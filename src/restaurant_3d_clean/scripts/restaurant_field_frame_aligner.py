#!/usr/bin/env python3
"""从占据栅格外框自动建立正交的比赛 field 坐标系。"""

import json
import hashlib
import datetime
import math
import os
import pathlib
import sys
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse
from visualization_msgs.msg import Marker, MarkerArray

# 避免 rosrun/catkin 包装器目录中的同名可执行包装器遮蔽真实验证器源码。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from field_asset_validator import source_asset_metadata


def normalize_angle(angle):
    """把角度归一化到 [-pi, pi)。"""

    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(quaternion):
    """只提取平面导航需要的 yaw，避免依赖旧版 tf Python 包。"""

    numerator = 2.0 * (
        quaternion.w * quaternion.z + quaternion.x * quaternion.y
    )
    denominator = 1.0 - 2.0 * (
        quaternion.y * quaternion.y + quaternion.z * quaternion.z
    )
    return math.atan2(numerator, denominator)


def unwrap_line_angle_near(angle, reference):
    """直线方向以 pi 为周期，把 angle 展开到 reference 附近。"""

    while angle - reference > math.pi / 2.0:
        angle -= math.pi
    while angle - reference <= -math.pi / 2.0:
        angle += math.pi
    return angle


def rotate_point(x_value, y_value, yaw):
    cosine = math.cos(yaw)
    sine = math.sin(yaw)
    return (
        cosine * x_value - sine * y_value,
        sine * x_value + cosine * y_value,
    )


def line_concentration_score(points, tangent_angle, bin_width, top_bin_count):
    """用简化 Hough 投影评价某一方向上直线的集中程度。"""

    normal_x = -math.sin(tangent_angle)
    normal_y = math.cos(tangent_angle)
    counts = {}
    for point_x, point_y in points:
        projection = point_x * normal_x + point_y * normal_y
        key = int(round(projection / bin_width))
        counts[key] = counts.get(key, 0) + 1
    strongest = sorted(counts.values(), reverse=True)[:top_bin_count]
    return sum(value * value for value in strongest)


def best_line_angle(points, expected_angle, resolution, search_degrees,
                    step_degrees, top_bin_count):
    """在期望方向附近寻找墙体最集中的直线方向。"""

    step_count = int(round(search_degrees / step_degrees))
    best = None
    bin_width = resolution * 0.70
    for index in range(-step_count, step_count + 1):
        offset_degrees = index * step_degrees
        angle = expected_angle + math.radians(offset_degrees)
        score = line_concentration_score(points, angle, bin_width, top_bin_count)
        key = (score, -abs(offset_degrees), -offset_degrees)
        if best is None or key > best[0]:
            best = (key, angle)
    return unwrap_line_angle_near(best[1], expected_angle), best[0][0]


def projection_histogram(points, axis, bin_width):
    counts = {}
    for point_x, point_y in points:
        projection = point_x * axis[0] + point_y * axis[1]
        key = int(round(projection / bin_width))
        counts[key] = counts.get(key, 0) + 1
    return counts


def select_boundary_pair(points, axis, expected_length, resolution,
                         length_tolerance, minimum_support):
    """选择相距约 3m、支持度最高的一对外墙。"""

    counts = projection_histogram(points, axis, resolution)
    candidates = sorted(
        (key, count) for key, count in counts.items() if count >= minimum_support
    )
    best = None
    for first_index, (first_key, first_count) in enumerate(candidates):
        for second_key, second_count in candidates[first_index + 1:]:
            separation = abs(second_key - first_key) * resolution
            error = abs(separation - expected_length)
            if error > length_tolerance:
                continue
            # 两侧都必须有足够墙体；同时优先选择更接近规则边长的一对。
            score = (
                2.0 * min(first_count, second_count)
                + 0.25 * (first_count + second_count)
                - 8.0 * error / resolution
            )
            key = (score, -error, min(first_count, second_count))
            if best is None or key > best[0]:
                best = (
                    key,
                    first_key * resolution,
                    second_key * resolution,
                    first_count,
                    second_count,
                    separation,
                )
    if best is None:
        raise ValueError("没有找到相距约 {:.3f}m 的两条外墙".format(expected_length))
    return {
        "first": best[1],
        "second": best[2],
        "first_support": best[3],
        "second_support": best[4],
        "separation": best[5],
    }


def corner_from_projections(axis_x, axis_y, projection_x, projection_y):
    return (
        axis_x[0] * projection_x + axis_y[0] * projection_y,
        axis_x[1] * projection_x + axis_y[1] * projection_y,
    )


def calculate_alignment(points, resolution, settings, start_reference):
    """从占用点计算场地原点、正交方向和质量指标。"""

    # 先用“建图起始机器人在 field 中的已知位姿”反推出大致外参。
    # 这一步决定四个外框角中哪一个才是原点，不能简单选择离机器人最近的角。
    start_model_yaw = normalize_angle(
        start_reference[2] - settings["expected_start_yaw_field"]
    )
    rotated_start = rotate_point(
        settings["expected_start_x_field"],
        settings["expected_start_y_field"],
        start_model_yaw,
    )
    modeled_origin = (
        start_reference[0] - rotated_start[0],
        start_reference[1] - rotated_start[1],
    )

    raw_yaw_x, score_x = best_line_angle(
        points,
        start_model_yaw,
        resolution,
        settings["angle_search_degrees"],
        settings["angle_step_degrees"],
        settings["hough_top_bin_count"],
    )
    raw_yaw_y, score_y = best_line_angle(
        points,
        start_model_yaw + math.pi / 2.0,
        resolution,
        settings["angle_search_degrees"],
        settings["angle_step_degrees"],
        settings["hough_top_bin_count"],
    )

    # 若两组墙分别为 89° 和 91°，把各自误差对称分摊到严格正交的两条轴。
    yaw_x_from_y = unwrap_line_angle_near(
        raw_yaw_y - math.pi / 2.0, raw_yaw_x
    )
    corrected_yaw_x = normalize_angle((raw_yaw_x + yaw_x_from_y) / 2.0)
    corrected_yaw_y = normalize_angle(corrected_yaw_x + math.pi / 2.0)
    orthogonality_error = normalize_angle(raw_yaw_y - raw_yaw_x - math.pi / 2.0)

    unsigned_axis_x = (math.cos(corrected_yaw_x), math.sin(corrected_yaw_x))
    unsigned_axis_y = (math.cos(corrected_yaw_y), math.sin(corrected_yaw_y))
    boundary_x = select_boundary_pair(
        points,
        unsigned_axis_x,
        settings["field_size_x_m"],
        resolution,
        settings["side_length_tolerance_m"],
        settings["minimum_side_support_cells"],
    )
    boundary_y = select_boundary_pair(
        points,
        unsigned_axis_y,
        settings["field_size_y_m"],
        resolution,
        settings["side_length_tolerance_m"],
        settings["minimum_side_support_cells"],
    )

    corners = []
    for projection_x in (boundary_x["first"], boundary_x["second"]):
        for projection_y in (boundary_y["first"], boundary_y["second"]):
            map_corner = corner_from_projections(
                unsigned_axis_x, unsigned_axis_y, projection_x, projection_y
            )
            distance = math.hypot(
                map_corner[0] - modeled_origin[0],
                map_corner[1] - modeled_origin[1],
            )
            corners.append((distance, projection_x, projection_y, map_corner))
    corners.sort(key=lambda entry: entry[0])
    model_corner_distance, origin_projection_x, origin_projection_y, origin = corners[0]

    opposite_projection_x = (
        boundary_x["second"]
        if origin_projection_x == boundary_x["first"]
        else boundary_x["first"]
    )
    opposite_projection_y = (
        boundary_y["second"]
        if origin_projection_y == boundary_y["first"]
        else boundary_y["first"]
    )
    sign_x = 1.0 if opposite_projection_x > origin_projection_x else -1.0
    sign_y = 1.0 if opposite_projection_y > origin_projection_y else -1.0
    axis_x = (sign_x * unsigned_axis_x[0], sign_x * unsigned_axis_x[1])
    axis_y = (sign_y * unsigned_axis_y[0], sign_y * unsigned_axis_y[1])
    handedness = axis_x[0] * axis_y[1] - axis_x[1] * axis_y[0]
    field_yaw = normalize_angle(
        corrected_yaw_x + (math.pi if sign_x < 0.0 else 0.0)
    )
    measured_x = abs(opposite_projection_x - origin_projection_x)
    measured_y = abs(opposite_projection_y - origin_projection_y)

    model_origin_error = math.hypot(
        origin[0] - modeled_origin[0], origin[1] - modeled_origin[1]
    )
    origin_to_start_distance = math.hypot(
        origin[0] - start_reference[0], origin[1] - start_reference[1]
    )
    model_yaw_error = abs(normalize_angle(field_yaw - start_model_yaw))

    quality_reasons = []
    if handedness < 0.99:
        quality_reasons.append("所选起点角不能形成右手正交坐标系")
    if abs(measured_x - settings["field_size_x_m"]) > settings["side_length_tolerance_m"]:
        quality_reasons.append("x 边长偏差过大")
    if abs(measured_y - settings["field_size_y_m"]) > settings["side_length_tolerance_m"]:
        quality_reasons.append("y 边长偏差过大")
    if abs(orthogonality_error) > math.radians(settings["max_raw_orthogonality_error_degrees"]):
        quality_reasons.append("两组原始墙方向偏离直角过大")
    if model_origin_error > settings["max_origin_model_error_m"]:
        quality_reasons.append("墙角原点与建图起始模型不一致")
    if model_yaw_error > math.radians(settings["max_yaw_model_error_degrees"]):
        quality_reasons.append("墙方向与建图起始朝向不一致")

    result = {
        "status": "accepted" if not quality_reasons else "needs_review",
        "quality_reasons": quality_reasons,
        "origin_x": origin[0],
        "origin_y": origin[1],
        "yaw": field_yaw,
        "raw_yaw_x": raw_yaw_x,
        "raw_yaw_y": raw_yaw_y,
        "corrected_yaw_x": field_yaw,
        "corrected_yaw_y": normalize_angle(field_yaw + math.pi / 2.0),
        "raw_orthogonality_error_degrees": math.degrees(orthogonality_error),
        "measured_size_x_m": measured_x,
        "measured_size_y_m": measured_y,
        "origin_to_start_distance_m": origin_to_start_distance,
        "model_corner_distance_m": model_corner_distance,
        "start_model_origin_error_m": model_origin_error,
        "start_model_yaw_error_degrees": math.degrees(model_yaw_error),
        "axis_x": axis_x,
        "axis_y": axis_y,
        "handedness": handedness,
        "line_score_x": score_x,
        "line_score_y": score_y,
        "side_support_x": [
            boundary_x["first_support"], boundary_x["second_support"]
        ],
        "side_support_y": [
            boundary_y["first_support"], boundary_y["second_support"]
        ],
        "detected_corners_map": [entry[3] for entry in corners],
        "start_reference_map": start_reference,
        "modeled_origin_map": modeled_origin,
    }
    return result


def format_report(result, settings, map_frame, field_frame, occupied_count, resolution,
                  source_assets, generation_parameters):
    parameters_json = json.dumps(
        generation_parameters, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    )
    parameters_sha256 = hashlib.sha256(parameters_json.encode("utf-8")).hexdigest()
    generated_at_utc = datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="seconds"
    ).replace("+00:00", "Z")
    lines = [
        "# 自动场地坐标识别报告；由 restaurant_field_frame_aligner.py 生成。",
        "version: 2",
        "status: {}".format(result["status"]),
        "map_frame: {}".format(map_frame),
        "field_frame: {}".format(field_frame),
        "source_assets:",
        "  map_yaml: {}".format(source_assets["map_yaml"]),
        "  map_yaml_sha256: {}".format(source_assets["map_yaml_sha256"]),
        "  map_image: {}".format(source_assets["map_image"]),
        "  map_image_sha256: {}".format(source_assets["map_image_sha256"]),
        "generation:",
        "  algorithm: outer_wall_orthogonal_v2",
        "  generated_at_utc: \"{}\"".format(generated_at_utc),
        "  parameters_sha256: {}".format(parameters_sha256),
        "  parameters: {}".format(parameters_json),
        "coordinate_definition:",
        "  origin: start_pose_inferred_outer_corner",
        "  x_axis_endpoint: [3.0, 0.0]",
        "  y_axis_endpoint: [0.0, 3.0]",
        "  opposite_corner: [3.0, 3.0]",
        "field_origin_in_map: {x: %.6f, y: %.6f, yaw: %.9f}" % (
            result["origin_x"], result["origin_y"], result["yaw"]
        ),
        "field_size_m: {x: %.6f, y: %.6f}" % (
            settings["field_size_x_m"], settings["field_size_y_m"]
        ),
        "measured_size_m: {x: %.6f, y: %.6f}" % (
            result["measured_size_x_m"], result["measured_size_y_m"]
        ),
        "raw_wall_yaw_rad: {x: %.9f, y: %.9f}" % (
            result["raw_yaw_x"], result["raw_yaw_y"]
        ),
        "corrected_wall_yaw_rad: {x: %.9f, y: %.9f}" % (
            result["corrected_yaw_x"], result["corrected_yaw_y"]
        ),
        "raw_orthogonality_error_degrees: %.6f" % (
            result["raw_orthogonality_error_degrees"]
        ),
        "map_resolution_m: %.6f" % resolution,
        "occupied_cell_count: {}".format(occupied_count),
        "quality:",
        "  acceptance_limits:",
        "    side_length_tolerance_m: %.6f" % settings["side_length_tolerance_m"],
        "    max_origin_model_error_m: %.6f" % settings["max_origin_model_error_m"],
        "    max_yaw_model_error_degrees: %.6f" % settings["max_yaw_model_error_degrees"],
        "    max_raw_orthogonality_error_degrees: %.6f" % (
            settings["max_raw_orthogonality_error_degrees"]
        ),
        "  origin_to_start_distance_m: %.6f" % result["origin_to_start_distance_m"],
        "  model_corner_distance_m: %.6f" % result["model_corner_distance_m"],
        "  start_model_origin_error_m: %.6f" % result["start_model_origin_error_m"],
        "  start_model_yaw_error_degrees: %.6f" % (
            result["start_model_yaw_error_degrees"]
        ),
        "  handedness: %.6f" % result["handedness"],
        "  reasons:",
    ]
    if result["quality_reasons"]:
        lines.extend("    - {}".format(reason) for reason in result["quality_reasons"])
    else:
        lines[-1] = "  reasons: []"
    lines.append("detected_corners_map:")
    for index, corner in enumerate(result["detected_corners_map"]):
        lines.append("  - {index: %d, x: %.6f, y: %.6f}" % (index, corner[0], corner[1]))
    lines.append("")
    return "\n".join(lines)


class FieldFrameAligner:
    def __init__(self):
        self._lock = threading.RLock()
        self._map = None
        self._last_calculation_wall_time = 0.0
        self._result = None
        self._captured_start_reference = None

        self._map_frame = rospy.get_param("~map_frame", "map")
        self._field_frame = rospy.get_param("~field_frame", "field")
        self._base_frame = rospy.get_param("~base_frame", "base_footprint")
        self._map_topic = rospy.get_param("~map_topic", "/map")
        self._result_topic = rospy.get_param(
            "~result_topic", "/restaurant_field_alignment/result"
        )
        self._marker_topic = rospy.get_param(
            "~marker_topic", "/restaurant_field_alignment/markers"
        )
        self._report_file = str(rospy.get_param("~report_file", "")).strip()
        self._write_report_on_accept = bool(
            rospy.get_param("~write_report_on_accept", False)
        )
        self._broadcast_needs_review = bool(
            rospy.get_param("~broadcast_needs_review", False)
        )
        self._auto_recalculate = bool(rospy.get_param("~auto_recalculate", True))
        self._auto_period = float(rospy.get_param("~auto_recalculate_period_s", 2.0))
        self._publish_rate = float(rospy.get_param("~publish_rate_hz", 10.0))
        self._capture_start_from_tf = bool(
            rospy.get_param("~capture_start_pose_from_tf", False)
        )
        self._maximum_occupied_points = int(
            rospy.get_param("~maximum_occupied_points", 20000)
        )
        self._minimum_occupied_cells = int(
            rospy.get_param("~minimum_occupied_cells", 100)
        )
        self._occupied_threshold = int(rospy.get_param("~occupied_threshold", 65))

        self._fallback_start_reference = (
            float(rospy.get_param("~start_reference_map_x", 0.0)),
            float(rospy.get_param("~start_reference_map_y", 0.0)),
            float(rospy.get_param("~start_heading_map_yaw", 0.0)),
        )
        self._settings = {
            "field_size_x_m": float(rospy.get_param("~field_size_x_m", 3.0)),
            "field_size_y_m": float(rospy.get_param("~field_size_y_m", 3.0)),
            "expected_start_x_field": float(
                rospy.get_param("~expected_start_x_field", 0.25)
            ),
            "expected_start_y_field": float(
                rospy.get_param("~expected_start_y_field", 0.25)
            ),
            "expected_start_yaw_field": float(
                rospy.get_param("~expected_start_yaw_field", math.pi / 2.0)
            ),
            "angle_search_degrees": float(
                rospy.get_param("~angle_search_degrees", 15.0)
            ),
            "angle_step_degrees": float(
                rospy.get_param("~angle_step_degrees", 0.1)
            ),
            "hough_top_bin_count": int(
                rospy.get_param("~hough_top_bin_count", 10)
            ),
            "side_length_tolerance_m": float(
                rospy.get_param("~side_length_tolerance_m", 0.20)
            ),
            "minimum_side_support_cells": int(
                rospy.get_param("~minimum_side_support_cells", 8)
            ),
            "max_raw_orthogonality_error_degrees": float(
                rospy.get_param("~max_raw_orthogonality_error_degrees", 5.0)
            ),
            "max_origin_model_error_m": float(
                rospy.get_param("~max_origin_model_error_m", 0.50)
            ),
            "max_yaw_model_error_degrees": float(
                rospy.get_param("~max_yaw_model_error_degrees", 15.0)
            ),
        }
        self._validate_parameters()

        self._tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)
        self._tf_broadcaster = tf2_ros.TransformBroadcaster()
        self._result_publisher = rospy.Publisher(
            self._result_topic, String, queue_size=1, latch=True
        )
        self._marker_publisher = rospy.Publisher(
            self._marker_topic, MarkerArray, queue_size=1, latch=True
        )
        self._map_subscriber = rospy.Subscriber(
            self._map_topic, OccupancyGrid, self._map_callback, queue_size=1
        )
        self._recalculate_service = rospy.Service(
            "~recalculate", Trigger, self._recalculate_service_callback
        )
        self._save_service = rospy.Service(
            "~save_report", Trigger, self._save_service_callback
        )
        self._timer = rospy.Timer(
            rospy.Duration(1.0 / self._publish_rate), self._timer_callback
        )
        rospy.loginfo(
            "Field aligner waiting for %s; output TF is %s -> %s",
            self._map_topic,
            self._map_frame,
            self._field_frame,
        )

    def _validate_parameters(self):
        finite_values = list(self._fallback_start_reference) + list(self._settings.values())
        if not all(math.isfinite(float(value)) for value in finite_values):
            raise ValueError("自动建系参数必须全部为有限数")
        if self._field_frame == self._map_frame:
            raise ValueError("field_frame 不能与 map_frame 相同")
        if not 0 < self._occupied_threshold <= 100:
            raise ValueError("occupied_threshold 必须位于 (0, 100]")
        if self._minimum_occupied_cells < 20:
            raise ValueError("minimum_occupied_cells 不能小于 20")
        if self._maximum_occupied_points < self._minimum_occupied_cells:
            raise ValueError("maximum_occupied_points 不能小于 minimum_occupied_cells")
        if self._auto_period <= 0.0 or self._publish_rate <= 0.0:
            raise ValueError("自动重算周期和 TF 发布频率必须大于 0")
        if self._settings["angle_step_degrees"] <= 0.0:
            raise ValueError("angle_step_degrees 必须大于 0")
        if not 0.0 < self._settings["angle_search_degrees"] <= 45.0:
            raise ValueError("angle_search_degrees 必须位于 (0, 45]")

    def _map_callback(self, message):
        if not message.data or message.info.resolution <= 0.0:
            rospy.logwarn_throttle(5.0, "收到的 /map 元数据无效，暂不建立 field 坐标")
            return
        with self._lock:
            self._map = message
        if self._auto_recalculate:
            now = time.monotonic()
            if now - self._last_calculation_wall_time >= self._auto_period:
                self._calculate_and_publish()

    def _try_capture_start_reference(self):
        if not self._capture_start_from_tf or self._captured_start_reference is not None:
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._base_frame,
                rospy.Time(0),
                rospy.Duration(0.03),
            )
        except Exception:
            return
        quaternion = transform.transform.rotation
        yaw = yaw_from_quaternion(quaternion)
        self._captured_start_reference = (
            transform.transform.translation.x,
            transform.transform.translation.y,
            yaw,
        )
        rospy.loginfo(
            "Captured mapping start reference: map=(%.4f, %.4f), yaw=%.4f",
            self._captured_start_reference[0],
            self._captured_start_reference[1],
            self._captured_start_reference[2],
        )

    def _start_reference(self):
        return self._captured_start_reference or self._fallback_start_reference

    def _occupied_points(self, message):
        width = int(message.info.width)
        height = int(message.info.height)
        resolution = float(message.info.resolution)
        origin = message.info.origin
        quaternion = origin.orientation
        origin_yaw = yaw_from_quaternion(quaternion)
        cosine = math.cos(origin_yaw)
        sine = math.sin(origin_yaw)
        points = []
        for index, occupancy in enumerate(message.data):
            if occupancy < self._occupied_threshold:
                continue
            row, column = divmod(index, width)
            local_x = (column + 0.5) * resolution
            local_y = (row + 0.5) * resolution
            points.append((
                origin.position.x + cosine * local_x - sine * local_y,
                origin.position.y + sine * local_x + cosine * local_y,
            ))
        if len(points) > self._maximum_occupied_points:
            stride = int(math.ceil(len(points) / float(self._maximum_occupied_points)))
            points = points[::stride]
        return points

    def _calculate_and_publish(self):
        with self._lock:
            message = self._map
        if message is None:
            return False, "尚未收到 /map"
        self._last_calculation_wall_time = time.monotonic()
        self._try_capture_start_reference()
        points = self._occupied_points(message)
        if len(points) < self._minimum_occupied_cells:
            return False, "占用栅格不足：{} < {}".format(
                len(points), self._minimum_occupied_cells
            )
        try:
            result = calculate_alignment(
                points,
                float(message.info.resolution),
                self._settings,
                self._start_reference(),
            )
        except ValueError as error:
            rospy.logwarn_throttle(5.0, "自动 field 建系尚未通过：%s", error)
            return False, str(error)
        result["occupied_cell_count"] = len(points)
        result["map_resolution_m"] = float(message.info.resolution)
        with self._lock:
            self._result = result
        self._publish_result(result)
        if result["status"] == "accepted":
            if self._report_file and self._write_report_on_accept:
                self._write_report(result)
            rospy.loginfo_throttle(
                5.0,
                "Field alignment accepted: origin=(%.3f, %.3f), yaw=%.3f rad, "
                "size=(%.3f, %.3f)m",
                result["origin_x"], result["origin_y"], result["yaw"],
                result["measured_size_x_m"], result["measured_size_y_m"],
            )
            return True, "accepted"
        rospy.logwarn_throttle(
            5.0, "Field alignment needs review: %s", "; ".join(result["quality_reasons"])
        )
        return False, "; ".join(result["quality_reasons"])

    def _publish_result(self, result):
        serializable = dict(result)
        serializable["axis_x"] = list(result["axis_x"])
        serializable["axis_y"] = list(result["axis_y"])
        serializable["detected_corners_map"] = [
            list(corner) for corner in result["detected_corners_map"]
        ]
        serializable["start_reference_map"] = list(result["start_reference_map"])
        serializable["modeled_origin_map"] = list(result["modeled_origin_map"])
        self._result_publisher.publish(
            String(data=json.dumps(serializable, ensure_ascii=False, sort_keys=True))
        )
        self._marker_publisher.publish(self._build_markers())

    def _write_report(self, result):
        path = pathlib.Path(os.path.expanduser(self._report_file)).resolve()
        path.parent.mkdir(parents=True, exist_ok=True)
        suffix = ".field.yaml"
        if not path.name.endswith(suffix):
            raise OSError("field 报告文件名必须以 .field.yaml 结尾")
        map_path = path.with_name(path.name[:-len(suffix)] + ".yaml")
        try:
            source_assets = source_asset_metadata(map_path)
        except ValueError as error:
            raise OSError(str(error))
        start_reference = result["start_reference_map"]
        generation_parameters = dict(self._settings)
        generation_parameters.update({
            "map_frame": self._map_frame,
            "field_frame": self._field_frame,
            "base_frame": self._base_frame,
            "occupied_threshold": self._occupied_threshold,
            "minimum_occupied_cells": self._minimum_occupied_cells,
            "maximum_occupied_points": self._maximum_occupied_points,
            "start_reference_source": (
                "captured_tf" if self._captured_start_reference is not None
                else "configured_fallback"
            ),
            "start_reference_map": {
                "x": start_reference[0],
                "y": start_reference[1],
                "yaw": start_reference[2],
            },
        })
        report = format_report(
            result,
            self._settings,
            self._map_frame,
            self._field_frame,
            result["occupied_cell_count"],
            result["map_resolution_m"],
            source_assets,
            generation_parameters,
        )
        temporary = path.with_name(path.name + ".tmp")
        temporary.write_text(report, encoding="utf-8")
        os.replace(str(temporary), str(path))

    def _current_transform(self):
        with self._lock:
            result = self._result
        if result is not None and (
            result["status"] == "accepted" or self._broadcast_needs_review
        ):
            return result["origin_x"], result["origin_y"], result["yaw"]
        start_reference = self._start_reference()
        yaw = normalize_angle(
            start_reference[2] - self._settings["expected_start_yaw_field"]
        )
        start_offset = rotate_point(
            self._settings["expected_start_x_field"],
            self._settings["expected_start_y_field"],
            yaw,
        )
        return (
            start_reference[0] - start_offset[0],
            start_reference[1] - start_offset[1],
            yaw,
        )

    def _broadcast_transform(self):
        origin_x, origin_y, yaw = self._current_transform()
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = self._map_frame
        transform.child_frame_id = self._field_frame
        transform.transform.translation.x = origin_x
        transform.transform.translation.y = origin_y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        self._tf_broadcaster.sendTransform(transform)

    @staticmethod
    def _point(x_value, y_value, z_value=0.0):
        return Point(x=x_value, y=y_value, z=z_value)

    def _build_markers(self):
        size_x = self._settings["field_size_x_m"]
        size_y = self._settings["field_size_y_m"]
        marker_array = MarkerArray()
        stamp = rospy.Time.now()

        border = Marker()
        border.header.frame_id = self._field_frame
        border.header.stamp = stamp
        border.ns = "auto_field_border"
        border.id = 0
        border.type = Marker.LINE_LIST
        border.action = Marker.ADD
        border.pose.orientation.w = 1.0
        border.scale.x = 0.025
        border.color.r = 1.0
        border.color.g = 0.85
        border.color.b = 0.1
        border.color.a = 1.0
        border.points = [
            self._point(0.0, 0.0, 0.04), self._point(size_x, 0.0, 0.04),
            self._point(size_x, 0.0, 0.04), self._point(size_x, size_y, 0.04),
            self._point(size_x, size_y, 0.04), self._point(0.0, size_y, 0.04),
            self._point(0.0, size_y, 0.04), self._point(0.0, 0.0, 0.04),
        ]
        marker_array.markers.append(border)

        axes = Marker()
        axes.header.frame_id = self._field_frame
        axes.header.stamp = stamp
        axes.ns = "auto_field_axes"
        axes.id = 0
        axes.type = Marker.LINE_LIST
        axes.action = Marker.ADD
        axes.pose.orientation.w = 1.0
        axes.scale.x = 0.035
        axes.color.a = 1.0
        axes.points = [
            self._point(0.0, 0.0, 0.07), self._point(0.55, 0.0, 0.07),
            self._point(0.0, 0.0, 0.07), self._point(0.0, 0.55, 0.07),
        ]
        # LINE_LIST 只能统一颜色，因此轴使用醒目的白色，文字分别标明方向。
        axes.color.r = 1.0
        axes.color.g = 1.0
        axes.color.b = 1.0
        marker_array.markers.append(axes)

        labels = [
            (0.12, 0.10, "O (0,0)"),
            (size_x - 0.16, 0.10, "X (3,0)"),
            (0.14, size_y - 0.10, "Y (0,3)"),
            (size_x - 0.18, size_y - 0.10, "XY (3,3)"),
            (0.60, 0.10, "+x"),
            (0.10, 0.60, "+y"),
        ]
        for marker_id, (x_value, y_value, text) in enumerate(labels):
            marker = Marker()
            marker.header.frame_id = self._field_frame
            marker.header.stamp = stamp
            marker.ns = "auto_field_labels"
            marker.id = marker_id
            marker.type = Marker.TEXT_VIEW_FACING
            marker.action = Marker.ADD
            marker.pose.position = self._point(x_value, y_value, 0.12)
            marker.pose.orientation.w = 1.0
            marker.scale.z = 0.11
            marker.color.r = 1.0
            marker.color.g = 0.95
            marker.color.b = 0.25
            marker.color.a = 1.0
            marker.text = text
            marker_array.markers.append(marker)
        return marker_array

    def _timer_callback(self, _event):
        self._try_capture_start_reference()
        self._broadcast_transform()
        if self._result is not None:
            self._marker_publisher.publish(self._build_markers())

    def _recalculate_service_callback(self, _request):
        success, message = self._calculate_and_publish()
        with self._lock:
            result = self._result
        if result is not None:
            message = (
                "{}; origin=({:.4f},{:.4f}), yaw={:.6f}, size=({:.3f},{:.3f})".format(
                    message,
                    result["origin_x"], result["origin_y"], result["yaw"],
                    result["measured_size_x_m"], result["measured_size_y_m"],
                )
            )
        return TriggerResponse(success=success, message=message)

    def _save_service_callback(self, _request):
        with self._lock:
            result = self._result
        if not self._report_file:
            return TriggerResponse(success=False, message="没有配置 ~report_file")
        if result is None:
            return TriggerResponse(success=False, message="当前没有可保存的标定结果")
        try:
            self._write_report(result)
        except OSError as error:
            return TriggerResponse(success=False, message="写入报告失败：{}".format(error))
        return TriggerResponse(
            success=True,
            message="{}：{}".format(result["status"], self._report_file),
        )


def main():
    rospy.init_node("restaurant_field_frame_aligner")
    try:
        FieldFrameAligner()
    except (ValueError, KeyError) as error:
        rospy.logfatal("自动 field 建系参数错误：%s", error)
        return 1
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
