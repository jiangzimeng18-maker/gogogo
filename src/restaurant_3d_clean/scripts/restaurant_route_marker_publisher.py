#!/usr/bin/env python3
"""把全部导航目标、航向和执行顺序发布到 RViz。"""

import math
import pathlib
import sys

import rospy
from geometry_msgs.msg import Point
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

# Catkin 可执行包装器可能遮蔽 scripts/ 下的同级模块；始终优先使用源码目录。
SCRIPT_DIRECTORY = pathlib.Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))
from route_config import (  # noqa: E402
    resolve_motion_control,
    resolve_reference_points,
    resolve_route_points,
)


DO_HIGHLIGHT_START_EVENTS = {
    "VISION_HANDOFF_PROBE",
    "VISION_HANDOFF_ACCEPTED",
    "TRASH_DROP_REGION_START",
    "ACTION_START",
}
DO_HIGHLIGHT_END_EVENTS = {
    "TRASH_DROP_REGION_END",
    "ACTION_END",
    "ACTION_SKIP",
    "AUTO_ROUTE_SKIP",
}
ROUTE_HIGHLIGHT_END_EVENTS = {
    "ROUTE_END",
    "SEGMENT_TEST_PASS",
    "SEGMENT_TEST_FAIL",
    "FAULT_HOLD",
}


def normalized_event_label(point):
    return point[len("recovery_to_"):] if point.startswith("recovery_to_") else point


def next_highlight_label(event_type, point, current_label, do_labels):
    """根据运行事件更新唯一动态高亮；静止未执行的 do 点不高亮。"""
    normalized_point = normalized_event_label(point)
    if event_type == "NAV_START":
        return normalized_point
    if event_type in DO_HIGHLIGHT_START_EVENTS and normalized_point in do_labels:
        return normalized_point
    if event_type in DO_HIGHLIGHT_END_EVENTS and normalized_point == current_label:
        return None
    if event_type in ROUTE_HIGHLIGHT_END_EVENTS:
        return None
    return current_label


def finite_param(name):
    value = float(rospy.get_param(name))
    if not math.isfinite(value):
        raise ValueError("参数不是有限数：{}".format(name))
    return value


def heading_degrees_to_radians(value, label):
    degrees = float(value)
    if not math.isfinite(degrees) or not 0.0 <= degrees <= 360.0:
        raise ValueError("{}必须是 0~360° 的有限数".format(label))
    return math.radians(degrees % 360.0)


def field_to_map(field_x, field_y, field_yaw, origin):
    cosine = math.cos(origin[2])
    sine = math.sin(origin[2])
    return (
        origin[0] + cosine * field_x - sine * field_y,
        origin[1] + sine * field_x + cosine * field_y,
        math.atan2(math.sin(origin[2] + field_yaw), math.cos(origin[2] + field_yaw)),
    )


def map_point(x_value, y_value, z_value=0.0):
    return Point(x=x_value, y=y_value, z=z_value)


def field_point(field_x, field_y, origin, z_value=0.0):
    map_x, map_y, _ = field_to_map(field_x, field_y, 0.0, origin)
    return map_point(map_x, map_y, z_value)


def line_marker(namespace, marker_id, width, color, alpha):
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns = namespace
    marker.id = marker_id
    marker.type = Marker.LINE_LIST
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.scale.x = width
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = alpha
    return marker


def arrow_marker(namespace, marker_id, start, end, color):
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns = namespace
    marker.id = marker_id
    marker.type = Marker.ARROW
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.points = [start, end]
    marker.scale.x = 0.025
    marker.scale.y = 0.070
    marker.scale.z = 0.100
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = 1.0
    return marker


def text_marker(namespace, marker_id, position, text, color=(1.0, 1.0, 1.0), size=0.075):
    marker = Marker()
    marker.header.frame_id = "map"
    marker.ns = namespace
    marker.id = marker_id
    marker.type = Marker.TEXT_VIEW_FACING
    marker.action = Marker.ADD
    marker.pose.position = position
    marker.pose.orientation.w = 1.0
    marker.scale.z = size
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = 1.0
    marker.text = text
    return marker


def build_coordinate_markers(origin, field_size_x, field_size_y):
    """绘制 field 0.1m 网格，并同时标出 ROS map 原点用于检查整体偏移。"""
    result = MarkerArray()
    minor = line_marker("field_grid_minor_0p1m", 0, 0.004, (0.20, 0.75, 0.95), 0.24)
    major = line_marker("field_grid_major_0p5m", 0, 0.010, (0.25, 0.90, 1.00), 0.58)
    border = line_marker("field_border_3m", 0, 0.022, (1.00, 0.85, 0.10), 0.95)

    step = 0.1
    x_steps = int(round(field_size_x / step))
    y_steps = int(round(field_size_y / step))
    for index in range(x_steps + 1):
        field_x = index * step
        target = major if index % 5 == 0 else minor
        target.points.extend(
            [field_point(field_x, 0.0, origin, 0.025),
             field_point(field_x, field_size_y, origin, 0.025)]
        )
    for index in range(y_steps + 1):
        field_y = index * step
        target = major if index % 5 == 0 else minor
        target.points.extend(
            [field_point(0.0, field_y, origin, 0.025),
             field_point(field_size_x, field_y, origin, 0.025)]
        )

    border.points = [
        field_point(0.0, 0.0, origin, 0.035),
        field_point(field_size_x, 0.0, origin, 0.035),
        field_point(field_size_x, 0.0, origin, 0.035),
        field_point(field_size_x, field_size_y, origin, 0.035),
        field_point(field_size_x, field_size_y, origin, 0.035),
        field_point(0.0, field_size_y, origin, 0.035),
        field_point(0.0, field_size_y, origin, 0.035),
        field_point(0.0, 0.0, origin, 0.035),
    ]
    result.markers.extend([minor, major, border])

    field_origin = field_point(0.0, 0.0, origin, 0.055)
    result.markers.append(
        arrow_marker("field_axes", 0, field_origin,
                     field_point(0.45, 0.0, origin, 0.055), (1.0, 0.15, 0.10))
    )
    result.markers.append(
        arrow_marker("field_axes", 1, field_origin,
                     field_point(0.0, 0.45, origin, 0.055), (0.15, 1.0, 0.20))
    )
    result.markers.append(
        text_marker("field_axes_labels", 0, field_point(0.52, 0.0, origin, 0.09),
                    "field +x", (1.0, 0.25, 0.20), 0.09)
    )
    result.markers.append(
        text_marker("field_axes_labels", 1, field_point(0.0, 0.52, origin, 0.09),
                    "field +y", (0.20, 1.0, 0.30), 0.09)
    )
    result.markers.append(
        text_marker("field_axes_labels", 2, field_point(-0.08, -0.08, origin, 0.09),
                    "field(0,0)", (1.0, 0.90, 0.20), 0.09)
    )

    label_id = 0
    for index in range(0, x_steps + 1, 5):
        value = index * step
        result.markers.append(
            text_marker("field_x_ticks", label_id,
                        field_point(value, -0.08, origin, 0.07),
                        "{:.1f}".format(value), (0.65, 0.90, 1.0))
        )
        label_id += 1
    label_id = 0
    for index in range(0, y_steps + 1, 5):
        value = index * step
        result.markers.append(
            text_marker("field_y_ticks", label_id,
                        field_point(-0.08, value, origin, 0.07),
                        "{:.1f}".format(value), (0.65, 1.0, 0.75))
        )
        label_id += 1

    # map 原点和轴不经过 field 变换，用于直观看出两套坐标的平移与旋转关系。
    raw_map_origin = map_point(0.0, 0.0, 0.065)
    result.markers.append(
        arrow_marker("map_axes", 0, raw_map_origin, map_point(0.35, 0.0, 0.065),
                     (1.0, 0.0, 0.8))
    )
    result.markers.append(
        arrow_marker("map_axes", 1, raw_map_origin, map_point(0.0, 0.35, 0.065),
                     (0.25, 0.45, 1.0))
    )
    result.markers.append(
        text_marker("map_axes_labels", 0, map_point(0.0, -0.10, 0.10),
                    "map(0,0)", (1.0, 0.45, 1.0), 0.09)
    )
    return result


def load_route(field_size_x, field_size_y):
    origin = (
        finite_param("~field_origin_in_map/x"),
        finite_param("~field_origin_in_map/y"),
        finite_param("~field_origin_in_map/yaw"),
    )
    references = resolve_reference_points(
        rospy.get_param("~reference_points", None),
        field_size_x,
        field_size_y,
        require_complete=True,
    )
    motion_control = resolve_motion_control(rospy.get_param("~motion_control", None))
    configured = resolve_route_points(
        rospy.get_param("~route_points"), references, field_size_x, field_size_y,
        motion_control,
    )
    if not isinstance(configured, list) or len(configured) < 2:
        raise ValueError("route_points 至少需要起点和终点两行")

    poses = []
    previous_field_pose = None
    for index, entry in enumerate(configured):
        motion_mode = "normal_navigation"
        operation = ""
        if isinstance(entry, (list, tuple)) and len(entry) in (2, 3):
            field_x, field_y = float(entry[0]), float(entry[1])
            has_yaw = len(entry) == 3
            field_yaw = heading_degrees_to_radians(
                entry[2], "route_points[{}]/yaw_deg".format(index)
            ) if has_yaw else 0.0
            label = "point_{:02d}".format(index)
        elif isinstance(entry, dict) and "x" in entry and "y" in entry:
            if "yaw" in entry:
                raise ValueError(
                    "route_points[{}] 使用了旧 yaw(rad)，请改成 yaw_deg(0~360)".format(
                        index
                    )
                )
            field_x, field_y = float(entry["x"]), float(entry["y"])
            has_yaw = "yaw_deg" in entry
            field_yaw = heading_degrees_to_radians(
                entry.get("yaw_deg", 0.0),
                "route_points[{}]/yaw_deg".format(index),
            )
            label = str(entry.get("label", "point_{:02d}".format(index)))
            motion_mode = entry["motion_mode"]
            operation = str(entry.get("do", ""))
        else:
            raise ValueError("route_points[{}] 格式错误".format(index))
        if not all(math.isfinite(value) for value in (field_x, field_y, field_yaw)):
            raise ValueError("route_points[{}] 含非有限数".format(index))
        if index == 0 and not has_yaw:
            raise ValueError("route_points 第一行是起点，必须填写 yaw_deg")
        if not has_yaw and previous_field_pose is not None:
            delta_x = field_x - previous_field_pose[0]
            delta_y = field_y - previous_field_pose[1]
            field_yaw = previous_field_pose[2] if math.hypot(delta_x, delta_y) < 1e-6 else \
                math.atan2(delta_y, delta_x)
        field_pose = (field_x, field_y, field_yaw)
        poses.append(("point_{:02d}".format(index), label,
                      field_to_map(*field_pose, origin=origin), motion_mode,
                      operation))
        previous_field_pose = field_pose
    reference_poses = [
        (name, field_to_map(point["x"], point["y"], 0.0, origin))
        for name, point in references.items()
    ]
    return poses, reference_poses


def marker_color(marker, label):
    marker.color.a = 0.95
    if "餐具" in label:
        marker.color.r, marker.color.g, marker.color.b = 1.0, 0.55, 0.1
    elif "垃圾" in label or "投放" in label:
        marker.color.r, marker.color.g, marker.color.b = 0.95, 0.2, 0.25
    elif "返航" in label or "出发区" in label:
        marker.color.r, marker.color.g, marker.color.b = 0.2, 0.85, 0.35
    else:
        marker.color.r, marker.color.g, marker.color.b = 0.1, 0.65, 1.0


def build_markers(poses, reference_poses, current_target_label=None):
    now = rospy.Time.now()
    result = MarkerArray()

    for index, (name, (map_x, map_y, _)) in enumerate(reference_poses):
        reference = Marker()
        reference.header.frame_id = "map"
        reference.header.stamp = now
        reference.ns = "route_reference_points"
        reference.id = index
        reference.type = Marker.SPHERE
        reference.action = Marker.ADD
        reference.pose.position.x = map_x
        reference.pose.position.y = map_y
        reference.pose.position.z = 0.035
        reference.pose.orientation.w = 1.0
        reference.scale.x = reference.scale.y = 0.07
        reference.scale.z = 0.035
        if name.startswith("cup"):
            reference.color.r, reference.color.g, reference.color.b = 1.0, 0.55, 0.1
        elif name.startswith("trash"):
            reference.color.r, reference.color.g, reference.color.b = 0.95, 0.2, 0.25
        else:
            reference.color.r, reference.color.g, reference.color.b = 0.65, 0.25, 1.0
        reference.color.a = 0.95
        result.markers.append(reference)

        reference_label = Marker()
        reference_label.header.frame_id = "map"
        reference_label.header.stamp = now
        reference_label.ns = "route_reference_labels"
        reference_label.id = index
        reference_label.type = Marker.TEXT_VIEW_FACING
        reference_label.action = Marker.ADD
        reference_label.pose.position.x = map_x
        reference_label.pose.position.y = map_y + 0.07
        reference_label.pose.position.z = 0.16
        reference_label.pose.orientation.w = 1.0
        reference_label.scale.z = 0.08
        reference_label.color.r = reference_label.color.g = 1.0
        reference_label.color.b = 0.3
        reference_label.color.a = 1.0
        reference_label.text = name
        result.markers.append(reference_label)

    route_line = Marker()
    route_line.header.frame_id = "map"
    route_line.header.stamp = now
    route_line.ns = "route_order"
    route_line.id = 0
    route_line.type = Marker.LINE_STRIP
    route_line.action = Marker.ADD
    route_line.pose.orientation.w = 1.0
    route_line.scale.x = 0.025
    route_line.color.r, route_line.color.g, route_line.color.b, route_line.color.a = 0.2, 0.9, 1.0, 0.8
    for _, _, (map_x, map_y, _), _, _ in poses:
        route_line.points.append(Point(x=map_x, y=map_y, z=0.035))
    result.markers.append(route_line)

    precision_segments = line_marker(
        "route_precision_approach", 0, 0.045, (1.0, 0.15, 0.85), 0.95
    )
    for index in range(1, len(poses)):
        if poses[index][3] != "precision_approach":
            continue
        previous_map = poses[index - 1][2]
        current_map = poses[index][2]
        precision_segments.points.extend([
            Point(x=previous_map[0], y=previous_map[1], z=0.055),
            Point(x=current_map[0], y=current_map[1], z=0.055),
        ])
    result.markers.append(precision_segments)

    for index, (parameter, label, (map_x, map_y, map_yaw),
                motion_mode, operation) in enumerate(poses):
        arrow = Marker()
        arrow.header.frame_id = "map"
        arrow.header.stamp = now
        arrow.ns = "route_goals"
        arrow.id = 100 + index
        arrow.type = Marker.ARROW
        arrow.action = Marker.ADD
        arrow.pose.position.x = map_x
        arrow.pose.position.y = map_y
        arrow.pose.position.z = 0.06
        arrow.pose.orientation.z = math.sin(map_yaw / 2.0)
        arrow.pose.orientation.w = math.cos(map_yaw / 2.0)
        is_current_target = label == current_target_label
        # 只有当前正在接近或执行的点使用红色原尺寸箭头；未轮到的 do 点和
        # 普通过渡点都保持 0.4 倍，避免静态任务点长期遮挡地图和代价地图。
        linear_scale = 1.0 if is_current_target else 0.4
        arrow.scale.x = 0.24 * linear_scale
        arrow.scale.y = 0.055 * linear_scale
        arrow.scale.z = 0.055 * linear_scale
        if is_current_target:
            arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = (
                1.0, 0.0, 0.0, 1.0
            )
        else:
            marker_color(arrow, label)
        result.markers.append(arrow)

        text = Marker()
        text.header.frame_id = "map"
        text.header.stamp = now
        text.ns = "route_labels"
        text.id = 200 + index
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = map_x
        text.pose.position.y = map_y + (0.06 if index % 2 == 0 else -0.06)
        text.pose.position.z = 0.28 + 0.04 * (index % 2)
        text.pose.orientation.w = 1.0
        text.scale.z = 0.10
        text.color.r = text.color.g = text.color.b = text.color.a = 1.0
        text.text = (
            label + " [精确]"
            if motion_mode == "precision_approach" else label
        )
        result.markers.append(text)
    return result


def main():
    rospy.init_node("restaurant_route_marker_publisher")
    route_publisher = rospy.Publisher(
        "/restaurant_navigation/route_markers", MarkerArray, queue_size=1, latch=True
    )
    coordinate_publisher = rospy.Publisher(
        "/restaurant_navigation/coordinate_markers", MarkerArray, queue_size=1, latch=True
    )
    origin = (
        finite_param("~field_origin_in_map/x"),
        finite_param("~field_origin_in_map/y"),
        finite_param("~field_origin_in_map/yaw"),
    )
    field_size_x = finite_param("~field_size_x_m")
    field_size_y = finite_param("~field_size_y_m")
    route_poses, reference_poses = load_route(field_size_x, field_size_y)
    do_labels = {label for _, label, _, _, operation in route_poses if operation}
    coordinate_markers = build_coordinate_markers(origin, field_size_x, field_size_y)
    current_target = {"label": None}

    def event_callback(message):
        parts = message.data.split("\t", 2)
        if len(parts) != 3:
            return
        event_type, point, _ = parts
        current_target["label"] = next_highlight_label(
            event_type, point, current_target["label"], do_labels
        )

    rospy.Subscriber(
        "/restaurant_run/event", String, event_callback, queue_size=20
    )
    rate = rospy.Rate(1.0)
    initial_route_markers = build_markers(route_poses, reference_poses)
    rospy.loginfo(
        "Publishing %d route markers and %d coordinate markers",
        len(initial_route_markers.markers), len(coordinate_markers.markers)
    )
    while not rospy.is_shutdown():
        route_markers = build_markers(
            route_poses, reference_poses, current_target["label"]
        )
        route_publisher.publish(route_markers)
        coordinate_publisher.publish(coordinate_markers)
        rate.sleep()


if __name__ == "__main__":
    main()
