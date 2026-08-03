#!/usr/bin/env python3
"""通过四个场地参考点标定 field 坐标系到 ROS map 坐标系的变换。"""

import argparse
import datetime
import math
import pathlib
import queue
import re
import statistics
import sys
import time


class CalibrationError(RuntimeError):
    """标定无法继续时抛出的错误。"""


class UserAbort(RuntimeError):
    """用户主动退出标定。"""


def wrap_angle(angle):
    """把角度归一化到 [-pi, pi)。"""

    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_to_yaw(rotation):
    """从 geometry_msgs/Quaternion 计算平面航向。"""

    sin_yaw = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
    cos_yaw = 1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z)
    return math.atan2(sin_yaw, cos_yaw)


def mean_yaw(values):
    """使用圆周平均计算多帧航向。"""

    values = tuple(values)
    if not values:
        raise CalibrationError("没有可用于航向平均的样本")
    return math.atan2(
        sum(math.sin(value) for value in values),
        sum(math.cos(value) for value in values),
    )


def build_reference_points(field_size_x, field_size_y, inset_x, inset_y):
    """生成机器人中心在四角内缩参考点处的已知 field 坐标。"""

    return (
        {
            "key": "right_bottom",
            "label": "右下",
            "field_x": field_size_x - inset_x,
            "field_y": inset_y,
        },
        {
            "key": "left_bottom",
            "label": "左下",
            "field_x": inset_x,
            "field_y": inset_y,
        },
        {
            "key": "right_top",
            "label": "右上",
            "field_x": field_size_x - inset_x,
            "field_y": field_size_y - inset_y,
        },
        {
            "key": "left_top",
            "label": "左上",
            "field_x": inset_x,
            "field_y": field_size_y - inset_y,
        },
    )


def transform_field_to_map(field_x, field_y, origin_x, origin_y, yaw):
    """使用 field_origin_in_map 把 field 点转换到 map。"""

    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    return (
        origin_x + cos_yaw * field_x - sin_yaw * field_y,
        origin_y + sin_yaw * field_x + cos_yaw * field_y,
    )


def fit_rigid_transform(reference_points, captures):
    """使用全部参考点最小二乘拟合 map = R(yaw) * field + origin。"""

    if len(reference_points) != len(captures) or len(captures) < 2:
        raise CalibrationError("参考点与采集点数量不一致")

    field_center_x = statistics.fmean(point["field_x"] for point in reference_points)
    field_center_y = statistics.fmean(point["field_y"] for point in reference_points)
    map_center_x = statistics.fmean(point["map_x"] for point in captures)
    map_center_y = statistics.fmean(point["map_y"] for point in captures)

    dot_sum = 0.0
    cross_sum = 0.0
    field_energy = 0.0
    scale_numerator = 0.0
    centered_pairs = []
    for reference, capture in zip(reference_points, captures):
        field_x = reference["field_x"] - field_center_x
        field_y = reference["field_y"] - field_center_y
        map_x = capture["map_x"] - map_center_x
        map_y = capture["map_y"] - map_center_y
        dot_sum += field_x * map_x + field_y * map_y
        cross_sum += field_x * map_y - field_y * map_x
        field_energy += field_x * field_x + field_y * field_y
        centered_pairs.append((field_x, field_y, map_x, map_y))

    if field_energy <= 1e-12 or math.hypot(dot_sum, cross_sum) <= 1e-12:
        raise CalibrationError("四个参考点退化，无法计算场地朝向")

    yaw = math.atan2(cross_sum, dot_sum)
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    origin_x = map_center_x - (cos_yaw * field_center_x - sin_yaw * field_center_y)
    origin_y = map_center_y - (sin_yaw * field_center_x + cos_yaw * field_center_y)

    residuals = []
    for reference, capture in zip(reference_points, captures):
        predicted_x, predicted_y = transform_field_to_map(
            reference["field_x"],
            reference["field_y"],
            origin_x,
            origin_y,
            yaw,
        )
        residuals.append(math.hypot(capture["map_x"] - predicted_x,
                                    capture["map_y"] - predicted_y))

    for field_x, field_y, map_x, map_y in centered_pairs:
        rotated_x = cos_yaw * field_x - sin_yaw * field_y
        rotated_y = sin_yaw * field_x + cos_yaw * field_y
        scale_numerator += rotated_x * map_x + rotated_y * map_y
    scale = scale_numerator / field_energy

    return {
        "origin_x": origin_x,
        "origin_y": origin_y,
        "yaw": wrap_angle(yaw),
        "rms_error_m": math.sqrt(statistics.fmean(value * value for value in residuals)),
        "max_error_m": max(residuals),
        "estimated_scale": scale,
        "scale_error_ratio": abs(scale - 1.0),
        "residuals": residuals,
    }


def discover_workspace():
    """从源码位置或标准部署路径查找 restaurant_2026_ws。"""

    script_path = pathlib.Path(__file__).resolve()
    for parent in script_path.parents:
        if (parent / "src" / "restaurant_3d_clean").is_dir():
            return parent
    standard = pathlib.Path.home() / "restaurant_2026_ws"
    if standard.is_dir():
        return standard
    return pathlib.Path.cwd()


def default_output_path():
    timestamp = datetime.datetime.now().strftime("%Y%m%dT%H%M%S")
    return discover_workspace() / "logs" / "calibration" / (
        "navigation_field_{}.yaml".format(timestamp)
    )


def validate_arguments(args):
    """拒绝会生成无效几何或失控采样的参数。"""

    if args.field_size_x <= 0.0 or args.field_size_y <= 0.0:
        raise CalibrationError("场地长宽必须为正数")
    if not 0.0 < args.inset_x < args.field_size_x / 2.0:
        raise CalibrationError("inset-x 必须大于 0 且小于场地宽度的一半")
    if not 0.0 < args.inset_y < args.field_size_y / 2.0:
        raise CalibrationError("inset-y 必须大于 0 且小于场地高度的一半")
    if args.samples < 3:
        raise CalibrationError("每点采样数至少为 3")
    if args.sample_rate_hz <= 0.0 or args.tf_timeout_s <= 0.0 or args.max_tf_age_s <= 0.0:
        raise CalibrationError("采样频率、TF 超时和 TF 最大年龄必须为正数")
    if args.max_sample_deviation_m <= 0.0:
        raise CalibrationError("单点最大抖动阈值必须为正数")
    positive_relocalization_values = (
        ("service-timeout-s", args.service_timeout_s),
        ("relocalization-update-timeout-s", args.relocalization_update_timeout_s),
        ("relocalization-update-interval-s", args.relocalization_update_interval_s),
        ("max-amcl-position-std-m", args.max_amcl_position_std_m),
        ("max-amcl-yaw-std-rad", args.max_amcl_yaw_std_rad),
        ("max-relocalization-spread-m", args.max_relocalization_spread_m),
        ("max-relocalization-yaw-spread-rad", args.max_relocalization_yaw_spread_rad),
        ("max-amcl-tf-difference-m", args.max_amcl_tf_difference_m),
        ("max-amcl-tf-yaw-difference-rad", args.max_amcl_tf_yaw_difference_rad),
    )
    for name, value in positive_relocalization_values:
        if value <= 0.0:
            raise CalibrationError("{} 必须为正数".format(name))
    if args.relocalization_updates < 5:
        raise CalibrationError("relocalization-updates 至少为 5")
    if not 0.0 < args.min_interpoint_distance_ratio < 1.0:
        raise CalibrationError("min-interpoint-distance-ratio 必须在 (0, 1) 内")
    frame_pattern = re.compile(r"^[A-Za-z][A-Za-z0-9_/]*$")
    for name, value in (("map-frame", args.map_frame), ("base-frame", args.base_frame)):
        if not frame_pattern.fullmatch(value):
            raise CalibrationError("{} 包含不安全字符：{}".format(name, value))
    ros_name_pattern = re.compile(r"^/[A-Za-z][A-Za-z0-9_/]*$")
    for name, value in (
        ("amcl-pose-topic", args.amcl_pose_topic),
        ("global-localization-service", args.global_localization_service),
        ("nomotion-update-service", args.nomotion_update_service),
    ):
        if not ros_name_pattern.fullmatch(value):
            raise CalibrationError("{} 必须是安全的绝对 ROS 名称：{}".format(name, value))


def capture_stable_pose(tf_buffer, rospy, args):
    """连续读取多帧 TF，并返回稳定的平均位姿。"""

    samples = []
    rate = rospy.Rate(args.sample_rate_hz)
    last_stamp_s = None
    deadline = time.monotonic() + max(5.0, args.samples / args.sample_rate_hz * 4.0)
    while len(samples) < args.samples:
        if time.monotonic() >= deadline:
            raise CalibrationError("等待递增且新鲜的 TF 样本超时")
        transform = tf_buffer.lookup_transform(
            args.map_frame,
            args.base_frame,
            rospy.Time(0),
            rospy.Duration(args.tf_timeout_s),
        )
        stamp_s = float(transform.header.stamp.to_sec())
        now_s = float(rospy.Time.now().to_sec())
        age_s = now_s - stamp_s
        if (
            not math.isfinite(stamp_s)
            or stamp_s <= 0.0
            or not math.isfinite(age_s)
            or age_s < -0.5
            or age_s > args.max_tf_age_s
            or (last_stamp_s is not None and stamp_s <= last_stamp_s)
        ):
            rate.sleep()
            continue
        translation = transform.transform.translation
        yaw = quaternion_to_yaw(transform.transform.rotation)
        if not all(math.isfinite(value) for value in (translation.x, translation.y, yaw)):
            raise CalibrationError("TF 中出现 NaN 或 Inf")
        samples.append((translation.x, translation.y, yaw))
        last_stamp_s = stamp_s
        rate.sleep()

    map_x = statistics.fmean(sample[0] for sample in samples)
    map_y = statistics.fmean(sample[1] for sample in samples)
    map_yaw = mean_yaw(sample[2] for sample in samples)
    max_deviation = max(
        math.hypot(sample[0] - map_x, sample[1] - map_y) for sample in samples
    )
    yaw_deviation = max(abs(wrap_angle(sample[2] - map_yaw)) for sample in samples)
    return {
        "map_x": map_x,
        "map_y": map_y,
        "map_yaw": map_yaw,
        "max_sample_deviation_m": max_deviation,
        "max_yaw_deviation_rad": yaw_deviation,
        "samples": len(samples),
    }


def pose_message_to_sample(message):
    """把 /amcl_pose 消息转换为重定位质量检查所需的数据。"""

    covariance = message.pose.covariance
    if len(covariance) != 36:
        raise CalibrationError("/amcl_pose 协方差不是 6x6 矩阵")
    pose = message.pose.pose
    values = (
        pose.position.x,
        pose.position.y,
        covariance[0],
        covariance[7],
        covariance[35],
    )
    if not all(math.isfinite(value) for value in values):
        raise CalibrationError("/amcl_pose 中出现 NaN 或 Inf")
    if covariance[0] < 0.0 or covariance[7] < 0.0 or covariance[35] < 0.0:
        raise CalibrationError("/amcl_pose 中出现负协方差")
    return {
        "map_x": pose.position.x,
        "map_y": pose.position.y,
        "map_yaw": quaternion_to_yaw(pose.orientation),
        "std_x_m": math.sqrt(covariance[0]),
        "std_y_m": math.sqrt(covariance[7]),
        "std_yaw_rad": math.sqrt(covariance[35]),
    }


def summarize_relocalization(samples, args):
    """汇总最近 AMCL 样本，并判断雷达重定位是否达到采集门槛。"""

    if not samples:
        raise CalibrationError("没有收到可用于判断重定位质量的 /amcl_pose")
    recent = samples[-min(5, len(samples)):]
    center_x = statistics.fmean(sample["map_x"] for sample in recent)
    center_y = statistics.fmean(sample["map_y"] for sample in recent)
    center_yaw = mean_yaw(sample["map_yaw"] for sample in recent)
    position_spread = max(
        math.hypot(sample["map_x"] - center_x, sample["map_y"] - center_y)
        for sample in recent
    )
    yaw_spread = max(
        abs(wrap_angle(sample["map_yaw"] - center_yaw)) for sample in recent
    )
    last = samples[-1]
    max_position_std = max(last["std_x_m"], last["std_y_m"])
    accepted = (
        max_position_std <= args.max_amcl_position_std_m
        and last["std_yaw_rad"] <= args.max_amcl_yaw_std_rad
        and position_spread <= args.max_relocalization_spread_m
        and yaw_spread <= args.max_relocalization_yaw_spread_rad
    )
    return {
        "map_x": center_x,
        "map_y": center_y,
        "map_yaw": center_yaw,
        "max_position_std_m": max_position_std,
        "yaw_std_rad": last["std_yaw_rad"],
        "position_spread_m": position_spread,
        "yaw_spread_rad": yaw_spread,
        "accepted": accepted,
    }


def relocalize_with_lidar(rospy, args):
    """触发 AMCL 全局定位，并在车辆静止时强制使用多帧雷达更新。"""

    try:
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty
    except ImportError as error:
        raise CalibrationError("找不到 AMCL 重定位所需的 ROS 消息或服务") from error

    print("正在等待 AMCL 雷达重定位服务……")
    rospy.wait_for_service(args.global_localization_service, timeout=args.service_timeout_s)
    rospy.wait_for_service(args.nomotion_update_service, timeout=args.service_timeout_s)
    global_localization = rospy.ServiceProxy(args.global_localization_service, Empty)
    request_nomotion_update = rospy.ServiceProxy(args.nomotion_update_service, Empty)

    # 必须在请求静止更新之前建立订阅，否则 AMCL 可能在临时订阅建立前就完成
    # 唯一一次强制更新，导致脚本错过消息并一直等待。
    pose_queue = queue.Queue(maxsize=50)

    def pose_callback(message):
        try:
            pose_queue.put_nowait(message)
        except queue.Full:
            try:
                pose_queue.get_nowait()
            except queue.Empty:
                pass
            pose_queue.put_nowait(message)

    subscriber = rospy.Subscriber(
        args.amcl_pose_topic,
        PoseWithCovarianceStamped,
        pose_callback,
        queue_size=10,
    )
    try:
        connection_deadline = time.monotonic() + args.service_timeout_s
        while subscriber.get_num_connections() == 0:
            if rospy.is_shutdown():
                raise UserAbort("ROS 已关闭，雷达重定位未完成")
            if time.monotonic() >= connection_deadline:
                raise CalibrationError("等待 {} 发布者连接超时".format(args.amcl_pose_topic))
            rospy.sleep(0.05)

        global_localization()
        print("已把 AMCL 粒子撒到整张地图，开始静止雷达更新。")

        samples = []
        for index in range(1, args.relocalization_updates + 1):
            if rospy.is_shutdown():
                raise UserAbort("ROS 已关闭，雷达重定位未完成")
            while True:
                try:
                    pose_queue.get_nowait()
                except queue.Empty:
                    break
            request_nomotion_update()
            try:
                message = pose_queue.get(timeout=args.relocalization_update_timeout_s)
            except queue.Empty as error:
                raise CalibrationError(
                    "第 {} 次静止雷达更新后没有收到 {}".format(
                        index, args.amcl_pose_topic
                    )
                ) from error
            sample = pose_message_to_sample(message)
            samples.append(sample)
            print(
                "  雷达更新 {}/{}：map=({:.3f}, {:.3f})，位置标准差=({:.3f}, {:.3f}) m，"
                "航向标准差={:.3f} rad".format(
                    index,
                    args.relocalization_updates,
                    sample["map_x"],
                    sample["map_y"],
                    sample["std_x_m"],
                    sample["std_y_m"],
                    sample["std_yaw_rad"],
                )
            )
            rospy.sleep(args.relocalization_update_interval_s)

        return summarize_relocalization(samples, args)
    finally:
        subscriber.unregister()


def print_relocalization_result(result):
    """输出雷达重定位候选位姿和自动质量检查。"""

    print(
        "雷达重定位候选：map=({:.4f}, {:.4f})，yaw={:.4f} rad".format(
            result["map_x"], result["map_y"], result["map_yaw"]
        )
    )
    print(
        "质量：位置标准差={:.4f} m，航向标准差={:.4f} rad，"
        "最近位置散布={:.4f} m，最近航向散布={:.4f} rad".format(
            result["max_position_std_m"],
            result["yaw_std_rad"],
            result["position_spread_m"],
            result["yaw_spread_rad"],
        )
    )


def captured_pose_matches_relocalization(capture, relocalization, args):
    """防止 AMCL 候选位姿与最终 TF 采样属于两个不同定位结果。"""

    position_error = math.hypot(
        capture["map_x"] - relocalization["map_x"],
        capture["map_y"] - relocalization["map_y"],
    )
    yaw_error = abs(wrap_angle(capture["map_yaw"] - relocalization["map_yaw"]))
    return (
        position_error <= args.max_amcl_tf_difference_m
        and yaw_error <= args.max_amcl_tf_yaw_difference_rad,
        position_error,
        yaw_error,
    )


def capture_all_points(args, reference_points):
    """按用户指定顺序交互采集右下、左下、右上、左上。"""

    try:
        import rospy
        import tf2_ros
    except ImportError as error:
        raise CalibrationError("找不到 ROS Python 模块，请在 ROS Noetic 环境运行") from error

    rospy.init_node("navigation_field_calibrator", anonymous=True)
    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
    tf_listener = tf2_ros.TransformListener(tf_buffer)
    rospy.sleep(0.8)

    captures = []
    for index, reference in enumerate(reference_points, start=1):
        while not rospy.is_shutdown():
            print()
            print("[{}/4] {}参考点".format(index, reference["label"]))
            print(
                "把机器人 base_footprint 中心移动到 field=({:.3f}, {:.3f}) m，"
                "完全停车后按回车。".format(reference["field_x"], reference["field_y"])
            )
            if args.radar_relocalize:
                prompt = "按回车开始雷达重定位；输入 q 回车退出："
            else:
                prompt = "按回车采集；输入 q 回车退出："
            answer = input(prompt).strip().lower()
            if answer in ("q", "quit", "exit"):
                raise UserAbort("用户主动退出")

            relocalization = None
            if args.radar_relocalize:
                try:
                    relocalization = relocalize_with_lidar(rospy, args)
                except Exception as error:  # ROS 服务异常类型因发行版而异。
                    print("雷达重定位失败：{}".format(error), file=sys.stderr)
                    print("请检查 /scan_filtered、/amcl_pose 和 AMCL 服务后重试。", file=sys.stderr)
                    continue
                print_relocalization_result(relocalization)
                if not relocalization["accepted"]:
                    print(
                        "雷达重定位未达到质量门槛，本次不采集。"
                        "场地对称时可在原地缓慢转动后重新尝试。",
                        file=sys.stderr,
                    )
                    continue
                confirmation = input(
                    "请在 RViz 确认雷达点与地图墙体重合；"
                    "按回车采集，输入 r 重新定位，输入 q 退出："
                ).strip().lower()
                if confirmation in ("q", "quit", "exit"):
                    raise UserAbort("用户主动退出")
                if confirmation in ("r", "retry"):
                    continue
                if confirmation:
                    print("无法识别输入，请重新放置并定位。", file=sys.stderr)
                    continue
            try:
                capture = capture_stable_pose(tf_buffer, rospy, args)
            except Exception as error:  # ROS 的 TF 异常类型因发行版而异。
                print("采集失败：{}".format(error), file=sys.stderr)
                print("请确认 map -> base_footprint 存在，然后重新按回车。", file=sys.stderr)
                continue

            if capture["max_sample_deviation_m"] > args.max_sample_deviation_m:
                print(
                    "单点位置抖动 {:.4f} m，超过阈值 {:.4f} m，本次不接受。".format(
                        capture["max_sample_deviation_m"], args.max_sample_deviation_m
                    ),
                    file=sys.stderr,
                )
                print("保持机器人静止后重新按回车。", file=sys.stderr)
                continue

            if relocalization is not None:
                matches, position_error, yaw_error = captured_pose_matches_relocalization(
                    capture, relocalization, args
                )
                if not matches:
                    print(
                        "AMCL 候选与最终 TF 不一致：位置差 {:.3f} m，航向差 {:.3f} rad；"
                        "本次不接受。".format(position_error, yaw_error),
                        file=sys.stderr,
                    )
                    continue

            if captures:
                previous_reference = reference_points[index - 2]
                previous_capture = captures[-1]
                expected_step = math.hypot(
                    reference["field_x"] - previous_reference["field_x"],
                    reference["field_y"] - previous_reference["field_y"],
                )
                observed_step = math.hypot(
                    capture["map_x"] - previous_capture["map_x"],
                    capture["map_y"] - previous_capture["map_y"],
                )
                if observed_step < expected_step * args.min_interpoint_distance_ratio:
                    print(
                        "与上一个采集点只相距 {:.3f} m，明显小于参考步长 {:.3f} m；"
                        "可能仍停留在旧定位，本次不接受。".format(
                            observed_step, expected_step
                        ),
                        file=sys.stderr,
                    )
                    continue

            capture["key"] = reference["key"]
            capture["label"] = reference["label"]
            captures.append(capture)
            print(
                "已记录 {}：map=({:.4f}, {:.4f}), yaw={:.4f} rad，最大抖动={:.4f} m".format(
                    reference["label"],
                    capture["map_x"],
                    capture["map_y"],
                    capture["map_yaw"],
                    capture["max_sample_deviation_m"],
                )
            )
            break

    if rospy.is_shutdown() and len(captures) != len(reference_points):
        raise UserAbort("ROS 已关闭，标定未完成")
    return captures


def format_yaml(args, reference_points, captures, result, corners, accepted):
    """生成不依赖 PyYAML 的可读标定报告。"""

    created_at = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
    lines = [
        "# 四点导航场地标定结果；仅在质量检查通过后写入路线配置。",
        'created_at: "{}"'.format(created_at),
        "calibration_type: four_point_rigid_2d",
        "map_frame: {}".format(args.map_frame),
        "base_frame: {}".format(args.base_frame),
        "field_size_m: {x: %.6f, y: %.6f}" % (args.field_size_x, args.field_size_y),
        "reference_inset_m: {x: %.6f, y: %.6f}" % (args.inset_x, args.inset_y),
        "reference_points:",
    ]
    for reference, capture, residual in zip(reference_points, captures, result["residuals"]):
        lines.extend(
            [
                "  {}:".format(reference["key"]),
                '    label: "{}"'.format(reference["label"]),
                "    field: {x: %.6f, y: %.6f}" % (
                    reference["field_x"], reference["field_y"]
                ),
                "    map: {x: %.6f, y: %.6f, yaw: %.6f}" % (
                    capture["map_x"], capture["map_y"], capture["map_yaw"]
                ),
                "    samples: {}".format(capture["samples"]),
                "    max_sample_deviation_m: {:.6f}".format(
                    capture["max_sample_deviation_m"]
                ),
                "    fit_residual_m: {:.6f}".format(residual),
            ]
        )
    lines.extend(
        [
            "transform:",
            "  field_origin_in_map: {x: %.6f, y: %.6f, yaw: %.6f}" % (
                result["origin_x"], result["origin_y"], result["yaw"]
            ),
            "field_corners_in_map:",
        ]
    )
    for key, label, field_x, field_y, map_x, map_y in corners:
        lines.extend(
            [
                "  {}:".format(key),
                '    label: "{}"'.format(label),
                "    field: {x: %.6f, y: %.6f}" % (field_x, field_y),
                "    map: {x: %.6f, y: %.6f}" % (map_x, map_y),
            ]
        )
    lines.extend(
        [
            "quality:",
            "  status: {}".format("accepted" if accepted else "needs_review"),
            "  rms_error_m: {:.6f}".format(result["rms_error_m"]),
            "  max_error_m: {:.6f}".format(result["max_error_m"]),
            "  estimated_scale: {:.6f}".format(result["estimated_scale"]),
            "  scale_error_ratio: {:.6f}".format(result["scale_error_ratio"]),
            "  max_allowed_rms_error_m: {:.6f}".format(args.max_rms_error_m),
            "  max_allowed_scale_error_ratio: {:.6f}".format(
                args.max_scale_error_ratio
            ),
            "",
        ]
    )
    return "\n".join(lines)


def calculate_corners(args, result):
    """计算四个真实墙角在 map 中的坐标，便于 RViz 复核。"""

    definitions = (
        ("right_bottom", "右下墙角", args.field_size_x, 0.0),
        ("left_bottom", "左下墙角", 0.0, 0.0),
        ("right_top", "右上墙角", args.field_size_x, args.field_size_y),
        ("left_top", "左上墙角", 0.0, args.field_size_y),
    )
    corners = []
    for key, label, field_x, field_y in definitions:
        map_x, map_y = transform_field_to_map(
            field_x,
            field_y,
            result["origin_x"],
            result["origin_y"],
            result["yaw"],
        )
        corners.append((key, label, field_x, field_y, map_x, map_y))
    return corners


def print_result(result, corners, accepted, output_path):
    """在终端输出可直接复制的 YAML 和四角 map 坐标。"""

    print()
    print("========== 四点标定结果 ==========")
    print(
        "field_origin_in_map: {x: %.6f, y: %.6f, yaw: %.6f}" % (
            result["origin_x"], result["origin_y"], result["yaw"]
        )
    )
    print("真实场地四个墙角在 map 中的坐标：")
    for _, label, _, _, map_x, map_y in corners:
        print("  {}: map=({:.6f}, {:.6f})".format(label, map_x, map_y))
    print(
        "质量：RMS={:.4f} m，最大残差={:.4f} m，估算比例={:.5f}".format(
            result["rms_error_m"], result["max_error_m"], result["estimated_scale"]
        )
    )
    print("结论：{}".format("通过" if accepted else "需要复核，禁止直接写入路线"))
    print("完整报告：{}".format(output_path))


def run_self_test():
    """使用无噪声合成四点验证拟合公式。"""

    references = build_reference_points(3.0, 3.0, 0.25, 0.25)
    expected_origin_x = 1.2
    expected_origin_y = -0.7
    expected_yaw = 0.63
    captures = []
    for reference in references:
        map_x, map_y = transform_field_to_map(
            reference["field_x"],
            reference["field_y"],
            expected_origin_x,
            expected_origin_y,
            expected_yaw,
        )
        captures.append({"map_x": map_x, "map_y": map_y})
    result = fit_rigid_transform(references, captures)
    assert abs(result["origin_x"] - expected_origin_x) < 1e-10
    assert abs(result["origin_y"] - expected_origin_y) < 1e-10
    assert abs(wrap_angle(result["yaw"] - expected_yaw)) < 1e-10
    assert result["rms_error_m"] < 1e-10
    assert result["scale_error_ratio"] < 1e-10
    quality_args = argparse.Namespace(
        max_amcl_position_std_m=0.20,
        max_amcl_yaw_std_rad=0.35,
        max_relocalization_spread_m=0.08,
        max_relocalization_yaw_spread_rad=0.20,
    )
    stable_samples = [
        {
            "map_x": 1.0 + index * 0.002,
            "map_y": -0.5 - index * 0.001,
            "map_yaw": 0.4 + index * 0.001,
            "std_x_m": 0.04,
            "std_y_m": 0.05,
            "std_yaw_rad": 0.08,
        }
        for index in range(5)
    ]
    assert summarize_relocalization(stable_samples, quality_args)["accepted"]
    unstable_samples = list(stable_samples)
    unstable_samples[-1] = dict(unstable_samples[-1], std_x_m=0.50)
    assert not summarize_relocalization(unstable_samples, quality_args)["accepted"]
    print("四点刚体拟合自检通过。")
    print("雷达重定位质量门槛自检通过。")


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="依次采集右下、左下、右上、左上参考点，计算 field_origin_in_map。"
    )
    parser.add_argument("--field-size-x", type=float, default=3.0, help="场地 x 尺寸，默认 3m")
    parser.add_argument("--field-size-y", type=float, default=3.0, help="场地 y 尺寸，默认 3m")
    parser.add_argument(
        "--inset-x", type=float, default=0.25,
        help="机器人中心距左右围板的参考内缩量，默认 0.25m",
    )
    parser.add_argument(
        "--inset-y", type=float, default=0.25,
        help="机器人中心距上下围板的参考内缩量，默认 0.25m",
    )
    parser.add_argument("--map-frame", default="map", help="地图坐标系名称")
    parser.add_argument("--base-frame", default="base_footprint", help="底盘中心坐标系名称")
    parser.add_argument(
        "--radar-relocalize",
        action="store_true",
        help="每个点采集前调用 AMCL 全局定位和静止雷达更新",
    )
    parser.add_argument("--amcl-pose-topic", default="/amcl_pose", help="AMCL 位姿话题")
    parser.add_argument(
        "--global-localization-service",
        default="/global_localization",
        help="AMCL 全局重定位服务",
    )
    parser.add_argument(
        "--nomotion-update-service",
        default="/request_nomotion_update",
        help="AMCL 静止更新服务",
    )
    parser.add_argument("--service-timeout-s", type=float, default=12.0, help="等待 AMCL 服务的秒数")
    parser.add_argument(
        "--relocalization-updates",
        type=int,
        default=16,
        help="每次全局重定位后的静止雷达更新次数",
    )
    parser.add_argument(
        "--relocalization-update-timeout-s",
        type=float,
        default=3.0,
        help="每次等待 AMCL 位姿更新的超时秒数",
    )
    parser.add_argument(
        "--relocalization-update-interval-s",
        type=float,
        default=0.30,
        help="静止雷达更新之间的间隔秒数",
    )
    parser.add_argument(
        "--max-amcl-position-std-m",
        type=float,
        default=0.20,
        help="允许的 AMCL 最大位置标准差",
    )
    parser.add_argument(
        "--max-amcl-yaw-std-rad",
        type=float,
        default=0.35,
        help="允许的 AMCL 最大航向标准差",
    )
    parser.add_argument(
        "--max-relocalization-spread-m",
        type=float,
        default=0.08,
        help="最近 AMCL 候选位置允许的最大散布",
    )
    parser.add_argument(
        "--max-relocalization-yaw-spread-rad",
        type=float,
        default=0.20,
        help="最近 AMCL 候选航向允许的最大散布",
    )
    parser.add_argument(
        "--max-amcl-tf-difference-m",
        type=float,
        default=0.20,
        help="AMCL 候选与最终 map TF 允许的最大位置差",
    )
    parser.add_argument(
        "--max-amcl-tf-yaw-difference-rad",
        type=float,
        default=0.35,
        help="AMCL 候选与最终 map TF 允许的最大航向差",
    )
    parser.add_argument(
        "--min-interpoint-distance-ratio",
        type=float,
        default=0.25,
        help="相邻实测距离相对参考距离的最低比例，用于拒绝仍停在旧定位的结果",
    )
    parser.add_argument("--samples", type=int, default=20, help="每个点连续采样帧数")
    parser.add_argument("--sample-rate-hz", type=float, default=10.0, help="采样频率")
    parser.add_argument("--tf-timeout-s", type=float, default=1.0, help="每次 TF 查询超时")
    parser.add_argument(
        "--max-tf-age-s", type=float, default=1.0,
        help="采样 TF 允许的最大时间戳年龄",
    )
    parser.add_argument(
        "--max-sample-deviation-m", type=float, default=0.015,
        help="单个参考点允许的最大位置抖动",
    )
    parser.add_argument(
        "--max-rms-error-m", type=float, default=0.05,
        help="四点刚体拟合允许的最大 RMS 残差",
    )
    parser.add_argument(
        "--max-scale-error-ratio", type=float, default=0.03,
        help="地图估算比例相对 1.0 的最大允许误差",
    )
    parser.add_argument("--output", type=pathlib.Path, help="完整 YAML 报告输出路径")
    parser.add_argument("--self-test", action="store_true", help="只运行数学自检，不连接 ROS")
    return parser.parse_args()


def main():
    args = parse_arguments()
    if args.self_test:
        run_self_test()
        return 0

    try:
        validate_arguments(args)
        references = build_reference_points(
            args.field_size_x, args.field_size_y, args.inset_x, args.inset_y
        )
        print("四点导航场地标定不会发布 /cmd_vel，也不会启动导航。")
        print("采集顺序：右下 -> 左下 -> 右上 -> 左上。")
        print("参考点是 base_footprint 中心位置，不是车壳边缘或墙角本身。")
        print("默认四点距离围板 0.25m；如果现场标记不同，请通过 --inset-x/y 指定。")
        if args.radar_relocalize:
            print("雷达重定位模式已开启：每次搬车后自动调用 AMCL 全局定位和静止更新。")
            print("自动检查通过后，仍必须在 RViz 确认雷达点与地图墙体重合。")
        captures = capture_all_points(args, references)
        result = fit_rigid_transform(references, captures)
        corners = calculate_corners(args, result)
        accepted = (
            result["rms_error_m"] <= args.max_rms_error_m
            and result["scale_error_ratio"] <= args.max_scale_error_ratio
        )
        output_path = (args.output or default_output_path()).expanduser().resolve()
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(
            format_yaml(args, references, captures, result, corners, accepted),
            encoding="utf-8",
        )
        print_result(result, corners, accepted, output_path)
        return 0 if accepted else 2
    except UserAbort as error:
        print("标定已取消：{}".format(error), file=sys.stderr)
        return 130
    except (CalibrationError, KeyboardInterrupt, EOFError) as error:
        print("标定失败：{}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
