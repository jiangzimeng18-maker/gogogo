#!/usr/bin/env python3
"""用 Tag 1/2 对中底盘，再按 YAML 标称坐标执行一次机械臂抓取。"""

import csv
import json
import math
import os
import statistics
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone

import rospy
import tf2_geometry_msgs  # noqa: F401  注册 PointStamped 的 TF2 转换。
import tf2_ros
import yaml
from apriltag_ros.msg import AprilTagDetectionArray
from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

# catkin_install_python 会在 devel/lib 下生成包装器。必须把真实源码目录放在最前，
# 否则包装器可能把同名辅助文件当成可执行包装器再次导入。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from arm_sequence_common import (  # noqa: E402
    ArmController,
    SequenceError,
    execute_action_path,
    load_bound_sequence,
)


class AlignmentRecheckRequired(SequenceError):
    """第二道伸臂复核失准时返回底盘对准阶段，不进入永久故障。"""

    def __init__(self, message, measurement):
        super().__init__(message)
        self.measurement = measurement


def utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace(
        "+00:00", "Z"
    )


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_yaw(orientation):
    sin_yaw = 2.0 * (
        orientation.w * orientation.z + orientation.x * orientation.y
    )
    cos_yaw = 1.0 - 2.0 * (
        orientation.y * orientation.y + orientation.z * orientation.z
    )
    return math.atan2(sin_yaw, cos_yaw)


def finite_number(value, name, lower, upper):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SequenceError(f"~{name} 必须是数字")
    result = float(value)
    if not math.isfinite(result) or not lower <= result <= upper:
        raise SequenceError(f"~{name} 必须位于 [{lower}, {upper}]")
    return result


def positive_integer(value, name, lower, upper):
    if isinstance(value, bool) or not isinstance(value, int):
        raise SequenceError(f"~{name} 必须是整数")
    if not lower <= value <= upper:
        raise SequenceError(f"~{name} 必须位于 [{lower}, {upper}]")
    return value


SUPPORTED_TAG_OBJECTS = {
    1: ("cup", "水杯"),
    2: ("trash", "垃圾方块"),
}


def analyze_supported_tag_detections(message, max_age_s):
    """保留自动选目标所需的原始编号、帧年龄和逐项拒绝原因。"""
    now = rospy.Time.now()
    raw_ids = []
    tag_ids = set()
    latest_stamp_ns = 0
    valid_stamps_s = []
    ages_s = []
    rejections = []
    for index, detection in enumerate(message.detections):
        if not detection.id:
            raw_ids.append(None)
            rejections.append({"index": index, "reason": "missing_id"})
            continue
        tag_id = detection.id[0]
        raw_ids.append(tag_id)
        if tag_id not in SUPPORTED_TAG_OBJECTS:
            rejections.append(
                {"index": index, "tag_id": tag_id, "reason": "unsupported_id"}
            )
            continue
        position = detection.pose.pose.pose.position
        stamp = detection.pose.header.stamp
        age = (now - stamp).to_sec() if not stamp.is_zero() else math.inf
        ages_s.append(age if math.isfinite(age) else None)
        if not all(
            math.isfinite(value)
            for value in (position.x, position.y, position.z)
        ):
            rejections.append(
                {"index": index, "tag_id": tag_id, "reason": "non_finite_pose"}
            )
            continue
        if position.z <= 0.0:
            rejections.append(
                {"index": index, "tag_id": tag_id, "reason": "non_positive_depth"}
            )
            continue
        if stamp.is_zero():
            rejections.append(
                {"index": index, "tag_id": tag_id, "reason": "zero_stamp"}
            )
            continue
        if age < -0.5:
            rejections.append(
                {
                    "index": index,
                    "tag_id": tag_id,
                    "reason": "future_stamp",
                    "age_s": age,
                }
            )
            continue
        if age > max_age_s:
            rejections.append(
                {
                    "index": index,
                    "tag_id": tag_id,
                    "reason": "stale_stamp",
                    "age_s": age,
                }
            )
            continue
        tag_ids.add(tag_id)
        latest_stamp_ns = max(latest_stamp_ns, stamp.to_nsec())
        valid_stamps_s.append(stamp.to_sec())
    return {
        "detection_count": len(message.detections),
        "raw_ids": raw_ids,
        "fresh_supported_ids": sorted(tag_ids),
        "latest_stamp_ns": latest_stamp_ns,
        "latest_stamp_s": max(valid_stamps_s) if valid_stamps_s else None,
        "ages_s": ages_s,
        "rejections": rejections,
    }


def valid_supported_tag_ids(message, max_age_s):
    """兼容回归测试：返回当前新鲜检测帧中的受支持编号和最新时间戳。"""
    analysis = analyze_supported_tag_detections(message, max_age_s)
    return set(analysis["fresh_supported_ids"]), analysis["latest_stamp_ns"]


def select_one_shot_target():
    """先等待首帧有效 Tag，再保持底盘零速完成连续编号选择。"""
    warmup_timeout_s = finite_number(
        rospy.get_param("~vision_one_shot_warmup_timeout_s", 30.0),
        "vision_one_shot_warmup_timeout_s",
        5.0,
        120.0,
    )
    timeout_s = finite_number(
        rospy.get_param("~vision_one_shot_target_timeout_s", 20.0),
        "vision_one_shot_target_timeout_s",
        2.0,
        120.0,
    )
    required_frames = positive_integer(
        rospy.get_param("~vision_one_shot_target_frames", 4),
        "vision_one_shot_target_frames",
        3,
        15,
    )
    max_age_s = finite_number(
        rospy.get_param("~tag_max_age_s"), "tag_max_age_s", 0.05, 1.0
    )
    max_gap_s = finite_number(
        rospy.get_param("~vision_pick_tag_batch_max_gap_s"),
        "vision_pick_tag_batch_max_gap_s",
        0.15,
        2.0,
    )
    output_dir = os.path.abspath(
        os.path.expanduser(str(rospy.get_param("~output_dir", "")).strip())
    )
    if not output_dir:
        raise SequenceError("~output_dir 不能为空")
    os.makedirs(output_dir, exist_ok=True)
    selection_log = open(
        os.path.join(output_dir, "target_selection.csv"),
        "w",
        newline="",
        encoding="utf-8",
    )
    selection_writer = csv.writer(selection_log)
    selection_writer.writerow(
        [
            "utc",
            "phase",
            "message_sequence",
            "detection_count",
            "raw_ids",
            "fresh_supported_ids",
            "latest_stamp_s",
            "ages_s",
            "rejections",
            "candidate_id",
            "consecutive_frames",
            "decision",
        ]
    )
    selection_log.flush()
    command_publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    message_lock = threading.Lock()
    message_state = {"sequence": 0, "message": None}

    def detection_callback(message):
        with message_lock:
            message_state["sequence"] += 1
            message_state["message"] = message

    detection_subscriber = rospy.Subscriber(
        "/tag_detections",
        AprilTagDetectionArray,
        detection_callback,
        queue_size=1,
    )
    warmup_deadline = time.monotonic() + warmup_timeout_s
    selection_deadline = None
    candidate_id = None
    consecutive_frames = 0
    last_sample_wall = 0.0
    last_stamp_ns = 0
    last_message_sequence = 0
    received_arrays = 0
    raw_id_counts = {}
    rejection_counts = {}
    rate = rospy.Rate(20)
    try:
        while not rospy.is_shutdown():
            command_publisher.publish(Twist())
            now_wall = time.monotonic()
            if selection_deadline is None and now_wall >= warmup_deadline:
                raise SequenceError(
                    "视觉专项感知预热超时："
                    f"{warmup_timeout_s:.1f}s 内收到 {received_arrays} 个检测数组，"
                    f"原始编号计数={raw_id_counts}，拒绝计数={rejection_counts}"
                )
            if selection_deadline is not None and now_wall >= selection_deadline:
                raise SequenceError(
                    f"首帧有效目标出现后 {timeout_s:.1f}s 内没有连续 "
                    f"{required_frames} 帧确认单一 Tag 1 或 Tag 2；"
                    f"原始编号计数={raw_id_counts}，拒绝计数={rejection_counts}"
                )
            with message_lock:
                sequence = message_state["sequence"]
                message = message_state["message"]
            if sequence == last_message_sequence or message is None:
                rate.sleep()
                continue
            last_message_sequence = sequence
            received_wall = time.monotonic()
            received_arrays += 1
            analysis = analyze_supported_tag_detections(message, max_age_s)
            for raw_id in analysis["raw_ids"]:
                key = "missing" if raw_id is None else str(raw_id)
                raw_id_counts[key] = raw_id_counts.get(key, 0) + 1
            for rejection in analysis["rejections"]:
                reason = rejection["reason"]
                rejection_counts[reason] = rejection_counts.get(reason, 0) + 1
            tag_ids = set(analysis["fresh_supported_ids"])
            stamp_ns = analysis["latest_stamp_ns"]
            decision = ""
            if len(tag_ids) != 1:
                if len(tag_ids) > 1:
                    decision = "ambiguous_supported_ids"
                    rospy.logwarn_throttle(
                        2.0,
                        "视觉专项同时看到 Tag 1 和 Tag 2；保持零速，等待画面中只剩一个目标。",
                    )
                elif analysis["detection_count"] == 0:
                    decision = "empty_detection_array"
                else:
                    decision = "no_fresh_supported_id"
                candidate_id = None
                consecutive_frames = 0
                last_sample_wall = 0.0
                selection_writer.writerow(
                    [
                        utc_now(),
                        "warmup" if selection_deadline is None else "selection",
                        sequence,
                        analysis["detection_count"],
                        json.dumps(analysis["raw_ids"], separators=(",", ":")),
                        json.dumps(
                            analysis["fresh_supported_ids"], separators=(",", ":")
                        ),
                        analysis["latest_stamp_s"],
                        json.dumps(analysis["ages_s"], separators=(",", ":")),
                        json.dumps(
                            analysis["rejections"],
                            ensure_ascii=False,
                            separators=(",", ":"),
                        ),
                        "",
                        0,
                        decision,
                    ]
                )
                selection_log.flush()
                continue
            tag_id = next(iter(tag_ids))
            if stamp_ns <= last_stamp_ns:
                decision = "duplicate_stamp"
                selection_writer.writerow(
                    [
                        utc_now(),
                        "warmup" if selection_deadline is None else "selection",
                        sequence,
                        analysis["detection_count"],
                        json.dumps(analysis["raw_ids"], separators=(",", ":")),
                        json.dumps(
                            analysis["fresh_supported_ids"], separators=(",", ":")
                        ),
                        analysis["latest_stamp_s"],
                        json.dumps(analysis["ages_s"], separators=(",", ":")),
                        json.dumps(
                            analysis["rejections"],
                            ensure_ascii=False,
                            separators=(",", ":"),
                        ),
                        candidate_id if candidate_id is not None else "",
                        consecutive_frames,
                        decision,
                    ]
                )
                selection_log.flush()
                continue
            last_stamp_ns = stamp_ns
            if selection_deadline is None:
                selection_deadline = received_wall + timeout_s
                rospy.loginfo(
                    "视觉专项感知预热完成：收到首帧新鲜 Tag %d，开始连续 %d 帧选择。",
                    tag_id,
                    required_frames,
                )
            if (
                tag_id != candidate_id
                or last_sample_wall <= 0.0
                or received_wall - last_sample_wall > max_gap_s
            ):
                candidate_id = tag_id
                consecutive_frames = 1
                decision = "candidate_started_or_reset"
            else:
                consecutive_frames += 1
                decision = "candidate_continued"
            last_sample_wall = received_wall
            if consecutive_frames >= required_frames:
                decision = "target_selected"
            selection_writer.writerow(
                [
                    utc_now(),
                    "selection",
                    sequence,
                    analysis["detection_count"],
                    json.dumps(analysis["raw_ids"], separators=(",", ":")),
                    json.dumps(
                        analysis["fresh_supported_ids"], separators=(",", ":")
                    ),
                    analysis["latest_stamp_s"],
                    json.dumps(analysis["ages_s"], separators=(",", ":")),
                    json.dumps(
                        analysis["rejections"],
                        ensure_ascii=False,
                        separators=(",", ":"),
                    ),
                    candidate_id,
                    consecutive_frames,
                    decision,
                ]
            )
            selection_log.flush()
            if consecutive_frames >= required_frames:
                object_type, object_label = SUPPORTED_TAG_OBJECTS[tag_id]
                rospy.loginfo(
                    "视觉专项已连续 %d 帧确认 Tag %d：%s。",
                    consecutive_frames,
                    tag_id,
                    object_label,
                )
                return object_type, tag_id
            rate.sleep()
    finally:
        detection_subscriber.unregister()
        selection_log.close()
        for _index in range(3):
            command_publisher.publish(Twist())
            time.sleep(0.03)
    raise SequenceError("视觉专项在 ROS 关闭前没有完成目标选择")


def write_one_shot_startup_failure(reason):
    """自动选目标或参数初始化失败时也留下可读终态。"""
    output_dir = os.path.abspath(
        os.path.expanduser(str(rospy.get_param("~output_dir", "")).strip())
    )
    if not output_dir:
        return
    os.makedirs(output_dir, exist_ok=True)
    report = {
        "schema_version": 2,
        "status": "rejected",
        "reason": str(reason),
        "mode": "one_shot_auto",
        "phase": "target_selection_or_startup",
        "utc": utc_now(),
    }
    with open(
        os.path.join(output_dir, "summary.yaml"),
        "w",
        encoding="utf-8",
    ) as stream:
        yaml.safe_dump(report, stream, allow_unicode=True, sort_keys=False)


class VisionGuidedPick:
    """只做一次杯子或垃圾块视觉抓取，可按模式保持在线或完成即退出。"""

    def __init__(self):
        self.lock = threading.RLock()
        self.file_lock = threading.Lock()
        self.tag_history = deque(maxlen=500)
        self.latest_scan = None
        self.latest_scan_wall = 0.0
        self.latest_odom = None
        self.latest_odom_wall = 0.0
        self.last_tag_stamp_ns = None
        self.last_tag_detection_wall = 0.0
        self.empty_tag_message_count = 0
        self.state = "STARTUP"
        # 非 arm-only 模式分成两次人工确认：第一次只允许底盘对准，第二次才伸臂。
        # 复用同一个事件，但每个阶段消费后都会立即 clear，避免一次服务调用跨过两道门禁。
        self.start_requested = threading.Event()
        self.abort_requested = threading.Event()
        self.summary_written = False
        self.logging_closed = False
        self.alignment_result = None
        self.arm_result = None
        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        self.object_type = str(rospy.get_param("~object_type")).strip().lower()
        expected_tag_ids = {
            object_type: tag_id
            for tag_id, (object_type, _label) in SUPPORTED_TAG_OBJECTS.items()
        }
        if self.object_type not in expected_tag_ids:
            raise SequenceError("~object_type 只能是 cup 或 trash")
        self.object_label = "杯子" if self.object_type == "cup" else "垃圾方块"
        self.tag_id = positive_integer(rospy.get_param("~tag_id"), "tag_id", 1, 2)
        if self.tag_id != expected_tag_ids[self.object_type]:
            raise SequenceError(
                f"{self.object_type} 必须使用 Tag {expected_tag_ids[self.object_type]}，"
                f"不能使用 Tag {self.tag_id}"
            )
        self.auto_start = bool(rospy.get_param("~auto_start", False))
        self.arm_only = bool(rospy.get_param("~arm_only", False))
        self.auto_detect_object = bool(
            rospy.get_param("~auto_detect_object", False)
        )
        self.one_shot = bool(rospy.get_param("~one_shot", False))
        self.use_scan_safety = bool(rospy.get_param("~use_scan_safety", True))
        if self.one_shot and (not self.auto_start or self.arm_only):
            raise SequenceError(
                "~one_shot 必须与 ~auto_start=true、~arm_only=false 一起使用"
            )
        self.output_dir = os.path.abspath(
            os.path.expanduser(rospy.get_param("~output_dir"))
        )
        if not self.output_dir:
            raise SequenceError("~output_dir 不能为空")
        os.makedirs(self.output_dir, exist_ok=True)

        self.tag_max_age_s = self.param("tag_max_age_s", 0.05, 1.0)
        self.lateral_tolerance_m = self.param(
            "tag_lateral_tolerance_m", 0.001, 0.02
        )
        self.distance_tolerance_m = self.param(
            "tag_distance_tolerance_m", 0.001, 0.02
        )
        self.heading_gain = self.param("tag_heading_gain", 0.1, 10.0)
        self.distance_gain = self.param("tag_distance_gain", 0.05, 2.0)
        self.min_linear_mps = self.param("min_align_linear_mps", 0.01, 0.08)
        self.min_angular_rps = self.param("min_align_angular_rps", 0.05, 0.5)
        self.max_linear_mps = self.param("max_align_linear_mps", 0.01, 0.15)
        self.max_angular_rps = self.param("max_align_angular_rps", 0.05, 0.6)
        if self.min_linear_mps > self.max_linear_mps:
            raise SequenceError("最小直线速度不能大于最大直线速度")
        if self.min_angular_rps > self.max_angular_rps:
            raise SequenceError("最小旋转速度不能大于最大旋转速度")
        self.post_pulse_frames = positive_integer(
            rospy.get_param("~vision_pick_post_pulse_frames"),
            "vision_pick_post_pulse_frames",
            3,
            10,
        )
        # 原地转向和直线微调的实车死区不同，不能再共用同一个最短脉冲。
        # 旋转需要较长脉冲才能克服静摩擦，直线末端则要保留更细的毫米级步进。
        self.linear_pulse_min_s = self.param(
            "vision_pick_linear_pulse_min_s", 0.04, 0.25
        )
        self.angular_pulse_min_s = self.param(
            "vision_pick_angular_pulse_min_s", 0.04, 0.25
        )
        self.linear_pulse_max_s = self.param(
            "vision_pick_linear_pulse_max_s", 0.05, 0.50
        )
        self.angular_pulse_max_s = self.param(
            "vision_pick_angular_pulse_max_s", 0.05, 0.50
        )
        self.coarse_lateral_threshold_m = self.param(
            "vision_pick_coarse_lateral_threshold_m", 0.005, 0.08
        )
        self.coarse_angular_pulse_max_s = self.param(
            "vision_pick_coarse_angular_pulse_max_s", 0.18, 0.60
        )
        self.coarse_distance_threshold_m = self.param(
            "vision_pick_coarse_distance_threshold_m", 0.01, 0.20
        )
        self.coarse_linear_pulse_max_s = self.param(
            "vision_pick_coarse_linear_pulse_max_s", 0.20, 1.50
        )
        self.coarse_post_pulse_frames = positive_integer(
            rospy.get_param("~vision_pick_coarse_post_pulse_frames"),
            "vision_pick_coarse_post_pulse_frames",
            1,
            self.post_pulse_frames,
        )
        self.post_pulse_timeout_s = self.param(
            "vision_pick_post_pulse_timeout_s", 0.40, 3.0
        )
        if self.linear_pulse_min_s > self.linear_pulse_max_s:
            raise SequenceError("视觉对准直线最短脉冲不能大于直线最长脉冲")
        if self.angular_pulse_min_s > self.angular_pulse_max_s:
            raise SequenceError("视觉对准旋转最短脉冲不能大于旋转最长脉冲")
        if self.coarse_angular_pulse_max_s < self.angular_pulse_max_s:
            raise SequenceError("视觉粗调旋转脉冲不能短于精调旋转脉冲")
        if self.coarse_linear_pulse_max_s < self.linear_pulse_max_s:
            raise SequenceError("视觉粗调直线脉冲不能短于精调直线脉冲")

        alignment_timeout_value = rospy.get_param(
            "~vision_pick_alignment_timeout_s"
        )
        if isinstance(alignment_timeout_value, bool) or not isinstance(
            alignment_timeout_value, (int, float)
        ):
            raise SequenceError("~vision_pick_alignment_timeout_s 必须是数字")
        self.alignment_timeout_s = float(alignment_timeout_value)
        if not math.isfinite(self.alignment_timeout_s) or self.alignment_timeout_s < 0.0:
            raise SequenceError(
                "~vision_pick_alignment_timeout_s 必须是非负有限数；0 表示不设总时限"
            )
        # 0 表示不限制整段非零底盘微调总时长。单批 Tag 等待、Tag 新鲜度、
        # 雷达、odom、累计运动包络和最终停车帧仍各自保留有限故障看门狗。
        self.final_verification_timeout_s = self.param(
            "vision_pick_final_verification_timeout_s", 2.0, 20.0
        )
        self.alignment_recheck_max = positive_integer(
            rospy.get_param("~vision_pick_alignment_recheck_max"),
            "vision_pick_alignment_recheck_max",
            1,
            10,
        )
        self.max_translation_m = self.param(
            "vision_pick_max_translation_m", 0.02, 0.30
        )
        self.max_yaw_rad = math.radians(
            self.param("vision_pick_max_yaw_deg", 1.0, 90.0)
        )
        self.scan_stale_timeout_s = self.param(
            "vision_pick_scan_stale_timeout_s", 0.05, 1.0
        )
        self.odom_stale_timeout_s = self.param(
            "vision_pick_odom_stale_timeout_s", 0.05, 1.5
        )
        self.robot_radius_m = self.param("vision_pick_robot_radius_m", 0.10, 0.30)
        self.safety_margin_m = self.param(
            "vision_pick_safety_margin_m", 0.005, 0.10
        )
        self.measurement_frames = positive_integer(
            rospy.get_param("~vision_pick_measurement_frames"),
            "vision_pick_measurement_frames",
            5,
            50,
        )
        # 一组中值样本必须来自连续检测流。短时丢码后丢弃断流前的半组数据，
        # 等检测恢复后重新收满，避免把相隔数秒的旧帧和新帧混成一次停车复核。
        self.tag_batch_max_gap_s = self.param(
            "vision_pick_tag_batch_max_gap_s", 0.15, 2.0
        )
        self.arm_only_max_translation_m = self.param(
            "vision_pick_arm_only_max_translation_m", 0.001, 0.02
        )
        self.arm_only_max_yaw_rad = math.radians(
            self.param("vision_pick_arm_only_max_yaw_deg", 0.1, 3.0)
        )

        self.arm_frame = str(
            rospy.get_param("~vision_geometry/arm_frame", "")
        ).strip()
        if not self.arm_frame:
            raise SequenceError("~vision_geometry/arm_frame 不能为空")
        self.object_forward_m = self.param(
            f"vision_geometry/{self.object_type}_tag_to_object_forward_m",
            0.0,
            0.10,
        )
        self.object_left_m = self.param(
            "vision_geometry/tag_to_object_left_m", -0.10, 0.10
        )
        self.grasp_left_offset_m = self.param(
            f"vision_geometry/{self.object_type}_grasp_left_offset_m", -0.05, 0.05
        )
        self.object_up_m = self.param(
            f"vision_geometry/{self.object_type}_tag_to_object_up_m", 0.05, 0.30
        )
        outer_size = self.param("vision_geometry/tag_outer_size_m", 0.02, 0.10)
        bottom_height = self.param(
            "vision_geometry/tag_bottom_height_m", 0.05, 0.30
        )
        table_height = self.param("vision_geometry/table_height_m", 0.10, 0.60)
        object_size = self.param(
            f"vision_geometry/{self.object_type}_size_m", 0.01, 0.10
        )
        expected_up = table_height + object_size / 2.0 - (
            bottom_height + outer_size / 2.0
        )
        if not math.isclose(self.object_up_m, expected_up, abs_tol=0.001):
            raise SequenceError(
                f"Tag 到{self.object_label}中心的高度差与桌高、Tag 高度和物体尺寸不一致："
                f"配置 {self.object_up_m:.4f}m，推算 {expected_up:.4f}m"
            )

        self.arm_config = {
            "arm_sequences": rospy.get_param("~arm_sequences"),
            "arm_bindings": rospy.get_param("~arm_bindings"),
        }
        self.idle_sequence_name, self.idle_sequence = load_bound_sequence(
            self.arm_config, "idle"
        )
        targets = rospy.get_param("~vision_pick_targets")
        if not isinstance(targets, dict):
            raise SequenceError("~vision_pick_targets 必须包含 cup/trash 标称目标")
        nominal_target = targets.get(self.object_type)
        if not isinstance(nominal_target, dict) or set(nominal_target) != {"x", "y"}:
            raise SequenceError(
                f"~vision_pick_targets/{self.object_type} 必须且只包含 x/y"
            )
        # YAML/ArmPosition 的实机约定是 x 向车体右侧为正；TF 中
        # arm_base_link.y 仍按 ROS 向左为正。只在这里建立唯一符号边界。
        self.nominal_arm_x_right_m = finite_number(
            nominal_target["x"],
            f"vision_pick_targets/{self.object_type}/x",
            -400.0,
            400.0,
        ) / 1000.0
        self.nominal_object_left_m = -self.nominal_arm_x_right_m
        self.nominal_arm_forward_m = finite_number(
            nominal_target["y"],
            f"vision_pick_targets/{self.object_type}/y",
            50.0,
            400.0,
        ) / 1000.0
        # 视觉只选择 binding，不根据 cup/trash 名称规定动作内容。
        self.vision_binding = (
            "vision_cup" if self.object_type == "cup" else "vision_trash"
        )
        self.vision_sequence_name, self.vision_path = load_bound_sequence(
            self.arm_config, self.vision_binding
        )

        timing = {
            "service_wait_s": 15.0,
            "arm_settle_s": self.param("arm_settle_s", 0.0, math.inf),
            "grip_settle_s": self.param("grip_settle_s", 0.0, math.inf),
            "path_step_mm": self.param(
                "pick_path_step_mm", 1e-9, math.inf
            ),
            "path_period_s": self.param(
                "pick_path_period_s", 1e-9, math.inf
            ),
            "path_final_settle_s": self.param(
                "pick_path_final_settle_s", 0.0, math.inf
            ),
        }
        self.arm = ArmController(timing)

        self.events_file = open(
            os.path.join(self.output_dir, "events.csv"),
            "w",
            newline="",
            encoding="utf-8",
        )
        self.events_writer = csv.writer(self.events_file)
        self.events_writer.writerow(["utc", "state", "event", "details"])
        self.samples_file = open(
            os.path.join(self.output_dir, "vision_samples.csv"),
            "w",
            newline="",
            encoding="utf-8",
        )
        self.samples_writer = csv.writer(self.samples_file)
        self.samples_writer.writerow(
            [
                "utc",
                "stamp_s",
                "tag_x_right_m",
                "tag_y_down_m",
                "tag_z_forward_m",
                "object_left_arm_m",
                "object_forward_arm_m",
            ]
        )
        self.motion_file = open(
            os.path.join(self.output_dir, "motion.csv"),
            "w",
            newline="",
            encoding="utf-8",
        )
        self.motion_writer = csv.writer(self.motion_file)
        self.motion_writer.writerow(
            ["utc", "linear_x_mps", "angular_z_rps", "reason"]
        )
        self.tag_stream_file = open(
            os.path.join(self.output_dir, "tag_stream.csv"),
            "w",
            newline="",
            encoding="utf-8",
        )
        self.tag_stream_writer = csv.writer(self.tag_stream_file)
        self.tag_stream_writer.writerow(
            [
                "utc",
                "detection_count",
                "target_tag_found",
                "target_stamp_s",
                "tag_x_right_m",
                "tag_z_forward_m",
                "target_gap_s",
                "empty_target_messages_streak",
            ]
        )

        self.cmd_pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.status_pub = rospy.Publisher(
            "/restaurant_vision_pick/status", String, queue_size=1, latch=True
        )
        self.tag_sub = rospy.Subscriber(
            "/tag_detections", AprilTagDetectionArray, self.tag_callback, queue_size=1
        )
        self.scan_sub = (
            rospy.Subscriber("/scan", LaserScan, self.scan_callback, queue_size=1)
            if self.use_scan_safety
            else None
        )
        self.odom_sub = rospy.Subscriber(
            "/wheel_odom", Odometry, self.odom_callback, queue_size=5
        )
        self.start_service = rospy.Service(
            "/restaurant_vision_pick/start", Trigger, self.start_callback
        )
        self.abort_service = rospy.Service(
            "/restaurant_vision_pick/abort", Trigger, self.abort_callback
        )
        rospy.on_shutdown(self.shutdown)
        self.set_state("STARTUP", "节点已启动，底盘保持零速")
        # 独立定时器在非对准阶段持续发布零速度。这样第二次人工确认后的机械臂
        # 服务即使阻塞，底盘也不会沿用视觉脉冲或其他流程留下的旧速度。
        self.zero_timer = rospy.Timer(
            rospy.Duration(0.1), self.arm_only_zero_callback
        )

    @staticmethod
    def param(name, lower, upper):
        return finite_number(rospy.get_param(f"~{name}"), name, lower, upper)

    def write_event(self, event, details=""):
        with self.file_lock:
            if self.logging_closed:
                return
            self.events_writer.writerow([utc_now(), self.state, event, details])
            self.events_file.flush()

    def set_state(self, state, details=""):
        self.state = state
        payload = json.dumps(
            {"state": state, "details": details, "utc": utc_now()},
            ensure_ascii=False,
            separators=(",", ":"),
        )
        self.status_pub.publish(String(data=payload))
        self.write_event("STATE", details)
        rospy.loginfo("视觉抓取状态 %s：%s", state, details)

    def start_callback(self, _request):
        if self.state not in ("WAIT_START", "WAIT_ARM_START"):
            return TriggerResponse(
                success=False, message=f"当前状态 {self.state}，尚不能开始"
            )
        if self.start_requested.is_set():
            return TriggerResponse(success=False, message="本阶段的开始请求已经收到")
        self.start_requested.set()
        phase = "arm" if self.arm_only or self.state == "WAIT_ARM_START" else "base_align"
        self.write_event("START_REQUEST", f"operator_service:{phase}")
        if self.arm_only:
            message = f"已接受，底盘锁定零速并开始 Tag {self.tag_id} {self.object_label}抓取"
        elif self.state == "WAIT_START":
            message = (
                f"已接受，本次只让底盘对准 Tag {self.tag_id}；"
                "对准后必须再次调用 start 才会伸臂"
            )
        else:
            message = f"已接受，重新复核 Tag {self.tag_id} 后执行{self.object_label}抓取"
        return TriggerResponse(
            success=True,
            message=message,
        )

    def abort_callback(self, _request):
        self.abort_requested.set()
        self.publish_stop("operator_abort")
        self.write_event("ABORT_REQUEST", "operator_service")
        return TriggerResponse(success=True, message="已请求停止，底盘已发送零速度")

    def tag_callback(self, message):
        now = rospy.Time.now()
        received_wall = time.monotonic()
        selected = None
        for detection in message.detections:
            if not detection.id or detection.id[0] != self.tag_id:
                continue
            position = detection.pose.pose.pose.position
            stamp = detection.pose.header.stamp
            age = (now - stamp).to_sec() if not stamp.is_zero() else math.inf
            if (
                not all(math.isfinite(v) for v in (position.x, position.y, position.z))
                or position.z <= 0.0
                or age < -0.5
                or age > self.tag_max_age_s
            ):
                continue
            candidate = (
                stamp.to_nsec(),
                stamp.to_sec(),
                str(detection.pose.header.frame_id),
                float(position.x),
                float(position.y),
                float(position.z),
            )
            if not candidate[2]:
                continue
            if selected is None or candidate[5] < selected[5]:
                selected = candidate
        recovered_empty_messages = 0
        recovered_gap_s = None
        with self.lock:
            previous_detection_wall = self.last_tag_detection_wall
            if selected is None:
                self.empty_tag_message_count += 1
                sample = None
            elif selected[0] == self.last_tag_stamp_ns:
                sample = None
            else:
                self.last_tag_stamp_ns = selected[0]
                sample = {
                    "stamp_ns": selected[0],
                    "stamp_s": selected[1],
                    "frame_id": selected[2],
                    "wall": received_wall,
                    "x": selected[3],
                    "y": selected[4],
                    "z": selected[5],
                }
                self.tag_history.append(sample)
                recovered_empty_messages = self.empty_tag_message_count
                self.empty_tag_message_count = 0
                if previous_detection_wall > 0.0:
                    recovered_gap_s = received_wall - previous_detection_wall
                self.last_tag_detection_wall = received_wall

            target_gap_s = (
                recovered_gap_s
                if selected is not None and recovered_gap_s is not None
                else (
                    received_wall - self.last_tag_detection_wall
                    if self.last_tag_detection_wall > 0.0
                    else None
                )
            )
            empty_total = self.empty_tag_message_count

        with self.file_lock:
            if self.logging_closed:
                return
            self.tag_stream_writer.writerow(
                [
                    utc_now(),
                    len(message.detections),
                    1 if selected is not None else 0,
                    f"{selected[1]:.9f}" if selected is not None else "",
                    f"{selected[3]:.9f}" if selected is not None else "",
                    f"{selected[5]:.9f}" if selected is not None else "",
                    f"{target_gap_s:.6f}" if target_gap_s is not None else "",
                    empty_total,
                ]
            )
            self.tag_stream_file.flush()

        if selected is None or sample is None:
            return
        if (
            recovered_gap_s is not None
            and recovered_gap_s > self.tag_batch_max_gap_s
        ):
            self.write_event(
                "TAG_STREAM_RECOVERED",
                json.dumps(
                    {
                        "gap_s": recovered_gap_s,
                        "empty_detection_arrays": recovered_empty_messages,
                    },
                    ensure_ascii=False,
                    separators=(",", ":"),
                ),
            )
        try:
            object_left, object_forward = self.object_arm_xy(sample)
        except SequenceError as error:
            rospy.logwarn_throttle(2.0, "Tag 点 TF 暂不可用：%s", error)
            return
        with self.file_lock:
            if self.logging_closed:
                return
            self.samples_writer.writerow(
                [
                    utc_now(),
                    f"{sample['stamp_s']:.9f}",
                    f"{sample['x']:.9f}",
                    f"{sample['y']:.9f}",
                    f"{sample['z']:.9f}",
                    f"{object_left:.9f}",
                    f"{object_forward:.9f}",
                ]
            )
            self.samples_file.flush()

    def scan_callback(self, message):
        with self.lock:
            self.latest_scan = message
            self.latest_scan_wall = time.monotonic()

    def odom_callback(self, message):
        position = message.pose.pose.position
        yaw = quaternion_yaw(message.pose.pose.orientation)
        if not all(math.isfinite(v) for v in (position.x, position.y, yaw)):
            return
        with self.lock:
            self.latest_odom = (float(position.x), float(position.y), yaw)
            self.latest_odom_wall = time.monotonic()

    def object_arm_xy(self, sample):
        """只把 Tag 中心点通过 TF 换到机械臂坐标；不读取二维码姿态角。"""
        frame_id = str(sample.get("frame_id", "")).strip()
        stamp_s = sample.get("stamp_s")
        if not frame_id or not isinstance(stamp_s, (int, float)):
            raise SequenceError("Tag 样本缺少坐标系或时间戳")
        point = PointStamped()
        point.header.frame_id = frame_id
        point.header.stamp = rospy.Time.from_sec(float(stamp_s))
        point.point.x = float(sample["x"])
        point.point.y = float(sample["y"])
        point.point.z = float(sample["z"])
        try:
            arm_point = self.tf_buffer.transform(
                point, self.arm_frame, rospy.Duration(0.10)
            )
        except (
            tf2_ros.LookupException,
            tf2_ros.ConnectivityException,
            tf2_ros.ExtrapolationException,
        ) as error:
            raise SequenceError(
                f"Tag 点无法从 {frame_id} 变换到 {self.arm_frame}：{error}"
            )
        coordinates = (arm_point.point.x, arm_point.point.y, arm_point.point.z)
        if not all(math.isfinite(value) for value in coordinates):
            raise SequenceError("相机到机械臂 TF 得到非有限坐标")

        # arm_base_link 使用 ROS 轴：x 向前、y 向左、z 向上。物体相对 Tag
        # 的固定几何在机械臂坐标中叠加，避免把相机光学轴误当机械臂前向。
        object_left = (
            arm_point.point.y + self.object_left_m + self.grasp_left_offset_m
        )
        object_forward = arm_point.point.x + self.object_forward_m
        return object_left, object_forward

    def latest_tag(self):
        with self.lock:
            if not self.tag_history:
                return None
            sample = dict(self.tag_history[-1])
        if time.monotonic() - sample["wall"] > self.tag_max_age_s:
            return None
        return sample

    def publish_command(self, linear, angular, reason):
        if self.arm_only and (abs(linear) > 1e-9 or abs(angular) > 1e-9):
            self.cmd_pub.publish(Twist())
            raise SequenceError("纯机械臂模式拒绝任何非零底盘速度")
        command = Twist()
        command.linear.x = linear
        command.angular.z = angular
        self.cmd_pub.publish(command)
        with self.file_lock:
            self.motion_writer.writerow(
                [utc_now(), f"{linear:.6f}", f"{angular:.6f}", reason]
            )
            self.motion_file.flush()

    def publish_stop(self, reason):
        self.publish_command(0.0, 0.0, reason)

    def arm_only_zero_callback(self, _event):
        """除 ALIGNING 外持续以 10Hz 锁零；对准脉冲期间不能覆盖合法速度。"""
        if self.state != "ALIGNING":
            self.cmd_pub.publish(Twist())

    @staticmethod
    def bounded_command(error, gain, minimum, maximum, tolerance):
        if abs(error) <= tolerance:
            return 0.0
        command = max(-maximum, min(maximum, gain * error))
        if abs(command) < minimum:
            command = math.copysign(minimum, command)
        return command

    @staticmethod
    def median_tag_sample(samples):
        """把一组独立新帧压成一个中值样本，供脉冲后的下一次判断使用。"""
        frame_ids = {str(sample.get("frame_id", "")).strip() for sample in samples}
        if len(frame_ids) != 1 or not next(iter(frame_ids)):
            raise SequenceError("Tag 中值批次包含空坐标系或混合坐标系")
        return {
            "stamp_ns": max(sample["stamp_ns"] for sample in samples),
            "stamp_s": statistics.median(sample["stamp_s"] for sample in samples),
            "frame_id": next(iter(frame_ids)),
            "wall": time.monotonic(),
            "x": statistics.median(sample["x"] for sample in samples),
            "y": statistics.median(sample["y"] for sample in samples),
            "z": statistics.median(sample["z"] for sample in samples),
        }

    def scan_motion_is_safe(self, linear, angular):
        if not self.use_scan_safety:
            return True, "视觉专项已禁用雷达门禁"
        with self.lock:
            scan = self.latest_scan
            age = time.monotonic() - self.latest_scan_wall
        if scan is None or age > self.scan_stale_timeout_s:
            return False, f"雷达数据过期 {age:.3f}s"
        hard_radius = self.robot_radius_m + self.safety_margin_m
        # 0.5s 低速前视再加 2cm，覆盖驱动超时和发布周期；圆形底盘旋转不扩外包络。
        lookahead = abs(linear) * 0.5 + (0.02 if abs(linear) > 1e-6 else 0.0)
        start_center = min(0.0, linear * 0.5)
        end_center = max(0.0, linear * 0.5)
        if linear >= 0.0:
            end_center = max(end_center, lookahead)
        else:
            start_center = min(start_center, -lookahead)
        valid = 0
        angle = scan.angle_min
        for value in scan.ranges:
            distance = float(value)
            if (
                not math.isfinite(distance)
                or distance < scan.range_min
                or distance > min(scan.range_max, 1.0)
            ):
                angle += scan.angle_increment
                continue
            valid += 1
            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            nearest_x = max(start_center, min(end_center, x))
            if math.hypot(x - nearest_x, y) <= hard_radius:
                return False, (
                    f"扫掠圆内有障碍 base=({x:.3f},{y:.3f})m，"
                    f"硬半径={hard_radius:.3f}m"
                )
            angle += scan.angle_increment
        if valid < 10:
            return False, "1m 内有效雷达点过少"
        return True, ""

    def current_odom(self):
        with self.lock:
            odom = self.latest_odom
            age = time.monotonic() - self.latest_odom_wall
        if odom is None or age > self.odom_stale_timeout_s:
            raise SequenceError(f"轮式里程计过期 {age:.3f}s")
        return odom

    def alignment_motion_since(self, start_odom):
        """返回视觉对准开始后的累计平移和转角，并统一执行总运动门禁。"""
        current = self.current_odom()
        translation = math.hypot(
            current[0] - start_odom[0], current[1] - start_odom[1]
        )
        yaw_change = abs(normalize_angle(current[2] - start_odom[2]))
        if translation > self.max_translation_m or yaw_change > self.max_yaw_rad:
            raise SequenceError(
                f"视觉微调超过运动上限：{translation:.3f}m/"
                f"{math.degrees(yaw_change):.2f}°"
            )
        return translation, yaw_change

    def wait_for_fresh_tag_samples(
        self,
        minimum_stamp_ns,
        frame_count,
        expected_timeout_s,
        reason,
        hard_deadline=None,
        safety_check=None,
    ):
        """等待一组连续的新 Tag 帧；短时断流时保持停车并自动重新收满。"""
        started = time.monotonic()
        expected_deadline = started + expected_timeout_s
        deadline = expected_deadline if hard_deadline is None else hard_deadline
        samples = []
        seen = set()
        recovery_wait_logged = False
        reset_count = 0
        rate = rospy.Rate(30)
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if self.abort_requested.is_set():
                raise SequenceError("操作者在视觉对准测量阶段中止")
            if safety_check is not None:
                safety_check()
            self.publish_stop(reason)
            with self.lock:
                candidates = list(self.tag_history)
            for sample in candidates:
                if sample["stamp_ns"] <= minimum_stamp_ns:
                    continue
                if sample["stamp_ns"] in seen:
                    continue
                if time.monotonic() - sample["wall"] > 1.0:
                    continue
                seen.add(sample["stamp_ns"])
                if (
                    samples
                    and sample["wall"] - samples[-1]["wall"]
                    > self.tag_batch_max_gap_s
                ):
                    gap_s = sample["wall"] - samples[-1]["wall"]
                    discarded_frames = len(samples)
                    samples = []
                    reset_count += 1
                    self.write_event(
                        "TAG_BATCH_RESET",
                        json.dumps(
                            {
                                "reason": reason,
                                "gap_s": gap_s,
                                "discarded_frames": discarded_frames,
                                "reset_count": reset_count,
                            },
                            ensure_ascii=False,
                            separators=(",", ":"),
                        ),
                    )
                samples.append(sample)
            if len(samples) >= frame_count:
                return samples[-frame_count:]

            now_wall = time.monotonic()
            if (
                not recovery_wait_logged
                and hard_deadline is not None
                and now_wall >= expected_deadline
                and deadline > expected_deadline
            ):
                with self.lock:
                    last_detection_wall = self.last_tag_detection_wall
                    empty_messages = self.empty_tag_message_count
                last_detection_age_s = (
                    now_wall - last_detection_wall
                    if last_detection_wall > 0.0
                    else None
                )
                self.write_event(
                    "TAG_BATCH_RECOVERY_WAIT",
                    json.dumps(
                        {
                            "reason": reason,
                            "collected_frames": len(samples),
                            "required_frames": frame_count,
                            "expected_timeout_s": expected_timeout_s,
                            "remaining_s": max(0.0, deadline - now_wall),
                            "last_detection_age_s": last_detection_age_s,
                            "empty_detection_arrays": empty_messages,
                        },
                        ensure_ascii=False,
                        separators=(",", ":"),
                    ),
                )
                recovery_wait_logged = True
            rate.sleep()

        with self.lock:
            last_detection_wall = self.last_tag_detection_wall
            empty_messages = self.empty_tag_message_count
        now_wall = time.monotonic()
        details = {
            "reason": reason,
            "collected_frames": len(samples),
            "required_frames": frame_count,
            "waited_s": now_wall - started,
            "last_detection_age_s": (
                now_wall - last_detection_wall
                if last_detection_wall > 0.0
                else None
            ),
            "empty_detection_arrays": empty_messages,
            "batch_resets": reset_count,
        }
        self.write_event(
            "TAG_BATCH_TIMEOUT",
            json.dumps(details, ensure_ascii=False, separators=(",", ":")),
        )
        raise SequenceError(
            f"{reason} 在 {now_wall - started:.2f}s 内只取得 "
            f"{len(samples)}/{frame_count} 个连续的新 Tag {self.tag_id} 帧"
        )

    def wait_for_fresh_tag_median(
        self,
        minimum_stamp_ns,
        frame_count,
        timeout_s,
        reason,
        hard_deadline=None,
        safety_check=None,
    ):
        """停车取得连续新帧的中值；预期超时后可在安全总预算内等待恢复。"""
        selected = self.wait_for_fresh_tag_samples(
            minimum_stamp_ns,
            frame_count,
            timeout_s,
            reason,
            hard_deadline=hard_deadline,
            safety_check=safety_check,
        )
        median = self.median_tag_sample(selected)
        self.write_event(
            "TAG_BATCH",
            json.dumps(
                {
                    "reason": reason,
                    "frames": frame_count,
                    "tag_x_right_m": median["x"],
                    "tag_z_forward_m": median["z"],
                },
                ensure_ascii=False,
                separators=(",", ":"),
            ),
        )
        return median

    def execute_motion_pulse(self, linear, angular, duration_s, reason):
        """执行一次短脉冲；脉冲内持续复核雷达，结束立即连续发送零速度。"""
        safe, error = self.scan_motion_is_safe(linear, angular)
        if not safe:
            raise SequenceError(f"视觉微调被实时雷达硬保护停止：{error}")
        self.write_event(
            "ALIGN_PULSE",
            json.dumps(
                {
                    "linear_x_mps": linear,
                    "angular_z_rps": angular,
                    "duration_s": duration_s,
                    "reason": reason,
                },
                ensure_ascii=False,
                separators=(",", ":"),
            ),
        )
        deadline = time.monotonic() + duration_s
        rate = rospy.Rate(20)
        try:
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.abort_requested.is_set():
                    raise SequenceError("操作者在视觉对准脉冲期间中止")
                safe, error = self.scan_motion_is_safe(linear, angular)
                if not safe:
                    raise SequenceError(f"视觉微调被实时雷达硬保护停止：{error}")
                self.publish_command(linear, angular, reason)
                rate.sleep()
        finally:
            for _index in range(3):
                self.publish_stop("pulse_stop")
                time.sleep(0.03)

    def wait_for_inputs(self, timeout_s=20.0):
        deadline = time.monotonic() + timeout_s
        rate = rospy.Rate(20)
        dependencies_ready = False
        last_error = "尚未收到轮式里程计"
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            self.publish_stop("preflight_wait")
            try:
                self.current_odom()
                safe, scan_error = self.scan_motion_is_safe(0.0, 0.0)
                if not safe:
                    last_error = scan_error
            except SequenceError as error:
                safe = False
                last_error = str(error)
            if safe:
                dependencies_ready = True
                break
            rate.sleep()
        if not dependencies_ready:
            required_inputs = (
                "新雷达和轮式里程计"
                if self.use_scan_safety
                else "新轮式里程计"
            )
            raise SequenceError(
                f"预检未在限时内收到{required_inputs}：{last_error}"
            )
        if not self.use_scan_safety:
            self.write_event(
                "LIDAR_SKIPPED",
                "standalone_vision_arm_uses_camera_tag_wheel_odom_only",
            )

        # 相机刚启动时先等待一整组连续的新帧，再开放 start 服务。这样自动曝光、
        # image_proc 和 AprilTag 的首次抖动发生在 STARTUP，而不是第一次对准中途。
        with self.lock:
            minimum_stamp_ns = self.last_tag_stamp_ns or 0
        self.write_event(
            "TAG_STREAM_WARMUP_START",
            f"required_continuous_frames={self.measurement_frames}",
        )

        def startup_safety_check():
            self.current_odom()
            safe, error = self.scan_motion_is_safe(0.0, 0.0)
            if not safe:
                raise SequenceError(f"视觉预热期间雷达门禁失败：{error}")

        remaining_s = max(0.0, deadline - time.monotonic())
        self.wait_for_fresh_tag_median(
            minimum_stamp_ns,
            self.measurement_frames,
            min(3.0, remaining_s),
            "startup_tag_stream_warmup",
            hard_deadline=deadline,
            safety_check=startup_safety_check,
        )
        self.write_event(
            "TAG_STREAM_READY",
            f"continuous_frames={self.measurement_frames}",
        )
        return

    def align(self):
        self.set_state(
            "ALIGNING",
            (
                f"底盘对中目标为左 {self.nominal_object_left_m * 1000.0:.1f}mm、"
                f"前 {self.nominal_arm_forward_m * 1000.0:.1f}mm；"
                "按旋转、前后移动分轴执行短脉冲，每次停车等待新图像"
            ),
        )
        start_odom = self.current_odom()
        motion_deadline = (
            time.monotonic() + self.alignment_timeout_s
            if self.alignment_timeout_s > 0.0
            else None
        )
        verification_deadline = None
        recheck_count = 0

        def alignment_wait_safety_check():
            self.alignment_motion_since(start_odom)
            safe, error = self.scan_motion_is_safe(0.0, 0.0)
            if not safe:
                raise SequenceError(f"视觉停车等待期间雷达硬保护未通过：{error}")

        with self.lock:
            minimum_stamp_ns = self.last_tag_stamp_ns or 0
        sample = self.wait_for_fresh_tag_median(
            minimum_stamp_ns,
            self.post_pulse_frames,
            self.post_pulse_timeout_s,
            "alignment_initial_measurement",
            hard_deadline=motion_deadline,
            safety_check=alignment_wait_safety_check,
        )
        while not rospy.is_shutdown() and (
            motion_deadline is None or time.monotonic() < motion_deadline
        ):
            if self.abort_requested.is_set():
                raise SequenceError("操作者中止视觉对准")
            self.alignment_motion_since(start_odom)
            object_left, object_forward = self.object_arm_xy(sample)
            left_error = object_left - self.nominal_object_left_m
            forward_error = object_forward - self.nominal_arm_forward_m
            if (
                abs(left_error) <= self.lateral_tolerance_m
                and abs(forward_error) <= self.distance_tolerance_m
            ):
                self.publish_stop("alignment_in_tolerance")
                if verification_deadline is None:
                    verification_deadline = (
                        time.monotonic() + self.final_verification_timeout_s
                    )
                    self.write_event(
                        "ALIGNMENT_VERIFY_START",
                        json.dumps(
                            {
                                "required_frames": self.measurement_frames,
                                "zero_speed_timeout_s": (
                                    self.final_verification_timeout_s
                                ),
                                "motion_budget_remaining_s": (
                                    max(0.0, motion_deadline - time.monotonic())
                                    if motion_deadline is not None
                                    else "unlimited"
                                ),
                            },
                            ensure_ascii=False,
                            separators=(",", ":"),
                        ),
                    )
                measurement = self.collect_aligned_measurement(
                    require_alignment=False,
                    event_name="ALIGNMENT_RECHECK_SAMPLE",
                    hard_deadline=verification_deadline,
                    safety_check=alignment_wait_safety_check,
                )
                measured_left_error = measurement["left_error_m"]
                measured_forward_error = measurement["forward_error_m"]
                if (
                    abs(measured_left_error) <= self.lateral_tolerance_m
                    and abs(measured_forward_error) <= self.distance_tolerance_m
                ):
                    self.write_event(
                        "ALIGNMENT_ACCEPTED",
                        json.dumps(
                            measurement,
                            ensure_ascii=False,
                            separators=(",", ":"),
                        ),
                    )
                    return measurement

                # 快速值进入门限后，最终停车中值仍可能因底盘惯性漂出几毫米。
                # 这种情况继续受累计运动包络和雷达保护做短脉冲微调；12 秒最终
                # 复核预算本身绝不用于继续移动车辆。
                recheck_count += 1
                details = {
                    "recheck": recheck_count,
                    "max_rechecks": self.alignment_recheck_max,
                    "left_error_m": measured_left_error,
                    "forward_error_m": measured_forward_error,
                }
                self.write_event(
                    "ALIGNMENT_RECHECK",
                    json.dumps(details, ensure_ascii=False, separators=(",", ":")),
                )
                if recheck_count > self.alignment_recheck_max:
                    raise SequenceError(
                        "停车复核反复漂出机械臂标称抓取窗口："
                        f"左右 {measured_left_error * 1000.0:.1f}mm，"
                        f"前后 {measured_forward_error * 1000.0:.1f}mm；"
                        f"已完成 {self.alignment_recheck_max} 次重新微调"
                    )
                with self.lock:
                    recheck_stamp_ns = self.last_tag_stamp_ns or sample["stamp_ns"]
                sample = {
                    "frame_id": measurement["frame_id"],
                    "stamp_s": measurement["stamp_s"],
                    "x": measurement["tag_x_right_m"],
                    "y": measurement["tag_y_down_m"],
                    "z": measurement["tag_z_forward_m"],
                    "stamp_ns": recheck_stamp_ns,
                }
                continue

            # 差速底盘先旋转把目标放到机械臂正前方，再单独调整前后距离。
            # 脉冲长度和停车复核帧数随误差分级：远处长步、少帧复核，接近目标后
            # 自动回到短步、多帧复核，绝不把 10Hz 图像延迟连续积分成左右晃动。
            post_pulse_frames = self.post_pulse_frames
            desired_yaw = 0.0
            if abs(left_error) > self.lateral_tolerance_m:
                desired_yaw = math.atan2(
                    left_error, max(0.05, object_forward)
                )
                angular = self.bounded_command(
                    desired_yaw,
                    self.heading_gain,
                    self.min_angular_rps,
                    self.max_angular_rps,
                    0.0,
                )
                coarse_rotation = (
                    abs(left_error) > self.coarse_lateral_threshold_m
                )
                angular_pulse_max_s = (
                    self.coarse_angular_pulse_max_s
                    if coarse_rotation
                    else self.angular_pulse_max_s
                )
                duration_s = max(
                    self.angular_pulse_min_s,
                    min(angular_pulse_max_s, abs(desired_yaw / angular)),
                )
                linear = 0.0
                phase = "rotate_coarse" if coarse_rotation else "rotate_fine"
                if coarse_rotation:
                    post_pulse_frames = self.coarse_post_pulse_frames
            else:
                linear = self.bounded_command(
                    forward_error,
                    self.distance_gain,
                    self.min_linear_mps,
                    self.max_linear_mps,
                    self.distance_tolerance_m,
                )
                angular = 0.0
                coarse_translation = (
                    abs(forward_error) > self.coarse_distance_threshold_m
                )
                linear_pulse_max_s = (
                    self.coarse_linear_pulse_max_s
                    if coarse_translation
                    else self.linear_pulse_max_s
                )
                duration_s = max(
                    self.linear_pulse_min_s,
                    min(linear_pulse_max_s, abs(forward_error / linear)),
                )
                phase = (
                    "distance_coarse" if coarse_translation else "distance_fine"
                )
                if coarse_translation:
                    post_pulse_frames = self.coarse_post_pulse_frames
            reason = (
                f"{phase},left_error={left_error:.5f},"
                f"forward_error={forward_error:.5f},"
                f"desired_yaw_deg={math.degrees(desired_yaw):.3f},"
                f"angular_rps={angular:.4f},"
                f"post_pulse_frames={post_pulse_frames}"
            )
            self.execute_motion_pulse(
                linear,
                angular,
                duration_s,
                reason,
            )
            self.alignment_motion_since(start_odom)
            sample = self.wait_for_fresh_tag_median(
                sample["stamp_ns"],
                post_pulse_frames,
                self.post_pulse_timeout_s,
                "post_pulse_measurement",
                hard_deadline=motion_deadline,
                safety_check=alignment_wait_safety_check,
            )
        self.publish_stop("alignment_stopped")
        if self.alignment_timeout_s > 0.0:
            raise SequenceError(f"Tag {self.tag_id} 视觉对准超过配置总时限")
        raise SequenceError("ROS 已关闭，视觉对准停止")

    def collect_aligned_measurement(
        self,
        require_alignment=False,
        event_name="ALIGNMENT_ACCEPTED",
        hard_deadline=None,
        safety_check=None,
    ):
        self.publish_stop("alignment_measurement")
        minimum_stamp_ns = self.last_tag_stamp_ns or 0
        samples = self.wait_for_fresh_tag_samples(
            minimum_stamp_ns,
            self.measurement_frames,
            3.0,
            "alignment_stopped_median",
            hard_deadline=hard_deadline,
            safety_check=safety_check,
        )
        return self.accept_measurement(
            samples,
            event_name,
            require_alignment=require_alignment,
        )

    def accept_measurement(self, samples, event_name, require_alignment=False):
        """用多帧中值计算抓取坐标，并执行当前物体的修正门禁。"""
        median_x = statistics.median(sample["x"] for sample in samples)
        median_y = statistics.median(sample["y"] for sample in samples)
        median_z = statistics.median(sample["z"] for sample in samples)
        frame_ids = {str(sample.get("frame_id", "")).strip() for sample in samples}
        if len(frame_ids) != 1 or not next(iter(frame_ids)):
            raise SequenceError("停车复核样本包含空坐标系或混合坐标系")
        median_sample = {
            "stamp_s": max(sample["stamp_s"] for sample in samples),
            "frame_id": next(iter(frame_ids)),
            "x": median_x,
            "y": median_y,
            "z": median_z,
        }
        object_left, object_forward = self.object_arm_xy(median_sample)
        left_error = object_left - self.nominal_object_left_m
        forward_error = object_forward - self.nominal_arm_forward_m
        if require_alignment and (
            abs(left_error) > self.lateral_tolerance_m
            or abs(forward_error) > self.distance_tolerance_m
        ):
            raise SequenceError(
                "停车复核后底盘仍未对准机械臂标称抓取窗口："
                f"左右 {left_error * 1000.0:.1f}mm，"
                f"前后 {forward_error * 1000.0:.1f}mm"
            )
        result = {
            "frame_id": median_sample["frame_id"],
            "stamp_s": median_sample["stamp_s"],
            "tag_x_right_m": median_x,
            "tag_y_down_m": median_y,
            "tag_z_forward_m": median_z,
            "object_left_arm_m": object_left,
            "object_forward_arm_m": object_forward,
            "object_up_from_tag_m": self.object_up_m,
            "left_error_m": left_error,
            "forward_error_m": forward_error,
        }
        self.alignment_result = result
        self.write_event(
            event_name,
            json.dumps(result, ensure_ascii=False, separators=(",", ":")),
        )
        return result

    def collect_arm_only_measurement(self):
        """锁住底盘，只有已经位于标称窗口时才允许执行固定机械臂路径。"""
        self.set_state(
            "ARM_ONLY_MEASURE",
            f"底盘锁定零速；采集全新 Tag {self.tag_id} 中值，不执行视觉伺服",
        )
        self.publish_stop("arm_only_measurement_start")
        start_odom = self.current_odom()
        with self.lock:
            minimum_stamp_ns = self.last_tag_stamp_ns or 0
        deadline = time.monotonic() + self.final_verification_timeout_s

        def arm_only_safety_check():
            current = self.current_odom()
            translation = math.hypot(
                current[0] - start_odom[0], current[1] - start_odom[1]
            )
            yaw_change = abs(normalize_angle(current[2] - start_odom[2]))
            if (
                translation > self.arm_only_max_translation_m
                or yaw_change > self.arm_only_max_yaw_rad
            ):
                raise SequenceError(
                    "纯机械臂测量期间检测到底盘位移："
                    f"{translation * 1000.0:.1f}mm/"
                    f"{math.degrees(yaw_change):.2f}°"
                )

        samples = self.wait_for_fresh_tag_samples(
            minimum_stamp_ns,
            self.measurement_frames,
            4.0,
            "arm_only_measurement",
            hard_deadline=deadline,
            safety_check=arm_only_safety_check,
        )
        return self.accept_measurement(
            samples,
            "ARM_ONLY_MEASUREMENT_ACCEPTED",
            require_alignment=True,
        )

    def collect_arm_confirmation_measurement(self):
        """第二次人工确认后重新采样；车辆一旦挪动或目标失准就拒绝伸臂。"""
        self.set_state(
            "ARM_CONFIRM",
            (
                f"底盘锁定零速，重新采集 Tag {self.tag_id}；"
                "只有仍位于标称抓取窗口才允许伸臂"
            ),
        )
        self.publish_stop("arm_confirmation_start")
        start_odom = self.current_odom()
        with self.lock:
            minimum_stamp_ns = self.last_tag_stamp_ns or 0
        deadline = time.monotonic() + self.final_verification_timeout_s

        def arm_confirmation_safety_check():
            current = self.current_odom()
            translation = math.hypot(
                current[0] - start_odom[0], current[1] - start_odom[1]
            )
            yaw_change = abs(normalize_angle(current[2] - start_odom[2]))
            if (
                translation > self.arm_only_max_translation_m
                or yaw_change > self.arm_only_max_yaw_rad
            ):
                raise SequenceError(
                    "底盘对准后又发生位移，拒绝伸臂："
                    f"{translation * 1000.0:.1f}mm/"
                    f"{math.degrees(yaw_change):.2f}°"
                )
            safe, error = self.scan_motion_is_safe(0.0, 0.0)
            if not safe:
                raise SequenceError(f"伸臂前雷达硬保护未通过：{error}")

        samples = self.wait_for_fresh_tag_samples(
            minimum_stamp_ns,
            self.measurement_frames,
            4.0,
            "arm_confirmation",
            hard_deadline=deadline,
            safety_check=arm_confirmation_safety_check,
        )
        measurement = self.accept_measurement(
            samples,
            "ARM_CONFIRMATION_SAMPLE",
        )
        left_error = measurement["left_error_m"]
        forward_error = measurement["forward_error_m"]
        if (
            abs(left_error) > self.lateral_tolerance_m
            or abs(forward_error) > self.distance_tolerance_m
        ):
            raise AlignmentRecheckRequired(
                "伸臂前停车复核已漂出机械臂标称抓取窗口："
                f"左右 {left_error * 1000.0:.1f}mm，"
                f"前后 {forward_error * 1000.0:.1f}mm",
                measurement,
            )
        self.write_event(
            "ARM_CONFIRMATION_ACCEPTED",
            json.dumps(measurement, ensure_ascii=False, separators=(",", ":")),
        )
        return measurement

    @staticmethod
    def horizontal_pose_is_reachable(point):
        """复现驱动逆解，并返回可达性、原因、连杆余量和关节余量。"""
        x = float(point["x"])
        y = float(point["y"])
        z = float(point["z"])
        if not all(math.isfinite(value) for value in (x, y, z)):
            return False, "constraint=finite_xyz;problem=XYZ 含非有限值", None, None
        theta1 = math.degrees(math.atan2(x, y))
        if abs(theta1) > 135.0:
            return (
                False,
                f"constraint=joint_abs_max_deg;joint=1;actual_deg={theta1:.6f};"
                "allowed_abs_max_deg=135;problem=底座角超过限制",
                None,
                None,
            )

        l0, l1, l2, l3 = 110.0, 61.0, 81.0, 200.0
        y12 = math.hypot(y, x) - l3
        z12 = z - l0
        if z12 < -l0:
            return (
                False,
                f"constraint=kinematic_table_z_mm;actual_z_mm={z:.6f};"
                "problem=目标低于机械臂运动学桌面",
                None,
                None,
            )
        arm_distance = math.hypot(y12, z12)
        if not abs(l1 - l2) <= arm_distance <= l1 + l2:
            return (
                False,
                f"constraint=short_link_distance_mm;actual_mm={arm_distance:.6f};"
                f"allowed_min_mm={abs(l1 - l2):.6f};"
                f"allowed_max_mm={l1 + l2:.6f};problem=两短连杆距离超出可达域",
                None,
                None,
            )
        if arm_distance < 1e-9:
            return (
                False,
                "constraint=short_link_distance_mm;actual_mm=0;"
                "problem=两短连杆目标距离为零",
                None,
                None,
            )

        ccc = math.acos(max(-1.0, min(1.0, y12 / arm_distance)))
        bb = (
            arm_distance * arm_distance + l1 * l1 - l2 * l2
        ) / (2.0 * l1 * arm_distance)
        aa = (
            arm_distance * arm_distance + l2 * l2 - l1 * l1
        ) / (2.0 * l2 * arm_distance)
        bbb = math.acos(max(-1.0, min(1.0, bb)))
        aaa = math.acos(max(-1.0, min(1.0, aa)))
        z_sign = -1.0 if z12 < 0.0 else 1.0
        theta2 = math.degrees(math.pi / 2.0 - (ccc * z_sign + bbb))
        theta3 = math.degrees(aaa + bbb)
        theta4 = 90.0 - theta2 - theta3
        for joint, angle in (
            (2, theta2),
            (3, theta3),
            (4, theta4),
        ):
            if abs(angle) > 135.0:
                return (
                    False,
                    f"constraint=joint_abs_max_deg;joint={joint};"
                    f"actual_deg={angle:.6f};allowed_abs_max_deg=135;"
                    "problem=关节角超过限制",
                    None,
                    None,
                )
        link_margin_mm = min(
            arm_distance - abs(l1 - l2), l1 + l2 - arm_distance
        )
        joint_margin_deg = min(
            135.0 - abs(theta1),
            135.0 - abs(theta2),
            135.0 - abs(theta3),
            135.0 - abs(theta4),
        )
        return True, "", link_margin_mm, joint_margin_deg

    def require_horizontal_reachable(
        self, point, parameter, step_name, sample=""
    ):
        reachable, reason, _, _ = self.horizontal_pose_is_reachable(point)
        context = (
            f"parameter={parameter};step_name={step_name};"
            f"point_mm=[{point['x']:.6f},{point['y']:.6f},{point['z']:.6f}]"
        )
        if sample:
            context += f";sample={sample}"
        if not reachable:
            raise SequenceError(
                f"code=ARM_PATH_POSE_INVALID;{context};details={{{reason}}}"
            )

    def require_segment_reachable(
        self, start, end, parameter, step_name, segment_from_parameter,
        step_mm=None,
    ):
        """按实际插值步长预查整段轨迹，避免运动后才遇到逆解拒绝。"""
        distance = math.sqrt(
            sum((end[axis] - start[axis]) ** 2 for axis in ("x", "y", "z"))
        )
        spacing = self.arm.path_step_mm if step_mm is None else step_mm
        sample_count = max(1, int(math.ceil(distance / spacing)))
        for index in range(sample_count + 1):
            ratio = index / float(sample_count)
            point = {
                axis: start[axis] + ratio * (end[axis] - start[axis])
                for axis in ("x", "y", "z")
            }
            self.require_horizontal_reachable(
                point,
                parameter,
                step_name,
                sample=f"{index}/{sample_count};"
                f"segment_from_parameter={segment_from_parameter}",
            )

    def validate_arm_sequence(self, sequence):
        """只检查真实动作：move 查目标，path 才查实际插值线。"""
        previous = dict(self.arm.current_target) if self.arm.current_target else None
        previous_parameter = "current_arm_pose"
        for step in sequence:
            if step["action"] == "move":
                target = step["points"][0]
                self.require_horizontal_reachable(
                    target, step["parameter"], step["name"]
                )
                previous = target
                previous_parameter = step["parameter"]
            elif step["action"] == "path":
                points = step["points"]
                for point_index, target in enumerate(points):
                    self.require_horizontal_reachable(
                        target, step["parameter"], step["name"]
                    )
                    if previous is not None:
                        self.require_segment_reachable(
                            previous,
                            target,
                            step["parameter"],
                            step["name"],
                            previous_parameter,
                            step.get("step_mm"),
                        )
                    previous = target
                    previous_parameter = (
                        f"{step['parameter']}.points[{point_index}]"
                    )

    def execute_arm_pick(self, measurement):
        self.set_state(
            "ARM_PICK",
            f"解析并执行 YAML 中显式列出的{self.object_label}视觉抓取路径",
        )
        if self.abort_requested.is_set():
            raise SequenceError("操作者在机械臂动作前中止")
        measured_x_left_mm = measurement["object_left_arm_m"] * 1000.0
        measured_x_right_mm = -measured_x_left_mm
        measured_y_mm = measurement["object_forward_arm_m"] * 1000.0
        nominal_x_right_mm = self.nominal_arm_x_right_m * 1000.0
        nominal_y_forward_mm = self.nominal_arm_forward_m * 1000.0
        offset_x_mm = measured_x_right_mm - nominal_x_right_mm
        offset_y_mm = measured_y_mm - nominal_y_forward_mm
        if not all(
            math.isfinite(value)
            for value in (offset_x_mm, offset_y_mm)
        ):
            raise SequenceError("二维码停车残差不是有限数，拒绝执行机械臂")
        # 只使用最终停车多帧中值的中心残差，不读取二维码姿态角。偏移只叠加到
        # frame: task 的 YAML 点；整张修正路径随后重新做逆解和软件限位检查。
        sequence_name, resolved = load_bound_sequence(
            self.arm_config,
            self.vision_binding,
            {"x": offset_x_mm, "y": offset_y_mm, "z": 0.0},
        )
        if sequence_name != self.vision_sequence_name:
            raise SequenceError("视觉 binding 在运行期间发生变化")
        target_x_mm = nominal_x_right_mm + offset_x_mm
        target_y_mm = nominal_y_forward_mm + offset_y_mm
        target_source = "vision_center_residual_task_offset"
        # move 只检查真实目标；只有 path 才检查其明确配置的笛卡尔插值。
        self.validate_arm_sequence(resolved)
        logged_path = []
        for step in resolved:
            item = {"name": step["name"], "action": step["action"]}
            if "points" in step:
                item["points"] = step["points"]
                item["frame"] = step["frame"]
            if step["action"] in ("claw", "servo"):
                item["angle"] = step["angle"]
                item["speed"] = step["speed"]
            if step["action"] == "servo":
                item["id"] = step["id"]
            logged_path.append(item)
        self.write_event(
            "ARM_PATH_RESOLVED",
            json.dumps(logged_path, ensure_ascii=False, separators=(",", ":")),
        )
        for step in resolved:
            if self.abort_requested.is_set():
                raise SequenceError(f"操作者在 {step['name']} 前中止")
            execute_action_path(self.arm, [step])
        self.arm_result = {
            "target_x_mm": target_x_mm,
            "target_x_axis": "robot_right_positive",
            "target_y_forward_mm": target_y_mm,
            "measured_x_left_mm": measured_x_left_mm,
            "measured_x_right_mm": measured_x_right_mm,
            "measured_y_forward_mm": measured_y_mm,
            "task_offset_x_right_mm": offset_x_mm,
            "task_offset_y_forward_mm": offset_y_mm,
            "target_source": target_source,
            "grasp_left_offset_mm": self.grasp_left_offset_m * 1000.0,
            "path_source": f"arm_sequences/{self.vision_sequence_name}",
            "resolved_path": logged_path,
        }
        self.write_event(
            "ARM_PICK_ACCEPTED",
            json.dumps(self.arm_result, ensure_ascii=False, separators=(",", ":")),
        )

    def write_summary(self, status, reason):
        if self.summary_written:
            return
        report = {
            "schema_version": 2,
            "status": status,
            "reason": reason,
            "tag_id": self.tag_id,
            "object_type": self.object_type,
            "mode": (
                "one_shot_auto"
                if self.one_shot
                else ("arm_only" if self.arm_only else "base_align_then_pick")
            ),
            "target_selection": (
                "stable_tag_id" if self.auto_detect_object else "configured"
            ),
            "nominal_arm_target": {
                "x_right_mm": self.nominal_arm_x_right_m * 1000.0,
                "y_forward_mm": self.nominal_arm_forward_m * 1000.0,
            },
            "nominal_base_alignment_target": {
                "x_left_mm": self.nominal_object_left_m * 1000.0,
                "y_forward_mm": self.nominal_arm_forward_m * 1000.0,
            },
            "alignment_policy": {
                "lateral_tolerance_m": self.lateral_tolerance_m,
                "distance_tolerance_m": self.distance_tolerance_m,
                "angular_pulse_min_s": self.angular_pulse_min_s,
                "linear_pulse_min_s": self.linear_pulse_min_s,
                "coarse_distance_threshold_m": self.coarse_distance_threshold_m,
                "coarse_linear_pulse_max_s": self.coarse_linear_pulse_max_s,
                "coarse_post_pulse_frames": self.coarse_post_pulse_frames,
                "alignment_timeout_s": self.alignment_timeout_s,
                "final_verification_timeout_s": (
                    self.final_verification_timeout_s
                ),
                "alignment_recheck_max": self.alignment_recheck_max,
                "measurement_frames": self.measurement_frames,
                "tag_batch_max_gap_s": self.tag_batch_max_gap_s,
                "wheel_odometry_required": True,
                "lidar_scan_safety_enabled": self.use_scan_safety,
            },
            "geometry": {
                "arm_frame": self.arm_frame,
                "camera_to_arm_source": "tf",
                "tag_to_object_forward_m": self.object_forward_m,
                "tag_to_object_left_m": self.object_left_m,
                "tag_to_object_up_m": self.object_up_m,
                "grasp_left_offset_m": self.grasp_left_offset_m,
            },
            "alignment": self.alignment_result,
            "arm": self.arm_result,
            "files": {
                "events_csv": os.path.join(self.output_dir, "events.csv"),
                "vision_samples_csv": os.path.join(
                    self.output_dir, "vision_samples.csv"
                ),
                "motion_csv": os.path.join(self.output_dir, "motion.csv"),
                "tag_stream_csv": os.path.join(
                    self.output_dir, "tag_stream.csv"
                ),
                "target_selection_csv": (
                    os.path.join(self.output_dir, "target_selection.csv")
                    if self.auto_detect_object
                    else None
                ),
            },
        }
        with open(
            os.path.join(self.output_dir, "summary.yaml"),
            "w",
            encoding="utf-8",
        ) as stream:
            yaml.safe_dump(report, stream, allow_unicode=True, sort_keys=False)
        self.summary_written = True

    def hold(self, state, details, status, reason):
        self.publish_stop("hold_enter")
        self.set_state(state, details)
        self.write_summary(status, reason)
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            self.publish_stop("hold")
            rate.sleep()

    def wait_for_start_gate(self):
        """等待且只消费当前阶段的一次 start 请求。"""
        rate = rospy.Rate(10)
        while not rospy.is_shutdown() and not self.start_requested.is_set():
            if self.abort_requested.is_set():
                raise SequenceError("操作者在开始前中止")
            self.publish_stop("wait_start")
            rate.sleep()
        if rospy.is_shutdown():
            return False
        self.start_requested.clear()
        return True

    def run(self):
        try:
            self.arm.preflight(self.idle_sequence, self.vision_path)
            # 不读取也不判断机械臂当前关节状态，直接执行 idle binding；不调用归零。
            self.validate_arm_sequence(self.idle_sequence)
            execute_action_path(self.arm, self.idle_sequence)
            self.wait_for_inputs()
            self.set_state(
                "WAIT_START",
                (
                    f"Tag {self.tag_id}、轮式里程计和机械臂均就绪；"
                    + (
                        "雷达门禁已就绪；"
                        if self.use_scan_safety
                        else "独立专项未启动雷达；"
                    )
                    + ("纯机械臂模式已锁住底盘；" if self.arm_only else "")
                    + (
                        "一次性专项将自动开始"
                        if self.one_shot
                        else "等待 start 服务"
                    )
                ),
            )
            if self.auto_start:
                self.write_event("START_REQUEST", "explicit_auto_start")
                if self.one_shot:
                    rospy.logwarn(
                        "已显式启用一次性视觉专项：自动对准 Tag %d，"
                        "复核通过后执行%s机械臂路径并退出。",
                        self.tag_id,
                        self.object_label,
                    )
                elif self.arm_only:
                    rospy.logwarn(
                        "已显式启用 --arm-only --execute，预检后立即执行 Tag %d %s抓取。",
                        self.tag_id,
                        self.object_label,
                    )
                else:
                    rospy.logwarn(
                        "已显式启用 --execute，但两阶段门禁只会自动开始底盘对准；"
                        "对准后仍需人工第二次调用 start 才会伸臂。"
                    )
                self.start_requested.set()
            if not self.wait_for_start_gate():
                return 0

            if self.arm_only:
                measurement = self.collect_arm_only_measurement()
                self.execute_arm_pick(measurement)
            else:
                confirmation_rechecks = 0
                while not rospy.is_shutdown():
                    base_alignment = self.align()
                    self.alignment_result = {"base_alignment": base_alignment}
                    if self.one_shot:
                        self.set_state(
                            "ONE_SHOT_ARM_CONFIRM",
                            (
                                "一次性视觉专项已完成底盘对准并锁零；"
                                "自动执行伸臂前多帧复核，复核通过后执行机械臂动作"
                            ),
                        )
                    else:
                        self.set_state(
                            "WAIT_ARM_START",
                            (
                                "底盘对准完成并已锁定零速；本阶段没有伸臂。"
                                f"复核误差：左右 {base_alignment['left_error_m'] * 1000.0:.1f}mm，"
                                f"前后 {base_alignment['forward_error_m'] * 1000.0:.1f}mm。"
                                "现场确认车辆与 30×40×30cm 桌箱净空后，再次调用 start"
                            ),
                        )
                        if not self.wait_for_start_gate():
                            return 0
                    try:
                        arm_confirmation = self.collect_arm_confirmation_measurement()
                    except AlignmentRecheckRequired as error:
                        self.alignment_result = {
                            "base_alignment": base_alignment,
                            "arm_confirmation_rejected": error.measurement,
                        }
                        self.write_event(
                            "ARM_CONFIRMATION_REALIGN",
                            json.dumps(
                                error.measurement,
                                ensure_ascii=False,
                                separators=(",", ":"),
                            ),
                        )
                        if self.one_shot:
                            confirmation_rechecks += 1
                            if confirmation_rechecks > self.alignment_recheck_max:
                                raise SequenceError(
                                    "一次性视觉专项伸臂前复核反复失准，"
                                    f"已完成 {self.alignment_recheck_max} 次重新微调"
                                )
                            self.set_state(
                                "ONE_SHOT_REALIGN",
                                (
                                    f"{error}；没有伸臂。"
                                    f"自动执行第 {confirmation_rechecks}/"
                                    f"{self.alignment_recheck_max} 次重新微调"
                                ),
                            )
                        else:
                            self.set_state(
                                "WAIT_START",
                                (
                                    f"{error}；没有伸臂。"
                                    "如现场仍允许底盘微调，请再次调用 start；"
                                    "重新对准后仍需另一条 start 才会伸臂"
                                ),
                            )
                            if not self.wait_for_start_gate():
                                return 0
                        continue
                    self.alignment_result = {
                        "base_alignment": base_alignment,
                        "arm_confirmation": arm_confirmation,
                    }
                    self.execute_arm_pick(arm_confirmation)
                    break
            success_details = (
                f"Tag {self.tag_id} {self.object_label}已执行视觉微调和机械臂动作"
            )
            success_reason = f"vision_guided_{self.object_type}_pick_completed"
            if self.one_shot:
                self.publish_stop("one_shot_success")
                self.set_state("SUCCESS", success_details + "；正在自动退出")
                self.write_summary("accepted", success_reason)
                return 0
            self.hold(
                "SUCCESS_HOLD",
                success_details + "并保持搬运姿态；底盘持续零速",
                "accepted",
                success_reason,
            )
            return 0
        except (SequenceError, rospy.ROSException, rospy.ServiceException) as error:
            rospy.logerr("视觉抓取停止：%s", error)
            self.write_event("FAULT", str(error))
            if self.one_shot:
                self.publish_stop("one_shot_fault")
                self.set_state("FAILED", f"{error}；正在自动退出")
                self.write_summary("rejected", str(error))
                return 1
            self.hold("FAULT_HOLD", str(error), "rejected", str(error))
            return 1

    def shutdown(self):
        try:
            for _index in range(3):
                self.publish_stop("shutdown")
                time.sleep(0.03)
        except Exception:  # 关闭阶段只保证尽力发送零速度，不能掩盖原始异常。
            pass
        for subscriber in (
            getattr(self, "tag_sub", None),
            getattr(self, "scan_sub", None),
            getattr(self, "odom_sub", None),
        ):
            if subscriber is not None:
                subscriber.unregister()
        with self.file_lock:
            self.logging_closed = True
            for stream in (
                getattr(self, "events_file", None),
                getattr(self, "samples_file", None),
                getattr(self, "motion_file", None),
                getattr(self, "tag_stream_file", None),
            ):
                if stream is not None:
                    stream.close()


def main():
    rospy.init_node("restaurant_vision_guided_pick", anonymous=False)
    try:
        if bool(rospy.get_param("~auto_detect_object", False)):
            object_type, tag_id = select_one_shot_target()
            rospy.set_param("~object_type", object_type)
            rospy.set_param("~tag_id", tag_id)
        node = VisionGuidedPick()
    except (
        KeyError,
        OSError,
        SequenceError,
        rospy.ROSException,
        yaml.YAMLError,
    ) as error:
        rospy.logfatal("视觉抓取参数无效：%s", error)
        if bool(rospy.get_param("~one_shot", False)):
            try:
                write_one_shot_startup_failure(error)
            except (OSError, yaml.YAMLError) as summary_error:
                rospy.logerr("视觉专项启动失败摘要写入失败：%s", summary_error)
        return 2
    return node.run()


if __name__ == "__main__":
    sys.exit(main())
