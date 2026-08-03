#!/usr/bin/env python3
"""持久化记录餐厅赛项每次运行的时间-地点-动作遥测。"""

import collections
import csv
import datetime as dt
import hashlib
import json
import math
import os
import pathlib
import re
import subprocess
import sys
import threading
import time

import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

# Catkin 可执行包装器可能遮蔽 scripts/ 下的同级模块；始终优先使用源码目录。
SCRIPT_DIRECTORY = os.path.dirname(os.path.realpath(__file__))
if SCRIPT_DIRECTORY not in sys.path:
    sys.path.insert(0, SCRIPT_DIRECTORY)
from route_config import (  # noqa: E402
    resolve_motion_control,
    resolve_reference_points,
    resolve_route_points,
)


TERMINAL_EVENTS = {
    "ROUTE_END", "FAIL", "SEGMENT_TEST_PASS", "SEGMENT_TEST_FAIL",
}
NONTERMINAL_STATUS_EVENTS = {"FAULT_HOLD", "NAV_RECOVERY_HOLD"}

# 原始消息由同一 launch 下的 required rosbag 完整保存；CSV 只写适合快速检索的摘要。
RAW_DIAGNOSTIC_TOPICS = (
    "/scan",
    "/scan_filtered",
    "/wheel_odom",
    "/robot_pose_ekf/odom_combined",
    "/amcl_pose",
    "/particlecloud",
    "/initialpose",
    "/tf",
    "/tf_static",
    "/cmd_vel",
    "/move_base/status",
    "/move_base/feedback",
    "/move_base/result",
    "/rosout_agg",
)

# 100% 表示约占满一个 CPU 核；同一标签匹配到多个进程时求和。
PROCESS_LABELS = collections.OrderedDict((
    ("full_task", ("restaurant_2026_node",)),
    ("navigation_task", ("restaurant_navigation_only_node",)),
    ("amcl", ("/amcl/amcl",)),
    ("move_base", ("/move_base/move_base",)),
    ("lidar", ("/bluesea2/bluesea2_node",)),
    ("lidar_filter", ("/upros_lidar_filter/blob_lidar_filter",)),
    ("wheel_driver", ("/zoo_bringup/zoo_driver",)),
    ("robot_pose_ekf", ("/robot_pose_ekf/robot_pose_ekf",)),
    ("odom_ekf", ("odom_ekf.py",)),
    ("rviz", ("/rviz/rviz",)),
    ("run_logger", ("restaurant_run_logger.py",)),
    ("rosbag", ("lib/rosbag/record", "/rosbag/record")),
))


def utc_now():
    return dt.datetime.now(dt.timezone.utc)


def iso_utc(value=None):
    return (value or utc_now()).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def normalize_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


def heading_degrees_to_radians(value, label):
    degrees = float(value)
    if not math.isfinite(degrees) or not 0.0 <= degrees <= 360.0:
        raise ValueError("{}必须是 0~360° 的有限数".format(label))
    return math.radians(degrees % 360.0)


def radians_to_heading_degrees(value):
    """把 ROS 弧度转换成便于人读取的 [0, 360)° 航向。"""
    return math.degrees(value) % 360.0


def yaw_from_quaternion(rotation):
    numerator = 2.0 * (rotation.w * rotation.z + rotation.x * rotation.y)
    denominator = 1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z)
    return math.atan2(numerator, denominator)


def clean_text(value):
    return str(value).replace("\t", " ").replace("\r", " ").replace("\n", " ").strip()


def finite_text(value, digits=6):
    if value is None or not math.isfinite(value):
        return ""
    return ("{:.%df}" % digits).format(value)


def covariance_standard_deviation(value):
    """负的数值噪声夹到 0；NaN/Inf 必须保留为无效，不能伪装成零误差。"""
    numeric = float(value)
    if not math.isfinite(numeric):
        return float("nan")
    return math.sqrt(max(0.0, numeric))


def stamp_seconds(stamp):
    value = float(stamp.to_sec())
    return value if value > 0.0 and math.isfinite(value) else float("nan")


def default_log_root():
    return os.path.join(inferred_workspace_root(), "logs", "restaurant_2026_runs")


def inferred_workspace_root():
    script_directory = os.path.dirname(os.path.realpath(__file__))
    return os.path.abspath(os.path.join(script_directory, "..", "..", ".."))


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


class RestaurantRunLogger:
    def __init__(self):
        self._lock = threading.RLock()
        self._finalized = False
        self._terminal_timer = None
        self._timer = None
        self._cpu_timer = None
        self._started_utc = utc_now()
        self._started_monotonic = time.monotonic()

        self._run_mode = clean_text(rospy.get_param("~run_mode", "unknown")) or "unknown"
        self._run_mode = re.sub(r"[^A-Za-z0-9_-]+", "_", self._run_mode)
        self._sample_hz = self._finite_param("~sample_hz", 5.0, 0.2, 50.0)
        self._cpu_sample_hz = self._finite_param("~cpu_sample_hz", 1.0, 0.2, 5.0)
        self._tf_timeout_s = self._finite_param("~tf_timeout_s", 0.05, 0.0, 1.0)
        self._tf_stale_timeout_s = self._finite_param(
            "~tf_stale_timeout_s", 1.0, 0.1, 5.0
        )
        self._fsync_interval_s = self._finite_param("~fsync_interval_s", 1.0, 0.1, 30.0)
        self._terminal_grace_s = self._finite_param("~terminal_grace_s", 0.5, 0.0, 10.0)
        self._field_size_x = self._finite_param("~field_size_x_m", 3.0, 0.1, 20.0)
        self._field_size_y = self._finite_param("~field_size_y_m", 3.0, 0.1, 20.0)
        self._origin_x = self._required_finite_param("~field_origin_in_map/x")
        self._origin_y = self._required_finite_param("~field_origin_in_map/y")
        self._origin_yaw = self._required_finite_param("~field_origin_in_map/yaw")
        self._event_topic = clean_text(rospy.get_param("~event_topic", "/restaurant_run/event"))
        self._cmd_vel_topic = clean_text(rospy.get_param("~cmd_vel_topic", "/cmd_vel"))
        self._rosout_topic = clean_text(rospy.get_param("~rosout_topic", "/rosout_agg"))
        self._scan_topic = clean_text(rospy.get_param("~scan_topic", "/scan_filtered"))
        self._wheel_odom_topic = clean_text(
            rospy.get_param("~wheel_odom_topic", "/wheel_odom")
        )
        self._wheel_track_m = self._finite_param("~wheel_track_m", 0.216, 0.10, 0.80)
        self._amcl_pose_topic = clean_text(rospy.get_param("~amcl_pose_topic", "/amcl_pose"))
        self._particlecloud_topic = clean_text(
            rospy.get_param("~particlecloud_topic", "/particlecloud")
        )
        self._map_file = os.path.abspath(os.path.expanduser(str(rospy.get_param("~map_file"))))
        self._field_report_file = os.path.abspath(
            os.path.expanduser(str(rospy.get_param("~field_report_file")))
        )
        self._route_config_file = os.path.abspath(
            os.path.expanduser(str(rospy.get_param("~route_config_file")))
        )
        for label, path in (
            ("map_file", self._map_file),
            ("field_report_file", self._field_report_file),
            ("route_config_file", self._route_config_file),
        ):
            if not os.path.isfile(path):
                raise ValueError("{} does not exist: {}".format(label, path))

        configured_root = os.path.expandvars(os.path.expanduser(str(rospy.get_param("~log_root", ""))))
        if not configured_root:
            configured_root = default_log_root()
        self._log_root = os.path.abspath(configured_root)
        os.makedirs(self._log_root, exist_ok=True)
        configured_run_dir = os.path.expandvars(
            os.path.expanduser(str(rospy.get_param("~run_dir", "")))
        )
        if configured_run_dir:
            self._run_id, self._run_dir = self._use_preallocated_run_directory(
                configured_run_dir
            )
        else:
            self._run_id, self._run_dir = self._create_run_directory()
        self._write_latest_pointer()

        self._reference_points = {}
        self._route_points = self._load_route_points()
        self._current_event_type = "LOGGER"
        self._current_point = "startup"
        self._current_action = "waiting_for_task"
        self._last_pose = None
        self._last_pose_elapsed = None
        self._last_tf_stamp_s = None
        self._last_distance_pose = None
        self._latest_cmd = (0.0, 0.0, None)
        self._sample_count = 0
        self._event_count = 0
        self._tf_failure_count = 0
        self._out_of_bounds_count = 0
        self._jump_count = 0
        self._distance_m = 0.0
        self._ros_warning_count = 0
        self._ros_error_count = 0
        self._last_fsync_monotonic = 0.0
        self._terminal_status = "shutdown"
        self._latest_scan = None
        self._latest_wheel_odom = None
        self._latest_amcl_pose = None
        self._latest_particles = None
        self._diagnostic_sample_count = 0
        self._cpu_sample_count = 0
        self._process_previous = {}
        self._clock_ticks = float(os.sysconf("SC_CLK_TCK"))
        self._page_size = float(os.sysconf("SC_PAGE_SIZE"))
        self._total_cpu_previous = None
        self._process_max_cpu = {label: 0.0 for label in PROCESS_LABELS}

        self._trajectory_file = open(
            os.path.join(self._run_dir, "trajectory.csv"), "w", newline="", encoding="utf-8"
        )
        self._events_file = open(
            os.path.join(self._run_dir, "events.csv"), "w", newline="", encoding="utf-8"
        )
        self._rosout_file = open(
            os.path.join(self._run_dir, "rosout.csv"), "w", newline="", encoding="utf-8"
        )
        self._localization_diagnostics_file = open(
            os.path.join(self._run_dir, "localization_diagnostics.csv"),
            "w", newline="", encoding="utf-8",
        )
        self._process_cpu_file = open(
            os.path.join(self._run_dir, "process_cpu.csv"),
            "w", newline="", encoding="utf-8",
        )
        self._trajectory_writer = csv.writer(self._trajectory_file)
        self._events_writer = csv.writer(self._events_file)
        self._rosout_writer = csv.writer(self._rosout_file)
        self._localization_diagnostics_writer = csv.writer(
            self._localization_diagnostics_file
        )
        self._process_cpu_writer = csv.writer(self._process_cpu_file)
        self._trajectory_writer.writerow(
            (
                "utc_time",
                "elapsed_s",
                "ros_time_s",
                "tf_valid",
                "map_x",
                "map_y",
                "map_yaw_deg",
                "field_x",
                "field_y",
                "field_yaw_deg",
                "inside_field",
                "nearest_point",
                "nearest_point_distance_m",
                "step_distance_m",
                "jump_flag",
                "cmd_linear_x_mps",
                "cmd_angular_z_rps",
                "cmd_age_s",
                "event_type",
                "point",
                "action",
                "tf_error",
            )
        )
        self._events_writer.writerow(
            (
                "utc_time",
                "elapsed_s",
                "event_type",
                "point",
                "action",
                "field_x",
                "field_y",
                "field_yaw_deg",
                "pose_age_s",
            )
        )
        self._rosout_writer.writerow(
            (
                "utc_time",
                "elapsed_s",
                "level",
                "level_name",
                "node",
                "message",
                "file",
                "function",
                "line",
                "topics",
            )
        )
        self._localization_diagnostics_writer.writerow(
            (
                "utc_time", "elapsed_s", "ros_time_s",
                "scan_stamp_s", "scan_age_s", "scan_finite_count",
                "scan_min_m", "scan_max_m",
                "wheel_stamp_s", "wheel_age_s", "wheel_x", "wheel_y",
                "wheel_yaw_deg", "wheel_linear_x_mps", "wheel_angular_z_rps",
                "left_wheel_mps", "right_wheel_mps",
                "amcl_stamp_s", "amcl_age_s", "amcl_map_x", "amcl_map_y",
                "amcl_yaw_deg", "amcl_std_x_m", "amcl_std_y_m",
                "amcl_std_yaw_deg",
                "particle_stamp_s", "particle_age_s", "particle_count",
                "particle_mean_x", "particle_mean_y", "particle_mean_yaw_deg",
                "particle_std_x_m", "particle_std_y_m", "particle_std_yaw_deg",
                "map_odom_valid", "map_odom_stamp_s", "map_odom_age_s",
                "map_odom_x", "map_odom_y", "map_odom_yaw_deg",
                "map_odom_error",
            )
        )
        process_header = [
            "utc_time", "elapsed_s", "system_cpu_percent",
            "load_1", "load_5", "load_15", "memory_available_mb",
        ]
        for label in PROCESS_LABELS:
            process_header.extend((label + "_cpu_percent", label + "_rss_mb"))
        self._process_cpu_writer.writerow(tuple(process_header))
        self._write_metadata()

        self._tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer)
        self._event_subscriber = rospy.Subscriber(
            self._event_topic, String, self._event_callback, queue_size=100
        )
        self._cmd_subscriber = rospy.Subscriber(
            self._cmd_vel_topic, Twist, self._cmd_callback, queue_size=20
        )
        self._rosout_subscriber = rospy.Subscriber(
            self._rosout_topic, Log, self._rosout_callback, queue_size=1000
        )
        self._scan_subscriber = rospy.Subscriber(
            self._scan_topic, LaserScan, self._scan_callback,
            queue_size=10, tcp_nodelay=True,
        )
        self._wheel_odom_subscriber = rospy.Subscriber(
            self._wheel_odom_topic, Odometry, self._wheel_odom_callback,
            queue_size=20, tcp_nodelay=True,
        )
        self._amcl_pose_subscriber = rospy.Subscriber(
            self._amcl_pose_topic, PoseWithCovarianceStamped, self._amcl_pose_callback,
            queue_size=10, tcp_nodelay=True,
        )
        self._particlecloud_subscriber = rospy.Subscriber(
            self._particlecloud_topic, PoseArray, self._particlecloud_callback,
            queue_size=2, tcp_nodelay=True,
        )
        rospy.on_shutdown(self.finalize)
        self._record_event("LOGGER", "startup", "logger_started")
        self._timer = rospy.Timer(rospy.Duration(1.0 / self._sample_hz), self._sample_callback)
        self._cpu_timer = rospy.Timer(
            rospy.Duration(1.0 / self._cpu_sample_hz), self._cpu_sample_callback
        )
        rospy.loginfo("Persistent restaurant run log: %s", self._run_dir)

    @staticmethod
    def _required_finite_param(name):
        if not rospy.has_param(name):
            raise ValueError("missing required parameter: {}".format(name))
        value = float(rospy.get_param(name))
        if not math.isfinite(value):
            raise ValueError("non-finite parameter: {}".format(name))
        return value

    @staticmethod
    def _finite_param(name, default, lower, upper):
        value = float(rospy.get_param(name, default))
        if not math.isfinite(value) or value < lower or value > upper:
            raise ValueError("{} outside [{}, {}]: {}".format(name, lower, upper, value))
        return value

    def _create_run_directory(self):
        base = self._started_utc.strftime("%Y%m%dT%H%M%S.%fZ")
        for suffix in range(100):
            run_id = "{}_{}_{}".format(base, self._run_mode, os.getpid())
            if suffix:
                run_id += "_{}".format(suffix)
            run_dir = os.path.join(self._log_root, run_id)
            try:
                os.mkdir(run_dir)
                return run_id, run_dir
            except FileExistsError:
                continue
        raise RuntimeError("could not allocate a unique run log directory")

    def _use_preallocated_run_directory(self, configured_run_dir):
        """使用启动器预先分配的唯一目录，使 CSV 与 rosbag 严格属于同一次运行。"""
        run_dir = os.path.abspath(configured_run_dir)
        if os.path.dirname(run_dir) != self._log_root:
            raise ValueError("run_dir 必须是 log_root 的直接子目录")
        run_id = os.path.basename(run_dir)
        if not re.fullmatch(r"[A-Za-z0-9_.-]+", run_id):
            raise ValueError("run_dir 名称含不安全字符")
        if os.path.islink(run_dir):
            raise ValueError("run_dir 不得是符号链接")
        os.makedirs(run_dir, exist_ok=True)
        if not os.path.isdir(run_dir) or os.path.realpath(os.path.dirname(run_dir)) != \
                os.path.realpath(self._log_root):
            raise ValueError("run_dir 不是 log_root 下的普通目录")
        return run_id, run_dir

    def _write_latest_pointer(self):
        latest_text = os.path.join(self._log_root, "LATEST")
        temporary_text = latest_text + ".tmp"
        with open(temporary_text, "w", encoding="ascii") as output:
            output.write(self._run_id + "\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary_text, latest_text)

        latest_link = os.path.join(self._log_root, "latest")
        temporary_link = latest_link + ".tmp"
        try:
            if os.path.lexists(temporary_link):
                os.unlink(temporary_link)
            os.symlink(self._run_id, temporary_link)
            os.replace(temporary_link, latest_link)
        except OSError as error:
            rospy.logwarn("Could not update latest log symlink: %s", error)

    def _load_route_points(self):
        self._motion_control = resolve_motion_control(
            rospy.get_param("~motion_control", None)
        )
        self._reference_points = resolve_reference_points(
            rospy.get_param("~reference_points", None),
            self._field_size_x,
            self._field_size_y,
            require_complete=True,
        )
        configured = resolve_route_points(
            rospy.get_param("~route_points"),
            self._reference_points,
            self._field_size_x,
            self._field_size_y,
            self._motion_control,
        )
        if not isinstance(configured, list) or len(configured) < 2:
            raise ValueError("route_points must contain at least start and finish")
        points = []
        for index, entry in enumerate(configured):
            operation = ""
            task_reference = ""
            pause_s = 0.0
            if isinstance(entry, (list, tuple)):
                raise ValueError(
                    "route_points[{}] 不再支持缺少逐点容差和时限的短列表".format(index)
                )
            elif isinstance(entry, dict) and "x" in entry and "y" in entry:
                if "yaw" in entry:
                    raise ValueError(
                        "route_points[{}] 使用了旧 yaw(rad)，请改成 yaw_deg(0~360)".format(
                            index
                        )
                    )
                allowed_fields = {
                    "x", "y", "yaw_deg", "label", "do", "task_ref",
                    "pause_s",
                    "position_tolerance_m", "yaw_tolerance_deg", "timeout_s",
                    "motion_mode",
                }
                unknown_fields = set(entry) - allowed_fields
                if "action" in entry:
                    raise ValueError(
                        "route_points[{}] 使用了旧字段 action，请改成 do".format(index)
                    )
                if unknown_fields:
                    raise ValueError(
                        "route_points[{}] 含未知字段：{}".format(
                            index, ", ".join(sorted(str(field) for field in unknown_fields))
                        )
                    )
                x_value, y_value = float(entry["x"]), float(entry["y"])
                has_yaw = "yaw_deg" in entry
                yaw_value = heading_degrees_to_radians(
                    entry.get("yaw_deg", 0.0),
                    "route_points[{}]/yaw_deg".format(index),
                )
                point_name = clean_text(entry.get("label", "point_{:02d}".format(index)))
                operation = clean_text(entry.get("do", ""))
                task_reference = clean_text(entry.get("task_ref", ""))
                pause_s = float(entry.get("pause_s", 0.0))
                position_tolerance_m = float(entry["position_tolerance_m"])
                yaw_tolerance_deg = float(entry["yaw_tolerance_deg"])
                timeout_s = float(entry["timeout_s"])
                motion_mode = clean_text(entry["motion_mode"])
            else:
                raise ValueError("invalid route_points[{}]".format(index))
            if index == 0 and not has_yaw:
                raise ValueError("route_points 第一行必须填写 yaw_deg")
            if all(math.isfinite(value) for value in (
                    x_value, y_value, yaw_value, pause_s,
                    position_tolerance_m, yaw_tolerance_deg, timeout_s)):
                if not has_yaw and points:
                    delta_x = x_value - points[-1]["x"]
                    delta_y = y_value - points[-1]["y"]
                    yaw_value = heading_degrees_to_radians(
                        points[-1]["yaw_deg"], "上一有效航向"
                    ) if math.hypot(delta_x, delta_y) < 1e-6 else \
                        math.atan2(delta_y, delta_x)
                points.append({
                    "name": point_name,
                    "x": x_value,
                    "y": y_value,
                    "yaw_deg": radians_to_heading_degrees(yaw_value),
                    "do": operation,
                    "task_ref": task_reference,
                    "pause_s": pause_s,
                    "position_tolerance_m": position_tolerance_m,
                    "yaw_tolerance_deg": yaw_tolerance_deg,
                    "timeout_s": timeout_s,
                    "motion_mode": motion_mode,
                })
            else:
                raise ValueError("non-finite route_points[{}]".format(index))
        return points

    def _write_metadata(self):
        with open(self._map_file, "r", encoding="utf-8-sig") as source:
            map_yaml = yaml.safe_load(source)
        if not isinstance(map_yaml, dict):
            raise ValueError("map YAML must be a mapping")
        image_reference = str(map_yaml.get("image", "")).strip()
        map_image_file = os.path.expanduser(image_reference)
        if not os.path.isabs(map_image_file):
            map_image_file = os.path.join(os.path.dirname(self._map_file), map_image_file)
        map_image_file = os.path.abspath(map_image_file)
        if not os.path.isfile(map_image_file):
            raise ValueError("map image does not exist: {}".format(map_image_file))

        workspace_root = inferred_workspace_root()
        git_commit = None
        git_dirty = None
        try:
            git_commit = subprocess.check_output(
                ["git", "-C", workspace_root, "rev-parse", "HEAD"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=2.0,
            ).strip()
            git_dirty = bool(subprocess.check_output(
                ["git", "-C", workspace_root, "status", "--porcelain"],
                stderr=subprocess.DEVNULL,
                text=True,
                timeout=2.0,
            ).strip())
        except (OSError, subprocess.SubprocessError):
            pass

        metadata = {
            # 版本 9：在分层运动模式基础上，记录每个路线点自己的到达时限。
            "schema_version": 10,
            "run_id": self._run_id,
            "run_directory": self._run_dir,
            "run_mode": self._run_mode,
            "started_utc": iso_utc(self._started_utc),
            "coordinate_frame": {
                "name": "field",
                "definition": "origin lower-left, +x right, +y up, metres",
                "size_x_m": self._field_size_x,
                "size_y_m": self._field_size_y,
                "origin_in_map": {
                    "x": self._origin_x,
                    "y": self._origin_y,
                    "yaw_deg": radians_to_heading_degrees(self._origin_yaw),
                },
            },
            "sample_hz": self._sample_hz,
            "cpu_sample_hz": self._cpu_sample_hz,
            "event_topic": self._event_topic,
            "cmd_vel_topic": self._cmd_vel_topic,
            "rosout_topic": self._rosout_topic,
            "diagnostics": {
                "raw_bag": "navigation_diagnostics.bag",
                "raw_topics": list(RAW_DIAGNOSTIC_TOPICS),
                "localization_csv": "localization_diagnostics.csv",
                "process_cpu_csv": "process_cpu.csv",
                "scan_topic": self._scan_topic,
                "wheel_odom_topic": self._wheel_odom_topic,
                "amcl_pose_topic": self._amcl_pose_topic,
                "particlecloud_topic": self._particlecloud_topic,
                "map_odom_transform": "map -> odom_combined",
                "process_labels": list(PROCESS_LABELS),
            },
            "reference_points": self._reference_points,
            "motion_control": self._motion_control,
            "route_points": self._route_points,
            "source_assets": {
                "map_yaml": {"path": self._map_file, "sha256": sha256_file(self._map_file)},
                "map_image": {"path": map_image_file, "sha256": sha256_file(map_image_file)},
                "field_report": {
                    "path": self._field_report_file,
                    "sha256": sha256_file(self._field_report_file),
                },
                "route_config": {
                    "path": self._route_config_file,
                    "sha256": sha256_file(self._route_config_file),
                },
                "git_commit": git_commit,
                "git_dirty": git_dirty,
            },
        }
        self._atomic_json("metadata.json", metadata)

    def _atomic_json(self, filename, payload):
        destination = os.path.join(self._run_dir, filename)
        temporary = destination + ".tmp"
        with open(temporary, "w", encoding="utf-8") as output:
            json.dump(payload, output, ensure_ascii=False, indent=2, sort_keys=True)
            output.write("\n")
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, destination)

    def _elapsed(self):
        return time.monotonic() - self._started_monotonic

    def _cmd_callback(self, message):
        with self._lock:
            self._latest_cmd = (float(message.linear.x), float(message.angular.z), self._elapsed())

    def _scan_callback(self, message):
        finite_ranges = [float(value) for value in message.ranges if math.isfinite(value)]
        summary = {
            "stamp_s": stamp_seconds(message.header.stamp),
            "receipt_elapsed_s": self._elapsed(),
            "finite_count": len(finite_ranges),
            "min_m": min(finite_ranges) if finite_ranges else float("nan"),
            "max_m": max(finite_ranges) if finite_ranges else float("nan"),
        }
        with self._lock:
            if not self._finalized:
                self._latest_scan = summary

    def _wheel_odom_callback(self, message):
        linear_x = float(message.twist.twist.linear.x)
        angular_z = float(message.twist.twist.angular.z)
        summary = {
            "stamp_s": stamp_seconds(message.header.stamp),
            "receipt_elapsed_s": self._elapsed(),
            "x": float(message.pose.pose.position.x),
            "y": float(message.pose.pose.position.y),
            "yaw": yaw_from_quaternion(message.pose.pose.orientation),
            "linear_x": linear_x,
            "angular_z": angular_z,
            "left_wheel": linear_x - angular_z * self._wheel_track_m * 0.5,
            "right_wheel": linear_x + angular_z * self._wheel_track_m * 0.5,
        }
        with self._lock:
            if not self._finalized:
                self._latest_wheel_odom = summary

    def _amcl_pose_callback(self, message):
        covariance = message.pose.covariance
        summary = {
            "stamp_s": stamp_seconds(message.header.stamp),
            "receipt_elapsed_s": self._elapsed(),
            "x": float(message.pose.pose.position.x),
            "y": float(message.pose.pose.position.y),
            "yaw": yaw_from_quaternion(message.pose.pose.orientation),
            "std_x": covariance_standard_deviation(covariance[0]),
            "std_y": covariance_standard_deviation(covariance[7]),
            "std_yaw": covariance_standard_deviation(covariance[35]),
        }
        with self._lock:
            if not self._finalized:
                self._latest_amcl_pose = summary

    def _particlecloud_callback(self, message):
        # 单个损坏粒子不能把整帧均值和离散度都传播成 NaN；原始 PoseArray
        # 仍由 rosbag 完整保存，CSV 只统计可用于数值诊断的有限粒子。
        particles = []
        for pose in message.poses:
            x_value = float(pose.position.x)
            y_value = float(pose.position.y)
            yaw_value = yaw_from_quaternion(pose.orientation)
            if all(math.isfinite(value) for value in (x_value, y_value, yaw_value)):
                particles.append((x_value, y_value, yaw_value))
        count = len(particles)
        if count:
            x_values = [particle[0] for particle in particles]
            y_values = [particle[1] for particle in particles]
            yaw_values = [particle[2] for particle in particles]
            mean_x = sum(x_values) / count
            mean_y = sum(y_values) / count
            mean_sin = sum(math.sin(value) for value in yaw_values) / count
            mean_cos = sum(math.cos(value) for value in yaw_values) / count
            mean_yaw = math.atan2(mean_sin, mean_cos)
            std_x = math.sqrt(sum((value - mean_x) ** 2 for value in x_values) / count)
            std_y = math.sqrt(sum((value - mean_y) ** 2 for value in y_values) / count)
            resultant = min(1.0, math.hypot(mean_sin, mean_cos))
            std_yaw = min(
                math.pi,
                math.sqrt(max(0.0, -2.0 * math.log(max(resultant, 1e-12)))),
            )
        else:
            mean_x = mean_y = mean_yaw = float("nan")
            std_x = std_y = std_yaw = float("nan")
        summary = {
            "stamp_s": stamp_seconds(message.header.stamp),
            "receipt_elapsed_s": self._elapsed(),
            "count": count,
            "mean_x": mean_x,
            "mean_y": mean_y,
            "mean_yaw": mean_yaw,
            "std_x": std_x,
            "std_y": std_y,
            "std_yaw": std_yaw,
        }
        with self._lock:
            if not self._finalized:
                self._latest_particles = summary

    def _rosout_callback(self, message):
        level_names = {
            Log.DEBUG: "DEBUG",
            Log.INFO: "INFO",
            Log.WARN: "WARN",
            Log.ERROR: "ERROR",
            Log.FATAL: "FATAL",
        }
        with self._lock:
            if self._finalized:
                return
            if message.level == Log.WARN:
                self._ros_warning_count += 1
            elif message.level in (Log.ERROR, Log.FATAL):
                self._ros_error_count += 1
            self._rosout_writer.writerow(
                (
                    iso_utc(),
                    "{:.6f}".format(self._elapsed()),
                    int(message.level),
                    level_names.get(message.level, str(message.level)),
                    clean_text(message.name),
                    clean_text(message.msg),
                    clean_text(message.file),
                    clean_text(message.function),
                    int(message.line),
                    " ".join(clean_text(topic) for topic in message.topics),
                )
            )
            if message.level in (Log.WARN, Log.ERROR, Log.FATAL):
                self._flush(force=True)

    def _event_callback(self, message):
        fields = message.data.split("\t", 2)
        while len(fields) < 3:
            fields.append("")
        event_type, point, action = (clean_text(field) for field in fields)
        if not event_type:
            event_type = "EVENT"
        self._record_event(event_type, point, action)
        if event_type in NONTERMINAL_STATUS_EVENTS:
            # 故障保持只更新摘要状态，绝不能像旧 FAIL 一样关闭日志节点；
            # 操作者需要继续看到 RViz、恢复尝试和保持期间的位置。
            self._terminal_status = "{}:{}:{}".format(event_type, point, action)
        elif event_type == "NAV_RECOVERY_RESUME":
            self._terminal_status = "running_after_navigation_recovery"
        if event_type in TERMINAL_EVENTS:
            self._terminal_status = "{}:{}:{}".format(event_type, point, action)
            with self._lock:
                if self._terminal_timer is None:
                    self._terminal_timer = rospy.Timer(
                        rospy.Duration(self._terminal_grace_s),
                        self._terminal_shutdown,
                        oneshot=True,
                    )

    @staticmethod
    def _terminal_shutdown(_event):
        rospy.signal_shutdown("competition route reached a terminal event")

    def _record_event(self, event_type, point, action):
        elapsed = self._elapsed()
        with self._lock:
            if self._finalized:
                return
            self._current_event_type = clean_text(event_type)
            self._current_point = clean_text(point)
            self._current_action = clean_text(action)
            pose = self._last_pose
            pose_age = ""
            if pose is not None and self._last_pose_elapsed is not None:
                pose_age = max(0.0, elapsed - self._last_pose_elapsed)
            self._events_writer.writerow(
                (
                    iso_utc(),
                    "{:.6f}".format(elapsed),
                    self._current_event_type,
                    self._current_point,
                    self._current_action,
                    "" if pose is None else "{:.6f}".format(pose["field_x"]),
                    "" if pose is None else "{:.6f}".format(pose["field_y"]),
                    "" if pose is None else "{:.6f}".format(
                        radians_to_heading_degrees(pose["field_yaw"])
                    ),
                    "" if pose_age == "" else "{:.6f}".format(pose_age),
                )
            )
            self._event_count += 1
            self._flush(force=True)

    def _lookup_pose(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                "map",
                "base_footprint",
                rospy.Time(0),
                rospy.Duration(self._tf_timeout_s),
            )
            stamp_s = float(transform.header.stamp.to_sec())
            now_s = float(rospy.Time.now().to_sec())
            if not math.isfinite(stamp_s) or stamp_s <= 0.0:
                raise ValueError("map TF has a zero or invalid timestamp")
            age_s = now_s - stamp_s
            if not math.isfinite(age_s) or age_s < -0.5 or age_s > self._tf_stale_timeout_s:
                raise ValueError("map TF is stale by {:.6f}s".format(age_s))
            if self._last_tf_stamp_s is not None and stamp_s <= self._last_tf_stamp_s:
                raise ValueError("map TF timestamp did not advance")
            map_x = float(transform.transform.translation.x)
            map_y = float(transform.transform.translation.y)
            map_yaw = yaw_from_quaternion(transform.transform.rotation)
            if not all(math.isfinite(value) for value in (map_x, map_y, map_yaw)):
                raise ValueError("non-finite map pose")
            self._last_tf_stamp_s = stamp_s
            delta_x = map_x - self._origin_x
            delta_y = map_y - self._origin_y
            cosine = math.cos(self._origin_yaw)
            sine = math.sin(self._origin_yaw)
            field_x = cosine * delta_x + sine * delta_y
            field_y = -sine * delta_x + cosine * delta_y
            field_yaw = normalize_angle(map_yaw - self._origin_yaw)
            return {
                "map_x": map_x,
                "map_y": map_y,
                "map_yaw": map_yaw,
                "field_x": field_x,
                "field_y": field_y,
                "field_yaw": field_yaw,
            }, ""
        except Exception as error:  # tf2 raises several exception subclasses.
            return None, clean_text(error)

    def _lookup_map_odom(self):
        try:
            transform = self._tf_buffer.lookup_transform(
                "map", "odom_combined", rospy.Time(0), rospy.Duration(self._tf_timeout_s)
            )
            stamp_s = stamp_seconds(transform.header.stamp)
            values = {
                "stamp_s": stamp_s,
                "x": float(transform.transform.translation.x),
                "y": float(transform.transform.translation.y),
                "yaw": yaw_from_quaternion(transform.transform.rotation),
            }
            if not all(math.isfinite(value) for value in values.values()):
                raise ValueError("map -> odom_combined 含无效值")
            return values, ""
        except Exception as error:
            return None, clean_text(error)

    @staticmethod
    def _message_age(now_ros_s, summary):
        if summary is None:
            return float("nan")
        stamp_s = summary.get("stamp_s", float("nan"))
        if not math.isfinite(stamp_s):
            return float("nan")
        return now_ros_s - stamp_s

    def _write_localization_diagnostics(self, elapsed, now_ros_s, map_odom, map_odom_error):
        scan = self._latest_scan
        wheel = self._latest_wheel_odom
        amcl = self._latest_amcl_pose
        particles = self._latest_particles

        def value(summary, key):
            return float("nan") if summary is None else summary.get(key, float("nan"))

        self._localization_diagnostics_writer.writerow((
            iso_utc(), finite_text(elapsed), finite_text(now_ros_s, 9),
            finite_text(value(scan, "stamp_s"), 9),
            finite_text(self._message_age(now_ros_s, scan)),
            "" if scan is None else int(scan["finite_count"]),
            finite_text(value(scan, "min_m")), finite_text(value(scan, "max_m")),
            finite_text(value(wheel, "stamp_s"), 9),
            finite_text(self._message_age(now_ros_s, wheel)),
            finite_text(value(wheel, "x")), finite_text(value(wheel, "y")),
            finite_text(math.degrees(value(wheel, "yaw")) % 360.0),
            finite_text(value(wheel, "linear_x")), finite_text(value(wheel, "angular_z")),
            finite_text(value(wheel, "left_wheel")),
            finite_text(value(wheel, "right_wheel")),
            finite_text(value(amcl, "stamp_s"), 9),
            finite_text(self._message_age(now_ros_s, amcl)),
            finite_text(value(amcl, "x")), finite_text(value(amcl, "y")),
            finite_text(math.degrees(value(amcl, "yaw")) % 360.0),
            finite_text(value(amcl, "std_x")), finite_text(value(amcl, "std_y")),
            finite_text(math.degrees(value(amcl, "std_yaw"))),
            finite_text(value(particles, "stamp_s"), 9),
            finite_text(self._message_age(now_ros_s, particles)),
            "" if particles is None else int(particles["count"]),
            finite_text(value(particles, "mean_x")),
            finite_text(value(particles, "mean_y")),
            finite_text(math.degrees(value(particles, "mean_yaw")) % 360.0),
            finite_text(value(particles, "std_x")),
            finite_text(value(particles, "std_y")),
            finite_text(math.degrees(value(particles, "std_yaw"))),
            map_odom is not None,
            "" if map_odom is None else finite_text(map_odom["stamp_s"], 9),
            "" if map_odom is None else finite_text(now_ros_s - map_odom["stamp_s"]),
            "" if map_odom is None else finite_text(map_odom["x"]),
            "" if map_odom is None else finite_text(map_odom["y"]),
            "" if map_odom is None else finite_text(
                radians_to_heading_degrees(map_odom["yaw"])
            ),
            map_odom_error,
        ))
        self._diagnostic_sample_count += 1

    def _nearest_point(self, pose):
        if pose is None or not self._route_points:
            return "", ""
        nearest = min(
            self._route_points,
            key=lambda point: math.hypot(pose["field_x"] - point["x"], pose["field_y"] - point["y"]),
        )
        distance = math.hypot(pose["field_x"] - nearest["x"], pose["field_y"] - nearest["y"])
        return nearest["name"], distance

    def _sample_callback(self, _event):
        elapsed = self._elapsed()
        pose, tf_error = self._lookup_pose()
        map_odom, map_odom_error = self._lookup_map_odom()
        now_ros_s = float(rospy.Time.now().to_sec())
        with self._lock:
            if self._finalized:
                return
            step_distance = ""
            jump_flag = False
            inside_field = ""
            nearest_name, nearest_distance = self._nearest_point(pose)
            if pose is None:
                self._tf_failure_count += 1
            else:
                inside_field = (
                    0.0 <= pose["field_x"] <= self._field_size_x
                    and 0.0 <= pose["field_y"] <= self._field_size_y
                )
                if not inside_field:
                    self._out_of_bounds_count += 1
                if self._last_distance_pose is not None:
                    step_distance = math.hypot(
                        pose["field_x"] - self._last_distance_pose[0],
                        pose["field_y"] - self._last_distance_pose[1],
                    )
                    jump_flag = step_distance > 0.50
                    self._distance_m += step_distance
                    if jump_flag:
                        self._jump_count += 1
                self._last_distance_pose = (pose["field_x"], pose["field_y"])
                self._last_pose = pose
                self._last_pose_elapsed = elapsed

            linear_x, angular_z, command_elapsed = self._latest_cmd
            command_age = "" if command_elapsed is None else max(0.0, elapsed - command_elapsed)
            self._trajectory_writer.writerow(
                (
                    iso_utc(),
                    "{:.6f}".format(elapsed),
                    "{:.9f}".format(now_ros_s),
                    pose is not None,
                    "" if pose is None else "{:.6f}".format(pose["map_x"]),
                    "" if pose is None else "{:.6f}".format(pose["map_y"]),
                    "" if pose is None else "{:.6f}".format(
                        radians_to_heading_degrees(pose["map_yaw"])
                    ),
                    "" if pose is None else "{:.6f}".format(pose["field_x"]),
                    "" if pose is None else "{:.6f}".format(pose["field_y"]),
                    "" if pose is None else "{:.6f}".format(
                        radians_to_heading_degrees(pose["field_yaw"])
                    ),
                    inside_field,
                    nearest_name,
                    "" if nearest_distance == "" else "{:.6f}".format(nearest_distance),
                    "" if step_distance == "" else "{:.6f}".format(step_distance),
                    jump_flag,
                    "{:.6f}".format(linear_x),
                    "{:.6f}".format(angular_z),
                    "" if command_age == "" else "{:.6f}".format(command_age),
                    self._current_event_type,
                    self._current_point,
                    self._current_action,
                    tf_error,
                )
            )
            self._write_localization_diagnostics(
                elapsed, now_ros_s, map_odom, map_odom_error
            )
            self._sample_count += 1
            self._flush(force=False)

    def _read_total_cpu(self):
        with open("/proc/stat", "r", encoding="ascii") as stream:
            values = [float(value) for value in stream.readline().split()[1:]]
        total = sum(values)
        idle = values[3] + (values[4] if len(values) > 4 else 0.0)
        current = (total, idle)
        if self._total_cpu_previous is None:
            percent = float("nan")
        else:
            total_delta = total - self._total_cpu_previous[0]
            idle_delta = idle - self._total_cpu_previous[1]
            percent = 100.0 * (1.0 - idle_delta / total_delta) \
                if total_delta > 0.0 else float("nan")
        self._total_cpu_previous = current
        return percent

    @staticmethod
    def _read_memory_available_mb():
        with open("/proc/meminfo", "r", encoding="ascii") as stream:
            for line in stream:
                if line.startswith("MemAvailable:"):
                    return float(line.split()[1]) / 1024.0
        return float("nan")

    def _read_processes(self, now_monotonic):
        totals = {
            label: {
                "cpu": 0.0,
                "rss": 0.0,
                "process_found": False,
                "cpu_delta_found": False,
            }
            for label in PROCESS_LABELS
        }
        current_keys = set()
        for pid_text in os.listdir("/proc"):
            if not pid_text.isdigit():
                continue
            pid = int(pid_text)
            try:
                cmdline = pathlib.Path("/proc", pid_text, "cmdline").read_bytes().replace(
                    b"\0", b" "
                ).decode("utf-8", errors="replace")
                label = next((
                    candidate
                    for candidate, patterns in PROCESS_LABELS.items()
                    if any(pattern in cmdline for pattern in patterns)
                ), None)
                if label is None:
                    continue
                stat_text = pathlib.Path("/proc", pid_text, "stat").read_text(
                    encoding="ascii"
                )
                tail = stat_text[stat_text.rfind(")") + 2:].split()
                ticks = float(tail[11]) + float(tail[12])
                rss_pages = float(pathlib.Path("/proc", pid_text, "statm").read_text(
                    encoding="ascii"
                ).split()[1])
            except (OSError, ValueError, IndexError):
                continue
            key = (label, pid)
            current_keys.add(key)
            previous = self._process_previous.get(key)
            cpu = float("nan")
            if previous is not None:
                elapsed = now_monotonic - previous[1]
                if elapsed > 0.0:
                    cpu = 100.0 * (ticks - previous[0]) / self._clock_ticks / elapsed
            self._process_previous[key] = (ticks, now_monotonic)
            totals[label]["process_found"] = True
            totals[label]["rss"] += rss_pages * self._page_size / (1024.0 * 1024.0)
            if math.isfinite(cpu):
                totals[label]["cpu_delta_found"] = True
                totals[label]["cpu"] += max(0.0, cpu)
        self._process_previous = {
            key: value for key, value in self._process_previous.items()
            if key in current_keys
        }
        return {
            label: (
                values["cpu"] if values["cpu_delta_found"] else float("nan"),
                values["rss"] if values["process_found"] else float("nan"),
            )
            for label, values in totals.items()
        }

    def _cpu_sample_callback(self, _event):
        now_monotonic = time.monotonic()
        try:
            system_cpu = self._read_total_cpu()
            load_1, load_5, load_15 = [
                float(value)
                for value in pathlib.Path("/proc/loadavg").read_text(
                    encoding="ascii"
                ).split()[:3]
            ]
            memory_mb = self._read_memory_available_mb()
            processes = self._read_processes(now_monotonic)
        except (OSError, ValueError) as error:
            rospy.logwarn_throttle(5.0, "读取导航进程 CPU 失败：%s", error)
            return
        row = [
            iso_utc(), finite_text(self._elapsed()), finite_text(system_cpu, 3),
            finite_text(load_1, 3), finite_text(load_5, 3), finite_text(load_15, 3),
            finite_text(memory_mb, 3),
        ]
        for label in PROCESS_LABELS:
            process_cpu, process_rss = processes[label]
            row.extend((finite_text(process_cpu, 3), finite_text(process_rss, 3)))
            if math.isfinite(process_cpu):
                self._process_max_cpu[label] = max(
                    self._process_max_cpu[label], process_cpu
                )
        with self._lock:
            if self._finalized:
                return
            self._process_cpu_writer.writerow(tuple(row))
            self._cpu_sample_count += 1
            self._flush(force=False)

    def _flush(self, force):
        now = time.monotonic()
        if not force and now - self._last_fsync_monotonic < self._fsync_interval_s:
            return
        self._trajectory_file.flush()
        self._events_file.flush()
        self._rosout_file.flush()
        self._localization_diagnostics_file.flush()
        self._process_cpu_file.flush()
        os.fsync(self._trajectory_file.fileno())
        os.fsync(self._events_file.fileno())
        os.fsync(self._rosout_file.fileno())
        os.fsync(self._localization_diagnostics_file.fileno())
        os.fsync(self._process_cpu_file.fileno())
        self._last_fsync_monotonic = now

    def finalize(self):
        # 先在锁内禁止新写入，再在锁外等待定时器线程结束。rospy.Timer.shutdown()
        # 会等待回调返回；若持锁等待，而回调正等待同一把锁，就会形成退出死锁。
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
            timers = (self._timer, self._cpu_timer)

        for timer in timers:
            if timer is not None:
                timer.shutdown()

        with self._lock:
            self._flush(force=True)
            ended_utc = utc_now()
            summary = {
                "schema_version": 2,
                "run_id": self._run_id,
                "run_mode": self._run_mode,
                "started_utc": iso_utc(self._started_utc),
                "ended_utc": iso_utc(ended_utc),
                "duration_s": self._elapsed(),
                "terminal_status": self._terminal_status,
                "sample_count": self._sample_count,
                "diagnostic_sample_count": self._diagnostic_sample_count,
                "cpu_sample_count": self._cpu_sample_count,
                "process_max_cpu_percent": self._process_max_cpu,
                "event_count": self._event_count,
                "tf_failure_count": self._tf_failure_count,
                "out_of_bounds_sample_count": self._out_of_bounds_count,
                "localization_jump_count_over_0_5m": self._jump_count,
                "sampled_path_length_m": self._distance_m,
                "ros_warning_count": self._ros_warning_count,
                "ros_error_or_fatal_count": self._ros_error_count,
            }
            self._trajectory_file.close()
            self._events_file.close()
            self._rosout_file.close()
            self._localization_diagnostics_file.close()
            self._process_cpu_file.close()
            self._atomic_json("summary.json", summary)

        report_script = os.path.join(os.path.dirname(os.path.realpath(__file__)), "plot_restaurant_run.py")
        try:
            completed = subprocess.run(
                [sys.executable, report_script, self._run_dir],
                check=False,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=20.0,
            )
            if completed.returncode != 0:
                rospy.logwarn("Run report generation failed: %s", clean_text(completed.stderr))
        except Exception as error:
            rospy.logwarn("Run report generation failed: %s", error)
        rospy.loginfo("Restaurant run log finalized: %s", self._run_dir)


def main():
    rospy.init_node("restaurant_run_logger")
    try:
        logger = RestaurantRunLogger()
    except Exception as error:
        rospy.logfatal("Could not start persistent restaurant run logger: %s", error)
        return 1
    rospy.spin()
    logger.finalize()
    return 0


if __name__ == "__main__":
    sys.exit(main())
