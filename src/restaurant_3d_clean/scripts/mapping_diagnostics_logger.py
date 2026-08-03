#!/usr/bin/env python3
"""低开销记录建图时序、TF、传感器质量和小电脑系统负载。"""

import collections
import csv
import datetime
import glob
import json
import math
import os
import pathlib
import re
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float64


PROCESS_LABELS = collections.OrderedDict((
    ("gmapping", ("/slam_gmapping",)),
    ("rviz", ("/rviz/rviz",)),
    ("field_aligner", ("restaurant_field_frame_aligner.py",)),
    ("lidar", ("/bluesea2_node",)),
    ("lidar_filter", ("/blob_lidar_filter",)),
    ("robot_pose_ekf", ("/robot_pose_ekf",)),
    ("odom_ekf", ("odom_ekf.py",)),
    ("rosbag", ("lib/rosbag/record", "/rosbag/record")),
    ("diagnostics", ("mapping_diagnostics_logger.py",)),
))


def utc_now_text():
    """返回毫秒精度 UTC 时间；所有 CSV 都用它作为第一列。"""
    return datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


def finite_text(value, digits=6):
    """把有限浮点数稳定格式化；无效值写成空列。"""
    if value is None or not math.isfinite(value):
        return ""
    return ("{:.%df}" % digits).format(value)


def stamp_seconds(stamp):
    """ROS 消息时间戳为零时返回 NaN，避免产生巨大的假延迟。"""
    value = stamp.to_sec()
    return value if value > 0.0 and math.isfinite(value) else float("nan")


def quaternion_yaw(quaternion):
    """只提取平面建图所需的 yaw。"""
    sin_yaw = 2.0 * (quaternion.w * quaternion.z +
                     quaternion.x * quaternion.y)
    cos_yaw = 1.0 - 2.0 * (quaternion.y * quaternion.y +
                           quaternion.z * quaternion.z)
    return math.atan2(sin_yaw, cos_yaw)


def normalize_angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class TopicWindow:
    """保存最近接收时间，并累计整场最大消息间隔与最大时间戳延迟。"""

    def __init__(self):
        self.receipts = collections.deque(maxlen=4000)
        self.count = 0
        self.last_receipt = None
        self.last_age = float("nan")
        self.max_gap = 0.0
        self.max_age = 0.0

    def add(self, receipt, age):
        if self.last_receipt is not None:
            self.max_gap = max(self.max_gap, receipt - self.last_receipt)
        self.last_receipt = receipt
        self.receipts.append(receipt)
        self.count += 1
        self.last_age = age
        if math.isfinite(age):
            self.max_age = max(self.max_age, age)

    def snapshot(self, now, window_s=3.0):
        cutoff = now - window_s
        while len(self.receipts) > 1 and self.receipts[0] < cutoff:
            self.receipts.popleft()
        if len(self.receipts) >= 2:
            span = self.receipts[-1] - self.receipts[0]
            rate = (len(self.receipts) - 1) / span if span > 0.0 else float("nan")
        else:
            rate = 0.0
        gap = now - self.last_receipt if self.last_receipt is not None else float("inf")
        return rate, gap, self.last_age


class CsvSink:
    """行缓冲 CSV；异常断电时也尽量保留已经写入的样本。"""

    def __init__(self, path, header):
        self.stream = open(path, "w", encoding="utf-8", newline="", buffering=1)
        self.writer = csv.writer(self.stream)
        self.writer.writerow(header)

    def write(self, row):
        self.writer.writerow(row)

    def close(self):
        self.stream.flush()
        self.stream.close()


class MappingDiagnosticsLogger:
    """把原始 rosbag 之外最适合快速检索的指标写成 CSV 和摘要。"""

    def __init__(self):
        log_dir = rospy.get_param("~log_dir", "").strip()
        if not log_dir:
            raise RuntimeError("~log_dir 不能为空")
        self.log_dir = pathlib.Path(log_dir).expanduser().resolve()
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.started_mono = time.monotonic()
        self.started_utc = utc_now_text()
        self.lock = threading.RLock()
        self.closed = False
        self.sinks = {}
        self.topics = {name: TopicWindow() for name in (
            "cmd_vel", "wheel_odom", "fused_odom", "ekf_odom", "imu",
            "scan_raw", "scan_filtered", "map", "slam_update",
        )}
        self.latest_cmd = (0.0, 0.0)
        self.latest_map_pose = None
        self.previous_map_pose = None
        self.previous_map_odom = None
        self.tf_missing_samples = 0
        self.last_warning = {}
        self.events = []
        self.maxima = {
            "total_cpu_percent": 0.0,
            "temperature_c": 0.0,
            "map_pose_jump_m": 0.0,
            "map_pose_jump_deg": 0.0,
            "map_odom_jump_m": 0.0,
            "map_odom_jump_deg": 0.0,
            "scan_filtered_transport_after_end_s": 0.0,
        }
        self.min_available_memory_mb = float("inf")
        self.min_disk_available_mb = float("inf")
        self.process_max_cpu = {label: 0.0 for label in PROCESS_LABELS}
        self.process_previous = {}
        self.cpu_previous = None
        self.disk_previous = None
        self.network_previous = None
        self.last_csv_write = {}
        self.filtered_stamp_at_midpoint = bool(
            rospy.get_param("~filtered_scan_stamp_at_midpoint", True))
        self.latest_filtered_scan_end_latency = float("nan")
        self.clock_ticks = float(os.sysconf(os.sysconf_names["SC_CLK_TCK"]))
        self.page_size = float(os.sysconf("SC_PAGE_SIZE"))

        self._open_sinks()
        self.console_stream = open(
            self.log_dir / "diagnostics_console.log", "a", encoding="utf-8", buffering=1)

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.subscribers = self._subscribe()
        # 5Hz 足以定位 GMapping 的 5Hz 输入与约 0.5--1Hz 地图修正，同时把
        # 弱电脑上三次 TF 查询的开销减半；原始 TF 仍由 rosbag 全速保存。
        self.tf_timer = rospy.Timer(rospy.Duration(0.2), self._tf_timer)
        self.system_timer = rospy.Timer(rospy.Duration(1.0), self._system_timer)
        self.summary_timer = rospy.Timer(rospy.Duration(2.0), self._summary_timer)
        rospy.on_shutdown(self.shutdown)
        self._event("INFO", "diagnostics_started",
                    "建图诊断已启动；原始消息由同会话 rosbag 保存")

    def _open_sinks(self):
        common = ("utc_time", "elapsed_s", "ros_receive_time_s")
        self.sinks["cmd_vel"] = CsvSink(self.log_dir / "cmd_vel.csv", common + (
            "linear_x_mps", "linear_y_mps", "angular_z_radps",
        ))
        odom_header = common + (
            "message_stamp_s", "message_age_s", "frame_id", "child_frame_id",
            "x_m", "y_m", "z_m", "yaw_rad", "yaw_deg", "linear_x_mps",
            "linear_y_mps", "angular_z_radps",
        )
        for name in ("wheel_odom", "fused_odom", "ekf_odom"):
            self.sinks[name] = CsvSink(self.log_dir / (name + ".csv"), odom_header)
        self.sinks["imu"] = CsvSink(self.log_dir / "imu.csv", common + (
            "message_stamp_s", "message_age_s", "frame_id", "qx", "qy", "qz",
            "qw", "yaw_rad", "yaw_deg", "angular_x_radps", "angular_y_radps",
            "angular_z_radps", "linear_accel_x_mps2", "linear_accel_y_mps2",
            "linear_accel_z_mps2",
        ))
        scan_header = common + (
            "message_stamp_s", "message_age_s", "message_interval_s", "frame_id",
            "angle_min_rad", "angle_max_rad", "angle_increment_rad",
            "time_increment_s", "scan_time_s", "range_min_m", "range_max_m",
            "estimated_transport_after_scan_end_s", "range_stats_sampled",
            "sample_count", "valid_count", "inf_count", "nan_count",
            "valid_min_m", "valid_mean_m", "valid_max_m",
        )
        self.sinks["scan_raw"] = CsvSink(self.log_dir / "scan_raw_stats.csv", scan_header)
        self.sinks["scan_filtered"] = CsvSink(
            self.log_dir / "scan_filtered_stats.csv", scan_header)
        self.sinks["map"] = CsvSink(self.log_dir / "map_stats.csv", common + (
            "message_stamp_s", "message_age_s", "frame_id", "resolution_m",
            "width_cells", "height_cells", "data_cells", "origin_x_m", "origin_y_m",
            "origin_yaw_rad", "physical_width_m", "physical_height_m",
        ))
        self.sinks["slam_update"] = CsvSink(
            self.log_dir / "gmapping_updates.csv", common + ("entropy",))
        self.sinks["tf"] = CsvSink(self.log_dir / "tf_pose.csv", common + (
            "map_base_valid", "map_base_stamp_s", "map_base_age_s", "map_x_m",
            "map_y_m", "map_yaw_rad", "map_yaw_deg", "odom_base_valid",
            "odom_x_m", "odom_y_m", "odom_yaw_rad", "odom_yaw_deg",
            "map_odom_valid", "map_odom_x_m", "map_odom_y_m", "map_odom_yaw_rad",
            "map_odom_yaw_deg", "map_pose_step_m", "map_pose_step_deg",
            "map_odom_step_m", "map_odom_step_deg",
        ))
        process_columns = []
        for label in PROCESS_LABELS:
            process_columns.extend((label + "_cpu_percent", label + "_rss_mb"))
        self.sinks["system"] = CsvSink(self.log_dir / "system_metrics.csv", common + (
            "total_cpu_percent", "load_1m", "load_5m", "load_15m",
            "mem_available_mb", "temperature_max_c", "cpu_freq_min_mhz",
            "cpu_freq_avg_mhz", "cpu_freq_max_mhz", "disk_available_mb",
            "disk_read_mb_s", "disk_write_mb_s", "network_receive_mb_s",
            "network_transmit_mb_s", "rosbag_size_mb",
        ) + tuple(process_columns))
        self.sinks["events"] = CsvSink(self.log_dir / "diagnostic_events.csv", common + (
            "severity", "event", "detail",
        ))

    def _subscribe(self):
        return (
            rospy.Subscriber("/cmd_vel", Twist, self._cmd_cb, queue_size=50,
                             tcp_nodelay=True),
            rospy.Subscriber("/wheel_odom", Odometry, self._odom_cb,
                             callback_args="wheel_odom", queue_size=100,
                             tcp_nodelay=True),
            rospy.Subscriber("/odom", Odometry, self._odom_cb,
                             callback_args="fused_odom", queue_size=100,
                             tcp_nodelay=True),
            # robot_pose_ekf 的该话题实际类型是 PoseWithCovarianceStamped，
            # 不能按 nav_msgs/Odometry 订阅，否则 ROS 会拒绝连接。
            rospy.Subscriber("/robot_pose_ekf/odom_combined",
                             PoseWithCovarianceStamped, self._ekf_pose_cb,
                             queue_size=100,
                             tcp_nodelay=True),
            rospy.Subscriber("/imu/data", Imu, self._imu_cb, queue_size=100,
                             tcp_nodelay=True),
            rospy.Subscriber("/scan", LaserScan, self._scan_cb,
                             callback_args="scan_raw", queue_size=20,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/scan_filtered", LaserScan, self._scan_cb,
                             callback_args="scan_filtered", queue_size=20,
                             buff_size=4 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/map", OccupancyGrid, self._map_cb, queue_size=2,
                             buff_size=8 * 1024 * 1024, tcp_nodelay=True),
            rospy.Subscriber("/slam_gmapping/entropy", Float64,
                             self._slam_update_cb, queue_size=20,
                             tcp_nodelay=True),
        )

    def _timing(self, stamp=None):
        now_mono = time.monotonic()
        ros_now = rospy.get_time()
        message_stamp = stamp_seconds(stamp) if stamp is not None else float("nan")
        age = ros_now - message_stamp if math.isfinite(message_stamp) else float("nan")
        return now_mono, ros_now, message_stamp, age, (
            utc_now_text(), finite_text(now_mono - self.started_mono, 6),
            finite_text(ros_now, 9),
        )

    def _write(self, sink, row):
        with self.lock:
            if not self.closed:
                self.sinks[sink].write(row)

    def _csv_sample_due(self, name, now_mono, minimum_period_s):
        """限制派生 CSV 的采样开销；原始消息仍由 rosbag 全量保存。"""
        with self.lock:
            previous = self.last_csv_write.get(name, float("-inf"))
            if now_mono - previous < minimum_period_s:
                return False
            self.last_csv_write[name] = now_mono
            return True

    def _cmd_cb(self, message):
        now_mono, _, _, _, common = self._timing()
        with self.lock:
            self.topics["cmd_vel"].add(now_mono, float("nan"))
            self.latest_cmd = (message.linear.x, message.angular.z)
        self._write("cmd_vel", common + (
            finite_text(message.linear.x), finite_text(message.linear.y),
            finite_text(message.angular.z),
        ))

    def _odom_cb(self, message, name):
        now_mono, _, stamp, age, common = self._timing(message.header.stamp)
        with self.lock:
            self.topics[name].add(now_mono, age)
        pose = message.pose.pose
        twist = message.twist.twist
        yaw = quaternion_yaw(pose.orientation)
        self._write(name, common + (
            finite_text(stamp, 9), finite_text(age, 6), message.header.frame_id,
            message.child_frame_id, finite_text(pose.position.x),
            finite_text(pose.position.y), finite_text(pose.position.z),
            finite_text(yaw), finite_text(math.degrees(yaw), 3),
            finite_text(twist.linear.x), finite_text(twist.linear.y),
            finite_text(twist.angular.z),
        ))

    def _ekf_pose_cb(self, message):
        """记录 robot_pose_ekf 的真实 PoseWithCovarianceStamped 输出。"""
        now_mono, _, stamp, age, common = self._timing(message.header.stamp)
        with self.lock:
            self.topics["ekf_odom"].add(now_mono, age)
        pose = message.pose.pose
        yaw = quaternion_yaw(pose.orientation)
        # 该消息不含 child_frame_id 和速度；保留空列，维持三路位姿 CSV 的统一表头。
        self._write("ekf_odom", common + (
            finite_text(stamp, 9), finite_text(age, 6), message.header.frame_id,
            "base_footprint", finite_text(pose.position.x),
            finite_text(pose.position.y), finite_text(pose.position.z),
            finite_text(yaw), finite_text(math.degrees(yaw), 3), "", "", "",
        ))

    def _imu_cb(self, message):
        now_mono, _, stamp, age, common = self._timing(message.header.stamp)
        with self.lock:
            self.topics["imu"].add(now_mono, age)
        # IMU 约 200Hz；20Hz CSV 足以定位姿态/角速度变化，200Hz 原始样本全部在 bag 中。
        if not self._csv_sample_due("imu", now_mono, 0.05):
            return
        yaw = quaternion_yaw(message.orientation)
        self._write("imu", common + (
            finite_text(stamp, 9), finite_text(age, 6), message.header.frame_id,
            finite_text(message.orientation.x), finite_text(message.orientation.y),
            finite_text(message.orientation.z), finite_text(message.orientation.w),
            finite_text(yaw), finite_text(math.degrees(yaw), 3),
            finite_text(message.angular_velocity.x),
            finite_text(message.angular_velocity.y),
            finite_text(message.angular_velocity.z),
            finite_text(message.linear_acceleration.x),
            finite_text(message.linear_acceleration.y),
            finite_text(message.linear_acceleration.z),
        ))

    def _scan_cb(self, message, name):
        now_mono, _, stamp, age, common = self._timing(message.header.stamp)
        with self.lock:
            previous_stamp = getattr(self, "_last_{}_stamp".format(name), float("nan"))
            setattr(self, "_last_{}_stamp".format(name), stamp)
            self.topics[name].add(now_mono, age)
        interval = stamp - previous_stamp if (math.isfinite(stamp) and
                                                math.isfinite(previous_stamp)) else float("nan")
        scan_duration = float(message.scan_time)
        stamp_is_midpoint = name == "scan_filtered" and self.filtered_stamp_at_midpoint
        remaining_acquisition = (0.5 if stamp_is_midpoint else 1.0) * scan_duration
        end_latency = age - remaining_acquisition if (
            math.isfinite(age) and math.isfinite(scan_duration)) else float("nan")
        if name == "scan_filtered" and math.isfinite(end_latency):
            with self.lock:
                self.latest_filtered_scan_end_latency = end_latency
                self.maxima["scan_filtered_transport_after_end_s"] = max(
                    self.maxima["scan_filtered_transport_after_end_s"], end_latency)

        # 仍逐帧记录时间戳/间隔；遍历 1800 束的有效点统计降到 2Hz，避免诊断器
        # 自己与单线程 GMapping 争抢 CPU。未采样帧以空列表示，不能当成零个有效点。
        sample_range_stats = self._csv_sample_due(name + "_ranges", now_mono, 0.5)
        valid_count = inf_count = nan_count = None
        valid_mean = valid_min = valid_max = float("nan")
        if sample_range_stats:
            valid_count = 0
            inf_count = 0
            nan_count = 0
            valid_sum = 0.0
            valid_min = float("inf")
            valid_max = 0.0
            for value in message.ranges:
                if math.isnan(value):
                    nan_count += 1
                elif math.isinf(value):
                    inf_count += 1
                elif message.range_min <= value <= message.range_max:
                    valid_count += 1
                    valid_sum += value
                    valid_min = min(valid_min, value)
                    valid_max = max(valid_max, value)
            valid_mean = valid_sum / valid_count if valid_count else float("nan")
            if not valid_count:
                valid_min = float("nan")
                valid_max = float("nan")
        self._write(name, common + (
            finite_text(stamp, 9), finite_text(age, 6), finite_text(interval, 6),
            message.header.frame_id, finite_text(message.angle_min),
            finite_text(message.angle_max), finite_text(message.angle_increment, 9),
            finite_text(message.time_increment, 9), finite_text(message.scan_time, 6),
            finite_text(message.range_min), finite_text(message.range_max),
            finite_text(end_latency, 6), int(sample_range_stats), len(message.ranges),
            "" if valid_count is None else valid_count,
            "" if inf_count is None else inf_count,
            "" if nan_count is None else nan_count,
            finite_text(valid_min), finite_text(valid_mean), finite_text(valid_max),
        ))

    def _slam_update_cb(self, message):
        """以 entropy 发布作为一次 GMapping 有效更新的轻量时间标记。"""
        now_mono, _, _, _, common = self._timing()
        with self.lock:
            self.topics["slam_update"].add(now_mono, float("nan"))
        self._write("slam_update", common + (finite_text(message.data),))

    def _map_cb(self, message):
        now_mono, _, stamp, age, common = self._timing(message.header.stamp)
        with self.lock:
            self.topics["map"].add(now_mono, age)
        info = message.info
        yaw = quaternion_yaw(info.origin.orientation)
        self._write("map", common + (
            finite_text(stamp, 9), finite_text(age, 6), message.header.frame_id,
            finite_text(info.resolution), info.width, info.height, len(message.data),
            finite_text(info.origin.position.x), finite_text(info.origin.position.y),
            finite_text(yaw), finite_text(info.width * info.resolution),
            finite_text(info.height * info.resolution),
        ))

    def _lookup_tf(self, target, source):
        transform = self.tf_buffer.lookup_transform(
            target, source, rospy.Time(0), rospy.Duration(0.02))
        translation = transform.transform.translation
        yaw = quaternion_yaw(transform.transform.rotation)
        stamp = stamp_seconds(transform.header.stamp)
        age = rospy.get_time() - stamp if math.isfinite(stamp) else float("nan")
        return translation.x, translation.y, yaw, stamp, age

    @staticmethod
    def _step(previous, current):
        if previous is None or current is None:
            return float("nan"), float("nan")
        distance = math.hypot(current[0] - previous[0], current[1] - previous[1])
        angle = abs(math.degrees(normalize_angle(current[2] - previous[2])))
        return distance, angle

    def _tf_timer(self, _event):
        if self.closed:
            return
        _, ros_now, _, _, common = self._timing()
        values = {}
        for name, target, source in (
                ("map_base", "map", "base_footprint"),
                ("odom_base", "odom_combined", "base_footprint"),
                ("map_odom", "map", "odom_combined")):
            try:
                values[name] = self._lookup_tf(target, source)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                values[name] = None

        map_pose = values["map_base"]
        map_odom = values["map_odom"]
        map_step_m, map_step_deg = self._step(self.previous_map_pose, map_pose)
        correction_step_m, correction_step_deg = self._step(self.previous_map_odom, map_odom)
        if map_pose is not None:
            self.previous_map_pose = map_pose[:3]
            self.latest_map_pose = map_pose[:3]
            self.tf_missing_samples = 0
        else:
            self.tf_missing_samples += 1
        if map_odom is not None:
            self.previous_map_odom = map_odom[:3]

        with self.lock:
            for key, value in (
                    ("map_pose_jump_m", map_step_m),
                    ("map_pose_jump_deg", map_step_deg),
                    ("map_odom_jump_m", correction_step_m),
                    ("map_odom_jump_deg", correction_step_deg)):
                if math.isfinite(value):
                    self.maxima[key] = max(self.maxima[key], value)

        if math.isfinite(map_step_m) and (map_step_m > 0.12 or map_step_deg > 12.0):
            self._warning("map_pose_jump", "map->base_footprint 单次跳变 {:.3f}m/{:.1f}°".format(
                map_step_m, map_step_deg), cooldown=0.5)
        if math.isfinite(correction_step_m) and (correction_step_m > 0.06 or
                                                  correction_step_deg > 6.0):
            self._warning("map_odom_jump", "GMapping 的 map->odom 修正突跳 {:.3f}m/{:.1f}°".format(
                correction_step_m, correction_step_deg), cooldown=0.5)

        def tf_columns(value, include_stamp=False):
            if value is None:
                return ((0, "", "") if include_stamp else (0,)) + ("", "", "", "")
            x, y, yaw, stamp, age = value
            prefix = (1, finite_text(stamp, 9), finite_text(age, 6)) if include_stamp else (1,)
            return prefix + (finite_text(x), finite_text(y), finite_text(yaw),
                             finite_text(math.degrees(yaw), 3))

        row = common + tf_columns(values["map_base"], include_stamp=True)
        row += tf_columns(values["odom_base"])
        row += tf_columns(values["map_odom"])
        row += (finite_text(map_step_m), finite_text(map_step_deg, 3),
                finite_text(correction_step_m), finite_text(correction_step_deg, 3))
        self._write("tf", row)

    def _read_total_cpu(self):
        with open("/proc/stat", "r", encoding="ascii") as stream:
            values = [float(value) for value in stream.readline().split()[1:]]
        total = sum(values)
        idle = values[3] + (values[4] if len(values) > 4 else 0.0)
        current = (total, idle)
        if self.cpu_previous is None:
            percent = float("nan")
        else:
            total_delta = total - self.cpu_previous[0]
            idle_delta = idle - self.cpu_previous[1]
            percent = 100.0 * (1.0 - idle_delta / total_delta) if total_delta > 0.0 else float("nan")
        self.cpu_previous = current
        return percent

    @staticmethod
    def _read_memory_mb():
        with open("/proc/meminfo", "r", encoding="ascii") as stream:
            for line in stream:
                if line.startswith("MemAvailable:"):
                    return float(line.split()[1]) / 1024.0
        return float("nan")

    @staticmethod
    def _read_temperature_c():
        temperatures = []
        for path in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
            try:
                value = float(pathlib.Path(path).read_text(encoding="ascii").strip())
                value = value / 1000.0 if value > 200.0 else value
                if -20.0 < value < 150.0:
                    temperatures.append(value)
            except (OSError, ValueError):
                continue
        return max(temperatures) if temperatures else float("nan")

    @staticmethod
    def _read_cpu_frequencies_mhz():
        frequencies = []
        for path in glob.glob("/sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq"):
            try:
                frequencies.append(float(pathlib.Path(path).read_text(
                    encoding="ascii").strip()) / 1000.0)
            except (OSError, ValueError):
                continue
        if not frequencies:
            return float("nan"), float("nan"), float("nan")
        return min(frequencies), sum(frequencies) / len(frequencies), max(frequencies)

    def _read_disk_rates(self, now_mono):
        """按物理块设备扇区增量估算整机磁盘吞吐，避免重复统计分区。"""
        sectors_read = 0.0
        sectors_written = 0.0
        with open("/proc/diskstats", "r", encoding="ascii") as stream:
            for line in stream:
                parts = line.split()
                if len(parts) < 10 or not re.fullmatch(
                        r"(?:mmcblk\d+|nvme\d+n\d+|sd[a-z]+|vd[a-z]+)", parts[2]):
                    continue
                sectors_read += float(parts[5])
                sectors_written += float(parts[9])
        current = (sectors_read, sectors_written, now_mono)
        if self.disk_previous is None:
            rates = (float("nan"), float("nan"))
        else:
            elapsed = now_mono - self.disk_previous[2]
            scale = 512.0 / (1024.0 * 1024.0) / elapsed if elapsed > 0.0 else float("nan")
            rates = ((sectors_read - self.disk_previous[0]) * scale,
                     (sectors_written - self.disk_previous[1]) * scale)
        self.disk_previous = current
        return rates

    def _read_network_rates(self, now_mono):
        """记录含 loopback 在内的网络字节率；ROS 节点同机通信也会走 loopback。"""
        received = 0.0
        transmitted = 0.0
        with open("/proc/net/dev", "r", encoding="ascii") as stream:
            for line in stream:
                if ":" not in line:
                    continue
                values = line.split(":", 1)[1].split()
                if len(values) >= 9:
                    received += float(values[0])
                    transmitted += float(values[8])
        current = (received, transmitted, now_mono)
        if self.network_previous is None:
            rates = (float("nan"), float("nan"))
        else:
            elapsed = now_mono - self.network_previous[2]
            scale = 1.0 / (1024.0 * 1024.0) / elapsed if elapsed > 0.0 else float("nan")
            rates = ((received - self.network_previous[0]) * scale,
                     (transmitted - self.network_previous[1]) * scale)
        self.network_previous = current
        return rates

    def _disk_available_mb(self):
        stats = os.statvfs(str(self.log_dir))
        return stats.f_bavail * stats.f_frsize / (1024.0 * 1024.0)

    def _rosbag_size_mb(self):
        size = 0
        for path in self.log_dir.glob("mapping.bag*"):
            try:
                size += path.stat().st_size
            except OSError:
                continue
        return size / (1024.0 * 1024.0)

    def _read_processes(self, now_mono):
        totals = {label: {"cpu": 0.0, "rss": 0.0, "found": False}
                  for label in PROCESS_LABELS}
        current_keys = set()
        for pid_text in os.listdir("/proc"):
            if not pid_text.isdigit():
                continue
            pid = int(pid_text)
            try:
                cmdline = pathlib.Path("/proc", pid_text, "cmdline").read_bytes().replace(
                    b"\0", b" ").decode("utf-8", errors="replace")
                label = next((candidate for candidate, patterns in PROCESS_LABELS.items()
                              if any(pattern in cmdline for pattern in patterns)), None)
                if label is None:
                    continue
                stat_text = pathlib.Path("/proc", pid_text, "stat").read_text(encoding="ascii")
                tail = stat_text[stat_text.rfind(")") + 2:].split()
                ticks = float(tail[11]) + float(tail[12])
                rss_pages = float(pathlib.Path("/proc", pid_text, "statm").read_text(
                    encoding="ascii").split()[1])
            except (OSError, ValueError, IndexError):
                continue
            key = (label, pid)
            current_keys.add(key)
            previous = self.process_previous.get(key)
            cpu = float("nan")
            if previous is not None:
                delta_time = now_mono - previous[1]
                if delta_time > 0.0:
                    cpu = 100.0 * (ticks - previous[0]) / self.clock_ticks / delta_time
            self.process_previous[key] = (ticks, now_mono)
            totals[label]["found"] = True
            totals[label]["rss"] += rss_pages * self.page_size / (1024.0 * 1024.0)
            if math.isfinite(cpu):
                totals[label]["cpu"] += max(0.0, cpu)
        self.process_previous = {key: value for key, value in self.process_previous.items()
                                 if key in current_keys}
        result = {}
        for label, values in totals.items():
            result[label] = (
                values["cpu"] if values["found"] else float("nan"),
                values["rss"] if values["found"] else float("nan"),
            )
        return result

    def _system_timer(self, _event):
        if self.closed:
            return
        now_mono, _, _, _, common = self._timing()
        try:
            cpu = self._read_total_cpu()
            load_1, load_5, load_15 = [float(value) for value in pathlib.Path(
                "/proc/loadavg").read_text(encoding="ascii").split()[:3]]
            memory = self._read_memory_mb()
            temperature = self._read_temperature_c()
            freq_min, freq_avg, freq_max = self._read_cpu_frequencies_mhz()
            disk_available = self._disk_available_mb()
            disk_read, disk_write = self._read_disk_rates(now_mono)
            network_receive, network_transmit = self._read_network_rates(now_mono)
            rosbag_size = self._rosbag_size_mb()
            processes = self._read_processes(now_mono)
        except (OSError, ValueError) as error:
            self._warning("system_metrics_error", "读取 /proc 失败：{}".format(error), 5.0)
            return
        with self.lock:
            if math.isfinite(cpu):
                self.maxima["total_cpu_percent"] = max(
                    self.maxima["total_cpu_percent"], cpu)
            if math.isfinite(temperature):
                self.maxima["temperature_c"] = max(
                    self.maxima["temperature_c"], temperature)
            if math.isfinite(memory):
                self.min_available_memory_mb = min(self.min_available_memory_mb, memory)
            if math.isfinite(disk_available):
                self.min_disk_available_mb = min(self.min_disk_available_mb, disk_available)
            for label, (process_cpu, _) in processes.items():
                if math.isfinite(process_cpu):
                    self.process_max_cpu[label] = max(
                        self.process_max_cpu[label], process_cpu)
            self.latest_system = (cpu, load_1, memory, temperature, disk_available,
                                  disk_write, rosbag_size, processes)

        row = common + tuple(finite_text(value, 3) for value in (
            cpu, load_1, load_5, load_15, memory, temperature,
            freq_min, freq_avg, freq_max, disk_available, disk_read, disk_write,
            network_receive, network_transmit, rosbag_size,
        ))
        for label in PROCESS_LABELS:
            row += (finite_text(processes[label][0], 3),
                    finite_text(processes[label][1], 3))
        self._write("system", row)

        if math.isfinite(cpu) and cpu > 90.0:
            self._warning("total_cpu_high", "整机 CPU {:.1f}%".format(cpu), 5.0)
        gmapping_cpu = processes["gmapping"][0]
        if math.isfinite(gmapping_cpu) and gmapping_cpu > 90.0:
            self._warning("gmapping_cpu_high",
                          "GMapping 占用 {:.1f}%（100% 约等于占满一个核心）".format(
                              gmapping_cpu), 5.0)
        if math.isfinite(memory) and memory < 500.0:
            self._warning("memory_low", "可用内存仅 {:.0f}MB".format(memory), 5.0)
        if math.isfinite(disk_available) and disk_available < 1024.0:
            self._warning("disk_space_low", "日志盘可用空间仅 {:.0f}MB".format(
                disk_available), 5.0)
        if math.isfinite(temperature) and temperature > 80.0:
            self._warning("temperature_high", "最高温度 {:.1f}°C".format(temperature), 5.0)

    def _warning(self, key, detail, cooldown=5.0):
        now = time.monotonic()
        if now - self.last_warning.get(key, float("-inf")) < cooldown:
            return
        self.last_warning[key] = now
        self._event("WARN", key, detail)

    def _event(self, severity, event, detail):
        now_mono, _, _, _, common = self._timing()
        row = common + (severity, event, detail)
        with self.lock:
            if self.closed:
                return
            self.sinks["events"].write(row)
            record = {
                "utc_time": row[0], "elapsed_s": float(row[1]),
                "severity": severity, "event": event, "detail": detail,
            }
            if len(self.events) < 1000:
                self.events.append(record)
            line = "[建图诊断][{}][{} +{:.3f}s] {}: {}".format(
                severity, row[0], now_mono - self.started_mono, event, detail)
            self.console_stream.write(line + "\n")
        print(line, flush=True)

    def _topic_text(self, name, now):
        rate, gap, age = self.topics[name].snapshot(now)
        return rate, gap, age, "{:.1f}Hz/gap={:.0f}ms/age={}".format(
            rate, gap * 1000.0,
            "-" if not math.isfinite(age) else "{:.0f}ms".format(age * 1000.0))

    def _summary_timer(self, _event):
        if self.closed:
            return
        now = time.monotonic()
        elapsed = now - self.started_mono
        with self.lock:
            scan_rate, scan_gap, scan_age, scan_text = self._topic_text(
                "scan_filtered", now)
            odom_rate, odom_gap, odom_age, odom_text = self._topic_text("fused_odom", now)
            map_rate, map_gap, _, map_text = self._topic_text("map", now)
            slam_rate, slam_gap, _, _ = self._topic_text("slam_update", now)
            slam_text = "{:.2f}Hz/gap={}".format(
                slam_rate, "-" if not math.isfinite(slam_gap)
                else "{:.0f}ms".format(slam_gap * 1000.0))
            pose = self.latest_map_pose
            cmd = self.latest_cmd
            scan_end_latency = self.latest_filtered_scan_end_latency
            system = getattr(self, "latest_system", None)

        if elapsed > 6.0:
            if scan_gap > 0.30:
                self._warning("scan_gap", "过滤后激光已经 {:.3f}s 未到达".format(scan_gap), 2.0)
            elif scan_rate < 5.0:
                self._warning("scan_rate_low", "过滤后激光近 3 秒仅 {:.2f}Hz".format(
                    scan_rate), 4.0)
            if math.isfinite(scan_age) and scan_age > 0.20:
                self._warning("scan_age_high", "过滤后激光时间戳落后 {:.3f}s".format(
                    scan_age), 3.0)
            if math.isfinite(scan_end_latency) and scan_end_latency > 0.08:
                self._warning(
                    "scan_transport_high",
                    "过滤后激光在一圈采集结束后又延迟 {:.3f}s 到达".format(
                        scan_end_latency), 3.0)
            if odom_gap > 0.30:
                self._warning("odom_gap", "融合里程计已经 {:.3f}s 未到达".format(odom_gap), 2.0)
            elif odom_rate < 5.0:
                self._warning("odom_rate_low", "融合里程计近 3 秒仅 {:.2f}Hz".format(
                    odom_rate), 4.0)
            if math.isfinite(odom_age) and odom_age > 0.20:
                self._warning("odom_age_high", "融合里程计时间戳落后 {:.3f}s".format(
                    odom_age), 3.0)
            if self.topics["map"].count and map_gap > 6.0:
                self._warning("map_gap", "地图已经 {:.1f}s 未更新".format(map_gap), 5.0)
            moving = abs(cmd[0]) > 0.005 or abs(cmd[1]) > 0.01
            if moving and self.topics["slam_update"].count and slam_gap > 2.5:
                self._warning(
                    "gmapping_update_gap",
                    "机器人运动中 GMapping 已 {:.2f}s 没有完成有效更新".format(
                        slam_gap), 2.0)
            if self.tf_missing_samples >= 10:
                self._warning("map_tf_missing", "连续 {:.1f}s 无 map->base_footprint".format(
                    self.tf_missing_samples / 5.0), 3.0)

        pose_text = "pose=-"
        if pose is not None:
            pose_text = "pose=({:.3f},{:.3f},{:.1f}°)".format(
                pose[0], pose[1], math.degrees(pose[2]))
        system_text = "cpu=- load=- mem=- temp=- gmapping=- rviz=-"
        if system is not None:
            cpu, load_1, memory, temperature, disk_available, disk_write, rosbag_size, processes = system
            system_text = ("cpu={}% load={:.2f} mem={}MB temp={}°C disk={}MB/{}MBps "
                           "bag={:.1f}MB gmapping={}% rviz={}% rosbag={}% diag={}%").format(
                "-" if not math.isfinite(cpu) else "{:.0f}".format(cpu), load_1,
                "-" if not math.isfinite(memory) else "{:.0f}".format(memory),
                "-" if not math.isfinite(temperature) else "{:.1f}".format(temperature),
                "-" if not math.isfinite(disk_available) else "{:.0f}".format(disk_available),
                "-" if not math.isfinite(disk_write) else "{:.2f}".format(disk_write),
                rosbag_size,
                "-" if not math.isfinite(processes["gmapping"][0]) else
                "{:.0f}".format(processes["gmapping"][0]),
                "-" if not math.isfinite(processes["rviz"][0]) else
                "{:.0f}".format(processes["rviz"][0]),
                "-" if not math.isfinite(processes["rosbag"][0]) else
                "{:.0f}".format(processes["rosbag"][0]),
                "-" if not math.isfinite(processes["diagnostics"][0]) else
                "{:.0f}".format(processes["diagnostics"][0]))
        end_latency_text = "-" if not math.isfinite(scan_end_latency) else \
            "{:.0f}ms".format(scan_end_latency * 1000.0)
        line = ("[建图诊断][{} +{:.1f}s] scan={}/end-lat={} slam={} odom={} map={} {} "
                "cmd=({:.3f},{:.3f}) {}".format(
                    utc_now_text(), elapsed, scan_text, end_latency_text, slam_text,
                    odom_text, map_text, pose_text, cmd[0], cmd[1], system_text))
        with self.lock:
            if not self.closed:
                self.console_stream.write(line + "\n")
        print(line, flush=True)

    def shutdown(self):
        with self.lock:
            if self.closed:
                return
            elapsed = time.monotonic() - self.started_mono
            summary = {
                "schema_version": 1,
                "started_utc": self.started_utc,
                "ended_utc": utc_now_text(),
                "duration_s": elapsed,
                "log_directory": str(self.log_dir),
                "topics": {},
                "maxima": self.maxima,
                "process_max_cpu_percent": self.process_max_cpu,
                "min_available_memory_mb": (
                    None if not math.isfinite(self.min_available_memory_mb)
                    else self.min_available_memory_mb),
                "min_disk_available_mb": (
                    None if not math.isfinite(self.min_disk_available_mb)
                    else self.min_disk_available_mb),
                "events": self.events,
                "notes": [
                    "100% process CPU means approximately one fully occupied CPU core.",
                    "Exact ROS messages are retained in mapping.bag; CSV files are search indexes.",
                    "IMU CSV is sampled at 20Hz and laser range statistics at 2Hz; timing counters still observe every received message.",
                ],
            }
            now = time.monotonic()
            for name, stats in self.topics.items():
                rate, gap, age = stats.snapshot(now)
                summary["topics"][name] = {
                    "messages": stats.count,
                    "final_recent_rate_hz": rate,
                    "final_gap_s": gap if math.isfinite(gap) else None,
                    "final_message_age_s": age if math.isfinite(age) else None,
                    "max_gap_s": stats.max_gap,
                    "max_message_age_s": stats.max_age,
                }
            temporary = self.log_dir / "summary.json.tmp"
            final = self.log_dir / "summary.json"
            with open(temporary, "w", encoding="utf-8") as stream:
                json.dump(summary, stream, ensure_ascii=False, indent=2, sort_keys=True)
                stream.write("\n")
            os.replace(str(temporary), str(final))
            line = "[建图诊断][INFO] 摘要已保存：{}".format(final)
            self.console_stream.write(line + "\n")
            print(line, flush=True)
            self.closed = True
            for timer in (self.tf_timer, self.system_timer, self.summary_timer):
                timer.shutdown()
            for sink in self.sinks.values():
                sink.close()
            self.console_stream.flush()
            self.console_stream.close()


def main():
    rospy.init_node("restaurant_mapping_diagnostics_logger")
    try:
        MappingDiagnosticsLogger()
    except (OSError, RuntimeError, ValueError) as error:
        rospy.logfatal("建图诊断启动失败：%s", error)
        raise
    rospy.spin()


if __name__ == "__main__":
    main()
