#!/usr/bin/env python3
"""记录 5.3→6.1 专项测试的原始频率运动、逐帧匹配和 PASS/FAIL 摘要。"""

import csv
import datetime
import math
import os
import threading
import time

import rospy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf.transformations import euler_from_quaternion


TERMINAL_EVENTS = {"SEGMENT_TEST_PASS", "SEGMENT_TEST_FAIL"}


def utc_now():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="milliseconds"
    ).replace("+00:00", "Z")


def yaw_from_message(orientation):
    return euler_from_quaternion((
        orientation.x, orientation.y, orientation.z, orientation.w
    ))[2]


def parse_details(text):
    result = {}
    for item in str(text).split(","):
        key, separator, value = item.partition("=")
        if separator and key.strip():
            result[key.strip()] = value.strip()
    return result


def finite_float(value, default=None):
    try:
        result = float(value)
    except (TypeError, ValueError):
        return default
    return result if math.isfinite(result) else default


class SegmentTestLogger:
    def __init__(self):
        self._lock = threading.RLock()
        self._finalized = False
        self._started_monotonic = time.monotonic()
        self._started_utc = utc_now()
        self._run_dir = os.path.abspath(os.path.expanduser(
            str(rospy.get_param("~run_dir"))
        ))
        if not os.path.isdir(self._run_dir):
            raise ValueError("~run_dir 必须是启动器已创建的目录")
        self._speed_profile = str(rospy.get_param("~speed_profile", "C"))
        self._profile_parameters = rospy.get_param(
            "~segment_test/speed_profiles/{}".format(self._speed_profile), {}
        )
        self._start_label = str(rospy.get_param("~segment_test/start_label"))
        self._finish_label = str(rospy.get_param("~segment_test/finish_label"))
        self._wheel_track_m = float(rospy.get_param(
            "~localization_recovery/wheel_track_m", 0.216
        ))
        if (self._speed_profile not in ("A", "B", "C") or
                not math.isfinite(self._wheel_track_m) or
                not 0.10 <= self._wheel_track_m <= 0.80):
            raise ValueError("专项速度方案或轮距参数无效")

        self._stage = "PRECHECK"
        self._target = "startup"
        self._latest_cmd = (0.0, 0.0, float("nan"))
        self._latest_wheel = None
        self._motion_rows = 0
        self._scan_rows = 0
        self._terminal = None
        self._nav_times = {}
        self._arrival_declarations = []
        self._stop_checks = []
        self._deep_check_entered = False
        self._corrections = []
        self._verification_batches = []
        self._stable_at_start_elapsed = None
        self._post_stop_frame_count = 0
        self._invalid_post_stop_frame_count = 0

        self._motion_path = os.path.join(
            self._run_dir, "segment_test_motion.csv"
        )
        self._scan_path = os.path.join(
            self._run_dir, "segment_test_scan_frames.csv"
        )
        self._summary_path = os.path.join(
            self._run_dir, "segment_test_summary.yaml"
        )
        self._motion_file = open(
            self._motion_path, "w", newline="", encoding="utf-8"
        )
        self._scan_file = open(
            self._scan_path, "w", newline="", encoding="utf-8"
        )
        self._motion_writer = csv.writer(self._motion_file)
        self._scan_writer = csv.writer(self._scan_file)
        self._motion_writer.writerow((
            "utc_time", "elapsed_s", "ros_stamp_s", "source", "stage",
            "target_label", "cmd_linear_x_mps", "cmd_angular_z_rps",
            "wheel_linear_x_mps", "wheel_angular_z_rps",
            "left_wheel_mps", "right_wheel_mps", "wheel_odom_x",
            "wheel_odom_y", "wheel_odom_yaw_deg",
        ))
        self._scan_writer.writerow((
            "utc_time", "elapsed_s", "point", "phase", "frame",
            "scan_stamp_s", "wheel_stable_stamp_s", "post_stop_new",
            "valid", "valid_beams", "mean_error_m", "match_fraction",
            "objective", "map_x", "map_y", "map_yaw_deg", "odom_x",
            "odom_y", "odom_yaw_deg", "wheel_linear_mps",
            "wheel_angular_rps", "left_wheel_mps", "right_wheel_mps",
        ))
        self._motion_file.flush()
        self._scan_file.flush()

        self._cmd_sub = rospy.Subscriber(
            "/cmd_vel", Twist, self._cmd_callback, queue_size=100,
            tcp_nodelay=True,
        )
        self._wheel_sub = rospy.Subscriber(
            "/wheel_odom", Odometry, self._wheel_callback, queue_size=100,
            tcp_nodelay=True,
        )
        self._event_sub = rospy.Subscriber(
            "/restaurant_run/event", String, self._event_callback,
            queue_size=200,
        )
        rospy.on_shutdown(self.finalize)
        rospy.loginfo("专项测试日志目录：%s", self._run_dir)

    def _elapsed(self):
        return time.monotonic() - self._started_monotonic

    @staticmethod
    def _stamp_seconds(stamp):
        value = float(stamp.to_sec())
        return value if math.isfinite(value) else float("nan")

    def _write_motion(self, source, ros_stamp_s):
        wheel = self._latest_wheel or {}
        command_linear, command_angular, _ = self._latest_cmd
        self._motion_writer.writerow((
            utc_now(), "{:.6f}".format(self._elapsed()),
            "{:.9f}".format(ros_stamp_s) if math.isfinite(ros_stamp_s) else "",
            source, self._stage, self._target,
            "{:.6f}".format(command_linear),
            "{:.6f}".format(command_angular),
            "" if not wheel else "{:.6f}".format(wheel["linear"]),
            "" if not wheel else "{:.6f}".format(wheel["angular"]),
            "" if not wheel else "{:.6f}".format(wheel["left"]),
            "" if not wheel else "{:.6f}".format(wheel["right"]),
            "" if not wheel else "{:.6f}".format(wheel["x"]),
            "" if not wheel else "{:.6f}".format(wheel["y"]),
            "" if not wheel else "{:.6f}".format(math.degrees(wheel["yaw"])),
        ))
        self._motion_rows += 1
        if self._motion_rows % 20 == 0:
            self._motion_file.flush()

    def _cmd_callback(self, message):
        with self._lock:
            if self._finalized:
                return
            self._latest_cmd = (
                float(message.linear.x), float(message.angular.z),
                float(rospy.Time.now().to_sec()),
            )
            self._write_motion("cmd_vel", self._latest_cmd[2])

    def _wheel_callback(self, message):
        linear = float(message.twist.twist.linear.x)
        angular = float(message.twist.twist.angular.z)
        left = linear - angular * self._wheel_track_m * 0.5
        right = linear + angular * self._wheel_track_m * 0.5
        wheel = {
            "linear": linear,
            "angular": angular,
            "left": left,
            "right": right,
            "x": float(message.pose.pose.position.x),
            "y": float(message.pose.pose.position.y),
            "yaw": yaw_from_message(message.pose.pose.orientation),
            "stamp": self._stamp_seconds(message.header.stamp),
        }
        if not all(math.isfinite(value) for value in wheel.values()):
            return
        with self._lock:
            if self._finalized:
                return
            self._latest_wheel = wheel
            self._write_motion("wheel_odom", wheel["stamp"])

    def _record_scan_frame(self, point, details):
        values = parse_details(details)
        post_stop_new = values.get("post_stop_new", "").lower() == "true"
        self._post_stop_frame_count += 1
        if not post_stop_new:
            self._invalid_post_stop_frame_count += 1
        self._scan_writer.writerow((
            utc_now(), "{:.6f}".format(self._elapsed()), point,
            values.get("phase", ""), values.get("frame", ""),
            values.get("scan_stamp_s", ""),
            values.get("wheel_stable_stamp_s", ""), post_stop_new,
            values.get("valid", ""), values.get("beams", ""),
            values.get("mean_error_m", ""),
            values.get("match_fraction", ""), values.get("objective", ""),
            values.get("map_x", ""), values.get("map_y", ""),
            values.get("map_yaw_deg", ""), values.get("odom_x", ""),
            values.get("odom_y", ""), values.get("odom_yaw_deg", ""),
            values.get("wheel_linear_mps", ""),
            values.get("wheel_angular_rps", ""),
            values.get("left_wheel_mps", ""),
            values.get("right_wheel_mps", ""),
        ))
        self._scan_rows += 1
        self._scan_file.flush()

    def _event_callback(self, message):
        fields = str(message.data).split("\t", 2)
        while len(fields) < 3:
            fields.append("")
        event_type, point, details = fields
        elapsed = self._elapsed()
        values = parse_details(details)
        with self._lock:
            if self._finalized:
                return
            self._stage = event_type
            self._target = point
            if event_type == "NAV_START" and point in (
                    self._start_label, self._finish_label):
                self._nav_times.setdefault(point, {})["start_elapsed_s"] = elapsed
                self._nav_times[point]["start_utc"] = utc_now()
            elif event_type == "NAV_END" and point in (
                    self._start_label, self._finish_label):
                self._nav_times.setdefault(point, {})["end_elapsed_s"] = elapsed
                self._nav_times[point]["end_utc"] = utc_now()
                self._nav_times[point]["result"] = details
            elif event_type == "WHEEL_STOP_STABLE":
                record = {"point": point, "elapsed_s": elapsed, "utc": utc_now()}
                record.update(values)
                self._stop_checks.append(record)
                if point.startswith(self._start_label):
                    self._stable_at_start_elapsed = elapsed
            elif event_type == "STOP_CHECK_START":
                declaration = {
                    "point": point, "elapsed_s": elapsed, "utc": utc_now()
                }
                declaration.update(values)
                self._arrival_declarations.append(declaration)
            elif event_type == "SCAN_MAP_SCORE":
                self._record_scan_frame(point, details)
                if values.get("phase") == "deep":
                    self._deep_check_entered = True
            elif event_type == "LOCAL_RELOCALIZATION_START":
                self._deep_check_entered = True
            elif event_type == "LOCAL_RELOCALIZATION_CANDIDATE":
                correction = {"point": point, "candidate_elapsed_s": elapsed}
                correction.update(values)
                correction["published"] = False
                self._corrections.append(correction)
            elif event_type == "LOCAL_RELOCALIZATION_POSE_WRITE":
                phase = values.get("phase", "")
                published = values.get("published", "").lower() == "true"
                if phase == "candidate" and self._corrections:
                    self._corrections[-1]["published"] = published
                    self._corrections[-1]["pose_write_details"] = details
                    if published:
                        self._corrections[-1]["publish_elapsed_s"] = elapsed
                elif phase == "trusted_anchor_rollback":
                    rollback_record = {
                        "point": point,
                        "source": "trusted_anchor_rollback",
                        "published": published,
                        "pose_write_details": details,
                    }
                    if published:
                        rollback_record["publish_elapsed_s"] = elapsed
                    self._corrections.append(rollback_record)
            elif event_type == "SCAN_MAP_BATCH" and values.get("phase") in (
                    "candidate_verification", "rollback_verification"):
                result = {"point": point, "elapsed_s": elapsed}
                result.update(values)
                self._verification_batches.append(result)
            if event_type in TERMINAL_EVENTS:
                self._terminal = {
                    "event": event_type,
                    "point": point,
                    "details": details,
                    "elapsed_s": elapsed,
                    "utc": utc_now(),
                }
                self.finalize()

    def _atomic_yaml(self, data):
        temporary = self._summary_path + ".tmp"
        with open(temporary, "w", encoding="utf-8", newline="\n") as output:
            yaml.safe_dump(
                data, output, allow_unicode=True, sort_keys=False,
                default_flow_style=False,
            )
            output.flush()
            os.fsync(output.fileno())
        os.replace(temporary, self._summary_path)

    def finalize(self):
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
            ended_elapsed = self._elapsed()
            terminal = self._terminal or {
                "event": "SHUTDOWN_WITHOUT_CONCLUSION",
                "point": self._target,
                "details": "ROS shutdown before PASS/FAIL",
                "elapsed_s": ended_elapsed,
                "utc": utc_now(),
            }
            total_segment_s = None
            if self._stable_at_start_elapsed is not None:
                total_segment_s = max(
                    0.0, terminal["elapsed_s"] - self._stable_at_start_elapsed
                )
            summary = {
                "schema_version": 1,
                "result": (
                    "PASS" if terminal["event"] == "SEGMENT_TEST_PASS"
                    else "FAIL"
                ),
                "terminal": terminal,
                "speed_profile": self._speed_profile,
                "speed_profile_parameters": self._profile_parameters,
                "start_label": self._start_label,
                "finish_label": self._finish_label,
                "started_utc": self._started_utc,
                "ended_utc": utc_now(),
                "duration_s": ended_elapsed,
                "navigation_times": self._nav_times,
                "arrival_declarations": self._arrival_declarations,
                "wheel_stop_checks": self._stop_checks,
                "start_stable_to_final_result_s": total_segment_s,
                "deep_check_entered": self._deep_check_entered,
                "localization_corrections": self._corrections,
                "post_correction_verification_batches": self._verification_batches,
                "scan_frame_count": self._post_stop_frame_count,
                "invalid_or_pre_stop_scan_frame_count": (
                    self._invalid_post_stop_frame_count
                ),
                "motion_row_count": self._motion_rows,
                "evidence_files": {
                    "motion": os.path.basename(self._motion_path),
                    "scan_frames": os.path.basename(self._scan_path),
                    "generic_events": "events.csv",
                    "map_odom_amcl_particles": "localization_diagnostics.csv",
                    "imu_and_raw_topics": "navigation_diagnostics.bag",
                    "cpu": "process_cpu.csv",
                },
            }
            self._motion_file.flush()
            self._scan_file.flush()
            os.fsync(self._motion_file.fileno())
            os.fsync(self._scan_file.fileno())
            self._motion_file.close()
            self._scan_file.close()
            self._atomic_yaml(summary)
        rospy.loginfo("专项测试结论已封口：%s", self._summary_path)


def main():
    rospy.init_node("segment_test_logger")
    try:
        SegmentTestLogger()
        rospy.spin()
    except Exception as error:
        rospy.logfatal("专项测试日志器启动失败：%s", error)
        raise


if __name__ == "__main__":
    main()
