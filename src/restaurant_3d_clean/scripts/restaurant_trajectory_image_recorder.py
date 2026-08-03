#!/usr/bin/env python3
"""订阅 5Hz field x/y，独立落盘并在任务结束时生成地图轨迹图。"""

import csv
import datetime
import json
import math
import os
import subprocess
import sys
import threading
import time


TERMINAL_EVENTS = {
    "ROUTE_END", "FAIL", "SEGMENT_TEST_PASS", "SEGMENT_TEST_FAIL",
}


def utc_now_text():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def new_run_id():
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
    return "{}_{}".format(stamp, os.getpid())


class TrajectoryImageRecorder:
    def __init__(self, rospy, point_stamped_type, string_type):
        self._rospy = rospy
        self._lock = threading.RLock()
        self._finalized = False
        self._terminal_timer = None
        self._started_monotonic = time.monotonic()
        self._started_utc = utc_now_text()
        self._sample_count = 0
        self._rejected_source_sample_count = 0
        self._distance_m = 0.0
        self._last_point = None
        self._last_source_stamp_s = None
        self._terminal_status = "shutdown"
        self._last_flush = time.monotonic()

        self._position_topic = str(rospy.get_param("~position_topic", "/restaurant_navigation/field_position")).strip()
        self._event_topic = str(rospy.get_param("~event_topic", "/restaurant_run/event")).strip()
        self._map_file = os.path.abspath(os.path.expanduser(str(rospy.get_param("~map_file"))))
        field_report = rospy.get_param(
            "~field_report", rospy.get_param("~route_config", "")
        )
        self._field_report = os.path.abspath(os.path.expanduser(str(field_report)))
        self._plot_script = os.path.abspath(os.path.expanduser(str(rospy.get_param("~plot_script"))))
        output_root = os.path.abspath(os.path.expanduser(str(rospy.get_param("~output_root"))))
        self._terminal_grace_s = float(rospy.get_param("~terminal_grace_s", 0.6))
        self._max_source_age_s = float(rospy.get_param("~max_source_age_s", 1.0))
        if not math.isfinite(self._terminal_grace_s) or not 0.0 <= self._terminal_grace_s <= 10.0:
            raise ValueError("~terminal_grace_s 必须位于 [0, 10]")
        if not math.isfinite(self._max_source_age_s) or not 0.1 <= self._max_source_age_s <= 5.0:
            raise ValueError("~max_source_age_s 必须位于 [0.1, 5.0]")
        for label, path in (("地图", self._map_file), ("field 报告", self._field_report), ("绘图脚本", self._plot_script)):
            if not os.path.isfile(path):
                raise FileNotFoundError("{}不存在：{}".format(label, path))

        self._run_id = new_run_id()
        self._run_dir = os.path.join(output_root, self._run_id)
        os.makedirs(self._run_dir, exist_ok=False)
        self._csv_path = os.path.join(self._run_dir, "field_position_5hz.csv")
        self._svg_path = os.path.join(self._run_dir, "trajectory_on_map.svg")
        self._metadata_path = os.path.join(self._run_dir, "metadata.json")
        self._csv_file = open(self._csv_path, "w", newline="", encoding="utf-8")
        self._writer = csv.writer(self._csv_file)
        self._writer.writerow(("utc_time", "elapsed_s", "ros_time_s", "field_x", "field_y"))
        self._csv_file.flush()

        self._position_subscriber = rospy.Subscriber(
            self._position_topic, point_stamped_type, self._position_callback, queue_size=100
        )
        self._event_subscriber = rospy.Subscriber(
            self._event_topic, string_type, self._event_callback, queue_size=100
        )
        rospy.on_shutdown(self._shutdown)
        rospy.loginfo("5Hz field trajectory recorder: %s", self._run_dir)

    def _position_callback(self, message):
        x_value = float(message.point.x)
        y_value = float(message.point.y)
        source_stamp_s = float(message.header.stamp.to_sec())
        age_s = float(self._rospy.Time.now().to_sec()) - source_stamp_s
        if not math.isfinite(x_value) or not math.isfinite(y_value):
            self._rospy.logwarn_throttle(2.0, "Ignoring non-finite field position")
            return
        with self._lock:
            if self._finalized:
                return
            if (
                not math.isfinite(source_stamp_s)
                or source_stamp_s <= 0.0
                or not math.isfinite(age_s)
                or age_s < -0.5
                or age_s > self._max_source_age_s
                or (
                    self._last_source_stamp_s is not None
                    and source_stamp_s <= self._last_source_stamp_s
                )
            ):
                self._rejected_source_sample_count += 1
                self._rospy.logwarn_throttle(
                    2.0, "忽略零时间戳、陈旧或未递增的 field 位置消息"
                )
                return
            self._last_source_stamp_s = source_stamp_s
            now_monotonic = time.monotonic()
            if self._last_point is not None:
                self._distance_m += math.hypot(x_value - self._last_point[0], y_value - self._last_point[1])
            self._last_point = (x_value, y_value)
            self._sample_count += 1
            self._writer.writerow((
                utc_now_text(),
                "{:.6f}".format(now_monotonic - self._started_monotonic),
                "{:.9f}".format(source_stamp_s),
                "{:.6f}".format(x_value),
                "{:.6f}".format(y_value),
            ))
            if now_monotonic - self._last_flush >= 1.0:
                self._csv_file.flush()
                self._last_flush = now_monotonic

    def _event_callback(self, message):
        parts = str(message.data).split("\t", 2)
        event_type = parts[0].strip() if parts else ""
        if event_type not in TERMINAL_EVENTS:
            return
        self._terminal_status = str(message.data)
        with self._lock:
            if self._finalized or self._terminal_timer is not None:
                return
            self._terminal_timer = threading.Timer(self._terminal_grace_s, self._finalize)
            self._terminal_timer.daemon = True
            self._terminal_timer.start()

    def _shutdown(self):
        self._finalize()

    def _finalize(self):
        with self._lock:
            if self._finalized:
                return
            self._finalized = True
            self._csv_file.flush()
            os.fsync(self._csv_file.fileno())
            self._csv_file.close()

        command = (
            sys.executable,
            self._plot_script,
            self._map_file,
            self._csv_path,
            "--frame", "field",
            "--field-report", self._field_report,
            "--straight",
            "--hide-labels",
            "--hide-legend",
            "--hide-points",
            "--crop-to-trajectory",
            "--line-width", "3.0",
            "--point-radius", "1.0",
            "--title", "真实导航轨迹（蓝→红）",
            "--output", self._svg_path,
        )
        plot_ok = False
        plot_skipped = self._sample_count == 0
        plot_error = ""
        if plot_skipped:
            plot_error = "任务在收到首个有效 field 位置前结束，未生成空轨迹图"
        else:
            try:
                result = subprocess.run(command, text=True, capture_output=True, timeout=30, check=False)
                plot_ok = result.returncode == 0 and os.path.isfile(self._svg_path)
                if not plot_ok:
                    plot_error = (result.stderr or result.stdout or "绘图脚本返回失败").strip()
            except Exception as error:
                plot_error = str(error)

        metadata = {
            "run_id": self._run_id,
            "started_utc": self._started_utc,
            "ended_utc": utc_now_text(),
            "terminal_status": self._terminal_status,
            "position_topic": self._position_topic,
            "event_topic": self._event_topic,
            "sample_count": self._sample_count,
            "rejected_source_sample_count": self._rejected_source_sample_count,
            "sampled_distance_m": self._distance_m,
            "csv": os.path.basename(self._csv_path),
            "svg": os.path.basename(self._svg_path) if plot_ok else None,
            "plot_ok": plot_ok,
            "plot_skipped": plot_skipped,
            "plot_error": plot_error,
        }
        temporary = self._metadata_path + ".tmp"
        with open(temporary, "w", encoding="utf-8", newline="\n") as output:
            json.dump(metadata, output, ensure_ascii=False, indent=2, sort_keys=True)
            output.write("\n")
        os.replace(temporary, self._metadata_path)
        if plot_ok:
            self._rospy.loginfo("Trajectory image generated: %s", self._svg_path)
        elif plot_skipped:
            self._rospy.loginfo("Trajectory image skipped: %s", plot_error)
        else:
            self._rospy.logerr("Trajectory image generation failed: %s", plot_error)


def run_ros_node():
    import rospy
    from geometry_msgs.msg import PointStamped
    from std_msgs.msg import String

    rospy.init_node("restaurant_trajectory_image_recorder")
    _recorder = TrajectoryImageRecorder(rospy, PointStamped, String)
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(run_ros_node())
