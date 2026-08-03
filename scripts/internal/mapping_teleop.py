#!/usr/bin/env python3
"""用于 W2A 建图会话的精简键盘操控节点，并持久化记录按键事件。"""

import argparse
import csv
import datetime
import math
import os
import select
import sys
import termios
import time
import tty

import rospy
from geometry_msgs.msg import Twist


HELP = """
W2A 键盘操控

  i       前进                 ,       后退
  j       左转                 l       右转
  u/o     前进并转向           m/.     后退并转向
  k 或空格 停止
  +/-     调整速度
  Ctrl-C  退出操控终端

地图保存请回到启动脚本所在的主终端，输入 q 后回车。
"""


MOVE_BINDINGS = {
    "i": (1.0, 0.0),
    ",": (-1.0, 0.0),
    "j": (0.0, 1.0),
    "l": (0.0, -1.0),
    "u": (1.0, 1.0),
    "o": (1.0, -1.0),
    "m": (-1.0, -1.0),
    ".": (-1.0, 1.0),
    "k": (0.0, 0.0),
    " ": (0.0, 0.0),
}


def utc_now_text():
    """返回带毫秒和 Z 后缀的 UTC 时间，便于和其他日志逐秒对齐。"""
    return datetime.datetime.now(datetime.timezone.utc).isoformat(
        timespec="milliseconds").replace("+00:00", "Z")


class EventLogger:
    """把每次有效按键、超时和最终停车记录成行缓冲 CSV。"""

    HEADER = (
        "utc_time", "elapsed_s", "ros_time_s", "event", "key",
        "linear_setting_mps", "arc_angular_setting_radps",
        "spin_angular_setting_radps", "cmd_linear_x_mps",
        "cmd_angular_z_radps", "detail",
    )

    def __init__(self, path):
        self._started = time.monotonic()
        self._stream = None
        self._writer = None
        if path:
            parent = os.path.dirname(os.path.abspath(path))
            os.makedirs(parent, exist_ok=True)
            self._stream = open(path, "w", encoding="utf-8", newline="", buffering=1)
            self._writer = csv.writer(self._stream)
            self._writer.writerow(self.HEADER)

    def write(self, event, key, linear_setting, arc_angular_setting,
              spin_angular_setting, command, detail=""):
        key_text = {
            " ": "SPACE",
            "\x03": "CTRL_C",
            "": "",
        }.get(key, key)
        elapsed = time.monotonic() - self._started
        ros_time = rospy.get_time() if rospy.core.is_initialized() else float("nan")
        row = (
            utc_now_text(), "{:.6f}".format(elapsed), "{:.9f}".format(ros_time),
            event, key_text, "{:.4f}".format(linear_setting),
            "{:.4f}".format(arc_angular_setting),
            "{:.4f}".format(spin_angular_setting),
            "{:.4f}".format(command.linear.x),
            "{:.4f}".format(command.angular.z), detail,
        )
        if self._writer is not None:
            self._writer.writerow(row)
        print("[{} +{:.3f}s] {} key={} cmd=({:.3f}m/s, {:.3f}rad/s) {}".format(
            row[0], elapsed, event, key_text or "-", command.linear.x,
            command.angular.z, detail), flush=True)

    def close(self):
        if self._stream is not None:
            self._stream.flush()
            self._stream.close()
            self._stream = None


def read_key(settings):
    tty.setraw(sys.stdin.fileno())
    try:
        readable, _, _ = select.select([sys.stdin], [], [], 0.1)
        if readable:
            return sys.stdin.read(1)
        return ""
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--linear", type=float, default=0.06,
                        help="直行和弧线的线速度，单位 m/s")
    parser.add_argument("--angular", type=float, default=0.15,
                        help="弧线转向角速度，单位 rad/s")
    parser.add_argument("--spin-angular", type=float, default=0.35,
                        help="j/l 原地旋转角速度，独立设置以越过底盘电机死区")
    parser.add_argument("--key-timeout", type=float, default=0.35)
    parser.add_argument("--event-log", default="",
                        help="按键事件 CSV；留空时只在终端输出")
    args = parser.parse_args()
    if (not math.isfinite(args.linear) or not math.isfinite(args.angular) or
            not math.isfinite(args.spin_angular) or
            not math.isfinite(args.key_timeout) or
            args.linear <= 0.0 or args.linear > 0.50 or
            args.angular <= 0.0 or args.angular > 1.50 or
            args.spin_angular <= 0.0 or args.spin_angular > 1.50 or
            args.key_timeout <= 0.0 or args.key_timeout > 5.0):
        parser.error("速度必须在安全范围内，按键超时必须大于 0 且不超过 5 秒")

    rospy.init_node("restaurant_mapping_teleop")
    publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
    rate = rospy.Rate(10)
    linear_speed = args.linear
    angular_speed = args.angular
    spin_angular_speed = args.spin_angular
    command = Twist()
    last_motion_time = None
    settings = termios.tcgetattr(sys.stdin)
    event_logger = EventLogger(args.event_log)

    print(HELP)
    event_logger.write("startup", "", linear_speed, angular_speed,
                       spin_angular_speed, command,
                       "直行/弧线/原地旋转速度已分别载入")
    try:
        while not rospy.is_shutdown():
            key = read_key(settings)
            if key == "\x03":
                event_logger.write("ctrl_c", key, linear_speed, angular_speed,
                                   spin_angular_speed, Twist(), "操控终端退出")
                break
            if key in MOVE_BINDINGS:
                linear, angular = MOVE_BINDINGS[key]
                command.linear.x = linear * linear_speed
                if linear == 0.0 and angular != 0.0:
                    command.angular.z = angular * spin_angular_speed
                    motion_kind = "原地旋转"
                else:
                    command.angular.z = angular * angular_speed
                    motion_kind = "停车" if key in ("k", " ") else "直行/弧线"
                if key in ("k", " "):
                    last_motion_time = None
                else:
                    last_motion_time = time.monotonic()
                event_logger.write("key_command", key, linear_speed, angular_speed,
                                   spin_angular_speed, command, motion_kind)
            elif key == "+":
                linear_speed = min(linear_speed + 0.02, 0.50)
                angular_speed = min(angular_speed + 0.05, 1.50)
                spin_angular_speed = min(spin_angular_speed + 0.05, 1.50)
                event_logger.write("speed_up", key, linear_speed, angular_speed,
                                   spin_angular_speed, command, "三档速度同步增加")
            elif key == "-":
                linear_speed = max(linear_speed - 0.02, 0.02)
                angular_speed = max(angular_speed - 0.05, 0.05)
                spin_angular_speed = max(spin_angular_speed - 0.05, 0.10)
                event_logger.write("speed_down", key, linear_speed, angular_speed,
                                   spin_angular_speed, command, "三档速度同步减小")
            elif key:
                command = Twist()
                last_motion_time = None
                event_logger.write("unknown_key", key, linear_speed, angular_speed,
                                   spin_angular_speed, command, "未识别按键，已停车")
            elif (last_motion_time is not None and
                  time.monotonic() - last_motion_time >= args.key_timeout):
                command = Twist()
                last_motion_time = None
                event_logger.write("key_timeout", "", linear_speed, angular_speed,
                                   spin_angular_speed, command, "按键超时，已自动停车")
            publisher.publish(command)
            rate.sleep()
    finally:
        publisher.publish(Twist())
        event_logger.write("shutdown_stop", "", linear_speed, angular_speed,
                           spin_angular_speed, Twist(), "退出前发送零速度")
        event_logger.close()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)


if __name__ == "__main__":
    main()
