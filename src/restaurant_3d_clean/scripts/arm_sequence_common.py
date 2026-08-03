#!/usr/bin/env python3
"""人工机械臂单项流程的公共校验和 ROS 调用工具。"""

import math
import os
import socket
import sys
import time
from urllib.parse import urlparse

import rospkg
import rospy
import yaml
from upros_message.srv import ArmPosition, ClawPosition, ServoPosition


class SequenceError(RuntimeError):
    pass


def default_config_path():
    return os.path.join(
        rospkg.RosPack().get_path("restaurant_3d_clean"),
        "config",
        "restaurant_2026.yaml",
    )


def load_config(path=None):
    config_path = os.path.abspath(os.path.expanduser(path or default_config_path()))
    with open(config_path, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise SequenceError("配置根节点必须是 YAML mapping")
    return config, config_path


def finite_number(value, name, lower=-math.inf, upper=math.inf):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SequenceError(f"{name} 必须是数字")
    result = float(value)
    if not math.isfinite(result) or not lower <= result <= upper:
        raise SequenceError(f"{name} 必须在 [{lower}, {upper}] 内")
    return result


def point(value, name):
    if not isinstance(value, dict):
        raise SequenceError(f"{name} 必须包含 x/y/z")
    return {
        axis: finite_number(value.get(axis), f"{name}.{axis}")
        for axis in ("x", "y", "z")
    }


def nonnegative_seconds(value, name):
    return finite_number(value, name, 0.0, math.inf)


def bounded_integer(value, name, lower, upper):
    if isinstance(value, bool) or not isinstance(value, int):
        raise SequenceError(f"{name} 必须是整数")
    if not lower <= value <= upper:
        raise SequenceError(f"{name} 必须在 [{lower}, {upper}] 内")
    return value


def timing_from_task_config(config):
    """把正式任务 YAML 的时间参数转换为机械臂控制器输入。"""
    return {
        # 人工入口需要等待最小机械臂环境启动；该值与独立视觉抓取一致，
        # 不是第二份可调机械臂路径配置。
        "service_wait_s": 15.0,
        "arm_settle_s": nonnegative_seconds(
            config.get("arm_settle_s"), "arm_settle_s"
        ),
        "grip_settle_s": nonnegative_seconds(
            config.get("grip_settle_s"), "grip_settle_s"
        ),
        "path_step_mm": finite_number(
            config.get("pick_path_step_mm"), "pick_path_step_mm", 1e-9, math.inf
        ),
        "path_period_s": finite_number(
            config.get("pick_path_period_s"), "pick_path_period_s", 1e-9, math.inf
        ),
        "path_final_settle_s": nonnegative_seconds(
            config.get("pick_path_final_settle_s"),
            "pick_path_final_settle_s",
        ),
    }


def _optional_nonnegative(raw, key, label):
    if key not in raw:
        return None
    return finite_number(raw.get(key), f"{label}.{key}", 0.0, math.inf)


def _parse_arm_sequence(config, sequence_name, stack):
    sequences = config.get("arm_sequences")
    if not isinstance(sequences, dict):
        raise SequenceError("arm_sequences 必须是“任意名称: 动作列表”的 mapping")
    if sequence_name not in sequences:
        raise SequenceError(f"机械臂动作表不存在：{sequence_name}")
    if sequence_name in stack:
        raise SequenceError(f"动作表 sequence 引用形成循环：{sequence_name}")
    raw_steps = sequences[sequence_name]
    if not isinstance(raw_steps, list):
        raise SequenceError(f"arm_sequences.{sequence_name} 必须是动作列表")

    stack.add(sequence_name)
    parsed_steps = []
    for index, raw in enumerate(raw_steps):
        label = f"arm_sequences.{sequence_name}[{index}]"
        if not isinstance(raw, dict):
            raise SequenceError(f"{label} 必须是 YAML mapping")
        action = raw.get("action")
        if not isinstance(action, str):
            raise SequenceError(f"{label}.action 缺失或不是字符串")
        name = raw.get("name", f"步骤 {index + 1}")
        if not isinstance(name, str):
            raise SequenceError(f"{label}.name 如果填写，必须是字符串")
        name = name.strip() or f"步骤 {index + 1}"

        if action == "sequence":
            nested = raw.get("sequence")
            if not isinstance(nested, str) or not nested:
                raise SequenceError(f"{label}.sequence 必须是非空字符串")
            parsed_steps.extend(_parse_arm_sequence(config, nested, stack))
            continue

        step = {"name": name, "action": action, "parameter": label}
        if action in ("move", "path"):
            frame = raw.get("frame", "robot")
            if frame not in ("robot", "task"):
                raise SequenceError(f"{label}.frame 必须是 robot 或 task")
            step["frame"] = frame
            step["settle_s"] = _optional_nonnegative(raw, "settle_s", label)
            if action == "move":
                raw_targets = raw.get("targets")
                has_direct_point = any(axis in raw for axis in ("x", "y", "z"))
                if raw_targets is not None:
                    if has_direct_point:
                        raise SequenceError(
                            f"{label} 不能同时填写 x/y/z 和 targets"
                        )
                    if not isinstance(raw_targets, dict) or not raw_targets:
                        raise SequenceError(
                            f"{label}.targets 必须是非空的“选择键: XYZ”mapping"
                        )
                    step["targets"] = {}
                    for selector, value in raw_targets.items():
                        if not isinstance(selector, str) or not selector:
                            raise SequenceError(
                                f"{label}.targets 的选择键必须是非空字符串"
                            )
                        step["targets"][selector] = point(
                            value, f"{label}.targets.{selector}"
                        )
                    step["points"] = []
                else:
                    step["points"] = [point(raw, label)]
            else:
                raw_points = raw.get("points")
                if not isinstance(raw_points, list) or not raw_points:
                    raise SequenceError(f"{label}.points 必须是非空 XYZ 列表")
                step["points"] = [
                    point(value, f"{label}.points[{point_index}]")
                    for point_index, value in enumerate(raw_points)
                ]
                step["step_mm"] = (
                    finite_number(
                        raw.get("step_mm"), f"{label}.step_mm", 1e-6, math.inf
                    )
                    if "step_mm" in raw else None
                )
                step["period_s"] = (
                    finite_number(
                        raw.get("period_s"), f"{label}.period_s", 1e-6, math.inf
                    )
                    if "period_s" in raw else None
                )
        elif action == "claw":
            step["angle"] = bounded_integer(
                raw.get("angle"), f"{label}.angle", -600, 600
            )
            step["speed"] = bounded_integer(
                raw.get("speed"), f"{label}.speed", 1, 1000
            )
            step["settle_s"] = _optional_nonnegative(raw, "settle_s", label)
        elif action == "servo":
            step["id"] = bounded_integer(raw.get("id"), f"{label}.id", 1, 6)
            step["angle"] = bounded_integer(
                raw.get("angle"), f"{label}.angle", -32768, 32767
            )
            step["speed"] = bounded_integer(
                raw.get("speed"), f"{label}.speed", 1, 1000
            )
            step["settle_s"] = _optional_nonnegative(raw, "settle_s", label)
        elif action == "wait":
            step["seconds"] = finite_number(
                raw.get("seconds"), f"{label}.seconds", 0.0, math.inf
            )
        else:
            raise SequenceError(
                f"{label}.action 只能是 move、path、claw、servo、wait 或 sequence"
            )
        # 额外字段可作为操作者备注或上层元数据，不因无害字段阻止机械臂调试。
        parsed_steps.append(step)
    stack.remove(sequence_name)
    return parsed_steps


def load_arm_sequence(config, sequence_name, task_offset=None, selector=None):
    """解析任意命名动作表；不根据名字推断张合爪次数或动作顺序。"""
    parsed = _parse_arm_sequence(config, sequence_name, set())
    offset = task_offset or {"x": 0.0, "y": 0.0, "z": 0.0}
    offset = point(offset, "task_offset")
    resolved = []
    for step in parsed:
        current = dict(step)
        if step["action"] in ("move", "path"):
            raw_points = step["points"]
            targets = step.get("targets")
            if targets:
                if not selector:
                    raise SequenceError(
                        f"{step['parameter']}.targets 需要选择键；"
                        f"可用：{', '.join(sorted(targets))}"
                    )
                if selector not in targets:
                    raise SequenceError(
                        f"{step['parameter']}.targets 没有 {selector}；"
                        f"可用：{', '.join(sorted(targets))}"
                    )
                raw_points = [targets[selector]]
            current["points"] = []
            for raw_point in raw_points:
                target = dict(raw_point)
                if step["frame"] == "task":
                    for axis in ("x", "y", "z"):
                        target[axis] += offset[axis]
                current["points"].append(target)
        resolved.append(current)
    return resolved


def bound_sequence_name(config, binding):
    bindings = config.get("arm_bindings")
    if not isinstance(bindings, dict):
        raise SequenceError("arm_bindings 必须是“用途: 动作表名称”的 mapping")
    name = bindings.get(binding)
    if not isinstance(name, str) or not name:
        raise SequenceError(f"arm_bindings.{binding} 必须指向一个动作表")
    return name


def load_bound_sequence(config, binding, task_offset=None, selector=None):
    name = bound_sequence_name(config, binding)
    return name, load_arm_sequence(config, name, task_offset, selector)


def arm_sequence_names(config):
    sequences = config.get("arm_sequences")
    if not isinstance(sequences, dict):
        raise SequenceError("arm_sequences 必须是 YAML mapping")
    if any(not isinstance(name, str) or not name for name in sequences):
        raise SequenceError("arm_sequences 的每个动作表名称都必须是非空字符串")
    return sorted(sequences)


def print_action_path(path, label, timing=None):
    """按 YAML 顺序打印已经解析的真实动作。"""
    timing = timing or {}
    for index, step in enumerate(path, start=1):
        prefix = f"{label} {index}/{len(path)} {step['name']}"
        if step["action"] == "move":
            print_point(prefix, step["points"][0])
            settle_s = (
                timing.get("arm_settle_s")
                if step["settle_s"] is None
                else step["settle_s"]
            )
            if settle_s is not None:
                print(f"    到位后等待: {settle_s:.3f}s")
        elif step["action"] == "path":
            step_mm = (
                timing.get("path_step_mm")
                if step["step_mm"] is None
                else step["step_mm"]
            )
            period_s = (
                timing.get("path_period_s")
                if step["period_s"] is None
                else step["period_s"]
            )
            print(
                f"  {prefix}: 连续经过 {len(step['points'])} 个点，"
                f"步长 {step_mm:.3f}mm，插值命令间隔 {period_s:.3f}s；"
                "每个下列显式点仍须反馈确认"
            )
            for point_index, target in enumerate(step["points"], start=1):
                print_point(f"    点 {point_index}", target)
            settle_s = (
                timing.get("path_final_settle_s")
                if step["settle_s"] is None
                else step["settle_s"]
            )
            if settle_s is not None:
                print(f"    整段完成后等待: {settle_s:.3f}s")
        elif step["action"] == "claw":
            print(
                f"  {prefix}: 夹爪到 {step['angle'] / 10.0:.1f}°，"
                f"速度 {step['speed']}"
            )
            settle_s = (
                timing.get("grip_settle_s")
                if step["settle_s"] is None
                else step["settle_s"]
            )
            if settle_s is not None:
                print(f"    到位后等待: {settle_s:.3f}s")
        elif step["action"] == "servo":
            print(
                f"  {prefix}: 舵机 {step['id']} 到 "
                f"{step['angle'] / 10.0:.1f}°，速度 {step['speed']}"
            )
            if step["settle_s"] is not None:
                print(f"    到位后等待: {step['settle_s']:.3f}s")
        else:
            print(f"  {prefix}: 等待 {step['seconds']:.3f}s")


def execute_action_path(arm, path):
    """严格按 YAML 顺序执行，不插入隐藏动作。"""
    for step in path:
        action = step["action"]
        if action == "move":
            arm.move(
                step["points"][0], step["name"], settle_s=step["settle_s"]
            )
        elif action == "path":
            arm.move_path(
                step["points"],
                step["name"],
                step_mm=step["step_mm"],
                period_s=step["period_s"],
                settle_s=step["settle_s"],
            )
        elif action == "claw":
            arm.set_claw(
                step["angle"], step["speed"], settle_s=step["settle_s"]
            )
        elif action == "servo":
            arm.rotate_servo(
                step["id"],
                step["angle"],
                step["speed"],
                step["name"],
                settle_s=step["settle_s"],
            )
        elif action == "wait":
            arm.wait(step["seconds"], step["name"])
        else:
            raise SequenceError(f"未知机械臂动作：{action}")
        print(f"确认：{step['name']} 已完成，允许执行下一条动作。")


def print_point(label, value):
    print(
        f"  {label}: x={value['x']:.1f}, y={value['y']:.1f}, "
        f"z={value['z']:.1f} mm"
    )


def require_execution_enabled(execute):
    if not execute:
        print("\n当前为预览模式，不连接 ROS、不驱动硬件。")
        print("确认流程和净空后，增加 --execute 才会真实运动。")
        return False
    print("\n警告：--execute 将真实驱动机械臂；请确认底盘静止、周围净空并守在急停旁。")
    return True


def require_ros_master(timeout_s=1.5):
    uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
    parsed = urlparse(uri)
    if parsed.scheme not in ("http", "https") or not parsed.hostname or not parsed.port:
        raise SequenceError(f"ROS_MASTER_URI 无效：{uri}")
    try:
        with socket.create_connection((parsed.hostname, parsed.port), timeout=timeout_s):
            pass
    except OSError as error:
        raise SequenceError(
            "ROS Master 未运行，不能执行机械臂动作。请先运行 "
            "bash scripts/run.sh navigation-arm --confirm-route --skip-build"
        ) from error


class ArmController:
    def __init__(self, timing):
        self.current_target = None
        self.service_wait_s = nonnegative_seconds(
            timing.get("service_wait_s"), "timing.service_wait_s"
        )
        self.arm_settle_s = nonnegative_seconds(
            timing.get("arm_settle_s"), "timing.arm_settle_s"
        )
        self.grip_settle_s = nonnegative_seconds(
            timing.get("grip_settle_s"), "timing.grip_settle_s"
        )
        self.path_step_mm = finite_number(
            timing.get("path_step_mm"), "timing.path_step_mm", 1e-9, math.inf
        )
        self.path_period_s = finite_number(
            timing.get("path_period_s"), "timing.path_period_s", 1e-9, math.inf
        )
        self.path_final_settle_s = nonnegative_seconds(
            timing.get("path_final_settle_s"), "timing.path_final_settle_s"
        )
        self.position_service = rospy.ServiceProxy(
            "/upros_arm_control/arm_position_service", ArmPosition
        )
        self.position_stream_service = rospy.ServiceProxy(
            "/upros_arm_control/arm_position_stream_service",
            ArmPosition,
            persistent=True,
        )
        self.claw_position_service = rospy.ServiceProxy(
            "/upros_arm_control/claw_position_service", ClawPosition
        )
        self.servo_position_service = rospy.ServiceProxy(
            "/upros_arm_control/servo_position_service", ServoPosition
        )

    def preflight(self, *sequences):
        actions = {
            step["action"]
            for sequence in sequences
            for step in sequence
        }
        services = []
        if actions.intersection(("move", "path")):
            services.append("/upros_arm_control/arm_position_service")
        if "path" in actions:
            services.append("/upros_arm_control/arm_position_stream_service")
        if "claw" in actions:
            services.append("/upros_arm_control/claw_position_service")
        if "servo" in actions:
            services.append("/upros_arm_control/servo_position_service")
        for service in services:
            rospy.wait_for_service(service, timeout=self.service_wait_s)
        print(
            "预检通过：本动作表实际使用的机械臂服务可用；"
            "move、claw、servo 和 path 中每个显式 YAML 点均由位置反馈确认；"
            "仅 path 内部插值采样采用连续非阻塞下发。"
        )

    @staticmethod
    def _wait(seconds):
        if seconds > 0.0:
            rospy.sleep(seconds)

    def set_claw(self, target_angle, speed, settle_s=None):
        target_angle = bounded_integer(target_angle, "grip_angle", -600, 600)
        speed = bounded_integer(speed, "grip_speed", 1, 1000)
        print(
            f"执行：夹爪到 {target_angle / 10.0:.1f}°，速度 {speed}"
        )
        response = self.claw_position_service(
            target_angle=target_angle,
            speed=speed,
        )
        if not response.success:
            raise SequenceError("机械臂拒绝夹爪角度或速度")
        self._wait(self.grip_settle_s if settle_s is None else settle_s)

    def move(self, target, label, settle_s=None):
        print_point(f"执行 {label}", target)
        response = self._send_position(self.position_service, target)
        if response.status != 1:
            raise SequenceError(f"机械臂拒绝目标：{label}")
        self.current_target = dict(target)
        self._wait(self.arm_settle_s if settle_s is None else settle_s)

    @staticmethod
    def _send_position(proxy, target):
        return proxy(x=target["x"], y=target["y"], z=target["z"])

    def move_path(
        self, targets, label, step_mm=None, period_s=None, settle_s=None
    ):
        if not targets:
            raise SequenceError(f"{label} 轨迹为空")
        step_mm = self.path_step_mm if step_mm is None else finite_number(
            step_mm, f"{label}.step_mm", 1e-6, math.inf
        )
        period_s = self.path_period_s if period_s is None else finite_number(
            period_s, f"{label}.period_s", 1e-6, math.inf
        )
        settle_s = (
            self.path_final_settle_s
            if settle_s is None
            else finite_number(settle_s, f"{label}.settle_s", 0.0, math.inf)
        )

        path = (
            [dict(self.current_target)] + targets
            if self.current_target is not None
            else targets
        )
        segment_lengths = [
            math.sqrt(
                sum(
                    (end[axis] - start[axis]) ** 2
                    for axis in ("x", "y", "z")
                )
            )
            for start, end in zip(path, path[1:])
        ]
        total_length = sum(segment_lengths)
        stream_command_count = sum(
            max(1, int(math.ceil(length / step_mm))) - 1
            for length in segment_lengths
        )
        print(
            f"执行：{label} 连续轨迹，长度 {total_length:.1f}mm，"
            f"{stream_command_count} 个非阻塞内部插值命令，"
            f"{len(targets)} 个显式点逐点反馈确认，"
            f"插值命令间隔 {period_s:.3f}s"
        )

        next_target_index = 0
        if self.current_target is None:
            print_point(f"执行 {label} 显式点 1/{len(targets)}", targets[0])
            response = self._send_position(self.position_service, targets[0])
            if response.status != 1:
                raise SequenceError(
                    f"{label} 显式点 1/{len(targets)} 未收到到位反馈"
                )
            self.current_target = dict(targets[0])
            print(f"确认：{label} 显式点 1/{len(targets)} 已到位。")
            next_target_index = 1

        stream_command_index = 0
        for target_index in range(next_target_index, len(targets)):
            start = dict(self.current_target)
            end = targets[target_index]
            delta = {
                axis: end[axis] - start[axis]
                for axis in ("x", "y", "z")
            }
            length = math.sqrt(sum(value ** 2 for value in delta.values()))
            sample_count = max(1, int(math.ceil(length / step_mm)))

            # 内部采样只连续刷新目标，不把每个采样误当成必须到位的动作点。
            # 端点始终通过带真实反馈的 position_service 单独确认。
            for sample in range(1, sample_count):
                normalized = sample / float(sample_count)
                eased = normalized ** 2 * (3.0 - 2.0 * normalized)
                target = {
                    axis: start[axis] + eased * delta[axis]
                    for axis in ("x", "y", "z")
                }
                stream_command_index += 1
                response = self._send_position(
                    self.position_stream_service, target
                )
                if response.status != 1:
                    raise SequenceError(
                        f"机械臂拒绝 {label} 内部插值命令 "
                        f"{stream_command_index}/{stream_command_count}"
                    )
                self._wait(period_s)

            waypoint_number = target_index + 1
            print_point(
                f"执行 {label} 显式点 {waypoint_number}/{len(targets)}",
                end,
            )
            response = self._send_position(self.position_service, end)
            if response.status != 1:
                raise SequenceError(
                    f"{label} 显式点 {waypoint_number}/{len(targets)} "
                    "未收到到位反馈"
                )
            self.current_target = dict(end)
            print(
                f"确认：{label} 显式点 "
                f"{waypoint_number}/{len(targets)} 已到位。"
            )

        self.current_target = dict(targets[-1])
        self._wait(settle_s)

    def rotate_servo(self, servo_id, angle, speed, label, settle_s=None):
        if not isinstance(servo_id, int) or isinstance(servo_id, bool) or not 1 <= servo_id <= 6:
            raise SequenceError("servo_id 必须在 [1, 6]")
        if not isinstance(speed, int) or isinstance(speed, bool) or not 1 <= speed <= 1000:
            raise SequenceError("servo_speed 必须是 [1, 1000] 内的整数")
        if not isinstance(angle, int) or isinstance(angle, bool) or not -32768 <= angle <= 32767:
            raise SequenceError("servo_angle 必须是 int16 范围内的整数")
        print(f"执行：{label}，舵机 {servo_id} -> {angle / 10.0:.1f}°")
        response = self.servo_position_service(
            servo_id=servo_id,
            target_angle=angle,
            speed=speed,
        )
        if not response.success:
            raise SequenceError(
                f"{label} 未收到到位反馈：目标 {angle}，实际 {response.actual_angle}"
            )
        self._wait(0.0 if settle_s is None else settle_s)

    def wait(self, seconds, label):
        seconds = finite_number(seconds, f"{label}.seconds", 0.0, math.inf)
        print(f"执行：{label}，等待 {seconds:.3f}s")
        self._wait(seconds)


def run_main(name, callback):
    try:
        return callback()
    except (SequenceError, KeyError, OSError, yaml.YAMLError, rospy.ROSException,
            rospy.ServiceException) as error:
        print(f"错误：{error}", file=sys.stderr)
        return 2
    except (KeyboardInterrupt, rospy.ROSInterruptException):
        print("已中断；未继续发送后续动作。", file=sys.stderr)
        return 130
