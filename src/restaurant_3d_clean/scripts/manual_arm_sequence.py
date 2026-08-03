#!/usr/bin/env python3
"""按名称预览或执行任意 YAML 机械臂动作表。"""

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from arm_sequence_common import (  # noqa: E402
    ArmController,
    SequenceError,
    arm_sequence_names,
    execute_action_path,
    load_arm_sequence,
    load_config,
    print_action_path,
    require_execution_enabled,
    require_ros_master,
    rospy,
    run_main,
    timing_from_task_config,
)


def parse_args():
    parser = argparse.ArgumentParser(
        description="像调导航点一样，按名称预览或执行任意机械臂动作表"
    )
    parser.add_argument("sequence", nargs="?", help="arm_sequences 下的任意名称")
    parser.add_argument("--config", help="YAML 配置路径；默认使用赛项包配置")
    parser.add_argument(
        "--target",
        help="选择动作中 targets 下的任意键，例如 cup1 或 cup2",
    )
    parser.add_argument("--list", action="store_true", help="列出全部动作表名称")
    parser.add_argument(
        "--execute", action="store_true", help="真实执行；省略时只解析并打印"
    )
    return parser.parse_args()


def program():
    args = parse_args()
    config, config_path = load_config(args.config)
    names = arm_sequence_names(config)
    if args.list:
        print(f"配置：{config_path}")
        for name in names:
            print(name)
        return 0
    if not args.sequence:
        raise SequenceError("请填写动作表名称，或使用 --list 查看")
    sequence = load_arm_sequence(config, args.sequence, selector=args.target)
    timing = timing_from_task_config(config)
    print(f"配置：{config_path}")
    print(f"机械臂动作表：{args.sequence}")
    if args.target:
        print(f"目标选择键：{args.target}")
    print_action_path(sequence, args.sequence, timing)
    if not require_execution_enabled(args.execute):
        return 0

    require_ros_master()
    rospy.init_node("manual_arm_sequence", anonymous=False)
    arm = ArmController(timing)
    arm.preflight(sequence)
    execute_action_path(arm, sequence)
    print(f"动作表 {args.sequence} 执行完成。")
    return 0


if __name__ == "__main__":
    sys.exit(run_main("manual_arm_sequence", program))
