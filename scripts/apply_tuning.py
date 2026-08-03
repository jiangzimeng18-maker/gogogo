#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
apply_tuning.py — 一键将 tuning_parameters.yaml 中的调参值注入到 ROS 源 YAML 文件。

用法:
  python apply_tuning.py --dry-run              # 预览所有变更，不写文件
  python apply_tuning.py --all                  # 将所有参数的 current 值写入源文件
  python apply_tuning.py --level P0             # 仅应用 P0 级参数（current 值）
  python apply_tuning.py --level P0 --use-suggested 0  # 用 suggested[0]
  python apply_tuning.py --param settle_s --value 0.2  # 单参数修改
  python apply_tuning.py --restore              # 从 .bak 恢复所有源文件

工作流:
  1. 打开 tuning_parameters.yaml
  2. 把想调的参数的 current 值改成你想要的值
  3. 运行 python apply_tuning.py --dry-run 预览
  4. 确认无误后运行 python apply_tuning.py --all 写入

依赖: pip install pyyaml (ROS 自带)
"""

import os
import sys
import yaml
import shutil
import argparse
import fnmatch
from pathlib import Path
from datetime import datetime
from collections import OrderedDict


# ============================================================================
# 路径配置
# ============================================================================
SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent  # d:\robot_gogogo
TUNING_FILE = PROJECT_ROOT / "tuning_parameters.yaml"
SRC_ROOT = PROJECT_ROOT / "src"

# 所有会被修改的源 YAML 文件
SOURCE_FILES = {
    "navigation_route": SRC_ROOT / "restaurant_3d_clean/config/navigation_route_2026.yaml",
    "restaurant":       SRC_ROOT / "restaurant_3d_clean/config/restaurant_2026.yaml",
    "localization":     SRC_ROOT / "restaurant_3d_clean/config/localization_recovery_2026.yaml",
    "teb_planner":      SRC_ROOT / "upros_navigation/config/planner/teb_local_planner_params.yaml",
    "move_base":        SRC_ROOT / "upros_navigation/config/move_base_params.yaml",
    "costmap_common":   SRC_ROOT / "upros_navigation/config/costmap/costmap_common_params.yaml",
    "costmap_local":    SRC_ROOT / "upros_navigation/config/costmap/local_costmap_params.yaml",
    "costmap_global":   SRC_ROOT / "upros_navigation/config/costmap/global_costmap_params.yaml",
    "base_driver":      SRC_ROOT / "upros_hardware/zoo_bringup/params/base_params_with_imu_w2a.yaml",
    "tags":             SRC_ROOT / "restaurant_3d_clean/config/tags_2026.yaml",
}


# ============================================================================
# 核心映射表: tuning 参数名 → (源文件 key, 源文件内 YAML 路径)
# ============================================================================
# 格式: "tuning_parameters.yaml 中的参数路径": ("SOURCE_FILES 的 key", "源文件内的 YAML 路径")
# YAML 路径用 . 分隔嵌套层级

MAPPING = {
    # ────────────────────────────────────────────────────────────────
    # P0 — 纯等待死时间
    # ────────────────────────────────────────────────────────────────
    "timing.action_arrival.settle_s": (
        "navigation_route", "motion_control.common.action_arrival.settle_s"
    ),
    "timing.arm.arm_settle_s": (
        "restaurant", "arm_settle_s"
    ),
    "timing.arm.grip_settle_s": (
        "restaurant", "grip_settle_s"
    ),
    "timing.arm.pick_path_final_settle_s": (
        "restaurant", "pick_path_final_settle_s"
    ),
    "speed.precision_approach.rotation_settle_s": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.settle_s"
    ),
    "timing.action_arrival.localization_refresh_timeout_s": (
        "navigation_route", "motion_control.common.action_arrival.localization_refresh_timeout_s"
    ),
    "timing.action_arrival.localization_refresh_count": (
        "navigation_route", "motion_control.common.action_arrival.localization_refresh_count"
    ),
    "timing.vision.post_pulse_timeout_s": (
        "restaurant", "vision_pick_post_pulse_timeout_s"
    ),

    # ────────────────────────────────────────────────────────────────
    # P1 — 转运速度
    # ────────────────────────────────────────────────────────────────
    "teb_local_planner.max_vel_x": (
        "teb_planner", "TebLocalPlannerROS.max_vel_x"
    ),
    "teb_local_planner.dt_ref": (
        "teb_planner", "TebLocalPlannerROS.dt_ref"
    ),
    "teb_local_planner.max_vel_theta": (
        "teb_planner", "TebLocalPlannerROS.max_vel_theta"
    ),
    "teb_local_planner.acc_lim_x": (
        "teb_planner", "TebLocalPlannerROS.acc_lim_x"
    ),
    "teb_local_planner.acc_lim_theta": (
        "teb_planner", "TebLocalPlannerROS.acc_lim_theta"
    ),
    "speed.normal_navigation.approach_slowdown_distance_m": (
        "navigation_route", "motion_control.modes.normal_navigation.approach_limits.slowdown_distance_m"
    ),
    "speed.normal_navigation.approach_max_linear_mps": (
        "navigation_route", "motion_control.modes.normal_navigation.approach_limits.max_linear_speed_mps"
    ),
    "speed.normal_navigation.approach_max_reverse_mps": (
        "navigation_route", "motion_control.modes.normal_navigation.approach_limits.max_reverse_speed_mps"
    ),
    "speed.normal_navigation.approach_max_angular_rps": (
        "navigation_route", "motion_control.modes.normal_navigation.approach_limits.max_angular_speed_rps"
    ),
    "speed.normal_navigation.action_max_linear_mps": (
        "navigation_route", "motion_control.modes.normal_navigation.action_limits.max_linear_speed_mps"
    ),
    "speed.normal_navigation.action_max_reverse_mps": (
        "navigation_route", "motion_control.modes.normal_navigation.action_limits.max_reverse_speed_mps"
    ),
    "speed.normal_navigation.action_max_angular_rps": (
        "navigation_route", "motion_control.modes.normal_navigation.action_limits.max_angular_speed_rps"
    ),
    "teb_local_planner.max_vel_x_backwards": (
        "teb_planner", "TebLocalPlannerROS.max_vel_x_backwards"
    ),

    # ────────────────────────────────────────────────────────────────
    # P2 — 精密段速度
    # ────────────────────────────────────────────────────────────────
    "speed.precision_approach.rotation_max_angular_rps": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.max_angular_speed_rps"
    ),
    "speed.precision_approach.rotation_min_angular_rps": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.min_angular_speed_rps"
    ),
    "speed.precision_approach.translation_max_linear_mps": (
        "navigation_route", "motion_control.modes.precision_approach.translation.max_linear_speed_mps"
    ),
    "speed.precision_approach.translation_min_linear_mps": (
        "navigation_route", "motion_control.modes.precision_approach.translation.min_linear_speed_mps"
    ),
    "speed.precision_approach.control_frequency_hz": (
        "navigation_route", "motion_control.modes.precision_approach.control_frequency_hz"
    ),
    "speed.precision_approach.rotation_p_gain": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.proportional_gain"
    ),
    "speed.precision_approach.translation_p_gain": (
        "navigation_route", "motion_control.modes.precision_approach.translation.proportional_gain"
    ),
    "speed.precision_approach.rotation_max_accel_rps2": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.max_angular_accel_rps2"
    ),
    "speed.precision_approach.translation_max_accel_mps2": (
        "navigation_route", "motion_control.modes.precision_approach.translation.max_linear_accel_mps2"
    ),
    "speed.precision_approach.translation_heading_gain": (
        "navigation_route", "motion_control.modes.precision_approach.translation.heading_gain"
    ),
    "speed.precision_approach.translation_max_heading_correction_rps": (
        "navigation_route", "motion_control.modes.precision_approach.translation.max_heading_correction_rps"
    ),
    "speed.precision_approach.translation_heading_abort_deg": (
        "navigation_route", "motion_control.modes.precision_approach.translation.heading_abort_deg"
    ),
    "speed.precision_approach.translation_lateral_abort_m": (
        "navigation_route", "motion_control.modes.precision_approach.translation.lateral_abort_m"
    ),
    "speed.precision_approach.translation_completion_tolerance_m": (
        "navigation_route", "motion_control.modes.precision_approach.translation.completion_tolerance_m"
    ),
    "speed.precision_approach.translation_timeout_scale": (
        "navigation_route", "motion_control.modes.precision_approach.translation.timeout_scale"
    ),
    "speed.precision_approach.translation_timeout_margin_s": (
        "navigation_route", "motion_control.modes.precision_approach.translation.timeout_margin_s"
    ),

    # ────────────────────────────────────────────────────────────────
    # P3 — 容差
    # ────────────────────────────────────────────────────────────────
    "tolerances.teb.xy_goal_tolerance_m": (
        "teb_planner", "TebLocalPlannerROS.xy_goal_tolerance"
    ),
    "tolerances.teb.yaw_goal_tolerance_rad": (
        "teb_planner", "TebLocalPlannerROS.yaw_goal_tolerance"
    ),
    "speed.precision_approach.rotation_tolerance_deg": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.tolerance_deg"
    ),
    "tolerances.precision_approach.completion_tolerance_m": (
        "navigation_route", "motion_control.modes.precision_approach.translation.completion_tolerance_m"
    ),

    # ────────────────────────────────────────────────────────────────
    # P4 — 超时
    # ────────────────────────────────────────────────────────────────
    "speed.normal_navigation.goal_timeout_s": (
        "navigation_route", "motion_control.modes.normal_navigation.goal_timeout_s"
    ),
    "timing.startup.localization_timeout_s": (
        "navigation_route", "localization_timeout_s"
    ),
    "timing.startup.startup_timeout_s": (
        "navigation_route", "startup_timeout_s"
    ),
    "timing.startup.map_timeout_s": (
        "navigation_route", "map_timeout_s"
    ),
    "timing.vision.alignment_timeout_s": (
        "restaurant", "vision_pick_alignment_timeout_s"
    ),
    "timing.vision.tag_timeout_s": (
        "restaurant", "tag_timeout_s"
    ),
    "timing.vision.final_verification_timeout_s": (
        "restaurant", "vision_pick_final_verification_timeout_s"
    ),
    "speed.precision_approach.rotation_timeout_s": (
        "navigation_route", "motion_control.modes.precision_approach.rotation.timeout_s"
    ),
    "timing.arm.arm_service_timeout_s": (
        "restaurant", "arm_service_timeout_s"
    ),
    "timing.vision.handoff_timeout_s": (
        "restaurant", "vision_pick_handoff_timeout_s"
    ),
    "timing.startup.localization_stale_timeout_s": (
        "navigation_route", "localization_stale_timeout_s"
    ),

    # ────────────────────────────────────────────────────────────────
    # P5 — 恢复策略
    # ────────────────────────────────────────────────────────────────
    "localization_recovery.stall.timeout_s": (
        "localization", "localization_recovery.stall_timeout_s"
    ),
    "move_base.controller_patience": (
        "move_base", "controller_patience"
    ),
    "move_base.planner_patience": (
        "move_base", "planner_patience"
    ),
    "failure_strategy.same_goal_retries": (
        "navigation_route", "motion_control.common.failure_recovery.same_goal_retries"
    ),
    "speed.failure_recovery.refresh_timeout_s": (
        "navigation_route", "motion_control.common.failure_recovery.refresh_timeout_s"
    ),
    "failure_recovery.backoff_distance_m": (
        "navigation_route", "motion_control.common.failure_recovery.backoff_distance_m"
    ),
    "failure_recovery.backoff_speed_mps": (
        "navigation_route", "motion_control.common.failure_recovery.backoff_speed_mps"
    ),
    "localization_recovery.wheel_stop.stop_timeout_s": (
        "localization", "localization_recovery.wheel_stop_timeout_s"
    ),
    "localization_recovery.wheel_stop.recovery_retry_wait_s": (
        "localization", "localization_recovery.recovery_retry_wait_s"
    ),
    "localization_recovery.stall.progress_m": (
        "localization", "localization_recovery.stall_progress_m"
    ),
    "localization_recovery.stall.progress_deg": (
        "localization", "localization_recovery.stall_progress_deg"
    ),
    "move_base.oscillation_timeout": (
        "move_base", "oscillation_timeout"
    ),
    "move_base.oscillation_distance": (
        "move_base", "oscillation_distance"
    ),
    "failure_strategy.backtrack_cycles": (
        "navigation_route", "motion_control.common.failure_recovery.backtrack_cycles"
    ),
    "failure_strategy.max_backtrack_points": (
        "navigation_route", "motion_control.common.failure_recovery.max_backtrack_points"
    ),
    "failure_strategy.same_point_retries": (
        "navigation_route", "motion_control.common.action_arrival.same_point_retries"
    ),
    "move_base.max_planning_retries": (
        "move_base", "max_planning_retries"
    ),

    # ────────────────────────────────────────────────────────────────
    # P6 — 视觉对准加速
    # ────────────────────────────────────────────────────────────────
    "speed.vision_alignment.max_linear_mps": (
        "restaurant", "max_align_linear_mps"
    ),
    "speed.vision_alignment.max_angular_rps": (
        "restaurant", "max_align_angular_rps"
    ),
    "speed.vision_alignment.min_linear_mps": (
        "restaurant", "min_align_linear_mps"
    ),
    "speed.vision_alignment.min_angular_rps": (
        "restaurant", "min_align_angular_rps"
    ),
    "speed.vision_alignment.distance_gain": (
        "restaurant", "tag_distance_gain"
    ),
    "speed.vision_alignment.heading_gain": (
        "restaurant", "tag_heading_gain"
    ),
    "timing.vision.measurement_frames": (
        "restaurant", "vision_pick_measurement_frames"
    ),
    "timing.vision.tag_batch_max_gap_s": (
        "restaurant", "vision_pick_tag_batch_max_gap_s"
    ),
    "timing.vision_pulse.post_pulse_frames": (
        "restaurant", "vision_pick_post_pulse_frames"
    ),
    "timing.vision_coarse.linear_pulse_max_s": (
        "restaurant", "vision_pick_coarse_linear_pulse_max_s"
    ),
    "timing.vision_coarse.angular_pulse_max_s": (
        "restaurant", "vision_pick_coarse_angular_pulse_max_s"
    ),
    "timing.vision_coarse.lateral_threshold_m": (
        "restaurant", "vision_pick_coarse_lateral_threshold_m"
    ),
    "timing.vision_coarse.distance_threshold_m": (
        "restaurant", "vision_pick_coarse_distance_threshold_m"
    ),
    "timing.vision_pulse.angular_pulse_min_s": (
        "restaurant", "vision_pick_angular_pulse_min_s"
    ),
    "timing.vision_pulse.linear_pulse_min_s": (
        "restaurant", "vision_pick_linear_pulse_min_s"
    ),
    "timing.vision_pulse.linear_pulse_max_s": (
        "restaurant", "vision_pick_linear_pulse_max_s"
    ),
    "timing.vision_pulse.angular_pulse_max_s": (
        "restaurant", "vision_pick_angular_pulse_max_s"
    ),
    "timing.vision.tag_max_age_s": (
        "restaurant", "tag_max_age_s"
    ),
    "tolerances.vision_alignment.tag_lateral_tolerance_m": (
        "restaurant", "tag_lateral_tolerance_m"
    ),
    "tolerances.vision_alignment.tag_distance_tolerance_m": (
        "restaurant", "tag_distance_tolerance_m"
    ),

    # ────────────────────────────────────────────────────────────────
    # P7 — 撤退与垃圾桶
    # ────────────────────────────────────────────────────────────────
    "speed.post_action.retreat_speed_mps": (
        "restaurant", "post_action_retreat_speed_mps"
    ),
    "speed.trash_bin.approach_speed_mps": (
        "restaurant", "trash_bin_drop_region.approach_speed_mps"
    ),
    "timing.post_action_sensor.post_action_sensor_timeout_s": (
        "restaurant", "post_action_sensor_timeout_s"
    ),
    "speed.post_action.retreat_completion_tolerance_m": (
        "restaurant", "protected_reverse_completion_tolerance_m"
    ),
    "speed.post_action.retreat_timeout_margin_s": (
        "restaurant", "protected_reverse_timeout_margin_s"
    ),
    "speed.trash_bin.yaw_tolerance_deg": (
        "restaurant", "trash_bin_drop_region.yaw_tolerance_deg"
    ),
    "speed.trash_bin.timeout_margin_s": (
        "restaurant", "trash_bin_drop_region.timeout_margin_s"
    ),

    # ────────────────────────────────────────────────────────────────
    # 补充 — costmap / 安全 / 底盘
    # ────────────────────────────────────────────────────────────────
    "costmap.common.robot_radius": (
        "costmap_common", "robot_radius"
    ),
    "costmap.common.inflation_radius": (
        "costmap_common", "inflation_layer.inflation_radius"
    ),
    "costmap.common.obstacle_range": (
        "costmap_common", "obstacle_layer.obstacle_range"
    ),
    "costmap.common.raytrace_range": (
        "costmap_common", "obstacle_layer.raytrace_range"
    ),
    "costmap.local.update_frequency": (
        "costmap_local", "update_frequency"
    ),
    "costmap.local.publish_frequency": (
        "costmap_local", "publish_frequency"
    ),
    "costmap.local.width": (
        "costmap_local", "width"
    ),
    "costmap.local.height": (
        "costmap_local", "height"
    ),
    "costmap.local.resolution": (
        "costmap_local", "resolution"
    ),
    "costmap.global.update_frequency": (
        "costmap_global", "update_frequency"
    ),
    "costmap.global.resolution": (
        "costmap_global", "resolution"
    ),
    "costmap.teb.min_obstacle_dist": (
        "teb_planner", "TebLocalPlannerROS.min_obstacle_dist"
    ),
    "costmap.teb.inflation_dist": (
        "teb_planner", "TebLocalPlannerROS.inflation_dist"
    ),
    "costmap.teb.obstacle_poses_affected": (
        "teb_planner", "TebLocalPlannerROS.obstacle_poses_affected"
    ),
    "costmap.navigation.occupied_threshold": (
        "navigation_route", "occupied_threshold"
    ),
    "costmap.navigation.footprint_radius_m": (
        "navigation_route", "footprint_radius_m"
    ),
    "costmap.navigation.footprint_safety_margin_m": (
        "navigation_route", "footprint_safety_margin_m"
    ),
    "costmap.navigation.local_costmap_collision_threshold": (
        "restaurant", "local_costmap_collision_threshold"
    ),
    "costmap.navigation.local_costmap_stale_timeout_s": (
        "restaurant", "local_costmap_stale_timeout_s"
    ),
    "move_base.controller_frequency": (
        "move_base", "controller_frequency"
    ),
    "move_base.planner_frequency": (
        "move_base", "planner_frequency"
    ),
    "move_base.conservative_reset_dist": (
        "move_base", "conservative_reset_dist"
    ),
    "move_base.recovery_reset_distance": (
        "move_base", "recovery_behavior_1.reset_distance"
    ),
    "base_driver.cmd_vel_timeout_s": (
        "base_driver", "cmd_vel_timeout_s"
    ),
    "safety.scan_stale_timeout_s": (
        "navigation_route", "motion_control.modes.precision_approach.safety.scan_stale_timeout_s"
    ),
    "safety.odom_stale_timeout_s": (
        "navigation_route", "motion_control.modes.precision_approach.safety.odom_stale_timeout_s"
    ),
    "safety.extra_clearance_m": (
        "navigation_route", "motion_control.modes.precision_approach.safety.extra_clearance_m"
    ),
    "safety.forward_lookahead_time_s": (
        "navigation_route", "motion_control.modes.precision_approach.safety.forward_lookahead_time_s"
    ),
    "safety.forward_lookahead_min_m": (
        "navigation_route", "motion_control.modes.precision_approach.safety.forward_lookahead_min_m"
    ),
    "safety.scan_range_m": (
        "navigation_route", "motion_control.modes.precision_approach.safety.scan_range_m"
    ),
    "safety.minimum_valid_scan_points": (
        "navigation_route", "motion_control.modes.precision_approach.safety.minimum_valid_scan_points"
    ),
    "safety.static_path_step_m": (
        "navigation_route", "motion_control.modes.precision_approach.safety.static_path_step_m"
    ),
    "apriltag.tag_threads": (
        "tags", "tag_threads"
    ),
    "apriltag.tag_decimate": (
        "tags", "tag_decimate"
    ),

    # ────────────────────────────────────────────────────────────────
    # 补充 — 视觉安全
    # ────────────────────────────────────────────────────────────────
    "safety.vision.scan_stale_timeout_s": (
        "restaurant", "vision_pick_scan_stale_timeout_s"
    ),
    "safety.vision.odom_stale_timeout_s": (
        "restaurant", "vision_pick_odom_stale_timeout_s"
    ),
    "safety.vision.robot_radius_m": (
        "restaurant", "vision_pick_robot_radius_m"
    ),
    "safety.vision.safety_margin_m": (
        "restaurant", "vision_pick_safety_margin_m"
    ),
    "speed.vision_alignment.max_cumulative_yaw_rad": (
        "restaurant", "tag_max_alignment_yaw_rad"
    ),
    "speed.vision_alignment.max_cumulative_translation_m": (
        "restaurant", "vision_pick_max_translation_m"
    ),
    "speed.vision_alignment.max_cumulative_yaw_deg": (
        "restaurant", "vision_pick_max_yaw_deg"
    ),
}


# ============================================================================
# 优先级分组 — 参数名 → 属于哪个 P 级
# ============================================================================
PRIORITY_GROUPS = {
    "P0": [
        "timing.action_arrival.settle_s",
        "timing.arm.arm_settle_s",
        "timing.arm.grip_settle_s",
        "timing.arm.pick_path_final_settle_s",
        "speed.precision_approach.rotation_settle_s",
        "timing.action_arrival.localization_refresh_timeout_s",
        "timing.action_arrival.localization_refresh_count",
        "timing.vision.post_pulse_timeout_s",
    ],
    "P1": [
        "teb_local_planner.max_vel_x",
        "teb_local_planner.dt_ref",
        "teb_local_planner.max_vel_theta",
        "teb_local_planner.acc_lim_x",
        "teb_local_planner.acc_lim_theta",
        "speed.normal_navigation.approach_slowdown_distance_m",
        "speed.normal_navigation.approach_max_linear_mps",
        "speed.normal_navigation.approach_max_reverse_mps",
        "speed.normal_navigation.approach_max_angular_rps",
        "speed.normal_navigation.action_max_linear_mps",
        "speed.normal_navigation.action_max_reverse_mps",
        "speed.normal_navigation.action_max_angular_rps",
        "teb_local_planner.max_vel_x_backwards",
    ],
    "P2": [
        "speed.precision_approach.rotation_max_angular_rps",
        "speed.precision_approach.rotation_min_angular_rps",
        "speed.precision_approach.translation_max_linear_mps",
        "speed.precision_approach.translation_min_linear_mps",
        "speed.precision_approach.control_frequency_hz",
        "speed.precision_approach.rotation_p_gain",
        "speed.precision_approach.translation_p_gain",
        "speed.precision_approach.rotation_max_accel_rps2",
        "speed.precision_approach.translation_max_accel_mps2",
        "speed.precision_approach.translation_heading_gain",
        "speed.precision_approach.translation_max_heading_correction_rps",
    ],
    "P3": [
        "tolerances.teb.xy_goal_tolerance_m",
        "tolerances.teb.yaw_goal_tolerance_rad",
        "speed.precision_approach.rotation_tolerance_deg",
        "tolerances.precision_approach.completion_tolerance_m",
    ],
    "P4": [
        "speed.normal_navigation.goal_timeout_s",
        "timing.startup.localization_timeout_s",
        "timing.startup.startup_timeout_s",
        "timing.startup.map_timeout_s",
        "timing.vision.alignment_timeout_s",
        "timing.vision.tag_timeout_s",
        "timing.vision.final_verification_timeout_s",
        "speed.precision_approach.rotation_timeout_s",
        "timing.arm.arm_service_timeout_s",
        "timing.vision.handoff_timeout_s",
    ],
    "P5": [
        "localization_recovery.stall.timeout_s",
        "move_base.controller_patience",
        "move_base.planner_patience",
        "failure_strategy.same_goal_retries",
        "speed.failure_recovery.refresh_timeout_s",
        "failure_recovery.backoff_distance_m",
        "failure_recovery.backoff_speed_mps",
        "localization_recovery.wheel_stop.stop_timeout_s",
        "localization_recovery.wheel_stop.recovery_retry_wait_s",
        "move_base.oscillation_timeout",
        "move_base.oscillation_distance",
    ],
    "P6": [
        "speed.vision_alignment.max_linear_mps",
        "speed.vision_alignment.max_angular_rps",
        "speed.vision_alignment.min_linear_mps",
        "speed.vision_alignment.min_angular_rps",
        "speed.vision_alignment.distance_gain",
        "speed.vision_alignment.heading_gain",
        "timing.vision.measurement_frames",
        "timing.vision.tag_batch_max_gap_s",
        "timing.vision_pulse.post_pulse_frames",
        "timing.vision_coarse.linear_pulse_max_s",
        "timing.vision_coarse.angular_pulse_max_s",
    ],
    "P7": [
        "speed.post_action.retreat_speed_mps",
        "speed.trash_bin.approach_speed_mps",
        "timing.post_action_sensor.post_action_sensor_timeout_s",
    ],
}


# ============================================================================
# YAML 工具函数
# ============================================================================

def load_yaml(filepath):
    """读取 YAML 文件，返回 (data, raw_text)。"""
    with open(filepath, "r", encoding="utf-8") as f:
        raw = f.read()
    data = yaml.safe_load(raw)
    if data is None:
        data = {}
    return data, raw


def save_yaml(filepath, data):
    """用 pyyaml 写回文件，尽量保持可读格式。"""
    with open(filepath, "w", encoding="utf-8") as f:
        yaml.safe_dump(
            data, f,
            default_flow_style=False,
            allow_unicode=True,
            sort_keys=False,
            width=120,
        )


def navigate_get(data, path):
    """沿 . 分隔的路径读取嵌套 dict 中的值。"""
    parts = path.split(".")
    cur = data
    for p in parts:
        if isinstance(cur, dict):
            if p not in cur:
                raise KeyError(f"路径 '{path}' 不存在: 缺少键 '{p}'")
            cur = cur[p]
        else:
            raise TypeError(f"路径 '{path}': '{p}' 不是 dict")
    return cur


def navigate_set(data, path, value):
    """沿 . 分隔的路径在嵌套 dict 中设置值（中间节点自动创建）。"""
    parts = path.split(".")
    cur = data
    for i, p in enumerate(parts[:-1]):
        if isinstance(cur, dict):
            if p not in cur:
                cur[p] = {}
            cur = cur[p]
        else:
            raise TypeError(f"路径 '{path}': '{p}' 不是 dict")
    last = parts[-1]
    if isinstance(cur, dict):
        cur[last] = value
    else:
        raise TypeError(f"路径 '{path}': 无法设置 '{last}'")
    return data


def backup_file(filepath):
    """创建 .bak 备份。"""
    bak = Path(str(filepath) + ".bak")
    if not bak.exists():
        shutil.copy2(filepath, bak)
        return bak
    return None


def restore_backup(filepath):
    """从 .bak 恢复。"""
    bak = Path(str(filepath) + ".bak")
    if bak.exists():
        shutil.copy2(bak, filepath)
        return True
    return False


# ============================================================================
# 参数读取
# ============================================================================

def _section_level(section_name):
    """从 YAML 段落名提取优先级 (如 p0_dead_wait_times → P0)。"""
    import re
    m = re.match(r"p(\d)", section_name, re.IGNORECASE)
    return f"P{m.group(1)}" if m else section_name


def parse_tuning_yaml(filepath):
    """
    从 tuning_parameters.yaml 的 P0-P8 区域提取参数列表。
    返回 {param_name: {"current": ..., "suggested": [...], "level": "P0"}}。
    """
    with open(filepath, "r", encoding="utf-8") as f:
        doc = yaml.safe_load(f)

    if doc is None:
        return {}

    params = {}
    for section_name, section_data in doc.items():
        # P0~P8 区域是 list
        if isinstance(section_data, list):
            for entry in section_data:
                if isinstance(entry, dict) and "name" in entry:
                    # 至少要有 current 或 suggested 之一
                    if "current" not in entry and "suggested" not in entry:
                        continue
                    name = entry["name"]
                    params[name] = {
                        "current": entry.get("current"),
                        "suggested": entry.get("suggested"),
                        "risk": entry.get("risk"),
                        "level": _section_level(section_name),
                        "section": section_name,
                    }
    return params


# ============================================================================
# 核心操作
# ============================================================================

def apply_param(param_name, value, dry_run=False):
    """将单个参数的值写入对应源 YAML 文件。"""
    if param_name not in MAPPING:
        return {"status": "skip", "reason": f"未在映射表中找到 '{param_name}'"}

    src_key, yaml_path = MAPPING[param_name]
    src_path = SOURCE_FILES[src_key]

    if not src_path.exists():
        return {"status": "error", "reason": f"源文件不存在: {src_path}"}

    # 读源文件
    data, raw = load_yaml(src_path)

    # 读旧值
    try:
        old_value = navigate_get(data, yaml_path)
    except (KeyError, TypeError) as e:
        return {"status": "error", "reason": str(e)}

    if old_value == value:
        return {"status": "unchanged", "old": old_value, "new": value,
                "file": str(src_path), "path": yaml_path}

    if dry_run:
        return {"status": "will_change", "old": old_value, "new": value,
                "file": str(src_path), "path": yaml_path}

    # 备份
    backup_file(src_path)

    # 修改 + 写回
    navigate_set(data, yaml_path, value)
    save_yaml(src_path, data)

    return {"status": "applied", "old": old_value, "new": value,
            "file": str(src_path), "path": yaml_path}


def apply_from_tuning(tuning_path, level=None, use_suggested=None, dry_run=False):
    """
    从 tuning_parameters.yaml 读取参数并应用。
    - level: 只应用指定 P 级 (P0, P1, ...)
    - use_suggested: 若为整数 N，使用 suggested[N] 而非 current 值
    （默认用 current，即用户直接在 YAML 里改 current 为目标值）
    """
    tuning_params = parse_tuning_yaml(tuning_path)
    results = []

    for param_name, info in tuning_params.items():
        # 过滤优先级
        if level is not None:
            lvl = info.get("level", "")
            if lvl != level:
                continue

        # 取目标值：默认用 current（用户直接改），也可用 suggested
        if use_suggested is not None:
            suggested = info.get("suggested", [])
            if not suggested:
                results.append({"param": param_name, "status": "skip",
                                "reason": "无 suggested 值"})
                continue
            if use_suggested >= len(suggested):
                results.append({"param": param_name, "status": "skip",
                                "reason": f"suggested 只有 {len(suggested)} 个值"})
                continue
            value = suggested[use_suggested]
        else:
            current = info.get("current")
            if current is None:
                results.append({"param": param_name, "status": "skip",
                                "reason": "无 current 值，请填写 current 或使用 --use-suggested"})
                continue
            value = current

        r = apply_param(param_name, value, dry_run=dry_run)
        r["param"] = param_name
        results.append(r)

    return results


def apply_single(param_name, value, dry_run=False):
    """应用单个参数。"""
    r = apply_param(param_name, value, dry_run=dry_run)
    r["param"] = param_name
    return [r]


def apply_preset(preset_name, dry_run=False):
    """
    应用预设方案。
    preset_name 可以是 experiment_plan 中的 round_1, round_2, ... 或者 'all_p0', 'all_p1' 等。
    """
    # 从 tuning_parameters.yaml 读取 experiment_plan
    with open(TUNING_FILE, "r", encoding="utf-8") as f:
        doc = yaml.safe_load(f)

    plan = doc.get("experiment_plan", {})
    if preset_name not in plan:
        return [], f"预设 '{preset_name}' 不存在。可用: {list(plan.keys())}"

    round_data = plan[preset_name]
    changes = round_data.get("changes", [])
    results = []

    for change in changes:
        # 格式: "path.to.param: old → new"
        # 解析: 取 param 路径和 new 值
        parts = change.split(":")
        if len(parts) < 2:
            continue
        param_path = parts[0].strip()
        value_str = parts[1].strip()
        # 从 "0.5 → 0.2" 中提取 new 值
        if "→" in value_str:
            value_str = value_str.split("→")[-1].strip()
        try:
            value = float(value_str)
        except ValueError:
            value = int(value_str) if value_str.isdigit() else value_str

        r = apply_param(param_path, value, dry_run=dry_run)
        r["param"] = param_path
        r["preset"] = preset_name
        results.append(r)

    return results, None


def restore_all():
    """恢复所有源文件的 .bak 备份。"""
    results = []
    for key, path in SOURCE_FILES.items():
        if restore_backup(path):
            results.append(f"✓ 恢复: {path}")
        else:
            bak = Path(str(path) + ".bak")
            if bak.exists():
                results.append(f"  已恢复: {path}")
            else:
                results.append(f"  (无备份): {path}")
    return results


# ============================================================================
# 报告输出
# ============================================================================

def print_results(results, dry_run=False):
    """格式化打印结果。"""
    if not results:
        print("没有需要应用的参数。")
        return

    applied = [r for r in results if r.get("status") == "applied"]
    will_change = [r for r in results if r.get("status") == "will_change"]
    unchanged = [r for r in results if r.get("status") == "unchanged"]
    skipped = [r for r in results if r.get("status") == "skip"]
    errors = [r for r in results if r.get("status") == "error"]

    action = "将修改" if dry_run else "已应用"

    for r in applied + will_change:
        print(f"  [{action}] {r['param']}")
        print(f"           {r['old']} → {r['new']}")
        print(f"           📄 {r.get('file', '?')}  →  {r.get('path', '?')}")
        print()

    for r in unchanged:
        print(f"  [不变] {r['param']}: 已是 {r['new']}")
        print()

    for r in skipped:
        print(f"  [跳过] {r['param']}: {r.get('reason', '?')}")
        print()

    for r in errors:
        print(f"  [错误] {r['param']}: {r.get('reason', '?')}")
        print()

    print(f"{'='*60}")
    total = len(results)
    n_applied = len(applied) + len(will_change)
    n_unchanged = len(unchanged)
    n_skipped = len(skipped)
    n_errors = len(errors)

    if dry_run:
        print(f"🔍 预览: {n_applied} 项将被修改, {n_unchanged} 项不变, "
              f"{n_skipped} 项跳过, {n_errors} 项错误")
    else:
        print(f"✅ 应用完毕: {n_applied} 项已修改, {n_unchanged} 项不变, "
              f"{n_skipped} 项跳过, {n_errors} 项错误")
        if n_applied > 0:
            print(f"💾 已自动创建 .bak 备份文件，可使用 --restore 恢复")


# ============================================================================
# CLI
# ============================================================================

def main():
    parser = argparse.ArgumentParser(
        description="一键将 tuning_parameters.yaml 的调参值注入 ROS 源 YAML 文件",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例:
  %(prog)s --dry-run                  # 预览所有变更
  %(prog)s --all                       # 将所有参数的 current 值写入源文件
  %(prog)s --level P0                  # 仅应用 P0 级参数的 current 值
  %(prog)s --level P0 --use-suggested 0  # 应用 P0 的 suggested[0]
  %(prog)s --preset round_1            # 应用预设实验方案 round_1
  %(prog)s --param settle_s --value 0.2  # 模糊匹配单个参数
  %(prog)s --restore                   # 从 .bak 恢复所有源文件
  %(prog)s --list                       # 列出所有可管参数及当前值
        """,
    )

    parser.add_argument("--dry-run", action="store_true",
                        help="仅预览，不修改任何文件")
    parser.add_argument("--all", action="store_true",
                        help="应用所有参数的第一个建议值")
    parser.add_argument("--level", type=str, choices=[f"P{i}" for i in range(9)],
                        help="仅应用指定优先级 (P0~P8)")
    parser.add_argument("--use-suggested", type=int, default=None, metavar="N",
                        help="使用 suggested[N] 而非 current 作为目标值 (默认直接用 current)")
    parser.add_argument("--preset", type=str,
                        help="应用 experiment_plan 中的预设方案 (round_1 ~ round_5)")
    parser.add_argument("--param", type=str,
                        help="单个参数名 (模糊匹配, 如 'settle_s' 或完整路径)")
    parser.add_argument("--value", type=float,
                        help="配合 --param 使用的目标值")
    parser.add_argument("--restore", action="store_true",
                        help="从 .bak 备份恢复所有源文件")
    parser.add_argument("--list", action="store_true",
                        help="列出 MAPPING 中所有参数及其当前值")

    args = parser.parse_args()

    # 检查 tuning 文件
    if not TUNING_FILE.exists() and not args.restore and not args.list:
        print(f"❌ 找不到 tuning_parameters.yaml: {TUNING_FILE}")
        sys.exit(1)

    # ── 恢复模式 ──
    if args.restore:
        print("🔄 从 .bak 恢复所有源文件...\n")
        results = restore_all()
        for r in results:
            print(r)
        return

    # ── 列表模式 ──
    if args.list:
        print(f"{'参数路径':<55} {'当前值':<10} 源文件")
        print("-" * 90)
        for param_name, (src_key, yaml_path) in sorted(MAPPING.items()):
            src_path = SOURCE_FILES[src_key]
            if src_path.exists():
                try:
                    data, _ = load_yaml(src_path)
                    val = navigate_get(data, yaml_path)
                    val_str = str(val)
                except Exception:
                    val_str = "?"
            else:
                val_str = "文件不存在"
            print(f"{param_name:<55} {val_str:<10} {src_key}/{yaml_path}")
        print(f"\n共 {len(MAPPING)} 个可管理参数")
        return

    # ── 应用模式 ──
    print(f"{'🔍 预览' if args.dry_run else '🚀 应用'} 调参...\n")

    if args.preset:
        results, err = apply_preset(args.preset, dry_run=args.dry_run)
        if err:
            print(f"❌ {err}")
            sys.exit(1)
    elif args.param:
        # 模糊匹配
        matches = [k for k in MAPPING if args.param in k]
        if not matches:
            print(f"❌ 找不到匹配 '{args.param}' 的参数")
            print(f"   可用参数示例: {list(MAPPING.keys())[:5]}...")
            sys.exit(1)
        if len(matches) > 1:
            print(f"🔍 匹配到 {len(matches)} 个参数: {matches}")
            if args.value is None:
                print("   使用 --value 指定目标值")
                sys.exit(1)
        results = []
        for m in matches:
            val = args.value if args.value is not None else None
            if val is None:
                # 尝试从 tuning YAML 读取 suggested
                tuning_params = parse_tuning_yaml(TUNING_FILE)
                if m in tuning_params and tuning_params[m].get("current") is not None:
                    val = tuning_params[m]["current"]
                else:
                    print(f"❌ 参数 '{m}' 需要 --value")
                    sys.exit(1)
            results.extend(apply_single(m, val, dry_run=args.dry_run))
    elif args.level:
        results = apply_from_tuning(TUNING_FILE, level=args.level,
                                    use_suggested=args.use_suggested,
                                    dry_run=args.dry_run)
    elif args.all:
        results = apply_from_tuning(TUNING_FILE,
                                    use_suggested=args.use_suggested,
                                    dry_run=args.dry_run)
    else:
        parser.print_help()
        print("\n💡 提示: 使用 --dry-run 预览，--all 应用全部，--level P0 按优先级应用")
        sys.exit(0)

    print_results(results, dry_run=args.dry_run)

    if args.dry_run:
        print("\n💡 移除 --dry-run 即可实际写入。")


if __name__ == "__main__":
    main()
