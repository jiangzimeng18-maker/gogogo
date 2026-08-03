#!/usr/bin/env python3
"""检查赛项源码资产是否完整并由 Git 跟踪。"""

import copy
import math
import os
import pathlib
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import yaml

WORKSPACE = pathlib.Path(__file__).resolve().parents[2]
REPOSITORY = WORKSPACE.parent
ENTRY_SCRIPT_DIRECTORY = WORKSPACE / "scripts"
INTERNAL_SCRIPT_DIRECTORY = ENTRY_SCRIPT_DIRECTORY / "internal"
MAP_DIRECTORY = WORKSPACE / "src" / "upros_navigation" / "maps"
PACKAGE_SCRIPT_DIRECTORY = WORKSPACE / "src" / "restaurant_3d_clean" / "scripts"
PACKAGE_DOC_DIRECTORY = WORKSPACE / "src" / "restaurant_3d_clean" / "docs"
ALIGNMENT_CONFIG = WORKSPACE / "src" / "restaurant_3d_clean" / "config" / "field_frame_alignment.yaml"
MANUAL_MAP_CONFIG = (WORKSPACE / "src" / "restaurant_3d_clean" / "config" /
                     "manual_field_map_2026.yaml")
MANUAL_MAP_GENERATOR = (WORKSPACE / "src" / "restaurant_3d_clean" / "scripts" /
                        "generate_manual_field_map.py")
COSTMAP_CONFIG = WORKSPACE / "src" / "upros_navigation" / "config" / "costmap" / "costmap_common_params.yaml"
LOCAL_COSTMAP_CONFIG = (WORKSPACE / "src" / "upros_navigation" / "config" /
                        "costmap" / "local_costmap_params.yaml")
GLOBAL_COSTMAP_CONFIG = (WORKSPACE / "src" / "upros_navigation" / "config" /
                         "costmap" / "global_costmap_params.yaml")
TEB_CONFIG = WORKSPACE / "src" / "upros_navigation" / "config" / "planner" / "teb_local_planner_params.yaml"
ROUTE_CONFIG = WORKSPACE / "src" / "restaurant_3d_clean" / "config" / "navigation_route_2026.yaml"
TASK_CONFIG = WORKSPACE / "src" / "restaurant_3d_clean" / "config" / "restaurant_2026.yaml"
TRASH_DROP_REGION_HEADER = (WORKSPACE / "src" / "restaurant_3d_clean" /
                            "include" / "restaurant_3d_clean" /
                            "trash_drop_region.hpp")
LOCALIZATION_RECOVERY_CONFIG = (WORKSPACE / "src" / "restaurant_3d_clean" /
                                "config" / "localization_recovery_2026.yaml")
ARM_SEQUENCE_COMMON = (PACKAGE_SCRIPT_DIRECTORY / "arm_sequence_common.py")
MANUAL_ARM_SCRIPT = (PACKAGE_SCRIPT_DIRECTORY / "manual_arm_sequence.py")
MANUAL_ARM_DOCUMENTS = (
    PACKAGE_DOC_DIRECTORY / "README.md",
    PACKAGE_DOC_DIRECTORY / "OPERATION_GUIDE.md",
    PACKAGE_DOC_DIRECTORY / "视觉二维码测距标定.md",
)
FULL_TASK_LAUNCH = WORKSPACE / "src" / "restaurant_3d_clean" / "launch" / "restaurant_2026.launch"
PACKAGE_CMAKE = WORKSPACE / "src" / "restaurant_3d_clean" / "CMakeLists.txt"
FULL_TASK_RVIZ = (WORKSPACE / "src" / "restaurant_3d_clean" / "rviz" /
                  "restaurant_full.rviz")
TAG_RVIZ_SCRIPT = (PACKAGE_SCRIPT_DIRECTORY /
                   "restaurant_tag_rviz_publisher.py")
ROUTE_MARKER_SCRIPT = (PACKAGE_SCRIPT_DIRECTORY /
                       "restaurant_route_marker_publisher.py")
NAVIGATION_LAUNCH = WORKSPACE / "src" / "restaurant_3d_clean" / "launch" / "restaurant_navigation_only.launch"
NAVIGATION_CALIBRATION_LAUNCH = (WORKSPACE / "src" / "restaurant_3d_clean" /
                                 "launch" / "navigation_calibration.launch")
NAVIGATION_CALIBRATION_SCRIPT = INTERNAL_SCRIPT_DIRECTORY / "calibrate_field.sh"
NAVIGATION_STACK_LAUNCH = (WORKSPACE / "src" / "upros_navigation" / "launch" /
                           "navigation.launch")
AMCL_LAUNCH = (WORKSPACE / "src" / "upros_navigation" / "launch" /
               "include" / "amcl.launch.xml")
RUN_LOGGING_CONFIG = (WORKSPACE / "src" / "restaurant_3d_clean" / "config" /
                      "run_logging_2026.yaml")
RUN_LOGGER_SCRIPT = (WORKSPACE / "src" / "restaurant_3d_clean" / "scripts" /
                     "restaurant_run_logger.py")
SEGMENT_TEST_CONFIG = (WORKSPACE / "src" / "restaurant_3d_clean" / "config" /
                       "segment_test_5_3_6_1.yaml")
SEGMENT_TEST_LOGGER = (WORKSPACE / "src" / "restaurant_3d_clean" / "scripts" /
                       "segment_test_logger.py")
RUN_SCRIPT = ENTRY_SCRIPT_DIRECTORY / "run.sh"
FLASH_SCRIPT = ENTRY_SCRIPT_DIRECTORY / "flash_robot.bat"
DEPLOY_SCRIPT = INTERNAL_SCRIPT_DIRECTORY / "deploy_workspace.ps1"
STOP_SCRIPT = INTERNAL_SCRIPT_DIRECTORY / "stop_run.sh"
W2A_URDF = WORKSPACE / "src" / "upros_hardware" / "zoo_description" / "urdf" / "w2a.urdf"
W2A_BRINGUP = WORKSPACE / "src" / "upros_bringup" / "launch" / "bringup_w2a.launch"
BASE_DRIVER_SOURCE = (WORKSPACE / "src" / "upros_hardware" / "zoo_bringup" /
                      "src" / "base_driver.cpp")
BASE_DRIVER_PARAMS = (WORKSPACE / "src" / "upros_hardware" / "zoo_bringup" /
                      "params" / "base_params_with_imu_w2a.yaml")
ARM_CONTROL_SOURCE = (WORKSPACE / "src" / "upros_arm" / "src" /
                      "control_center.cpp")
ARM_CONTROL_LAUNCH = (WORKSPACE / "src" / "upros_arm" / "launch" /
                      "control_center.launch")
UPROS_MESSAGE_CMAKE = WORKSPACE / "src" / "upros_message" / "CMakeLists.txt"
SERVO_POSITION_SERVICE = (WORKSPACE / "src" / "upros_message" / "srv" /
                          "ServoPosition.srv")
MOVE_BASE_LAUNCH = (WORKSPACE / "src" / "upros_navigation" / "launch" /
                    "include" / "move_base.launch.xml")
GMAPPING_LAUNCH = (WORKSPACE / "src" / "upros_navigation" / "launch" /
                   "gmapping.launch")
LIDAR_FILTER_SOURCE = (WORKSPACE / "src" / "upros_lidar_filter" / "src" /
                       "blob_lidar_filter.cpp")
MAPPING_SESSION_LAUNCH = (WORKSPACE / "src" / "restaurant_3d_clean" / "launch" /
                          "mapping_session.launch")
MAPPING_START_SCRIPT = ENTRY_SCRIPT_DIRECTORY / "mapping.sh"
MAPPING_WATCHDOG_SCRIPT = INTERNAL_SCRIPT_DIRECTORY / "mapping_watchdog.sh"
MAPPING_TELEOP_SCRIPT = INTERNAL_SCRIPT_DIRECTORY / "mapping_teleop.py"
MAPPING_DIAGNOSTICS_SCRIPT = (WORKSPACE / "src" / "restaurant_3d_clean" /
                              "scripts" / "mapping_diagnostics_logger.py")
MAPPING_RVIZ = (WORKSPACE / "src" / "restaurant_3d_clean" / "rviz" /
                "mapping_diagnostics.rviz")
VIEW_NAV_LAUNCH = (WORKSPACE / "src" / "upros_navigation" / "launch" /
                   "view_nav.launch")
ORBBEC_PACKAGE = WORKSPACE / "src" / "upros_hardware" / "orbbecsdk" / "package.xml"
TAG_CONFIG = (WORKSPACE / "src" / "restaurant_3d_clean" / "config" /
              "tags_2026.yaml")
ARM_APRILTAG_SETTINGS = WORKSPACE / "src" / "upros_arm" / "config" / "settings.yaml"
VISION_PICK_LAUNCH = (WORKSPACE / "src" / "restaurant_3d_clean" / "launch" /
                      "vision_guided_pick.launch")
VISION_PICK_SCRIPT = (WORKSPACE / "src" / "restaurant_3d_clean" / "scripts" /
                      "vision_guided_pick.py")
sys.path.insert(0, str(PACKAGE_SCRIPT_DIRECTORY))
from field_asset_validator import (  # noqa: E402
    FieldAssetError,
    validate_field_assets,
)
from generate_manual_field_map import (  # noqa: E402
    ManualMapError,
    validate_manual_map_assets,
)
from route_config import (  # noqa: E402
    REFERENCE_POINT_NAMES,
    RouteConfigError,
    resolve_motion_control,
    resolve_reference_points,
    resolve_route_points,
)


def git_output(*arguments):
    completed = subprocess.run(
        ["git", *arguments],
        cwd=str(REPOSITORY),
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        encoding="utf-8",
    )
    if completed.returncode != 0:
        raise RuntimeError(completed.stderr.strip() or "git command failed")
    return completed.stdout.splitlines()


def relative_to_repository(path):
    return path.resolve().relative_to(REPOSITORY.resolve()).as_posix()


def is_git_ignored(path):
    """显式忽略的本地文件不属于必须提交的仓库资产。"""
    relative = relative_to_repository(path)
    completed = subprocess.run(
        ["git", "check-ignore", "--quiet", "--", relative],
        cwd=str(REPOSITORY),
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.PIPE,
    )
    if completed.returncode not in (0, 1):
        raise RuntimeError(completed.stderr.decode("utf-8", errors="replace").strip())
    return completed.returncode == 0


def controlled_files():
    generated_runtime_links = {
        "src/upros_hardware/orbbecsdk/SDK/lib/arm64/libOrbbecSDK.so",
        "src/upros_hardware/orbbecsdk/SDK/lib/arm64/libOrbbecSDK.so.1.10",
        "src/upros_hardware/orbbecsdk/SDK/lib/arm64/libdepthengine.so",
    }
    result = set()
    for controlled_root in (WORKSPACE / "src", WORKSPACE / "scripts"):
        for path in controlled_root.rglob("*"):
            if not path.is_file() or "__pycache__" in path.parts or path.suffix == ".pyc":
                continue
            if is_git_ignored(path):
                continue
            relative_to_workspace = path.resolve().relative_to(WORKSPACE).as_posix()
            if relative_to_workspace in generated_runtime_links:
                continue
            result.add(path)
    log_placeholder = WORKSPACE / "logs" / ".gitkeep"
    if log_placeholder.is_file():
        result.add(log_placeholder)
    return result


def map_image_reference(yaml_path):
    for line in yaml_path.read_text(encoding="utf-8-sig").splitlines():
        match = re.match(r"^\s*image\s*:\s*(.*?)\s*$", line)
        if match:
            return match.group(1).strip('"\'')
    return ""


def load_yaml_mapping(path, label):
    value = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    if not isinstance(value, dict):
        raise ValueError("{}必须是 YAML 映射：{}".format(label, path))
    return value


def validate_manual_map_generation(errors):
    """确保正式 1cm 地图逐字节来自仓库中的中文几何配置。"""
    try:
        if not MANUAL_MAP_GENERATOR.is_file():
            raise ValueError("缺少手工地图生成器")
        result = validate_manual_map_assets(
            MANUAL_MAP_CONFIG,
            MAP_DIRECTORY / "restaurant_2026.yaml",
            MAP_DIRECTORY / "restaurant_2026.field.yaml",
        )
        if result["width"] != 400 or result["height"] != 400:
            raise ValueError("1cm 正式地图必须是 400×400 栅格")
        if not math.isclose(
                result["resolution_m"], 0.01, rel_tol=0.0, abs_tol=1e-12):
            raise ValueError("正式手工地图分辨率必须是 0.01m/格")
    except (OSError, ValueError, ManualMapError, yaml.YAMLError) as error:
        errors.append("1cm 手工正式地图错误：{}".format(error))


def finite_config_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError("{}必须是数值".format(label))
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("{}必须是有限数".format(label))
    return result


def horizontal_arm_pose_margins(point):
    """返回水平夹爪单点的连杆/关节余量；不可达时返回 None。"""
    x, y, z = point
    if not all(math.isfinite(value) for value in point):
        return None
    theta1 = math.degrees(math.atan2(x, y))
    if abs(theta1) > 135.0:
        return None
    l0, l1, l2, l3 = 110.0, 61.0, 81.0, 200.0
    y12 = math.hypot(y, x) - l3
    z12 = z - l0
    if z12 < -l0:
        return None
    arm_distance = math.hypot(y12, z12)
    if not abs(l1 - l2) <= arm_distance <= l1 + l2 or arm_distance < 1e-9:
        return None
    ccc = math.acos(max(-1.0, min(1.0, y12 / arm_distance)))
    bb = (arm_distance * arm_distance + l1 * l1 - l2 * l2) / (
        2.0 * l1 * arm_distance)
    aa = (arm_distance * arm_distance + l2 * l2 - l1 * l1) / (
        2.0 * l2 * arm_distance)
    bbb = math.acos(max(-1.0, min(1.0, bb)))
    aaa = math.acos(max(-1.0, min(1.0, aa)))
    z_sign = -1.0 if z12 < 0.0 else 1.0
    theta2 = math.degrees(math.pi / 2.0 - (ccc * z_sign + bbb))
    theta3 = math.degrees(aaa + bbb)
    theta4 = 90.0 - theta2 - theta3
    if not all(abs(angle) <= 135.0 for angle in (theta2, theta3, theta4)):
        return None
    return (
        min(arm_distance - abs(l1 - l2), l1 + l2 - arm_distance),
        min(135.0 - abs(angle) for angle in (theta1, theta2, theta3, theta4)),
    )


def horizontal_arm_pose_is_reachable(point):
    """按实车四连杆与 ±135° 关节边界检查水平夹爪单点。"""
    return horizontal_arm_pose_margins(point) is not None


def first_unreachable_arm_segment_sample(start, end, step_mm):
    """返回直线插值中首个不可达样本；整段可达时返回 None。"""
    distance = math.sqrt(sum(
        (end[axis] - start[axis]) ** 2 for axis in range(3)))
    sample_count = max(1, int(math.ceil(distance / step_mm)))
    for sample in range(sample_count + 1):
        ratio = sample / float(sample_count)
        point = tuple(
            start[axis] + ratio * (end[axis] - start[axis])
            for axis in range(3))
        if not horizontal_arm_pose_is_reachable(point):
            return sample, sample_count, point
    return None


def first_arm_segment_margin_violation(
        start, end, step_mm, minimum_link_margin_mm,
        minimum_joint_margin_deg):
    """返回首个未保留视觉终点安全余量的插值点。"""
    distance = math.sqrt(sum(
        (end[axis] - start[axis]) ** 2 for axis in range(3)))
    sample_count = max(1, int(math.ceil(distance / step_mm)))
    for sample in range(sample_count + 1):
        ratio = sample / float(sample_count)
        point = tuple(
            start[axis] + ratio * (end[axis] - start[axis])
            for axis in range(3))
        margins = horizontal_arm_pose_margins(point)
        if margins is None or margins[0] + 1e-9 < minimum_link_margin_mm or \
                margins[1] + 1e-9 < minimum_joint_margin_deg:
            return sample, sample_count, point, margins
    return None


def validate_w2a_base_tf_tree(errors):
    """确保 KDL 根无惯量，并且 base_link 只有一个 TF 父节点。"""
    try:
        urdf_root = ET.parse(str(W2A_URDF)).getroot()
        bringup_root = ET.parse(str(W2A_BRINGUP)).getroot()
        links = {link.get("name"): link for link in urdf_root.findall("link")}
        if "base_footprint" not in links or "base_link" not in links:
            raise ValueError("W2A URDF 必须同时定义 base_footprint 与 base_link")
        if links["base_footprint"].find("inertial") is not None:
            raise ValueError("URDF 根 base_footprint 不得带惯量")
        if links["base_link"].find("inertial") is None:
            raise ValueError("实体 base_link 必须保留惯量")

        parents_of_base_link = []
        root_joint = None
        for joint in urdf_root.findall("joint"):
            child = joint.find("child")
            parent = joint.find("parent")
            if child is not None and child.get("link") == "base_link":
                parents_of_base_link.append(parent.get("link") if parent is not None else "")
            if joint.get("name") == "base_footprint_joint":
                root_joint = joint
        if parents_of_base_link != ["base_footprint"]:
            raise ValueError("base_link 在 URDF 中必须只有 base_footprint 一个父节点")
        if root_joint is None or root_joint.get("type") != "fixed":
            raise ValueError("base_footprint_joint 必须存在且为 fixed")

        node_names = {node.get("name") for node in bringup_root.findall(".//node")}
        if "robot_state_publisher" not in node_names:
            raise ValueError("bringup 必须启动 robot_state_publisher")
        if "base_footprint_to_base_link" in node_names:
            raise ValueError("bringup 不得重复发布 base_footprint -> base_link 静态 TF")
    except (OSError, ValueError, ET.ParseError) as error:
        errors.append("W2A base TF/KDL 根配置错误：{}".format(error))


def validate_orbbec_rosdep_keys(errors):
    """防止把 Ubuntu 软件包名误写成 rosdep 键，导致每次启动都报依赖错误。"""
    try:
        package_root = ET.parse(str(ORBBEC_PACKAGE)).getroot()
        dependencies = {
            (element.text or "").strip()
            for tag in (
                "depend",
                "build_depend",
                "build_export_depend",
                "exec_depend",
                "test_depend",
            )
            for element in package_root.findall(tag)
        }
        if "libeigen3-dev" in dependencies:
            raise ValueError("libeigen3-dev 是 apt 包名；package.xml 必须使用 rosdep 键 eigen")
        if "eigen" not in dependencies:
            raise ValueError("Orbbec 使用 Eigen3，但 package.xml 缺少 rosdep 键 eigen")
    except (OSError, ValueError, ET.ParseError) as error:
        errors.append("Orbbec rosdep 配置错误：{}".format(error))


def validate_vision_tag_config(errors):
    """确保打印外框换算和正式 Tag 码族保持一致。"""
    try:
        tags = load_yaml_mapping(TAG_CONFIG, "AprilTag 配置")
        settings = load_yaml_mapping(ARM_APRILTAG_SETTINGS, "AprilTag 检测器配置")
        if settings.get("tag_family") != "tag36h11":
            raise ValueError("官方 PDF 必须使用 tag36h11")

        layout = tags.get("printed_layout")
        if not isinstance(layout, dict):
            raise ValueError("tags_2026.yaml 缺少 printed_layout")
        outer = finite_config_number(
            layout.get("outer_black_frame_size_m"),
            "printed_layout/outer_black_frame_size_m",
        )
        total = finite_config_number(
            layout.get("total_modules"), "printed_layout/total_modules"
        )
        detected = finite_config_number(
            layout.get("detection_edge_modules"),
            "printed_layout/detection_edge_modules",
        )
        if outer <= 0.0 or total <= 0.0 or detected <= 0.0 or detected > total:
            raise ValueError("printed_layout 的尺寸或格数无效")
        expected_size = outer * detected / total

        standalone = tags.get("standalone_tags")
        if not isinstance(standalone, list) or len(standalone) != 2:
            raise ValueError("standalone_tags 必须只定义 Tag 1 和 Tag 2")
        seen = set()
        for item in standalone:
            if not isinstance(item, dict) or set(item) != {"id", "size"}:
                raise ValueError("standalone_tags 每项只允许 id/size")
            tag_id = item.get("id")
            if isinstance(tag_id, bool) or tag_id not in (1, 2) or tag_id in seen:
                raise ValueError("standalone_tags 必须各定义一次 Tag 1/2")
            seen.add(tag_id)
            size = finite_config_number(item.get("size"), "Tag {} size".format(tag_id))
            if not math.isclose(size, expected_size, rel_tol=0.0, abs_tol=1e-7):
                raise ValueError(
                    "Tag {} size 应由外框换算为 {:.10f}m，而不是 {:.10f}m".format(
                        tag_id, expected_size, size
                    )
                )

    except (OSError, TypeError, ValueError, yaml.YAMLError) as error:
        errors.append("AprilTag 尺寸配置错误：{}".format(error))


def validate_vision_guided_pick(errors):
    """确保视觉中心既闭环对中底盘，也只以可达 task 偏移校准机械臂。"""
    try:
        task = load_yaml_mapping(TASK_CONFIG, "完整任务配置")
        geometry = task.get("vision_geometry")
        if not isinstance(geometry, dict):
            raise ValueError("restaurant_2026.yaml 缺少 vision_geometry")
        if geometry.get("arm_frame") != "arm_base_link":
            raise ValueError("vision_geometry/arm_frame 必须为 arm_base_link")
        expected = {
            "tag_outer_size_m": 0.05,
            "tag_bottom_height_m": 0.15,
            "table_height_m": 0.30,
            "trash_size_m": 0.04,
            "cup_size_m": 0.04,
            "trash_tag_to_object_forward_m": 0.02,
            "cup_tag_to_object_forward_m": 0.02,
            "tag_to_object_left_m": 0.0,
            "cup_grasp_left_offset_m": 0.0,
            "trash_grasp_left_offset_m": 0.0,
            "trash_tag_to_object_up_m": 0.145,
            "cup_tag_to_object_up_m": 0.145,
        }
        for key, expected_value in expected.items():
            actual = finite_config_number(geometry.get(key), "vision_geometry/" + key)
            if not math.isclose(actual, expected_value, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("vision_geometry/{} 必须为 {}".format(
                    key, expected_value))
        targets = task.get("vision_pick_targets")
        if not isinstance(targets, dict) or set(targets) != {"cup", "trash"}:
            raise ValueError("vision_pick_targets 必须且只包含 cup/trash")
        parsed_targets = {}
        for object_name in ("cup", "trash"):
            target = targets.get(object_name)
            if not isinstance(target, dict) or set(target) != {"x", "y"}:
                raise ValueError(
                    "vision_pick_targets/{} 必须且只包含 x/y".format(object_name))
            parsed_targets[object_name] = (
                finite_config_number(
                    target.get("x"), "vision_pick_targets/{}/x".format(object_name)),
                finite_config_number(
                    target.get("y"), "vision_pick_targets/{}/y".format(object_name)),
            )
            if parsed_targets[object_name] != (0.0, 305.0):
                raise ValueError(
                    "vision_pick_targets/{} 当前必须为 (0,305)mm".format(object_name))
        for key in ("tag_lateral_tolerance_m", "tag_distance_tolerance_m"):
            tolerance = finite_config_number(task.get(key), key)
            if not 0.001 <= tolerance <= 0.02:
                raise ValueError("{} 必须位于 [0.001,0.02]m".format(key))
        for removed in (
                "vision_pick_path_safety",
                "vision_pick_paths",
                "carry_pose",
                "idle_pose",
                "idle_claw_angle",
                "idle_claw_speed",
                "trash_drop_pose",
                "trash_drop_retreat_waypoints",
                "trash_drop_retreat_pose",
                "cup_dump_approach",
                "cup_dump_pose",
                "cup_storage_pose",
                "cup_tilt_servo_id",
                "cup_tilt_angle",
                "cup_tilt_restore_angle",
                "cup_tilt_duration_s",
                "cup_restore_duration_s",
                "arm_pose_compensation_max_m",
                "vision_pick_terminal_region",
                "vision_pick_max_arm_xy_correction_m",
                "vision_pick_cup_max_arm_xy_correction_m"):
            if removed in task:
                raise ValueError(
                    "机械臂已统一为 arm_sequences，不得保留旧分散字段：{}".format(
                        removed))
        for removed in (
                "camera_forward_from_arm_m", "camera_left_from_arm_m"):
            if removed in geometry:
                raise ValueError("相机到机械臂平移必须读取 TF，不得重复配置 {}".format(
                    removed))
        expected_pulse_values = {
            "vision_pick_post_pulse_frames": 4,
            "vision_pick_angular_pulse_min_s": 0.12,
            "vision_pick_linear_pulse_min_s": 0.08,
            "vision_pick_linear_pulse_max_s": 0.20,
            "vision_pick_angular_pulse_max_s": 0.18,
            "vision_pick_post_pulse_timeout_s": 1.20,
            "vision_pick_alignment_timeout_s": 25.0,
            "vision_pick_final_verification_timeout_s": 12.0,
            "vision_pick_alignment_recheck_max": 3,
            "vision_pick_max_translation_m": 0.12,
            "vision_pick_odom_stale_timeout_s": 0.50,
            "vision_pick_tag_batch_max_gap_s": 0.50,
            "vision_pick_coarse_distance_threshold_m": 0.040,
            "vision_pick_coarse_linear_pulse_max_s": 0.80,
            "vision_pick_coarse_post_pulse_frames": 2,
        }
        for key, expected_value in expected_pulse_values.items():
            actual = finite_config_number(task.get(key), key)
            if not math.isclose(
                    actual, expected_value, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("{} 必须为 {}".format(key, expected_value))
        # 最终停车帧使用独立零速预算；预算至少覆盖配置帧数在 10Hz 下的理论跨度。
        measurement_frames = task.get("vision_pick_measurement_frames")
        if isinstance(measurement_frames, bool) or \
                not isinstance(measurement_frames, int) or measurement_frames < 5:
            raise ValueError("vision_pick_measurement_frames 必须是不小于 5 的整数")
        minimum_frame_span_s = (measurement_frames - 1) / 10.0
        final_verification_timeout_s = expected_pulse_values[
            "vision_pick_final_verification_timeout_s"
        ]
        if final_verification_timeout_s <= minimum_frame_span_s:
            raise ValueError("最终零速复核预算不足以覆盖 10Hz 配置帧数")
        for removed in (
                "vision_pick_pulse_min_s",
                "vision_pick_arm_entry_z_mm",
                "vision_pick_cup_horizontal_approach_mm"):
            if removed in task:
                raise ValueError("独立视觉路径显式化后不得保留旧隐藏参数：{}".format(
                    removed))

        sequences = task.get("arm_sequences")
        bindings = task.get("arm_bindings")
        if not isinstance(sequences, dict):
            raise ValueError("restaurant_2026.yaml 缺少 arm_sequences")
        if not isinstance(bindings, dict):
            raise ValueError("restaurant_2026.yaml 缺少 arm_bindings")
        for binding, sequence_name in bindings.items():
            if not isinstance(binding, str) or not binding or \
                    not isinstance(sequence_name, str) or \
                    sequence_name not in sequences:
                raise ValueError(
                    "arm_bindings 必须把非空用途名称指向已有动作表")
        for binding in (
                "idle", "collect_cup", "pick_trash", "drop_trash",
                "vision_cup", "vision_trash"):
            sequence_name = bindings.get(binding)
            if not isinstance(sequence_name, str) or sequence_name not in sequences:
                raise ValueError(
                    "arm_bindings/{} 必须指向已有动作表".format(binding))
        for removed_binding in ("manual_cup", "manual_trash"):
            if removed_binding in bindings:
                raise ValueError(
                    "通用人工入口按动作表名称执行，不得恢复废弃 binding：{}".format(
                        removed_binding))

        path_step_mm = finite_config_number(
            task.get("pick_path_step_mm"), "pick_path_step_mm")
        if path_step_mm <= 0.0:
            raise ValueError("pick_path_step_mm 必须为正数")

        def arm_point_from_mapping(value, label):
            if not isinstance(value, dict):
                raise ValueError("{} 必须是 mapping".format(label))
            return tuple(
                finite_config_number(value.get(axis), label + "/" + axis)
                for axis in ("x", "y", "z")
            )

        def expanded_sequence(name, stack=None):
            stack = set() if stack is None else set(stack)
            if name in stack:
                raise ValueError("arm_sequences 引用形成循环：{}".format(name))
            raw_steps = sequences.get(name)
            if not isinstance(raw_steps, list):
                raise ValueError("arm_sequences/{} 必须是列表".format(name))
            stack.add(name)
            result = []
            for index, step in enumerate(raw_steps):
                label = "arm_sequences/{}/{}".format(name, index)
                if not isinstance(step, dict):
                    raise ValueError("{} 必须是 mapping".format(label))
                action = step.get("action")
                if action == "sequence":
                    nested = step.get("sequence")
                    if not isinstance(nested, str) or nested not in sequences:
                        raise ValueError("{} 引用了不存在的动作表".format(label))
                    result.extend(expanded_sequence(nested, stack))
                else:
                    result.append((label, step))
            return result

        def validate_arm_sequence(name, check_motion):
            previous = None
            previous_label = "unknown_current_pose"
            for label, step in expanded_sequence(name):
                action = step.get("action")
                if action in ("move", "path"):
                    if step.get("frame", "robot") not in ("robot", "task"):
                        raise ValueError("{} 的 frame 必须是 robot 或 task".format(
                            label))
                    settle = step.get("settle_s")
                    if settle is not None and finite_config_number(
                            settle, label + "/settle_s") < 0.0:
                        raise ValueError("{} 的 settle_s 不得为负数".format(label))
                    if action == "move":
                        raw_targets = step.get("targets")
                        has_direct_point = any(
                            axis in step for axis in ("x", "y", "z"))
                        if raw_targets is not None:
                            if has_direct_point:
                                raise ValueError(
                                    "{} 不能同时填写 x/y/z 和 targets".format(label))
                            if not isinstance(raw_targets, dict) or not raw_targets:
                                raise ValueError(
                                    "{} 的 targets 必须是非空 mapping".format(label))
                            points = []
                            for selector, target in raw_targets.items():
                                if not isinstance(selector, str) or not selector:
                                    raise ValueError(
                                        "{} 的 targets 选择键必须是非空字符串".format(
                                            label))
                                points.append(arm_point_from_mapping(
                                    target, "{}/targets/{}".format(
                                        label, selector)))
                        else:
                            points = [arm_point_from_mapping(step, label)]
                    else:
                        raw_points = step.get("points")
                        if not isinstance(raw_points, list) or not raw_points:
                            raise ValueError("{} 的 points 必须是非空列表".format(
                                label))
                        points = [
                            arm_point_from_mapping(
                                point, "{}/points/{}".format(label, index))
                            for index, point in enumerate(raw_points)
                        ]
                        spacing = finite_config_number(
                            step.get("step_mm", path_step_mm),
                            label + "/step_mm")
                        period = finite_config_number(
                            step.get(
                                "period_s",
                                task.get("pick_path_period_s")),
                            label + "/period_s")
                        if spacing <= 0.0 or period <= 0.0:
                            raise ValueError(
                                "{} 的 step_mm/period_s 必须为正数".format(label))
                    for point_index, point in enumerate(points):
                        if check_motion and horizontal_arm_pose_margins(
                                point) is None:
                            raise ValueError(
                                "{} 的真实目标不可达：{}".format(label, point))
                        # 普通 move 是关节目标，只检查终点；只有 path 才检查它明确
                        # 要求执行的笛卡尔直线插值。
                        if check_motion and action == "path" and \
                                previous is not None:
                            failure = first_unreachable_arm_segment_sample(
                                previous, point, spacing)
                            if failure is not None:
                                raise ValueError(
                                    "{} 的真实 path 在 {}/{} 不可达：{}".format(
                                        label, failure[0], failure[1],
                                        failure[2]))
                        previous = point
                        previous_label = "{}/points/{}".format(
                            label, point_index)
                    if action == "move" and len(points) > 1:
                        # targets 表示互斥分支，不能把最后一个候选伪装成下一条
                        # path 的唯一实际起点。各候选终点仍分别检查真实可达性。
                        previous = None
                        previous_label = label + "/targets:selected_at_runtime"
                elif action == "claw":
                    angle, speed = step.get("angle"), step.get("speed")
                    if isinstance(angle, bool) or not isinstance(angle, int) or \
                            not -600 <= angle <= 600:
                        raise ValueError("{} 的夹爪角度超限".format(label))
                    if isinstance(speed, bool) or not isinstance(speed, int) or \
                            not 1 <= speed <= 1000:
                        raise ValueError("{} 的夹爪速度超限".format(label))
                elif action == "servo":
                    servo_id, angle, speed = (
                        step.get("id"), step.get("angle"), step.get("speed"))
                    if isinstance(servo_id, bool) or not isinstance(
                            servo_id, int) or not 1 <= servo_id <= 6:
                        raise ValueError("{} 的舵机编号超限".format(label))
                    if isinstance(angle, bool) or not isinstance(angle, int) or \
                            not -32768 <= angle <= 32767:
                        raise ValueError("{} 的舵机角度不是 int16".format(label))
                    if isinstance(speed, bool) or not isinstance(speed, int) or \
                            not 1 <= speed <= 1000:
                        raise ValueError("{} 的舵机速度超限".format(label))
                elif action == "wait":
                    if finite_config_number(
                            step.get("seconds"), label + "/seconds") < 0.0:
                        raise ValueError("{} 的等待时间不得为负数".format(label))
                else:
                    raise ValueError(
                        "{} 的 action 只能是 move/path/claw/servo/wait/sequence".format(
                            label))

        # 全部动作表都检查格式、引用和协议范围；运动学只检查 binding 实际可能
        # 执行的动作表。这样操作者可以保留未绑定的实验草稿，不会阻塞完整任务。
        for sequence_name in sequences:
            validate_arm_sequence(sequence_name, False)
        for sequence_name in set(bindings.values()):
            validate_arm_sequence(sequence_name, True)
        cup_target_steps = [
            step.get("targets")
            for _, step in expanded_sequence(bindings["collect_cup"])
            if step.get("action") == "move" and "targets" in step
        ]
        if len(cup_target_steps) != 1 or \
                set(cup_target_steps[0]) != {"cup1", "cup2"}:
            raise ValueError(
                "collect_cup 必须且只包含一个 move.targets，并分别定义 cup1/cup2")
        launch_root = ET.parse(str(VISION_PICK_LAUNCH)).getroot()
        launch_text = VISION_PICK_LAUNCH.read_text(encoding="utf-8-sig")
        for forbidden in ("map_server", "move_base", "amcl", "rviz"):
            if 'pkg="{}"'.format(forbidden) in launch_text or \
                    'type="{}"'.format(forbidden) in launch_text:
                raise ValueError("独立视觉抓取 launch 不得启动 {}".format(forbidden))
        nodes = {(node.get("pkg"), node.get("type"))
                 for node in launch_root.findall(".//node")}
        for required in (
                ("image_proc", "image_proc"),
                ("apriltag_ros", "apriltag_ros_continuous_node"),
                ("restaurant_3d_clean", "vision_guided_pick.py")):
            if required not in nodes:
                raise ValueError("独立视觉抓取 launch 缺少节点：{}".format(required))
        pick_node = launch_root.find(".//node[@type='vision_guided_pick.py']")
        launch_args = {
            argument.get("name"): argument.get("default")
            for argument in launch_root.findall("./arg")
        }
        if launch_args.get("one_shot") != "false":
            raise ValueError("视觉抓取 launch 的常规模式必须默认保持在线")
        if launch_args.get("auto_detect_object") != "false":
            raise ValueError("视觉抓取 launch 只有显式专项模式才能自动选择目标")
        expected_one_shot_defaults = {
            "target_warmup_timeout_s": "30.0",
            "target_selection_timeout_s": "20.0",
            "target_selection_frames": "4",
            "start_lidar": "false",
            "use_scan_safety": "false",
        }
        for name, expected_value in expected_one_shot_defaults.items():
            if launch_args.get(name) != expected_value:
                raise ValueError(
                    "视觉专项 launch 参数 {} 必须默认为 {}".format(
                        name, expected_value))
        if pick_node is None or pick_node.get("required") != "$(arg one_shot)":
            raise ValueError(
                "视觉抓取节点必须仅在 one_shot 模式结束时关闭整套 launch")
        pick_params = {
            parameter.get("name"): parameter.get("value")
            for parameter in pick_node.findall("./param")
        }
        bringup_include = launch_root.find(
            ".//include[@file='$(find upros_bringup)/launch/bringup_w2a.launch']"
        )
        bringup_params = {
            argument.get("name"): argument.get("value")
            for argument in bringup_include.findall("./arg")
        } if bringup_include is not None else {}
        if bringup_params.get("start_lidar") != "$(arg start_lidar)":
            raise ValueError("独立视觉专项必须显式控制 start_lidar")
        for name, value in (
                ("auto_detect_object", "$(arg auto_detect_object)"),
                ("one_shot", "$(arg one_shot)"),
                ("use_scan_safety", "$(arg use_scan_safety)"),
                ("vision_one_shot_warmup_timeout_s",
                 "$(arg target_warmup_timeout_s)"),
                ("vision_one_shot_target_timeout_s",
                 "$(arg target_selection_timeout_s)"),
                ("vision_one_shot_target_frames",
                 "$(arg target_selection_frames)")):
            if pick_params.get(name) != value:
                raise ValueError("视觉专项 launch 缺少参数：{}".format(name))

        script_text = VISION_PICK_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                "tf2_ros.Buffer", "PointStamped", "self.tf_buffer.transform",
                "self.arm_frame", "+ self.grasp_left_offset_m",
                "scan_motion_is_safe", "/wheel_odom", "vision_pick_max_translation_m",
                "/restaurant_vision_pick/start", "/restaurant_vision_pick/abort",
                "arm_only_zero_callback", "collect_arm_only_measurement",
                "纯机械臂模式拒绝任何非零底盘速度",
                "horizontal_pose_is_reachable", "object_type", "vision_pick_targets",
                "require_segment_reachable", "arm_sequences",
                "load_bound_sequence", "validate_arm_sequence",
                "execute_action_path",
                "ARM_PATH_RESOLVED", "ALIGNMENT_RECHECK",
                "vision_pick_angular_pulse_min_s",
                "vision_pick_linear_pulse_min_s",
                "vision_pick_alignment_recheck_max",
                "vision_pick_final_verification_timeout_s",
                "ARM_CONFIRMATION_REALIGN",
                "execute_motion_pulse", "wait_for_fresh_tag_samples",
                "wait_for_fresh_tag_median", "TAG_STREAM_WARMUP_START",
                "TAG_STREAM_READY", "TAG_BATCH_RESET",
                "TAG_BATCH_RECOVERY_WAIT", "alignment_wait_safety_check",
                "motion_deadline", "verification_deadline",
                "ALIGNMENT_VERIFY_START",
                "tag_stream.csv",
                "WAIT_ARM_START", "ARM_CONFIRMATION_ACCEPTED",
                "vision_center_residual_task_offset", "require_alignment=True",
                "vision_pick_coarse_distance_threshold_m",
                "vision_pick_coarse_linear_pulse_max_s",
                "self.nominal_object_left_m = -self.nominal_arm_x_right_m",
                "ARM_ONLY_MEASUREMENT_ACCEPTED", "FAULT_HOLD", "SUCCESS_HOLD",
                "SUPPORTED_TAG_OBJECTS", "select_one_shot_target",
                "analyze_supported_tag_detections", "target_selection.csv",
                "vision_one_shot_warmup_timeout_s", "stale_stamp",
                "感知预热完成", "原始编号计数", "拒绝计数",
                "self.use_scan_safety", "LIDAR_SKIPPED",
                "lidar_scan_safety_enabled", "wheel_odometry_required",
                "parameter={parameter}", "segment_from_parameter",
                "write_one_shot_startup_failure",
                "len(tag_ids) != 1", "ONE_SHOT_ARM_CONFIRM",
                "ONE_SHOT_REALIGN", "one_shot_success", "return node.run()"):
            if required not in script_text:
                raise ValueError("视觉抓取节点缺少：{}".format(required))
        align_start = script_text.index("    def align(self):")
        align_end = script_text.index(
            "    def collect_aligned_measurement", align_start
        )
        align_body = script_text[align_start:align_end]
        if "hard_deadline=verification_deadline" not in align_body:
            raise ValueError("独立视觉抓取最终停车帧没有使用独立零速截止时间")
        if re.search(
                r'event_name="ALIGNMENT_RECHECK_SAMPLE",\s*'
                r'hard_deadline=motion_deadline',
                align_body,
        ):
            raise ValueError("独立视觉抓取最终停车帧错误复用非零运动截止时间")
        if "if verification_deadline is None:" not in align_body:
            raise ValueError("独立视觉抓取必须只建立一次最终复核截止时间")
        if "left_error = object_left - self.nominal_object_left_m" not in align_body:
            raise ValueError("独立视觉底盘对中没有使用 ROS 左正标称目标")
        if "left_error = object_left - self.nominal_arm_x_right_m" in align_body:
            raise ValueError("独立视觉仍把 ArmPosition 右正 x 误当作 ROS 左正")
        for required in (
                '"frame_id": measurement["frame_id"]',
                '"stamp_s": measurement["stamp_s"]'):
            if required not in align_body:
                raise ValueError(
                    "独立视觉重新微调样本没有保留 TF 身份：{}".format(required))
        measurement_start = script_text.index("    def accept_measurement")
        measurement_end = script_text.index(
            "    def collect_arm_only_measurement", measurement_start)
        measurement_body = script_text[measurement_start:measurement_end]
        for required in (
                '"frame_id": median_sample["frame_id"]',
                '"stamp_s": median_sample["stamp_s"]'):
            if required not in measurement_body:
                raise ValueError(
                    "独立视觉停车中值没有输出 TF 身份：{}".format(required))
        execute_start = script_text.index("    def execute_arm_pick")
        execute_end = script_text.index("    def write_summary", execute_start)
        execute_body = script_text[execute_start:execute_end]
        for forbidden in (
                "cup_stage_high", "cup_stage_low", "high_approach", "arm_entry",
                "self.pick_steps", "self.pre_rotate_radius_mm"):
            if forbidden in execute_body:
                raise ValueError("视觉抓取执行器仍在 Python 中隐藏生成路径：{}".format(
                    forbidden))
        for required in (
                "measured_x_right_mm = -measured_x_left_mm",
                "offset_x_mm = measured_x_right_mm - nominal_x_right_mm",
                "offset_y_mm = measured_y_mm - nominal_y_forward_mm",
                "sequence_name, resolved = load_bound_sequence(",
                '"x": offset_x_mm, "y": offset_y_mm, "z": 0.0'):
            if required not in execute_body:
                raise ValueError("视觉抓取机械臂没有应用可达的中心残差：{}".format(
                    required))
        for forbidden in (
                "target_x_mm = measured_x_mm",
                "target_y_mm = measured_y_mm",
                "vision_measured_arm_only"):
            if forbidden in execute_body:
                raise ValueError("视觉测量仍绕过 task-frame 路径校验：{}".format(forbidden))
        tag_callback_start = script_text.index("    def tag_callback")
        tag_callback_end = script_text.index("    def scan_callback", tag_callback_start)
        if "orientation" in script_text[tag_callback_start:tag_callback_end]:
            raise ValueError("独立视觉入口不得读取二维码姿态角")
        route = load_yaml_mapping(ROUTE_CONFIG, "路线配置")
        expected_points = {
            "cup1": (1.2600, 1.8400),
            "cup2": (1.2600, 2.0700),
            "trash1": (1.1200, 2.0800),
            "trash2": (1.1200, 1.8200),
            "bin": (1.5000, 1.9500),
        }
        references = route.get("reference_points", {})
        for name, coordinates in expected_points.items():
            value = references.get(name, {})
            actual = (finite_config_number(value.get("x"), name + "/x"),
                      finite_config_number(value.get("y"), name + "/y"))
            if actual != coordinates:
                raise ValueError("reference_points/{} 必须为 {}".format(
                    name, coordinates))
    except (OSError, TypeError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("独立视觉抓取配置错误：{}".format(error))


def validate_rviz_tag_visualization(errors):
    """确保完整模式显示检测框和 field 红线，且 RViz 默认全屏。"""
    try:
        if not FULL_TASK_RVIZ.is_file() or not TAG_RVIZ_SCRIPT.is_file():
            raise ValueError("缺少完整比赛 RViz 配置或二维码 Marker 节点")

        full_root = ET.parse(str(FULL_TASK_LAUNCH)).getroot()
        apriltag_node = full_root.find(
            ".//node[@type='apriltag_ros_continuous_node']")
        if apriltag_node is None:
            raise ValueError("完整比赛 launch 缺少 AprilTag 节点")
        image_parameter = apriltag_node.find(
            "./param[@name='publish_tag_detections_image']")
        if image_parameter is None or \
                image_parameter.get("value") != "$(arg start_rviz)":
            raise ValueError("检测框图必须只随 RViz 开关发布")

        marker_node = full_root.find(
            ".//node[@name='restaurant_tag_rviz_publisher']")
        if marker_node is None or \
                marker_node.get("type") != "restaurant_tag_rviz_publisher.py":
            raise ValueError("完整比赛 launch 缺少二维码 field Marker 节点")
        marker_params = {
            parameter.get("name"): parameter.get("value")
            for parameter in marker_node.findall("./param")
        }
        expected_marker_params = {
            "target_frame": "field",
            "detections_topic": "/tag_detections",
            "marker_topic": "/restaurant_vision/tag_markers",
            "outer_to_detection_size_scale": "1.5",
            "default_outer_size_m": "0.05",
            "marker_lifetime_s": "0.60",
        }
        if marker_params != expected_marker_params:
            raise ValueError("二维码 field Marker 参数不完整或出现第二套真值")

        full_launch_text = FULL_TASK_LAUNCH.read_text(encoding="utf-8-sig")
        for required in (
                "restaurant_full.rviz", "$(arg start_apriltag)",
                'unless="$(arg start_apriltag)"',
                "publish_tag_detections_image", "/restaurant_vision/tag_markers"):
            if required not in full_launch_text:
                raise ValueError("完整比赛视觉 RViz 启动链缺少：{}".format(required))

        rviz_config = yaml.safe_load(
            FULL_TASK_RVIZ.read_text(encoding="utf-8-sig"))
        manager = rviz_config.get("Visualization Manager", {})
        if manager.get("Global Options", {}).get("Fixed Frame") != "field":
            raise ValueError("完整比赛 RViz 必须固定在 field")
        displays = manager.get("Displays", [])
        image_displays = [
            display for display in displays
            if display.get("Class") == "rviz/Image"
            and display.get("Image Topic") == "/tag_detections_image"
        ]
        if len(image_displays) != 1 or image_displays[0].get("Enabled") is not True:
            raise ValueError("完整比赛 RViz 必须启用唯一二维码检测图")
        if int(image_displays[0].get("Queue Size", 0)) != 2 or \
                image_displays[0].get("Transport Hint") != "raw":
            raise ValueError("二维码检测图必须使用小队列 raw 传输")
        marker_displays = [
            display for display in displays
            if display.get("Class") == "rviz/MarkerArray"
            and display.get("Marker Topic") == "/restaurant_vision/tag_markers"
        ]
        if len(marker_displays) != 1 or marker_displays[0].get("Enabled") is not True:
            raise ValueError("完整比赛 RViz 必须启用唯一二维码 field 红线")
        image_geometry = rviz_config.get("Window Geometry", {}).get("Image", {})
        if image_geometry.get("collapsed") is not False:
            raise ValueError("二维码图像 dock 必须默认展开")

        marker_script_text = TAG_RVIZ_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                "AprilTagDetectionArray", "detection.pose.header",
                "self.tf_buffer.transform", "projected_tag_x_axis",
                "camera_origin_pose", "vision_camera_optical_center",
                "vision_camera_to_tag_ray",
                "Marker.LINE_LIST", 'marker.color.r = 1.0',
                'marker.color.g = 0.0', 'marker.color.b = 0.0',
                "marker.lifetime", "outer_to_detection_size_scale",
                "/restaurant_vision/tag_markers"):
            if required not in marker_script_text:
                raise ValueError("二维码 field Marker 实现缺少：{}".format(required))
        for forbidden in ("/cmd_vel", "ArmPosition", "upros_arm"):
            if forbidden in marker_script_text:
                raise ValueError("二维码 RViz 节点不得控制底盘或机械臂：{}".format(
                    forbidden))

        route_marker_text = ROUTE_MARKER_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                '"/restaurant_run/event"', 'event_type == "NAV_START"',
                'operation = str(entry.get("do", ""))',
                "DO_HIGHLIGHT_START_EVENTS", '"VISION_HANDOFF_PROBE"',
                '"VISION_HANDOFF_ACCEPTED"', '"TRASH_DROP_REGION_START"',
                '"ACTION_START"', "next_highlight_label",
                "normalized_point in do_labels",
                "DO_HIGHLIGHT_END_EVENTS", '"ACTION_END"',
                "normalized_point == current_label",
                "linear_scale = 1.0 if is_current_target else 0.4",
                "1.0, 0.0, 0.0, 1.0"):
            if required not in route_marker_text:
                raise ValueError("导航任务动态高亮实现缺少：{}".format(required))
        for forbidden in (
                "is_do_target = bool(operation)",
                "is_highlighted_target = is_current_target or is_do_target"):
            if forbidden in route_marker_text:
                raise ValueError("导航 Marker 又把未执行的 do 点永久放大：{}".format(
                    forbidden))
        full_task_source = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_2026.cpp"
        ).read_text(encoding="utf-8")
        if 'publishEvent("TRASH_DROP_REGION_START", current.label' not in \
                full_task_source:
            raise ValueError("垃圾桶专用接近没有发布动态高亮开始事件")

        cmake_text = PACKAGE_CMAKE.read_text(encoding="utf-8-sig")
        if "scripts/restaurant_tag_rviz_publisher.py" not in cmake_text:
            raise ValueError("CMake 没有安装二维码 RViz 节点")
        view_root = ET.parse(str(VIEW_NAV_LAUNCH)).getroot()
        rviz_node = view_root.find("./node[@name='rviz']")
        if rviz_node is None or \
                "--fullscreen" not in rviz_node.get("args", ""):
            raise ValueError("统一 RViz 启动入口必须默认全屏")
        for launch_path in (
                WORKSPACE / "src" / "restaurant_3d_clean" / "launch" /
                "field_frame_preview.launch",
                NAVIGATION_CALIBRATION_LAUNCH):
            launch_root = ET.parse(str(launch_path)).getroot()
            direct_rviz = launch_root.find(".//node[@type='rviz']")
            if direct_rviz is None or \
                    "--fullscreen" not in direct_rviz.get("args", ""):
                raise ValueError("{} 的 RViz 没有默认全屏".format(
                    launch_path.name))

        deploy_text = DEPLOY_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                "src/restaurant_3d_clean/rviz/restaurant_full.rviz",
                "src/restaurant_3d_clean/scripts/restaurant_tag_rviz_publisher.py"):
            if required not in deploy_text:
                raise ValueError("定向部署缺少视觉 RViz 资产：{}".format(required))
    except (OSError, TypeError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("二维码/RViz 可视化配置错误：{}".format(error))


def validate_direct_do_mode(errors):
    """确保完整比赛默认启用视觉，并与独立入口共用显式抓取路径。"""
    try:
        task = load_yaml_mapping(TASK_CONFIG, "完整任务配置")
        if task.get("use_vision_alignment") is not True:
            raise ValueError("use_vision_alignment 必须默认 true")
        targets = task.get("vision_pick_targets")
        sequences = task.get("arm_sequences")
        bindings = task.get("arm_bindings")
        if not isinstance(targets, dict) or set(targets) != {"cup", "trash"}:
            raise ValueError("完整比赛必须包含 cup/trash 两个 vision_pick_targets")
        if not isinstance(sequences, dict) or not isinstance(bindings, dict):
            raise ValueError("完整比赛必须使用通用 arm_sequences/arm_bindings")
        if task.get("local_costmap_collision_threshold") != 99:
            raise ValueError("局部 costmap 只应把 99/100 视为硬碰撞")
        if "tag_costmap_occupied_threshold" in task:
            raise ValueError("不得保留把软代价误作硬碰撞的旧阈值名")
        expected_post_action = {
            "post_action_sensor_timeout_s": 1.2,
            "post_action_retreat_speed_mps": 0.12,
            "protected_reverse_completion_tolerance_m": 0.005,
            "protected_reverse_timeout_margin_s": 1.0,
        }
        for key, expected in expected_post_action.items():
            value = finite_config_number(task.get(key), key)
            if not math.isclose(value, expected, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("{} 必须为 {}，保持动作后快速安全退出基线".format(
                    key, expected
                ))
        for obsolete_key in (
                "post_action_retreat_max_distance_m",
                "post_action_approach_heading_tolerance_deg"):
            if obsolete_key in task:
                raise ValueError("动作后退出不得恢复旧路线几何参数：{}".format(
                    obsolete_key
                ))
        field_validator_source = (
            PACKAGE_SCRIPT_DIRECTORY / "field_asset_validator.py"
        ).read_text(encoding="utf-8-sig")
        for obsolete_text in (
                "POST_ACTION_RETREAT_MAX_DISTANCE_M",
                "POST_ACTION_RETREAT_MIN_DISTANCE_M",
                "POST_ACTION_APPROACH_HEADING_TOLERANCE_RAD",
                "position_tolerance_m 必须小于",
                "动作后退出段"):
            if obsolete_text in field_validator_source:
                raise ValueError("field 路线验证仍保留旧路线几何门槛：{}".format(
                    obsolete_text
                ))
        if task.get("vision_pick_handoff_enabled") is not True:
            raise ValueError("完整比赛必须启用准备点 Tag 提前接管")
        handoff_timeout_s = finite_config_number(
            task.get("vision_pick_handoff_timeout_s"),
            "vision_pick_handoff_timeout_s")
        coarse_lateral_m = finite_config_number(
            task.get("vision_pick_coarse_lateral_threshold_m"),
            "vision_pick_coarse_lateral_threshold_m")
        coarse_pulse_s = finite_config_number(
            task.get("vision_pick_coarse_angular_pulse_max_s"),
            "vision_pick_coarse_angular_pulse_max_s")
        if not 0.2 <= handoff_timeout_s <= 3.0:
            raise ValueError("准备点 Tag 接管探测时间必须位于 [0.2,3.0]s")
        if not 0.005 <= coarse_lateral_m <= 0.08:
            raise ValueError("视觉粗调横向门限必须位于 [0.005,0.08]m")
        fine_pulse_s = finite_config_number(
            task.get("vision_pick_angular_pulse_max_s"),
            "vision_pick_angular_pulse_max_s")
        if not fine_pulse_s <= coarse_pulse_s <= 0.60:
            raise ValueError("视觉粗调旋转脉冲必须不短于精调且不超过 0.60s")
        coarse_distance_m = finite_config_number(
            task.get("vision_pick_coarse_distance_threshold_m"),
            "vision_pick_coarse_distance_threshold_m")
        coarse_linear_pulse_s = finite_config_number(
            task.get("vision_pick_coarse_linear_pulse_max_s"),
            "vision_pick_coarse_linear_pulse_max_s")
        fine_linear_pulse_s = finite_config_number(
            task.get("vision_pick_linear_pulse_max_s"),
            "vision_pick_linear_pulse_max_s")
        coarse_frames = task.get("vision_pick_coarse_post_pulse_frames")
        if not 0.01 <= coarse_distance_m <= 0.20:
            raise ValueError("视觉粗调前后门限必须位于 [0.01,0.20]m")
        if not fine_linear_pulse_s <= coarse_linear_pulse_s <= 1.50:
            raise ValueError("视觉粗调直线脉冲必须不短于精调且不超过 1.50s")
        if isinstance(coarse_frames, bool) or not isinstance(coarse_frames, int) or \
                not 1 <= coarse_frames <= task.get("vision_pick_post_pulse_frames", 0):
            raise ValueError("视觉粗调停车复核帧数必须位于精调帧数范围内")
        if "tag_max_alignment_translation_m" in task:
            raise ValueError("完整比赛不得再用固定累计平移值阻止逐脉冲安全视觉对中")

        drop_region = task.get("trash_bin_drop_region")
        expected_region_keys = {
            "enabled", "safe_drop_radius_mm", "candidate_step_mm",
            "preferred_arm_radius_mm", "base_distance_min_m",
            "base_distance_max_m", "approach_speed_mps",
            "yaw_tolerance_deg", "timeout_margin_s",
        }
        if not isinstance(drop_region, dict) or set(drop_region) != expected_region_keys:
            raise ValueError("trash_bin_drop_region 必须且只包含 9 个公开配置项")
        if drop_region.get("enabled") is not True:
            raise ValueError("正式比赛必须启用垃圾桶区域投放")
        safe_radius_mm = finite_config_number(
            drop_region.get("safe_drop_radius_mm"),
            "trash_bin_drop_region/safe_drop_radius_mm")
        candidate_step_mm = finite_config_number(
            drop_region.get("candidate_step_mm"),
            "trash_bin_drop_region/candidate_step_mm")
        preferred_radius_mm = finite_config_number(
            drop_region.get("preferred_arm_radius_mm"),
            "trash_bin_drop_region/preferred_arm_radius_mm")
        base_min_m = finite_config_number(
            drop_region.get("base_distance_min_m"),
            "trash_bin_drop_region/base_distance_min_m")
        base_max_m = finite_config_number(
            drop_region.get("base_distance_max_m"),
            "trash_bin_drop_region/base_distance_max_m")
        approach_speed_mps = finite_config_number(
            drop_region.get("approach_speed_mps"),
            "trash_bin_drop_region/approach_speed_mps")
        yaw_tolerance_deg = finite_config_number(
            drop_region.get("yaw_tolerance_deg"),
            "trash_bin_drop_region/yaw_tolerance_deg")
        timeout_margin_s = finite_config_number(
            drop_region.get("timeout_margin_s"),
            "trash_bin_drop_region/timeout_margin_s")
        if not 20.0 <= safe_radius_mm <= 50.0:
            raise ValueError("桶内安全圆必须位于 [20,50]mm，给 4cm 方块和桶沿留余量")
        if not 1.0 <= candidate_step_mm <= 10.0:
            raise ValueError("桶内候选搜索分度必须位于 [1,10]mm")
        if not 280.0 <= preferred_radius_mm <= 325.0:
            raise ValueError("机械臂优选工作半径必须位于 [280,325]mm")
        if not 0.30 <= base_min_m < base_max_m <= 0.38:
            raise ValueError("垃圾桶车心距离窗口必须位于 [0.30,0.38]m 且最小值小于最大值")
        if not 0.02 <= approach_speed_mps <= 0.10:
            raise ValueError("垃圾桶受保护直进速度必须位于 [0.02,0.10]m/s")
        if not 1.0 <= yaw_tolerance_deg <= 15.0:
            raise ValueError("垃圾桶固定航向门限必须位于 [1,15]°")
        if not 0.5 <= timeout_margin_s <= 5.0:
            raise ValueError("垃圾桶直进超时余量必须位于 [0.5,5.0]s")

        full_root = ET.parse(str(FULL_TASK_LAUNCH)).getroot()
        navigation_root = ET.parse(str(NAVIGATION_LAUNCH)).getroot()
        bringup_root = ET.parse(str(W2A_BRINGUP)).getroot()
        full_args = {
            argument.get("name"): argument.get("default")
            for argument in full_root.findall("./arg")
        }
        for argument_name in (
            "start_camera", "start_apriltag", "start_image_proc", "use_vision_alignment"
        ):
            if full_args.get(argument_name) != "true":
                raise ValueError("完整任务 {} 必须默认 true".format(argument_name))

        bringup_args = {
            argument.get("name"): argument.get("default")
            for argument in bringup_root.findall("./arg")
        }
        if bringup_args.get("start_camera") != "false":
            raise ValueError("W2A bringup 的相机必须默认关闭")
        if bringup_args.get("start_lidar") != "true":
            raise ValueError("W2A bringup 的雷达必须默认开启")
        camera_groups = [
            group for group in bringup_root.findall(".//group")
            if group.get("if") == "$(arg start_camera)"
        ]
        if not camera_groups or not any(
            group.find(".//node[@name='base_link_to_camera_link']") is not None
            for group in camera_groups
        ):
            raise ValueError("camera_link 静态 TF 必须与 start_camera 同开同关")
        lidar_groups = [
            group for group in bringup_root.findall(".//group")
            if group.get("if") == "$(arg start_lidar)"
        ]
        if not lidar_groups or not any(
            group.find(".//node[@name='base_link_to_laser_link']") is not None
            for group in lidar_groups
        ) or not any(
            group.find(
                ".//include[@file='$(find bluesea2)/launch/lidar_e200_w2a.launch']"
            ) is not None
            for group in lidar_groups
        ):
            raise ValueError("雷达驱动和 laser_link 静态 TF 必须与 start_lidar 同开同关")

        full_node = full_root.find(".//node[@type='restaurant_2026_node']")
        navigation_node = navigation_root.find(
            ".//node[@type='restaurant_navigation_only_node']"
        )
        if full_node is None or full_node.get("required") != "false":
            raise ValueError("完整任务节点不得 required，任务故障不能关闭整条 launch")
        if navigation_node is None or \
                navigation_node.get("required") != "$(arg segment_test)":
            raise ValueError(
                "仅导航节点只能在自动封口的 segment_test 中 required"
            )
        vision_param = full_node.find("./param[@name='use_vision_alignment']")
        if vision_param is None or vision_param.get("value") != "$(arg use_vision_alignment)":
            raise ValueError("完整任务节点必须显式接收 use_vision_alignment")

        launcher_text = RUN_SCRIPT.read_text(encoding="utf-8")
        launcher_defaults = launcher_text.split("usage()", 1)[0]
        for assignment in (
                "START_CAMERA=true", "START_APRILTAG=true",
                "START_IMAGE_PROC=true", "USE_VISION_ALIGNMENT=true"):
            if not re.search(r"(?m)^{}$".format(re.escape(assignment)),
                             launcher_defaults):
                raise ValueError("完整比赛启动器默认值缺少：{}".format(assignment))
        navigation_override = re.search(
            r'if \[\[ "\$NAVIGATION_ONLY" == true \]\]; then(?P<body>.*?)\nfi',
            launcher_text,
            re.DOTALL,
        )
        if navigation_override is None:
            raise ValueError("仅导航缺少参数解析后的视觉强制关闭块")
        for assignment in (
                "START_CAMERA=false", "START_APRILTAG=false",
                "START_IMAGE_PROC=false", "USE_VISION_ALIGNMENT=false"):
            if assignment not in navigation_override.group("body"):
                raise ValueError("仅导航没有强制关闭：{}".format(assignment))
        for required_text in (
            "--with-vision",
            "--no-vision",
            "check_skipped_build_freshness",
            '[[ "$input" -nt "$binary" ]]',
            "禁止 --skip-build 启动旧二进制",
            '"start_camera:=$START_CAMERA"',
            '"use_vision_alignment:=$USE_VISION_ALIGNMENT"',
        ):
            if required_text not in launcher_text:
                raise ValueError("统一启动脚本缺少：{}".format(required_text))
        task_source = (WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
                       "restaurant_2026.cpp").read_text(encoding="utf-8")
        if "costmapCenterIsClear(" not in task_source:
            raise ValueError("运行期 local costmap 必须按车心代价检查，禁止重复扫描 footprint")
        for forbidden_retreat_cap in (
                "post_action_retreat_max_distance_m_",
                "combined_distance_exceeds_limit",
                "navigation approach plus visual adjustment requires"):
            if forbidden_retreat_cap in task_source:
                raise ValueError("完整任务仍保留固定最大倒退距离：{}".format(
                    forbidden_retreat_cap))
        for removed_route_geometry in (
                "makeRetreatPlan", "retreatSegmentIsClear",
                "retreatAlongVerifiedApproach",
                "action_goal_return_to_previous_retries_",
                "post_action_approach_heading_tolerance_rad_"):
            if removed_route_geometry in task_source:
                raise ValueError("完整任务仍把相邻路线点当作直线退场约束：{}".format(
                    removed_route_geometry
                ))
        for required_direct_retreat in (
                "retreatDirectBaseMotion",
                "last_direct_base_forward_motion_m_",
                "recorded_direct_forward_m=",
                "protectedReverseDistance(current.label, commanded_distance"):
            if required_direct_retreat not in task_source:
                raise ValueError("实测直线运动退场链缺少：{}".format(
                    required_direct_retreat))
        for required_text in (
                'loadVisionPickTarget("vision_pick_targets/cup"',
                '"arm_sequences"', '"arm_bindings"',
                "parseSequences", "parseBindings",
                "waitForFreshTagMedian", "executeVisionMotionPulse",
                "vision_pick_odom_stale_timeout_s_",
                "vision_pick_final_verification_timeout_s_",
                "vision_pick_tag_batch_max_gap_s_", "TAG_BATCH_RESET",
                "TAG_BATCH_RECOVERY_WAIT", "TAG_BATCH_SAFETY_FAILED",
                "alignment_start_odom", "ALIGNMENT_RECHECK",
                "ALIGNMENT_VERIFY_START", "motion_deadline",
                "verification_deadline", "updateVisionForwardAdjustment",
                "ALIGNMENT_ODOM_SNAPSHOT_MISSED",
                "VISION_BASE_ADJUSTMENT",
                "ALIGNMENT_ACCEPTED",
                "probeVisionHandoff", "VISION_HANDOFF_ACCEPTED",
                "VISION_HANDOFF_FALLBACK",
                "vision_pick_coarse_angular_pulse_max_s_",
                "vision_pick_coarse_distance_threshold_m_",
                "vision_pick_coarse_linear_pulse_max_s_",
                "vision_pick_coarse_post_pulse_frames_",
                "robotLeftMetersFromArmServiceXMillimeters",
                "armServiceXMillimetersFromRobotLeftMeters",
                "tagObjectInArmAxes", "lookupTransform(vision_arm_frame_",
                "resolveBoundArmSequence", "validateArmSequence",
                "executeBoundArmSequence", "ARM_SEQUENCE_START",
                "ARM_SEQUENCE_END", "ARM_SEQUENCE_POINT_INVALID",
                "VISION_NAV_ALIGNMENT_ACCEPTED",
                "VISION_NAV_ALIGNMENT_REQUIRED",
                "VISION_ARM_RESIDUAL_APPLIED",
                "armSegmentIsReachable",
                "approachTrashBinDropRegion",
                "TRASH_DROP_REGION_ACCEPTED",
                "TRASH_DROP_REGION_ROLLBACK",
                "buildTrashDropPlan", "active_trash_drop_plan_",
                "protected_reverse_completion_tolerance_m_",
                "protected_reverse_timeout_margin_s_"):
            if required_text not in task_source:
                raise ValueError("完整比赛视觉/机械臂安全链缺少：{}".format(
                    required_text))
        if "tag_max_alignment_translation_m_" in task_source:
            raise ValueError("完整比赛仍用固定累计平移值阻止逐脉冲安全视觉对中")
        alignment_start = task_source.index("  bool alignToTag(")
        alignment_end = task_source.index(
            "  bool resolveBoundArmSequence(", alignment_start
        )
        alignment_body = task_source[alignment_start:alignment_end]
        if not re.search(
                r'"alignment_stopped_median",\s*settled_sample,\s*'
                r'verification_deadline',
                alignment_body,
        ):
            raise ValueError("完整比赛最终停车帧没有使用独立零速截止时间")
        if re.search(
                r'"alignment_stopped_median",\s*settled_sample,\s*'
                r'motion_deadline',
                alignment_body,
        ):
            raise ValueError("完整比赛最终停车帧错误复用非零运动截止时间")
        if "if (verification_deadline.isZero())" not in alignment_body:
            raise ValueError("完整比赛必须只建立一次最终复核截止时间")
        if "robotLeftMetersFromArmServiceXMillimeters(target.x)" not in alignment_body:
            raise ValueError("完整比赛底盘对中没有把 ArmPosition 右正 x 转成 ROS 左正")
        if "target.x / 1000.0" in alignment_body:
            raise ValueError("完整比赛仍把 ArmPosition 右正 x 误当作 ROS 左正")
        if not re.search(
                r'std::fabs\(lateral_error\) <= tag_lateral_tolerance_m_\s*&&\s*'
                r'std::fabs\(distance_error\) <= tag_distance_tolerance_m_',
                alignment_body,
        ):
            raise ValueError("完整比赛没有把左右/前后标称窗口作为视觉停车条件")
        for forbidden in (
                "validateVisionTerminalTarget(",
                "findForwardCorrectionToVisionTerminal(",
                "VISION_TERMINAL_ACCEPTED",
                "VISION_TERMINAL_BASE_PLAN"):
            if forbidden in task_source:
                raise ValueError("完整比赛仍保留动态机械臂视觉终点：{}".format(
                    forbidden))

        grab_start = task_source.index("  bool grabObject(")
        grab_end = task_source.index("  bool placeTrash(", grab_start)
        grab_body = task_source[grab_start:grab_end]
        alignment_result_index = grab_body.find(
            "const bool alignment_succeeded = alignToTag("
        )
        snapshot_index = grab_body.find(
            "action_arm_motion_start_ = captureMotionSnapshot();",
            alignment_result_index,
        )
        adjustment_event_index = grab_body.find(
            '"VISION_BASE_ADJUSTMENT"', snapshot_index
        )
        failure_check_index = grab_body.find(
            "if (!alignment_succeeded)", adjustment_event_index
        )
        if not (
                0 <= alignment_result_index < snapshot_index <
                adjustment_event_index < failure_check_index
        ):
            raise ValueError(
                "视觉成功或失败后必须先保存真实位移和机械臂起点，再处理失败"
            )
        sequence_index = grab_body.find(
            "executeBoundArmSequence(", failure_check_index
        )
        if sequence_index <= failure_check_index:
            raise ValueError("视觉对中后没有执行 YAML 绑定的机械臂动作表")
        for required_residual_offset in (
                "measured_left_m - nominal_left_m",
                "armServiceXMillimetersFromRobotLeftMeters(",
                "measured_object_forward_mm - nominal_target.y",
                '"VISION_ARM_RESIDUAL_APPLIED"'):
            if required_residual_offset not in grab_body[
                    failure_check_index:sequence_index]:
                raise ValueError(
                    "视觉成功后机械臂没有应用可达的中心残差：{}".format(
                        required_residual_offset))
        sequence_call_end = grab_body.find(");", sequence_index)
        sequence_call = grab_body[
            sequence_index:sequence_call_end + 2
        ]
        if "task_offset_x_mm, task_offset_y_mm, 0.0" not in sequence_call:
            raise ValueError("视觉中心残差没有作为 task-frame 偏移传给动作表")
        for measured_value in (
                "measured_object_left_mm", "measured_object_forward_mm"):
            if measured_value in sequence_call:
                raise ValueError("视觉原始量不得绕过 task-frame 残差转换直接传给动作表")

        compensation_start = task_source.index(
            "  bool prepareArmPoseCompensation("
        )
        compensation_end = task_source.index(
            "  bool buildTrashDropPlan(", compensation_start
        )
        compensation_body = task_source[compensation_start:compensation_end]
        if (
                "active_arm_correction_x_mm_ = arm_x_right_correction_mm;"
                not in compensation_body
                or "armServiceXMillimetersFromRobotLeftMeters(correction_left_m)"
                not in compensation_body
        ):
            raise ValueError("无视觉停车补偿没有在唯一边界转换为 ArmPosition 右正 x")
        if "active_arm_correction_x_mm_ = correction_left_m * 1000.0" in compensation_body:
            raise ValueError("无视觉停车补偿仍把 ROS 左正量直接交给机械臂")

        drop_plan_start = task_source.index(
            "  bool buildTrashDropPlan(", compensation_end
        )
        drop_plan_end = task_source.index(
            "  RouteNavigationResult approachTrashBinDropRegion(", drop_plan_start
        )
        drop_plan_body = task_source[drop_plan_start:drop_plan_end]
        if "armServiceXMillimetersFromRobotLeftMeters(bin_left_m)" not in drop_plan_body:
            raise ValueError("垃圾桶 ROS 左正位置没有转换为 ArmPosition 右正 x")
        tag_callback_start = task_source.index("  void tagCallback(")
        tag_callback_end = task_source.index(
            "  bool refreshActionLocalization", tag_callback_start)
        if ".orientation" in task_source[tag_callback_start:tag_callback_end]:
            raise ValueError("完整比赛不得读取二维码姿态角")

        arm_sequence_start = task_source.index("  bool executeArmSequence(")
        arm_service_start = task_source.index(
            "  bool callServiceWithTimeout(", arm_sequence_start
        )
        arm_sequence_body = task_source[arm_sequence_start:arm_service_start]
        route_wait_start = task_source.index(
            "  bool waitStopped(", arm_service_start
        )
        arm_wait_start = task_source.index(
            "  bool waitStoppedForArm(", route_wait_start
        )
        arm_service_body = task_source[arm_service_start:route_wait_start]
        arm_helpers_start = task_source.index(
            "  bool callPosition(", arm_wait_start
        )
        arm_helpers_end = task_source.index(
            "  void publishStop(", arm_helpers_start
        )
        arm_helpers_body = task_source[arm_helpers_start:arm_helpers_end]
        if "remainingRouteSeconds()" in arm_service_body:
            raise ValueError("机械臂服务仍被路线/视觉移动预算裁剪")
        if "const double allowed = arm_service_timeout_s_;" not in arm_service_body:
            raise ValueError("机械臂服务没有保留独立有限看门狗")
        if "return waitStopped(duration_s, action, false);" not in task_source[
                arm_wait_start:arm_helpers_start]:
            raise ValueError("机械臂稳定等待没有显式绕开路线移动预算")
        if "waitStopped(" in arm_sequence_body or "waitStopped(" in arm_helpers_body:
            raise ValueError("机械臂链仍直接调用受路线预算约束的停车等待")
        for required_arm_wait in (
                "waitStoppedForArm(settle_s",
                "waitStoppedForArm(step.seconds"):
            if required_arm_wait not in arm_sequence_body:
                raise ValueError("机械臂阶段等待缺少：{}".format(
                    required_arm_wait
                ))

        reverse_condition = (
            "progress + protected_reverse_completion_tolerance_m_ >= distance_m"
        )
        if reverse_condition not in task_source:
            raise ValueError("受保护后退没有使用毫米级完成容差")
        reverse_tolerance = expected_post_action[
            "protected_reverse_completion_tolerance_m"
        ]
        observed_target_m = 0.071366
        observed_progress_m = 0.067
        clearly_short_progress_m = 0.060
        if observed_progress_m + reverse_tolerance < observed_target_m:
            raise ValueError("5mm 后退完成容差仍会误拒绝已完成约 67/71.4mm 的实测场景")
        if clearly_short_progress_m + reverse_tolerance >= observed_target_m:
            raise ValueError("后退完成容差过宽，会错误接受明显不足的 60/71.4mm 场景")
        for forbidden_text in (
                'loadPickProfile("cup_pick"', 'loadPickProfile("trash_pick"',
                "vision_disabled_use_localization_compensated_xyz"):
            if forbidden_text in task_source:
                raise ValueError("完整比赛仍保留旧抓取分支：{}".format(
                    forbidden_text))
        run_index = task_source.find("int run()")
        dependency_index = task_source.find("waitForDependencies()", run_index)
        initial_fold_index = task_source.find('foldArm("initialization")')
        perception_restore_index = task_source.find(
            'restoreNavigationPerception("initialization")', initial_fold_index
        )
        route_validation_index = task_source.find(
            "validateRouteAgainstMap()", perception_restore_index
        )
        precheck_end_index = task_source.find('publishEvent("PRECHECK_END"')
        if initial_fold_index < 0:
            raise ValueError("完整任务预检必须执行 idle binding")
        if task_source.count('foldArm("initialization")') != 1:
            raise ValueError("初始化回收只能执行一次，开始服务后不得重复摆臂")
        startup_order = (
            run_index,
            dependency_index,
            initial_fold_index,
            perception_restore_index,
            route_validation_index,
            precheck_end_index,
        )
        if any(index < 0 for index in startup_order) or list(startup_order) != sorted(startup_order):
            raise ValueError(
                "完整任务启动顺序必须为依赖/定位 → 直接回收 → 恢复感知 → "
                "静态路线检查 → PRECHECK_END"
            )
        wait_definition_index = task_source.find("  bool waitForDependencies()")
        wait_definition_end = task_source.find("\n  void mapCallback", wait_definition_index)
        if wait_definition_index < 0 or wait_definition_end < 0:
            raise ValueError("无法定位 waitForDependencies 函数边界")
        wait_definition = task_source[wait_definition_index:wait_definition_end]
        if "localCostmapIsClear(" in wait_definition:
            raise ValueError("首次机械臂回收前不得用 local costmap 新鲜度或碰撞检查阻塞启动")
        if 'zeroArm("initialization")' in task_source or "arm_zero_client_" in task_source:
            raise ValueError("完整任务不得在开始时调用会让机械臂直立的 zero_service")
        for forbidden_text in (
                "arm_open_client_.waitForExistence",
                "arm_close_client_.waitForExistence",
                "claw_position_client_.waitForExistence",
                "arm_release_client_.waitForExistence"):
            if forbidden_text in task_source:
                raise ValueError("启动阶段不得预检整套机械臂服务：{}".format(
                    forbidden_text
                ))
        for required_text in (
                'fail("initial arm fold command")',
                'fail("initial navigation perception restore")',
                "const double allowed = route_started_",
                ": startup_timeout_s_",
                "fresh_scan_seen=",
                "fresh_costmap_seen=",
                "fresh_scan_and_costmap_processing_cycles",
                'getParam("/move_base/local_costmap/update_frequency"'):
            if required_text not in task_source:
                raise ValueError("初始化折叠/感知恢复链缺少：{}".format(required_text))
        for required_text in (
                "deriveArmSequenceTemplates",
                "trash_drop_template_valid_",
                'executeBoundArmSequence(\n        "drop_trash"',
                "arm_recovery_motion_blocked_ = true",
                '"protected_arm_sequence_incomplete"'):
            if required_text not in task_source:
                raise ValueError("完整任务垃圾桶退出保护缺少：{}".format(required_text))

        base_driver_text = BASE_DRIVER_SOURCE.read_text(encoding="utf-8")
        for required_text in (
                "ID_GET_SERVO_INFO", "request_servo_positions",
                "publish_servo_positions_if_updated", "servo_pos_update_count",
                "single servo id=%u,angle=%d,speed=%u"):
            if required_text not in base_driver_text:
                raise ValueError("底盘驱动缺少舵机位置反馈链：{}".format(required_text))
        base_params = load_yaml_mapping(BASE_DRIVER_PARAMS, "底盘驱动参数")
        if base_params.get("servo_positions_topic") != "/servo_positions":
            raise ValueError("底盘驱动必须在 /servo_positions 发布六路反馈")
        feedback_rate = finite_config_number(
            base_params.get("servo_feedback_rate_hz"), "servo_feedback_rate_hz")
        if not 1.0 <= feedback_rate <= 50.0:
            raise ValueError("servo_feedback_rate_hz 必须位于 [1,50]")
        for parameter_name in (
                "servo_command_guard_s", "servo_feedback_resume_delay_s"):
            quiet_window_s = finite_config_number(
                base_params.get(parameter_name), parameter_name)
            if not 0.005 <= quiet_window_s <= 0.2:
                raise ValueError("{} 必须位于 [0.005,0.2]".format(
                    parameter_name))
        for required_text in (
                "wait_for_servo_command_quiet_window",
                "pause_servo_feedback_after_command",
                "servo_feedback_resume_wall"):
            if required_text not in base_driver_text:
                raise ValueError("底盘驱动缺少舵机控制/反馈串口避让：{}".format(
                    required_text))

        arm_control_text = ARM_CONTROL_SOURCE.read_text(encoding="utf-8")
        for required_text in (
                "servo_feedback_callback", "wait_for_claw_open_feedback",
                "wait_for_last_command_feedback", "servo_position_callback",
                "arm_position_stream_service",
                "arm_position_stream_callback",
                "release_open_feedback_threshold", "stable_samples",
                "Waiting for servo feedback during", '<< " error="',
                "resendLastCommand", "SERVO_COMMAND_RETRY",
                "command_feedback_retry_min_progress"):
            if required_text not in arm_control_text:
                raise ValueError("机械臂松爪反馈门禁缺少：{}".format(required_text))
        stream_callback_start = arm_control_text.index(
            "bool ControlCenter::arm_position_stream_callback")
        stream_callback_end = arm_control_text.index(
            "bool ControlCenter::grab_callback", stream_callback_start)
        stream_callback_body = arm_control_text[
            stream_callback_start:stream_callback_end]
        for required_text in (
                "inverseHorizentalFind", "inverseMoveToPut",
                "arm path stream command"):
            if required_text not in stream_callback_body:
                raise ValueError(
                    "机械臂内部插值服务缺少：{}".format(required_text))
        if "wait_for_last_command_feedback" in stream_callback_body:
            raise ValueError("机械臂内部插值服务不得逐采样等待到位反馈")
        if "ServoPosition.srv" not in UPROS_MESSAGE_CMAKE.read_text(encoding="utf-8"):
            raise ValueError("upros_message 没有生成 ServoPosition.srv")
        servo_service_text = SERVO_POSITION_SERVICE.read_text(encoding="utf-8")
        for required_text in ("uint8 servo_id", "int16 target_angle",
                              "bool success", "int32 actual_angle"):
            if required_text not in servo_service_text:
                raise ValueError("ServoPosition.srv 缺少：{}".format(required_text))
        arm_launch_root = ET.parse(str(ARM_CONTROL_LAUNCH)).getroot()
        arm_node = arm_launch_root.find(".//node[@type='upros_arm_control']")
        if arm_node is None:
            raise ValueError("机械臂控制 launch 缺少 upros_arm_control 节点")
        arm_params = {
            parameter.get("name"): parameter.get("value")
            for parameter in arm_node.findall("./param")
        }
        expected_feedback_params = {
            "servo_feedback_topic": "/servo_positions",
            "release_open_feedback_threshold": "550",
            "release_feedback_stable_samples": "3",
            "release_feedback_timeout_s": "3.0",
            "command_feedback_stable_samples": "1",
            "command_feedback_timeout_s": "20.0",
            "command_feedback_retry_count": "2",
            "command_feedback_retry_interval_s": "1.5",
            "command_feedback_retry_min_progress": "5",
            "command_feedback_tolerance_servo_1": "30",
            "command_feedback_tolerance_servo_2": "70",
            "command_feedback_tolerance_servo_3": "60",
            "command_feedback_tolerance_servo_4": "50",
            "command_feedback_tolerance_servo_5": "30",
            "command_feedback_tolerance_servo_6": "50",
        }
        for parameter_name, expected_value in expected_feedback_params.items():
            if arm_params.get(parameter_name) != expected_value:
                raise ValueError("机械臂反馈参数 {} 必须为 {}".format(
                    parameter_name, expected_value))
        feedback_timeout_s = float(arm_params["command_feedback_timeout_s"])
        arm_service_timeout_s = finite_config_number(
            task.get("arm_service_timeout_s"), "arm_service_timeout_s")
        if arm_service_timeout_s < feedback_timeout_s + 5.0:
            raise ValueError(
                "完整任务机械臂服务看门狗必须比底层反馈确认至少多 5 秒")
        for required_text in (
                "upros_message::ServoPosition", "servo_position_client_",
                "callServoPosition",
                "arm_position_stream_client_", "sendStreamPosition",
                "ARM_PATH_WAYPOINT_CONFIRMED",
                "arm path stream service preflight",
                "arm_command_confirmation_failure_latched_",
                "ARM_CONFIRMATION_LATCHED",
                "arm_command_unconfirmed_latched",
                "ARM_SEQUENCE_STEP_CONFIRMED",
                "next_command_allowed=true",
                "point.task_reference_name",
                "selector.empty() ? \"none\" : selector"):
            if required_text not in task_source:
                raise ValueError("完整任务单舵机反馈链缺少：{}".format(required_text))
        path_start = task_source.index("  bool callPositionPath(")
        path_end = task_source.index("  bool callClawPosition(", path_start)
        path_body = task_source[path_start:path_end]
        for required_text in (
                "sendStreamPosition(", "sendPosition(confirmed_client",
                "sample < sample_count", "ARM_PATH_WAYPOINT_CONFIRMED"):
            if required_text not in path_body:
                raise ValueError(
                    "完整任务 path 显式点反馈边界缺少：{}".format(
                        required_text))
        if "sendPosition(client, target" in path_body:
            raise ValueError("完整任务仍在让每个内部插值点阻塞等待反馈")
        if "servo_pub_" in task_source or "upros_message::SingleServo" in task_source:
            raise ValueError("完整任务不得绕过反馈服务直接发布单舵机命令")
        if "Arm rejected unreachable target" in task_source or \
                "Arm position service did not confirm the target" not in task_source:
            raise ValueError("完整任务不得把反馈未确认误报为目标不可达")

        drop_header_text = TRASH_DROP_REGION_HEADER.read_text(encoding="utf-8")
        for required_text in (
                "struct RegionConfig", "struct DropPlan", "findDropPlan",
                "safe_drop_radius_mm", "preferred_arm_radius_mm",
                "CandidateValidator", "candidate_validator",
                "bin_x_right_mm", "offset_x_right",
                "output.bin_offset_left_mm = -offset_x_right",
                "bin_offset_left_mm", "bin_offset_forward_mm"):
            if required_text not in drop_header_text:
                raise ValueError("垃圾桶区域选点头文件缺少：{}".format(required_text))
        for forbidden_text in ("point_validator", "segment_validator"):
            if forbidden_text in drop_header_text:
                raise ValueError(
                    "垃圾桶选点仍把普通 move 当成直线轨迹：{}".format(
                        forbidden_text))
        run_script_text = RUN_SCRIPT.read_text(encoding="utf-8")
        for required_header in ("arm_sequence.hpp", "trash_drop_region.hpp"):
            if required_header not in run_script_text:
                raise ValueError(
                    "--skip-build 新旧二进制门禁缺少 {}".format(
                        required_header))
    except (OSError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("完整比赛视觉 do 启动链错误：{}".format(error))


def validate_manual_arm_single_source(errors):
    """确保任意命名动作表、人工入口和完整任务共用同一套解释器。"""
    try:
        old_config = TASK_CONFIG.with_name("manual_arm_sequences.yaml")
        if old_config.exists():
            raise ValueError("弃用的 manual_arm_sequences.yaml 不得继续存在")
        task = load_yaml_mapping(TASK_CONFIG, "正式机械臂配置")
        sequences = task.get("arm_sequences")
        bindings = task.get("arm_bindings")
        if not isinstance(sequences, dict) or not isinstance(bindings, dict):
            raise ValueError("正式配置必须包含 arm_sequences/arm_bindings")
        for binding in (
                "idle", "collect_cup", "pick_trash", "drop_trash",
                "vision_cup", "vision_trash"):
            sequence_name = bindings.get(binding)
            if not isinstance(sequence_name, str) or sequence_name not in sequences:
                raise ValueError(
                    "arm_bindings/{} 必须指向已有动作表".format(binding))

        common_text = ARM_SEQUENCE_COMMON.read_text(encoding="utf-8-sig")
        for required in (
                '"restaurant_2026.yaml"', "load_arm_sequence",
                "load_bound_sequence", "arm_sequence_names",
                "execute_action_path",
                "arm_sequences", "arm_bindings", "timing_from_task_config",
                "ArmPosition", "ClawPosition", "ServoPosition",
                "arm_position_service", "arm_position_stream_service",
                "position_stream_service", "显式点逐点反馈确认",
                "claw_position_service",
                "servo_position_service",
                "actual_angle", "允许执行下一条动作",
                'elif action == "wait"', 'raw.get("targets")',
                "selector not in targets"):
            if required not in common_text:
                raise ValueError("人工机械臂公共入口缺少：{}".format(required))
        move_path_start = common_text.index("    def move_path(")
        move_path_end = common_text.index(
            "    def rotate_servo(", move_path_start)
        move_path_body = common_text[move_path_start:move_path_end]
        for required in (
                "self.position_stream_service", "self.position_service",
                "for sample in range(1, sample_count)",
                "显式点 {waypoint_number}"):
            if required not in move_path_body:
                raise ValueError(
                    "Python path 显式点反馈边界缺少：{}".format(required))
        if "self._send_position(self.position_service, target)" in move_path_body:
            raise ValueError("Python path 仍在让每个内部插值点阻塞等待反馈")
        for forbidden in (
                "manual_arm_sequences.yaml", "finish_grip_angle",
                "finish_grip_speed", "pick_waypoints", "trash_waypoints",
                "vision_pick_paths", "load_nominal_action_path",
                "SingleServo", "servo_pub"):
            if forbidden in common_text:
                raise ValueError("人工公共入口仍引用旧配置字段：{}".format(forbidden))

        generic_text = MANUAL_ARM_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                "arm_sequence_names", "load_arm_sequence",
                "execute_action_path", "--list", "--execute",
                "--target", "selector=args.target",
                'parser.add_argument("sequence"'):
            if required not in generic_text:
                raise ValueError("通用人工机械臂入口缺少：{}".format(required))
        cmake_text = PACKAGE_CMAKE.read_text(encoding="utf-8-sig")
        for script in ("scripts/manual_arm_sequence.py",):
            if script not in cmake_text:
                raise ValueError("catkin_install_python 缺少 {}".format(script))
        for document_path in MANUAL_ARM_DOCUMENTS:
            document_text = document_path.read_text(encoding="utf-8-sig")
            if "restaurant_2026.yaml" not in document_text:
                raise ValueError("{} 未说明唯一正式机械臂配置".format(
                    document_path.name))
            for required in ("arm_sequences", "arm_bindings"):
                if required not in document_text:
                    raise ValueError("{} 未说明通用机械臂动作表：{}".format(
                        document_path.name, required))
            for forbidden in ("manual_arm_sequences.yaml",):
                if forbidden in document_text:
                    raise ValueError("{} 仍引用弃用配置：{}".format(
                        document_path.name, forbidden))
    except (OSError, ValueError, yaml.YAMLError) as error:
        errors.append("人工机械臂单一配置源错误：{}".format(error))


def validate_workspace_isolation_and_preservation(errors):
    """确保只有三个操作者入口，并保留部署/停止/地图安全门禁。"""
    try:
        deploy_text = DEPLOY_SCRIPT.read_text(encoding="utf-8-sig")
        flash_text = FLASH_SCRIPT.read_text(encoding="utf-8-sig")
        run_text = RUN_SCRIPT.read_text(encoding="utf-8-sig")
        mapping_text = MAPPING_START_SCRIPT.read_text(encoding="utf-8-sig")
        stop_text = STOP_SCRIPT.read_text(encoding="utf-8-sig")

        expected_entries = {"flash_robot.bat", "mapping.sh", "run.sh"}
        actual_entries = {
            path.name for path in ENTRY_SCRIPT_DIRECTORY.iterdir() if path.is_file()
        }
        if actual_entries != expected_entries:
            raise ValueError(
                "scripts 顶层只能保留三个操作者入口；当前差异：{}".format(
                    sorted(actual_entries.symmetric_difference(expected_entries))
                )
            )

        removed_assets = (
            WORKSPACE / "scripts" / "internal" / "check_arm_pose.py",
            WORKSPACE / "src" / "restaurant_3d_clean" / "launch" /
            "arm_calibration.launch",
            WORKSPACE / "src" / "restaurant_3d_clean" / "launch" /
            "vision_tag_diagnostic.launch",
            PACKAGE_SCRIPT_DIRECTORY / "manual_cup_sequence.py",
            PACKAGE_SCRIPT_DIRECTORY / "manual_trash_sequence.py",
            PACKAGE_SCRIPT_DIRECTORY / "vision_tag_diagnostic.py",
            PACKAGE_DOC_DIRECTORY / "餐厅3D清洁-技术文档-修订草稿.docx",
            PACKAGE_DOC_DIRECTORY / "餐厅3D清洁-技术文档-修订草稿-v2.docx",
        )
        for removed_asset in removed_assets:
            if removed_asset.exists() and not is_git_ignored(removed_asset):
                raise ValueError(
                    "已由正式入口替代的废弃资产不得恢复：{}".format(
                        removed_asset.relative_to(WORKSPACE)))

        # 当前操作文档不得继续给出已经移入 internal 或删除的旧入口命令；
        # 历史 codex-work 日志不在此门禁内，避免篡改当时事实。
        forbidden_document_commands = (
            "scripts/restaurant_tools", "scripts/build_and_run_restaurant",
            "scripts/start_mapping_session", "scripts/start_navigation_field_calibration",
            "scripts/start_field_frame_preview", "scripts/stop_restaurant_navigation",
            "scripts/start_vision", "scripts/stop_vision",
            "arm_calibration.launch", "vision_tag_diagnostic.launch",
            "manual_cup_sequence.py", "manual_trash_sequence.py",
            "scripts/internal/check_arm_pose.py", "scripts/check_arm_pose.py",
        )
        current_documents = [REPOSITORY / "README.md"] + sorted(
            PACKAGE_DOC_DIRECTORY.glob("*.md"))
        for document in current_documents:
            text = document.read_text(encoding="utf-8-sig")
            for forbidden in forbidden_document_commands:
                if forbidden in text:
                    raise ValueError(
                        "{} 仍给出弃用入口命令：{}".format(
                            document.name, forbidden))

        for internal_path in (
            DEPLOY_SCRIPT,
            INTERNAL_SCRIPT_DIRECTORY / "ssh_common.ps1",
            MAPPING_WATCHDOG_SCRIPT,
            MAPPING_TELEOP_SCRIPT,
            NAVIGATION_CALIBRATION_SCRIPT,
            INTERNAL_SCRIPT_DIRECTORY / "preview_field.sh",
            STOP_SCRIPT,
        ):
            if not internal_path.is_file():
                raise ValueError("缺少仍在使用的内部安全实现：{}".format(
                    internal_path.relative_to(WORKSPACE)))

        for mode in ("navigation)", "navigation-arm)", "full)", "vision-arm)"):
            if mode not in run_text:
                raise ValueError("run.sh 缺少运行模式：{}".format(mode[:-1]))
        for required_text in (
                "internal/stop_run.sh", "--confirm-route", "--skip-build",
                "START_ARM=true", "START_ARM=false", "NAVIGATION_ONLY=true",
                "trash_drop_region.hpp", "restore_misplaced_map_directory_if_safe",
                "before.sha256", "FAILED_HASH_ROLLED_BACK",
                "VISION_ONLY=true", "vision_guided_pick.launch",
                "auto_detect_object:=true", "one_shot:=true",
                "object_type:=auto", "tag_id:=0"):
            if required_text not in run_text:
                raise ValueError("run.sh 缺少模式或安全门禁：{}".format(required_text))
        for locale_text in (
                "export LANG=C.UTF-8", "export LC_ALL=C.UTF-8",
                "export PYTHONIOENCODING=UTF-8", "export PYTHONUTF8=1"):
            if locale_text not in run_text or locale_text not in mapping_text:
                raise ValueError("运行/建图入口缺少统一 UTF-8 环境：{}".format(
                    locale_text))

        for command in ("map)", "calibrate)", "preview)", "manual-map)"):
            if command not in mapping_text:
                raise ValueError("mapping.sh 缺少子命令：{}".format(command[:-1]))
        for required_text in (
                "internal/mapping_watchdog.sh", "internal/mapping_teleop.py",
                "internal/calibrate_field.sh", "internal/preview_field.sh",
                "generate_manual_field_map.py", ".deployments/build.lock",
                ".deployments/active.lock"):
            if required_text not in mapping_text:
                raise ValueError("mapping.sh 缺少安全实现：{}".format(required_text))

        for required_text in (
                "internal\\deploy_workspace.ps1", "-PreserveRemoteMaps",
                "-AllowMapOverwrite", "-PreserveRemoteRoute", "-Build"):
            if required_text not in flash_text:
                raise ValueError("flash_robot.bat 缺少部署保护：{}".format(required_text))

        for required_text in (
            "[switch]$PreserveRemoteRoute",
            "PRESERVE_REMOTE_ROUTE='__PRESERVE_REMOTE_ROUTE__'",
            "preserved-navigation-route.yaml",
            "navigation_route_2026[.]yaml$",
            ".Replace('__PRESERVE_REMOTE_ROUTE__', $preserveRemoteRouteValue)",
            "[ValidateSet('Full', 'FieldFrame', 'Mapping')]",
            "scripts/internal/mapping_teleop.py",
            "src/restaurant_3d_clean/scripts/mapping_diagnostics_logger.py",
            "src/restaurant_3d_clean/rviz/mapping_diagnostics.rviz",
            "src/restaurant_3d_clean/launch/mapping_session.launch",
            "src/upros_navigation/launch/gmapping.launch",
            "src/upros_navigation/launch/view_nav.launch",
            "src/restaurant_3d_clean/config/manual_field_map_2026.yaml",
            "src/restaurant_3d_clean/config/localization_recovery_2026.yaml",
            "src/restaurant_3d_clean/include/restaurant_3d_clean/localization_matcher.hpp",
            "src/restaurant_3d_clean/include/restaurant_3d_clean/localization_recovery.hpp",
            "src/restaurant_3d_clean/include/restaurant_3d_clean/trash_drop_region.hpp",
            "src/restaurant_3d_clean/scripts/generate_manual_field_map.py",
            "src/upros_navigation/maps/restaurant_2026.pgm",
            "src/upros_navigation/maps/restaurant_2026.yaml",
            "远端已有地图，但缺少本次正式命名资产",
            "src/restaurant_3d_clean/scripts/restaurant_route_marker_publisher.py",
            "src/restaurant_3d_clean/scripts/plot_restaurant_run.py",
            "src/upros_navigation/config/costmap/global_costmap_params.yaml",
            "src/upros_navigation/config/costmap/local_costmap_params.yaml",
            "src/upros_navigation/config/costmap/prohibition_areas.yaml",
            "src/upros_navigation/config/move_base_params.yaml",
            "src/upros_navigation/config/planner/global_planner_params.yaml",
            "src/upros_navigation/launch/include/amcl.launch.xml",
            "src/upros_navigation/launch/include/move_base.launch.xml",
            "src/upros_navigation/launch/navigation.launch",
            "scripts/internal/calibrate_field.sh",
            "restore_orbbec_runtime_links",
            "libOrbbecSDK.so.1.10.8",
            "libOrbbecSDK.so.1.10 not found",
            "libdepthengine.so.2.0",
        ):
            if required_text not in deploy_text:
                raise ValueError("事务部署器缺少受控文件或保留门禁：{}".format(required_text))

        for script_name, script_text in (
            ("停止脚本", stop_text),
            ("事务部署器", deploy_text),
        ):
            for required_text in (
                "prefix%%:*",
                "*/restaurant_2026_ws*/devel",
                "*/restaurant_2026_ws*/src",
            ):
                if required_text not in script_text:
                    raise ValueError("{}缺少副本隔离逻辑：{}".format(
                        script_name, required_text
                    ))
        for required_text in (
                "vision_guided_pick", "[r]estaurant_vision_guided_pick"):
            if required_text not in stop_text:
                raise ValueError(
                    "停止脚本缺少视觉专项归属清理：{}".format(required_text))
        stop_guard = stop_text.find("if ((${#launch_pids[@]} == 0))")
        zero_velocity = stop_text.find("rostopic pub -1 /cmd_vel")
        if stop_guard < 0 or zero_velocity < 0 or stop_guard > zero_velocity:
            raise ValueError("停止脚本必须先确认正式工作空间 launch，再发布零速度")
    except (OSError, ValueError) as error:
        errors.append("精简入口或工作空间隔离错误：{}".format(error))


def validate_navigation_footprint_consistency(errors):
    """防止车体模型、1cm 避障和人工航向单位再次发生分叉。"""
    try:
        costmap = load_yaml_mapping(COSTMAP_CONFIG, "costmap 配置")
        local_costmap_root = load_yaml_mapping(LOCAL_COSTMAP_CONFIG, "局部 costmap 配置")
        global_costmap_root = load_yaml_mapping(GLOBAL_COSTMAP_CONFIG, "全局 costmap 配置")
        teb_root = load_yaml_mapping(TEB_CONFIG, "TEB 配置")
        route = load_yaml_mapping(ROUTE_CONFIG, "路线配置")
        task = load_yaml_mapping(TASK_CONFIG, "完整任务配置")
        recovery_root = load_yaml_mapping(
            LOCALIZATION_RECOVERY_CONFIG, "自动定位恢复配置"
        )
        recovery = recovery_root.get("localization_recovery")
        if not isinstance(recovery, dict):
            raise ValueError("自动定位恢复配置缺少 localization_recovery")
        teb = teb_root.get("TebLocalPlannerROS")
        if not isinstance(teb, dict):
            raise ValueError("TEB 配置缺少 TebLocalPlannerROS")
        local_costmap = local_costmap_root.get("local_costmap")
        if not isinstance(local_costmap, dict):
            raise ValueError("局部 costmap 配置缺少 local_costmap")
        global_costmap = global_costmap_root.get("global_costmap")
        if not isinstance(global_costmap, dict):
            raise ValueError("全局 costmap 配置缺少 global_costmap")
        teb_footprint = teb.get("footprint_model")
        inflation_layer = costmap.get("inflation_layer")
        if not isinstance(teb_footprint, dict) or not isinstance(inflation_layer, dict):
            raise ValueError("TEB footprint_model 或 costmap inflation_layer 缺失")
        if "footprint" in costmap:
            raise ValueError("costmap 不得同时保留 polygon footprint；圆形模型只使用 robot_radius")
        local_resolution = finite_config_number(
            local_costmap.get("resolution"), "local_costmap/resolution"
        )
        if not math.isclose(local_resolution, 0.025, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("局部 costmap 必须使用 0.025m/格；不得手改静态地图分辨率代替")
        global_resolution = finite_config_number(
            global_costmap.get("resolution"), "global_costmap/resolution"
        )
        if not math.isclose(global_resolution, 0.01, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("全局 costmap 必须显式使用正式手工地图的 0.01m/格")
        if route.get("footprint_model") != "circular" or \
                teb_footprint.get("type") != "circular":
            raise ValueError("路线预检与 TEB footprint_model 必须同时为 circular")
        if "localization_jump_threshold_rad" in route or "start_yaw_tolerance_rad" in route:
            raise ValueError("路线配置不得保留旧 *_rad 航向门限")
        obsolete_global_tolerances = {
            "start_pose_tolerance_m", "start_yaw_tolerance_deg",
            "action_goal_position_tolerance_m", "action_goal_yaw_tolerance_deg",
        }
        present_obsolete = sorted(obsolete_global_tolerances.intersection(route))
        if present_obsolete:
            raise ValueError("路线配置仍保留全局容差：{}".format(
                ", ".join(present_obsolete)
            ))
        jump_threshold_deg = finite_config_number(
            route.get("localization_jump_threshold_deg"),
            "localization_jump_threshold_deg",
        )
        if jump_threshold_deg < 0.0:
            raise ValueError("localization_jump_threshold_deg 不能小于 0")
        route_timeout_s = finite_config_number(
            route.get("route_timeout_s"), "route_timeout_s"
        )
        if route_timeout_s < 0.0:
            raise ValueError("route_timeout_s 不能小于 0")
        route_size_x = finite_config_number(route.get("field_size_x_m"), "field_size_x_m")
        route_size_y = finite_config_number(route.get("field_size_y_m"), "field_size_y_m")
        references = resolve_reference_points(
            route.get("reference_points"), route_size_x, route_size_y,
            require_complete=True,
        )
        motion_control = resolve_motion_control(route.get("motion_control"))
        if tuple(references) != REFERENCE_POINT_NAMES:
            raise ValueError("reference_points 顺序必须为 cup1、cup2、trash1、trash2、bin")
        points = resolve_route_points(
            route.get("route_points"), references, route_size_x, route_size_y,
            motion_control,
        )
        action_indices = []
        for index, point in enumerate(points):
            if isinstance(point, dict):
                if "yaw" in point:
                    raise ValueError(
                        "route_points[{}] 仍使用旧 yaw(rad)".format(index)
                    )
                has_heading = "yaw_deg" in point
                heading = point.get("yaw_deg", 0.0)
                x_value = point.get("x")
                y_value = point.get("y")
                position_tolerance = finite_config_number(
                    point.get("position_tolerance_m"),
                    "route_points[{}]/position_tolerance_m".format(index),
                )
                yaw_tolerance_deg = finite_config_number(
                    point.get("yaw_tolerance_deg"),
                    "route_points[{}]/yaw_tolerance_deg".format(index),
                )
                point_timeout_s = finite_config_number(
                    point.get("timeout_s"),
                    "route_points[{}]/timeout_s".format(index),
                )
                if point.get("do"):
                    action_indices.append(index)
            elif isinstance(point, list):
                raise ValueError("route_points[{}] 不得使用缺少逐点容差的短列表".format(index))
            else:
                raise ValueError("route_points[{}] 格式错误".format(index))
            finite_config_number(x_value, "route_points[{}]/x".format(index))
            finite_config_number(y_value, "route_points[{}]/y".format(index))
            if position_tolerance < 0.0:
                raise ValueError("route_points[{}] 位置容差无效".format(index))
            if yaw_tolerance_deg < 0.0:
                raise ValueError("route_points[{}] 航向容差无效".format(index))
            if point_timeout_s < 0.0:
                raise ValueError("route_points[{}] 到达时限无效".format(index))
            if has_heading:
                heading = finite_config_number(
                    heading, "route_points[{}]/yaw_deg".format(index)
                )
                if not 0.0 <= heading <= 360.0:
                    raise ValueError("route_points[{}]/yaw_deg 必须位于 0~360°".format(index))
            if index == 0 and not has_heading:
                raise ValueError("route_points 第一行必须填写 yaw_deg")

        if any(index == 0 for index in action_indices):
            raise ValueError("route_points 第一行不得配置 do")

        costmap_radius = finite_config_number(costmap.get("robot_radius"), "robot_radius")
        teb_radius = finite_config_number(teb_footprint.get("radius"), "TEB footprint radius")
        route_radius = finite_config_number(route.get("footprint_radius_m"), "footprint_radius_m")
        padding = finite_config_number(costmap.get("footprint_padding"), "footprint_padding")
        total_inflation = finite_config_number(
            inflation_layer.get("inflation_radius"), "costmap inflation_radius"
        )
        teb_soft_clearance = finite_config_number(teb.get("inflation_dist"), "TEB inflation_dist")
        teb_close_clearance = finite_config_number(
            teb.get("min_obstacle_dist"), "TEB min_obstacle_dist"
        )
        route_margin = finite_config_number(
            route.get("footprint_safety_margin_m"), "footprint_safety_margin_m"
        )
        penalty_epsilon = finite_config_number(
            teb.get("penalty_epsilon"), "TEB penalty_epsilon"
        )
        teb_goal_tolerance = finite_config_number(
            teb.get("xy_goal_tolerance"), "TEB xy_goal_tolerance"
        )
        teb_yaw_tolerance = finite_config_number(
            teb.get("yaw_goal_tolerance"), "TEB yaw_goal_tolerance"
        )

        if costmap_radius <= 0.0 or not math.isclose(
                costmap_radius, teb_radius, rel_tol=0.0, abs_tol=1e-9
        ) or not math.isclose(
                costmap_radius, route_radius, rel_tol=0.0, abs_tol=1e-9
        ):
            raise ValueError("costmap、TEB 与路线预检的圆形半径不一致")
        if not math.isclose(padding, 0.0, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("footprint_padding 必须为 0，避免重复扩大实体圆")
        if not math.isclose(teb_close_clearance, 0.01, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("TEB 强避障距离必须为实体圆外 0.01m")
        if not math.isclose(
                teb_soft_clearance, teb_close_clearance,
                rel_tol=0.0, abs_tol=1e-9
        ):
            raise ValueError("TEB inflation_dist 必须等于 0.01m，关闭额外软缓冲")
        if not math.isclose(
                total_inflation, costmap_radius,
                rel_tol=0.0, abs_tol=1e-9
        ):
            raise ValueError("costmap inflation_radius 必须等于实体圆半径，不得再扩大蓝色软圈")
        if not math.isclose(route_margin, 0.01, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("目标点完整车体预检余量必须为 0.01m")
        if not math.isclose(penalty_epsilon, 0.0, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("TEB penalty_epsilon 必须为 0，避免给 1cm 强避障暗加余量")
        if not math.isclose(teb_goal_tolerance, 0.03, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("TEB 位置到点容差必须为 0.03m，防止在准备点提前成功")
        if teb_goal_tolerance <= 0.0 or teb_yaw_tolerance <= 0.0:
            raise ValueError("TEB 原始到点容差必须为正数，运行时再按路线点动态覆盖")
        obsolete_flat_motion_keys = {
            "move_timeout_s", "action_goal_settle_s",
            "action_goal_same_point_retries", "action_goal_max_vel_x",
            "action_goal_max_vel_x_backwards", "action_goal_max_vel_theta",
            "action_localization_refresh_count",
            "action_localization_refresh_timeout_s",
            "navigation_failure_same_goal_retries",
            "navigation_failure_backtrack_cycles",
            "navigation_failure_max_backtrack_points",
            "navigation_failure_backoff_m",
            "navigation_failure_backoff_speed_mps",
            "navigation_failure_refresh_timeout_s",
            "action_goal_return_to_previous_retries",
        }
        present_flat_motion = sorted(
            obsolete_flat_motion_keys.intersection(route)
        )
        if present_flat_motion:
            raise ValueError("路线仍保留未分层的运动参数：{}".format(
                ", ".join(present_flat_motion)
            ))
        expected_recovery_values = {
            "stall_timeout_s": 12.0,
            "stall_progress_m": 0.025,
            "stall_progress_deg": 5.0,
            "maximum_scan_beams": 120,
            "minimum_valid_beams": 45,
            "scan_maximum_range_m": 4.5,
            "wheel_track_m": 0.216,
            "wheel_odom_stale_timeout_s": 0.30,
            "stationary_linear_speed_mps": 0.010,
            "stationary_angular_speed_rps": 0.030,
            "stationary_wheel_speed_mps": 0.015,
            "wheel_stable_hold_s": 0.25,
            "wheel_stop_timeout_s": 3.0,
            "quick_scan_count": 3,
            "deep_scan_count": 5,
            "endpoint_match_distance_m": 0.05,
            "good_match_fraction": 0.75,
            "good_mean_distance_m": 0.04,
            "coarse_search_xy_m": 0.20,
            "expanded_search_xy_m": 0.35,
            "anchor_max_age_s": 120.0,
            "anchor_max_disagreement_m": 0.85,
            "anchor_max_disagreement_yaw_deg": 30.0,
            "nomotion_update_count": 3,
            "verification_scan_count": 3,
            "verification_timeout_s": 3.0,
            "relocalization_stop_hold_s": 1.0,
            "scan_pose_stability_m": 0.025,
            "scan_pose_stability_yaw_deg": 2.0,
            "stationary_odom_motion_m": 0.008,
            "stationary_odom_motion_yaw_deg": 1.0,
            "stable_approximate_match_fraction": 0.68,
            "stable_approximate_mean_distance_m": 0.04,
            "recovery_retry_wait_s": 0.25,
        }
        for key, expected_value in expected_recovery_values.items():
            actual_value = finite_config_number(recovery.get(key), key)
            if not math.isclose(actual_value, expected_value,
                                rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("自动定位恢复 {} 必须为 {}".format(
                    key, expected_value
                ))
        if recovery.get("enabled") is not True:
            raise ValueError("比赛必须启用停车 scan-map 定位复核")
        if recovery.get("stable_approximate_enabled") is not False:
            raise ValueError("未经 5.3→6.1 实测不得启用稳定近似通过")
        for obsolete_skip_gate in (
                "allow_route_point_skip", "maximum_consecutive_skips"):
            if obsolete_skip_gate in recovery:
                raise ValueError(
                    "不得保留与真实风险无关的跳点门禁：{}".format(
                        obsolete_skip_gate))
        if recovery["expanded_search_xy_m"] <= recovery["coarse_search_xy_m"]:
            raise ValueError("扩大搜索范围必须大于首轮局部搜索范围")
        if recovery["minimum_valid_beams"] > recovery["maximum_scan_beams"]:
            raise ValueError("有效激光束下限不得超过抽样束数")
        if task.get("arm_pose_compensation_enabled") is not True:
            raise ValueError("完整任务必须启用停车误差到机械臂目标的相对补偿")
        if "arm_pose_compensation_max_m" in task:
            raise ValueError(
                "机械臂停车补偿不得保留与真实可达性重复的人为距离上限")
        if "weight_inflation" in teb:
            raise ValueError("未启用额外软缓冲时不得保留无效 weight_inflation")
        if "cost_scaling_factor" in inflation_layer:
            raise ValueError("costmap 没有实体外软膨胀时不得保留无效 cost_scaling_factor")
        if teb.get("include_dynamic_obstacles") is not False:
            raise ValueError("当前静态赛场必须显式关闭 TEB 动态障碍预测")
        if teb.get("enable_homotopy_class_planning") is not False:
            raise ValueError("弱电脑必须显式关闭 TEB 同伦多路径搜索")
        if teb.get("oscillation_recovery") is not False:
            raise ValueError("必须显式关闭与 move_base 门禁重复的 TEB 振荡恢复")

        unused_teb_keys = {
            "costmap_converter_plugin", "costmap_converter_spin_thread",
            "costmap_converter_rate", "dynamic_obstacle_inflation_dist",
            "weight_dynamic_obstacle", "weight_dynamic_obstacle_inflation",
            "enable_multithreading", "max_number_classes",
            "roadmap_graph_no_samples", "roadmap_graph_area_width",
            "roadmap_graph_area_length_scale", "h_signature_prescaler",
            "h_signature_threshold", "oscillation_v_eps", "oscillation_omega_eps",
            "oscillation_recovery_min_duration", "oscillation_filter_duration",
        }
        remaining_unused = sorted(unused_teb_keys.intersection(teb))
        if remaining_unused:
            raise ValueError("TEB 仍保留未启用功能的冗余配置：{}".format(
                ", ".join(remaining_unused)
            ))

        move_base_root = ET.parse(str(MOVE_BASE_LAUNCH)).getroot()
        move_base_node = move_base_root.find("./node[@name='move_base']")
        if move_base_node is None or move_base_node.get("clear_params") != "true":
            raise ValueError("move_base 启动时必须 clear_params，防止已删除参数残留")
        for source_name in ("restaurant_2026.cpp", "restaurant_navigation_only.cpp"):
            source = (WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
                      source_name).read_text(encoding="utf-8")
            for locale_guard in ("#include <clocale>",
                                 "std::setlocale(LC_ALL, \"\")"):
                if locale_guard not in source:
                    raise ValueError(
                        "{} 缺少 ros::init 前 UTF-8 locale 初始化：{}".format(
                            source_name, locale_guard
                        )
                    )
            if "return 1;" in source or "return EXIT_FAILURE;" in source:
                raise ValueError(
                    "{} 仍包含任务节点非零退出；故障必须保持零速在线".format(
                        source_name
                    )
                )
            for required_text in (
                    "verifyActionGoalPose", "ACTION_POSE_VERIFIED",
                    "position_tolerance_m", "yaw_tolerance_rad",
                    "configureTebForPoint", "LOCALIZATION_REFRESH_START",
                    "initial_position_error",
                    "teb_initial_approach_configuration_failed"):
                if required_text not in source:
                    raise ValueError("{} 缺少 do 最终姿态复核：{}".format(
                        source_name, required_text
                    ))
            initial_approach = source.find(
                "if (initial_position_error <= approach_slowdown_distance_m_)"
            )
            send_goal = source.find("move_base_.sendGoal(goal)")
            if initial_approach < 0 or send_goal < 0 or initial_approach > send_goal:
                raise ValueError(
                    "{} 未在发送普通目标前应用初始末段减速".format(source_name)
                )
            for required_text in (
                    "navigateRoutePointWithRecovery", "NAV_RECOVERY_START",
                    "NAV_RECOVERY_BACKTRACK_START", "NAV_STALL_DETECTED",
                    "AUTO_ROUTE_SKIP", "AUTO_SAFE_STOP",
                    "verifyOrRelocalizeAgainstStaticMap", "local_relocalizer_",
                    "verifyAndReseedConfiguredStartPose",
                    "NAV_ARRIVAL_RELOCALIZED", 'current.label + "_arrival"',
                    "currentPoseWithinRouteTolerance",
                    "NAV_ARRIVAL_RELOCALIZATION_ACCEPTED",
                    "arrival_relocalization_limit_exceeded",
                    "verified_corrections=2,action=continue_route",
                    "final_home_goal_cannot_be_skipped", "FAULT_HOLD",
                    "recovery_anchor.operation.clear()",
                    "LOCAL_RELOCALIZATION_TRIGGER",
                    "remainingPointSeconds", "point.timeout_s",
                    "route_timeout_s_ <= 0.0",
                    "std::numeric_limits<double>::infinity()"):
                if required_text not in source:
                    raise ValueError("{} 缺少自动定位/路线回退：{}".format(
                        source_name, required_text
                    ))
            for required_text in (
                    "executeMotionMode", "movePrecision", "rotatePrecision",
                    "translatePrecision", "PRECISION_PHASE_START",
                    "effectivePrecisionPositionTolerance",
                    "effectivePrecisionYawTolerance",
                    "expectedRotationDuration",
                    "PRECISION_ROTATION_DEADZONE_BOOST",
                    "NAV_GOAL_TOLERANCE_ACCEPTED",
                    "succeeded_at_deadline",
                    "skipped_to_forward_correction",
                    "commanded_reverse=false", "precisionScanMotionIsSafe",
                    "command.linear.x = std::max(0.0, commanded_linear_mps)"):
                if required_text not in source:
                    raise ValueError("{} 缺少前进专用精确进场链：{}".format(
                        source_name, required_text
                    ))
            for forbidden_text in (
                    "waitForNavigationRetry", "NAV_RECOVERY_HOLD",
                    "retryCallback", "retry_requested_",
                    "arrival_relocalized_more_than_once",
                    "localization_recovery_config_.allow_route_point_skip",
                    "route_point_skip_disabled"):
                if forbidden_text in source:
                    raise ValueError("{} 仍依赖比赛中人工恢复：{}".format(
                        source_name, forbidden_text
                    ))
            if not re.search(
                    r"SimpleClientGoalState::ABORTED\s*\?\s*"
                    r"MoveFailureKind::kRecoverableNavigation",
                    source):
                raise ValueError("{} 没有把 move_base ABORTED 接入可恢复分支".format(
                    source_name
                ))
            startup_reseed_call = source.find(
                "if (!verifyAndReseedConfiguredStartPose(start_map_pose))"
            )
            localization_deadline = source.find(
                "const ros::WallTime localization_deadline"
            )
            if (startup_reseed_call < 0 or localization_deadline < 0 or
                    startup_reseed_call > localization_deadline):
                raise ValueError(
                    "{} 未在 AMCL 起点容差循环前完成已知起点扫描核验".format(
                        source_name
                    )
                )
            if not re.search(
                    r"int\s+fail\b.*?publishEvent\(\"FAULT_HOLD\".*?"
                    r"while\s*\(ros::ok\(\)\).*?publishStop\(\);",
                    source, re.DOTALL):
                raise ValueError("{} 的不可恢复故障仍可能退出而不是零速保持".format(
                    source_name
                ))
        localization_header = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "include" /
            "restaurant_3d_clean" / "localization_recovery.hpp"
        ).read_text(encoding="utf-8")
        matcher_header = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "include" /
            "restaurant_3d_clean" / "localization_matcher.hpp"
        ).read_text(encoding="utf-8")
        for required_text in (
                '"/initialpose"', "LOCAL_RELOCALIZATION_START",
                "LOCAL_RELOCALIZATION_CANDIDATE", "LOCAL_RELOCALIZATION_END",
                "SCAN_MAP_SCORE", "verification_scan_count",
                "LOCALIZATION_ANCHOR_UPDATED",
                "LOCAL_RELOCALIZATION_ANCHOR_START",
                "LOCAL_RELOCALIZATION_ANCHOR_REJECTED",
                "predictFromVerifiedAnchor", "lookupOdomLaserPose",
                "verifyKnownBasePoseAndReseed", "STARTUP_POSE_SCAN_SCORE",
                "STARTUP_POSE_RESEED", "baseToLaserPose",
                "relocalization_stop_hold_s", "waitForWheelStop",
                "collectObservedBatch", "analyzeBatch", "buildMatcherBatch",
                "LOCAL_RELOCALIZATION_CANDIDATE_REJECTED",
                "LOCAL_RELOCALIZATION_CANDIDATE_RECHECK",
                "LOCAL_RELOCALIZATION_ROLLBACK",
                "LOCAL_RELOCALIZATION_RECOVERY_RETRY",
                "request_nomotion_update_failed",
                "verification_scan_count(3)",
                "deep_batch_odom_unstable_reacquire",
                "!deep.odom_stable || !wheelIsStationary(config)",
                "LOCAL_RELOCALIZATION_SEARCH_START",
                "LOCAL_RELOCALIZATION_SEARCH_GUARD",
                "beginSearchWheelGuard", "searchWheelGuardHealthy",
                "waitForFreshStationaryWheelAfter",
                "fresh_wheel_sample_before_pose_write_timeout",
                "wheel_motion_during_search",
                "wheel_odom_callback_stale_during_search",
                "static_map_changed_during_search",
                "wheel_odom_continuity_lost_before_pose_write",
                "published=true,nomotion_updates=",
                "pose_publish_barrier_s", "confirmed_wheel_stamp_s",
                "candidate_scan_barrier", "rollback_scan_barrier"):
            if required_text not in localization_header:
                raise ValueError("自动定位恢复实现缺少：{}".format(required_text))
        pose_write_function = localization_header.find(
            "bool publishPoseAndNomotionUpdates("
        )
        fresh_wheel_guard = localization_header.find(
            "waitForFreshStationaryWheelAfter(", pose_write_function
        )
        odom_continuity_guard = localization_header.find(
            "wheel_odom_continuity_lost_before_pose_write",
            pose_write_function,
        )
        initialpose_publish = localization_header.find(
            "pose_publish_barrier = publishInitialPose", pose_write_function
        )
        if not (pose_write_function >= 0 and
                pose_write_function < fresh_wheel_guard <
                odom_continuity_guard < initialpose_publish):
            raise ValueError(
                "/initialpose 发布前缺少搜索后的新轮速或连续里程计门禁"
            )
        search_progress = localization_header.find(
            "const ScanMapMatcher::ProgressCallback search_progress"
        )
        search_progress_spin = localization_header.find(
            "ros::spinOnce()", search_progress
        )
        first_guarded_search = localization_header.find(
            "matcher_.search(", search_progress
        )
        candidate_post_search_stamp = localization_header.find(
            '"candidate", search_wheel_guard_start_stamp_'
        )
        if not (search_progress >= 0 and
                search_progress < search_progress_spin < first_guarded_search <
                candidate_post_search_stamp < pose_write_function):
            raise ValueError(
                "scan-map 搜索没有持续处理回调并绑定发布前的新轮速屏障"
            )
        if "wheel_motion_or_stale_odom_before_pose_write" in \
                localization_header:
            raise ValueError(
                "定位恢复仍把真实运动与搜索阻塞造成的回调陈旧混为同一原因"
            )
        if "scan_ ? scan_->header.stamp : reference_frame.scan->header.stamp" in \
                localization_header:
            raise ValueError("候选验证屏障仍取自 /initialpose 发布前的雷达帧")
        if "candidate_not_published" not in localization_header or \
                "!candidate_pose_prepared && candidate_scan_barrier.isZero()" \
                not in localization_header or \
                "!rollback_scan_barrier.isZero()" not in localization_header:
            raise ValueError(
                "已发布但 nomotion update 不完整的候选/回滚没有继续多帧验证"
            )
        for required_text in (
                "class ScanMapMatcher", "distance_field_", "ambiguous_candidate",
                "minimum_mean_improvement_m", "CandidateFilter",
                "searchAround", "correction_reference", "ranking_prior",
                "RelativeScan", "ScanBatch", "ProgressCallback",
                "search_cancelled", "visited_candidates++ % 64U"):
            if required_text not in matcher_header:
                raise ValueError("scan-map 匹配器缺少：{}".format(required_text))
        progress_gate = matcher_header.find("visited_candidates++ % 64U")
        progress_cancel = matcher_header.find(
            "!progress_callback()", progress_gate
        )
        candidate_score = matcher_header.find(
            "candidate.score = score", progress_gate
        )
        if not (progress_gate >= 0 and
                progress_gate < progress_cancel < candidate_score):
            raise ValueError(
                "scan-map 网格搜索没有在候选评分前周期让步或取消"
            )

        recovery_filename = "localization_recovery_2026.yaml"
        for launch_path, node_name in (
                (FULL_TASK_LAUNCH, "restaurant_2026"),
                (NAVIGATION_LAUNCH, "restaurant_navigation")):
            launch_root = ET.parse(str(launch_path)).getroot()
            task_node = launch_root.find("./node[@name='{}']".format(node_name))
            if task_node is None:
                raise ValueError("launch 缺少任务节点 {}".format(node_name))
            loaded_files = [
                item.get("file", "") for item in task_node.findall("./rosparam")
            ]
            if not any(recovery_filename in item for item in loaded_files):
                raise ValueError("{} 未加载自动定位恢复配置".format(
                    launch_path.name
                ))
            launch_text = launch_path.read_text(encoding="utf-8")
            if "/initialpose" not in launch_text:
                raise ValueError("{} 的诊断 bag 未记录 /initialpose".format(
                    launch_path.name
                ))
        full_task_source = (WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
                            "restaurant_2026.cpp").read_text(encoding="utf-8")
        for required_text in (
                "moveToActionWithRecovery", "ACTION_POSE_RETRY",
                "ACTION_POSE_RECOVERY_EXHAUSTED", "retreatDirectBaseMotion",
                "prepareArmPoseCompensation", "ARM_POSE_COMPENSATION",
                "active_arm_correction_x_mm_", "active_arm_correction_y_mm_"):
            if required_text not in full_task_source:
                raise ValueError("完整任务缺少动作点统一恢复链：{}".format(
                    required_text
                ))
        for required_text in (
                "protectedReverseDistance", "NAV_RECOVERY_BACKOFF",
                "staticReverseCorridorIsClear", "laserRetreatCorridorIsClear"):
            if required_text not in full_task_source:
                raise ValueError("完整任务缺少受保护短退恢复：{}".format(required_text))
    except (OSError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("导航 footprint/1cm 避障/角度配置不一致：{}".format(error))


def validate_route_reference_parser(errors):
    """故障注入验证五个基准点和 ref/dx/dy 解析门禁。"""
    try:
        unrestricted_route_files = (
            ROUTE_CONFIG,
            PACKAGE_SCRIPT_DIRECTORY / "route_config.py",
            PACKAGE_SCRIPT_DIRECTORY / "field_asset_validator.py",
            WORKSPACE / "src" / "restaurant_3d_clean" / "include" /
            "restaurant_3d_clean" / "route_config.hpp",
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_2026.cpp",
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_navigation_only.cpp",
        )
        for path in unrestricted_route_files:
            text = path.read_text(encoding="utf-8")
            if "max_segment_distance_m" in text:
                raise ValueError(
                    "{} 又加入了 precision_approach 人为长度上限".format(
                        path.name
                    )
                )

        route_parser_source = (
            PACKAGE_SCRIPT_DIRECTORY / "route_config.py"
        ).read_text(encoding="utf-8")
        full_task_source = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_2026.cpp"
        ).read_text(encoding="utf-8")
        navigation_source = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_navigation_only.cpp"
        ).read_text(encoding="utf-8")
        field_validator_source = (
            PACKAGE_SCRIPT_DIRECTORY / "field_asset_validator.py"
        ).read_text(encoding="utf-8")
        for source_name, source in (
                ("route_config.py", route_parser_source),
                ("restaurant_2026.cpp", full_task_source),
                ("restaurant_navigation_only.cpp", navigation_source)):
            for forbidden_text in (
                    "reference_matches", "expected_references",
                    "必须引用对应物体基准点", "必须引用对应的 cup"):
                if forbidden_text in source:
                    raise ValueError(
                        "{} 又把 do 与停车坐标 ref 强制绑定：{}".format(
                            source_name, forbidden_text
                        )
                    )
        for source_name, source in (
                ("restaurant_2026.cpp", full_task_source),
                ("field_asset_validator.py", field_validator_source)):
            for forbidden_text in (
                    "expected_operations", "task_reference_order",
                    "EXPECTED_ROUTE_DO_SEQUENCE",
                    "route_points do 顺序或数量不符合完整比赛流程"):
                if forbidden_text in source:
                    raise ValueError(
                        "{} 又加入了 do 固定数量或固定顺序限制：{}".format(
                            source_name, forbidden_text
                        )
                    )
        for required_text in (
                "resolveRoutePointTaskReference", "task_reference_name",
                "task_reference_point"):
            if required_text not in full_task_source:
                raise ValueError(
                    "完整任务缺少独立于停车 ref 的任务对象解析：{}".format(
                        required_text
                    )
                )
        for required_text in ("TASK_REFERENCE_NAMES_BY_DO", '"task_ref"'):
            if required_text not in route_parser_source:
                raise ValueError(
                    "Python 路线解析器缺少任务对象解析：{}".format(required_text)
                )

        configured_references = {
            "cup1": {"x": 1.30, "y": 1.80},
            "cup2": {"x": 1.30, "y": 2.00},
            "trash1": {"x": 1.10, "y": 2.00},
            "trash2": {"x": 1.10, "y": 1.80},
            "bin": {"x": 1.50, "y": 1.95},
        }
        references = resolve_reference_points(
            configured_references, 3.0, 3.0, require_complete=True
        )
        motion_control = resolve_motion_control(
            yaml.safe_load(ROUTE_CONFIG.read_text(encoding="utf-8"))[
                "motion_control"
            ]
        )

        def route_point(**values):
            point = {
                "position_tolerance_m": 0.05,
                "yaw_tolerance_deg": 10.0,
                "timeout_s": 25.0,
            }
            point.update(values)
            return point

        resolved = resolve_route_points(
            [
                route_point(x=2.75, y=0.40, yaw_deg=180),
                route_point(ref="cup1", dx=0.08, dy=-0.20, yaw_deg=90),
            ],
            references,
            3.0,
            3.0,
        )
        if not math.isclose(resolved[1]["x"], 1.38, abs_tol=1e-12) or \
                not math.isclose(resolved[1]["y"], 1.60, abs_tol=1e-12):
            raise ValueError("ref/dx/dy 没有解析成预期的绝对 field 坐标")

        def expect_error(label, callback):
            try:
                callback()
            except (RouteConfigError, ValueError):
                return
            raise ValueError("故障注入未被拒绝：{}".format(label))

        precision_points = resolve_route_points(
            [
                route_point(x=1.0, y=1.0, yaw_deg=0),
                route_point(
                    x=1.2, y=1.0, yaw_deg=0,
                    motion_mode="precision_approach",
                ),
            ],
            references, 3.0, 3.0, motion_control,
        )
        if precision_points[1].get("motion_mode") != "precision_approach":
            raise ValueError("precision_approach 路线选择被解析器丢失")
        long_precision_points = resolve_route_points(
            [
                route_point(x=0.1, y=0.1, yaw_deg=45),
                route_point(
                    x=2.9, y=2.9, yaw_deg=45,
                    motion_mode="precision_approach",
                ),
            ],
            references, 3.0, 3.0, motion_control,
        )
        long_distance = math.hypot(
            long_precision_points[1]["x"] - long_precision_points[0]["x"],
            long_precision_points[1]["y"] - long_precision_points[0]["y"],
        )
        if long_distance < 3.0:
            raise ValueError("长直线精确进场故障注入本身无效")

        unrestricted_motion = copy.deepcopy(motion_control)
        unrestricted_motion["common"]["action_arrival"]["settle_s"] = 15.0
        unrestricted_motion["common"]["action_arrival"][
            "localization_refresh_count"
        ] = 25
        unrestricted_motion["common"]["failure_recovery"][
            "same_goal_retries"
        ] = 50
        unrestricted_motion["modes"]["normal_navigation"]["action_limits"][
            "max_linear_speed_mps"
        ] = 0.5
        unrestricted_motion["modes"]["precision_approach"][
            "control_frequency_hz"
        ] = 200.0
        unrestricted_motion["modes"]["precision_approach"]["rotation"][
            "max_angular_speed_rps"
        ] = 2.0
        unrestricted_motion["modes"]["precision_approach"]["translation"][
            "max_linear_speed_mps"
        ] = 0.5
        unrestricted_motion["modes"]["precision_approach"]["safety"][
            "scan_range_m"
        ] = 10.0
        unrestricted_motion["modes"]["precision_approach"]["safety"][
            "minimum_valid_scan_points"
        ] = 1000
        resolved_unrestricted = resolve_motion_control(unrestricted_motion)
        if resolved_unrestricted != unrestricted_motion:
            raise ValueError("合法调参值被 motion_control 解析器静默改写")
        precision_default = copy.deepcopy(motion_control)
        precision_default["default_mode"] = "precision_approach"
        precision_default = resolve_motion_control(precision_default)
        precision_default_points = resolve_route_points(
            [
                route_point(
                    x=1.0, y=1.0, yaw_deg=0,
                    motion_mode="normal_navigation",
                ),
                route_point(x=1.2, y=1.0, yaw_deg=0),
            ],
            references, 3.0, 3.0, precision_default,
        )
        if precision_default_points[1]["motion_mode"] != "precision_approach":
            raise ValueError("precision_approach 全局默认模式没有生效")
        expect_error(
            "精确进场缺少最终 yaw",
            lambda: resolve_route_points(
                [
                    route_point(x=1.0, y=1.0, yaw_deg=0),
                    route_point(
                        x=1.2, y=1.0,
                        motion_mode="precision_approach",
                    ),
                ],
                references, 3.0, 3.0, motion_control,
            ),
        )
        expect_error(
            "未知运动模式",
            lambda: resolve_route_points(
                [
                    route_point(x=1.0, y=1.0, yaw_deg=0),
                    route_point(
                        x=1.2, y=1.0, yaw_deg=0,
                        motion_mode="reverse_parking",
                    ),
                ],
                references, 3.0, 3.0, motion_control,
            ),
        )
        expect_error(
            "运动模式树缺字段",
            lambda: resolve_motion_control({}),
        )

        missing_reference = dict(configured_references)
        missing_reference.pop("bin")
        expect_error(
            "缺少基准点",
            lambda: resolve_reference_points(
                missing_reference, 3.0, 3.0, require_complete=True
            ),
        )
        expect_error(
            "未知 ref",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0), route_point(ref="table")],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "绝对与相对坐标混写",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(x=1.0, y=1.0, ref="cup1")],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "偏移后越界",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0), route_point(ref="cup1", dx=2.0)],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "非有限偏移",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(ref="cup1", dy=math.nan)],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "未知路线字段",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(ref="cup1", offset=0.1)],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "缺少逐点容差",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0), {"x": 1.0, "y": 1.0}],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "短列表绕过逐点容差",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0), [1.0, 1.0]],
                references,
                3.0,
                3.0,
            ),
        )
        absolute_do = resolve_route_points(
            [route_point(x=0.0, y=0.0),
             route_point(x=0.75, y=1.25, yaw_deg=90, do="collect_cup")],
            references,
            3.0,
            3.0,
        )
        if absolute_do[1]["x"] != 0.75 or absolute_do[1]["y"] != 1.25 or \
                absolute_do[1].get("do") != "collect_cup" or \
                absolute_do[1].get("task_ref") != "cup1":
            raise ValueError("绝对 x/y + do 没有被原样接受")
        independent_ref_do = resolve_route_points(
            [route_point(x=0.0, y=0.0),
             route_point(ref="bin", dx=0.10, yaw_deg=90,
                         do="collect_cup", task_ref="cup2")],
            references,
            3.0,
            3.0,
        )
        if not math.isclose(independent_ref_do[1]["x"], 1.60,
                            abs_tol=1e-12) or \
                not math.isclose(independent_ref_do[1]["y"], 1.95,
                                 abs_tol=1e-12) or \
                independent_ref_do[1].get("do") != "collect_cup" or \
                independent_ref_do[1].get("task_ref") != "cup2":
            raise ValueError("task_ref 与停车 ref 没有保持独立")
        arbitrary_operations = resolve_route_points(
            [
                route_point(x=0.0, y=0.0, yaw_deg=0),
                route_point(
                    x=1.15, y=2.30, yaw_deg=270,
                    do="pick_trash", task_ref="trash1",
                ),
                route_point(
                    x=1.50, y=2.20, yaw_deg=270,
                    do="drop_trash",
                ),
                route_point(
                    x=1.20, y=2.30, yaw_deg=270,
                    do="collect_cup", task_ref="cup2",
                ),
                route_point(
                    x=1.20, y=2.30, yaw_deg=270,
                    do="collect_cup", task_ref="cup2",
                ),
            ],
            references,
            3.0,
            3.0,
        )
        if [point.get("do", "") for point in arbitrary_operations[1:]] != [
                "pick_trash", "drop_trash", "collect_cup", "collect_cup"]:
            raise ValueError("任意顺序或重复的合法 do 被解析器改写")
        if [point.get("task_ref") for point in arbitrary_operations[1:]] != [
                "trash1", "bin", "cup2", "cup2"]:
            raise ValueError("任意短路线没有解析出预期任务对象")
        expect_error(
            "task_ref 与 do 类型不匹配",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(
                     x=1.0, y=1.0, yaw_deg=90,
                     do="collect_cup", task_ref="trash1",
                 )],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "没有 do 却填写 task_ref",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(x=1.0, y=1.0, task_ref="cup1")],
                references,
                3.0,
                3.0,
            ),
        )
        wide_action = resolve_route_points(
            [route_point(x=0.0, y=0.0),
             route_point(ref="cup1", yaw_deg=90, do="collect_cup",
                         position_tolerance_m=0.30, yaw_tolerance_deg=720.0)],
            references,
            3.0,
            3.0,
        )
        if wide_action[1]["position_tolerance_m"] != 0.30 or \
                wide_action[1]["yaw_tolerance_deg"] != 720.0:
            raise ValueError("逐点宽容差被解析器静默改写")
        same_position = resolve_route_points(
            [
                route_point(x=1.0, y=1.0, yaw_deg=90),
                route_point(x=1.0, y=1.0, pause_s=2.0),
            ],
            references,
            3.0,
            3.0,
        )
        if same_position[1].get("pause_s") != 2.0:
            raise ValueError("同坐标停顿点没有被保留")
        zero_tolerance = resolve_route_points(
            [
                route_point(x=0.0, y=0.0),
                route_point(
                    ref="cup1", position_tolerance_m=0.0,
                    yaw_tolerance_deg=0.0,
                ),
            ],
            references,
            3.0,
            3.0,
        )
        if zero_tolerance[1]["position_tolerance_m"] != 0.0 or \
                zero_tolerance[1]["yaw_tolerance_deg"] != 0.0:
            raise ValueError("零容差被解析器静默改写")
        expect_error(
            "负位置容差",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(ref="cup1", position_tolerance_m=-0.001)],
                references,
                3.0,
                3.0,
            ),
        )
        expect_error(
            "负停车时间",
            lambda: resolve_route_points(
                [route_point(x=0.0, y=0.0),
                 route_point(ref="cup1", pause_s=-1.0)],
                references,
                3.0,
                3.0,
            ),
        )
    except (RouteConfigError, ValueError) as error:
        errors.append("导航基准点/相对偏移解析错误：{}".format(error))


def validate_navigation_diagnostics_and_amcl(errors):
    """固定导航原始证据、进程 CPU 和 3m 场地 AMCL 保守参数。"""
    try:
        required_bag_topics = {
            "/scan", "/scan_filtered", "/imu/data", "/wheel_odom",
            "/robot_pose_ekf/odom_combined", "/amcl_pose", "/particlecloud",
            "/initialpose", "/tf", "/tf_static", "/cmd_vel", "/move_base/status",
            "/move_base/feedback", "/move_base/result", "/rosout_agg",
        }
        for launch_path, label in (
                (FULL_TASK_LAUNCH, "完整任务"),
                (NAVIGATION_LAUNCH, "仅导航")):
            root = ET.parse(str(launch_path)).getroot()
            run_dir_arg = root.find("./arg[@name='run_log_dir']")
            if run_dir_arg is None or run_dir_arg.get("default") is not None:
                raise ValueError("{} launch 必须由统一启动器显式传入 run_log_dir".format(label))
            logger = root.find(".//node[@name='restaurant_run_logger']")
            run_dir_param = None if logger is None else logger.find("./param[@name='run_dir']")
            if run_dir_param is None or run_dir_param.get("value") != "$(arg run_log_dir)":
                raise ValueError("{} CSV 记录器没有绑定统一 run_log_dir".format(label))
            recorder = root.find(".//node[@name='restaurant_navigation_rosbag_recorder']")
            if recorder is None or recorder.get("required") != "true" or \
                    recorder.get("if") != "$(arg enable_run_logging)":
                raise ValueError("{} 必须启用 required 导航 rosbag".format(label))
            recorder_text = recorder.get("args", "")
            arguments = recorder_text.split()
            if "--buffsize=64" not in arguments or "--chunksize=768" not in arguments:
                raise ValueError("{} rosbag 必须限制为 64MB 缓冲且不启用压缩".format(label))
            if "$(arg run_log_dir)/navigation_diagnostics.bag" not in recorder_text:
                raise ValueError("{} rosbag 没有写入本次统一运行目录".format(label))
            missing_topics = sorted(required_bag_topics.difference(arguments))
            if missing_topics:
                raise ValueError("{} rosbag 缺少：{}".format(
                    label, ", ".join(missing_topics)
                ))

        launcher = RUN_SCRIPT.read_text(encoding="utf-8")
        if "allocate_run_log_directory" not in launcher or \
                launcher.count('"run_log_dir:=$RUN_LOG_DIR"') != 2:
            raise ValueError("统一启动器必须先分配一次 run_log_dir，并传给两种正式 launch")

        logging_config = load_yaml_mapping(RUN_LOGGING_CONFIG, "运行日志配置")
        expected_logging = {
            "sample_hz": 5.0,
            "cpu_sample_hz": 1.0,
            "scan_topic": "/scan_filtered",
            "wheel_odom_topic": "/wheel_odom",
            "amcl_pose_topic": "/amcl_pose",
            "particlecloud_topic": "/particlecloud",
        }
        for key, expected in expected_logging.items():
            if logging_config.get(key) != expected:
                raise ValueError("运行日志 {} 必须为 {}".format(key, expected))
        logger_text = RUN_LOGGER_SCRIPT.read_text(encoding="utf-8")
        for required_text in (
                '"schema_version": 10', '"motion_control": self._motion_control',
                '"task_ref": task_reference',
                "RAW_DIAGNOSTIC_TOPICS",
                "localization_diagnostics.csv", "process_cpu.csv",
                '"map", "odom_combined"', 'open("/proc/stat"',
                'os.listdir("/proc")', "PROCESS_LABELS",
                "covariance_standard_deviation", '"cpu_delta_found"',
                "for timer in timers", "particles.append"):
            if required_text not in logger_text:
                raise ValueError("导航日志记录器缺少：{}".format(required_text))

        def numeric_param(node, name):
            parameter = node.find("./param[@name='{}']".format(name))
            if parameter is None:
                raise ValueError("AMCL 缺少参数 {}".format(name))
            return float(parameter.get("value"))

        amcl_root = ET.parse(str(AMCL_LAUNCH)).getroot()
        amcl = amcl_root.find(".//node[@name='amcl']")
        if amcl is None:
            raise ValueError("找不到 AMCL 节点")
        expected_amcl = {
            "recovery_alpha_slow": 0.0,
            "recovery_alpha_fast": 0.0,
            "gui_publish_rate": 5.0,
            "laser_max_beams": 120.0,
            "laser_max_range": 4.5,
            "laser_z_hit": 0.95,
            "laser_z_rand": 0.05,
            "laser_sigma_hit": 0.15,
            "laser_likelihood_max_dist": 0.5,
        }
        for name, expected in expected_amcl.items():
            value = numeric_param(amcl, name)
            if not math.isclose(value, expected, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("AMCL {} 必须为 {}，当前为 {}".format(
                    name, expected, value
                ))
        laser_model = amcl.find("./param[@name='laser_model_type']")
        if laser_model is None or laser_model.get("value") != "likelihood_field":
            raise ValueError("AMCL 必须使用 likelihood_field 激光模型")
        if not math.isclose(
                numeric_param(amcl, "laser_z_hit") +
                numeric_param(amcl, "laser_z_rand"),
                1.0, rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("likelihood_field 的 laser_z_hit + laser_z_rand 必须为 1")

        for launch_path, label in (
                (NAVIGATION_STACK_LAUNCH, "正式导航"),
                (NAVIGATION_CALIBRATION_LAUNCH, "导航标定")):
            root = ET.parse(str(launch_path)).getroot()
            filter_node = root.find(".//node[@name='blob_lidar_filter']")
            if filter_node is None:
                raise ValueError("{} 找不到雷达过滤节点".format(label))
            parameter = filter_node.find("./param[@name='max_range_m']")
            value = float(parameter.get("value")) if parameter is not None else float("nan")
            if not math.isclose(value, 4.5, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("{} 雷达有效量程必须为 4.5m".format(label))
            midpoint = filter_node.find(
                "./param[@name='use_scan_midpoint_stamp']"
            )
            if midpoint is None or midpoint.get("value", "").lower() != "true":
                raise ValueError(
                    "{} 必须使用扫描中点时间戳，降低转弯期 AMCL 配准偏差".format(
                        label
                    )
                )
            compensation = filter_node.find(
                "./param[@name='use_imu_rotation_compensation']"
            )
            if compensation is None or \
                    compensation.get("value", "").lower() != "true":
                raise ValueError("{} 必须启用 IMU 逐束旋转补偿".format(label))
            expected_text_parameters = {
                "imu_topic": "/imu/data",
                "expected_imu_frame": "imu_link",
            }
            for name, expected in expected_text_parameters.items():
                parameter = filter_node.find("./param[@name='{}']".format(name))
                if parameter is None or parameter.get("value") != expected:
                    raise ValueError("{} 的 {} 必须为 {}".format(
                        label, name, expected
                    ))
            expected_numeric_parameters = {
                "imu_yaw_sign": 1.0,
                "imu_max_gap_s": 0.08,
                "imu_max_extrapolation_s": 0.02,
                "imu_scan_wait_timeout_s": 0.12,
            }
            for name, expected in expected_numeric_parameters.items():
                parameter = filter_node.find("./param[@name='{}']".format(name))
                value = float(parameter.get("value")) \
                    if parameter is not None else float("nan")
                if not math.isclose(value, expected,
                                    rel_tol=0.0, abs_tol=1e-9):
                    raise ValueError("{} 的 {} 必须为 {}".format(
                        label, name, expected
                    ))

        filter_source = LIDAR_FILTER_SOURCE.read_text(encoding="utf-8-sig")
        for required_text in (
                "sensor_msgs/Imu.h", "message->angular_velocity.z",
                "beam_time_increment_s * static_cast<double>(index)",
                "original_angle_rad + correction_rad",
                "filtered_scan.time_increment = 0.0f",
                "imu_max_gap_s_", "pending_scans_", "createWallTimer",
                "IMU_DESKEW_DEGRADED", "IMU_DESKEW_DROP reason=",
                "std::setlocale(LC_ALL, \"\")"):
            if required_text not in filter_source:
                raise ValueError("雷达过滤器缺少逐束 IMU 旋转补偿：{}".format(
                    required_text
                ))
    except (OSError, TypeError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("导航诊断/AMCL 配置错误：{}".format(error))


def validate_segment_test_chain(errors):
    """确保 5.3→6.1 专项复用正式路线、真实轮速门禁并自动封口。"""
    try:
        segment_root = load_yaml_mapping(SEGMENT_TEST_CONFIG, "5.3→6.1 专项配置")
        segment = segment_root.get("segment_test")
        if not isinstance(segment, dict):
            raise ValueError("专项配置缺少 segment_test")
        expected_top = {
            "enabled", "start_label", "finish_label",
            "recovery_hold_timeout_s", "final_zero_hold_s", "speed_profiles",
        }
        if set(segment) != expected_top:
            raise ValueError("专项配置字段不完整或含未知字段")
        if segment.get("enabled") is not True or \
                segment.get("start_label") != "5.3" or \
                segment.get("finish_label") != "6.1":
            raise ValueError("专项标签必须固定为 5.3→6.1")
        forbidden_coordinate_keys = {"x", "y", "yaw", "yaw_deg", "ref", "dx", "dy"}

        def reject_coordinates(value):
            if isinstance(value, dict):
                if forbidden_coordinate_keys.intersection(value):
                    raise ValueError("专项配置不得复制正式路线坐标")
                for nested in value.values():
                    reject_coordinates(nested)
            elif isinstance(value, list):
                for nested in value:
                    reject_coordinates(nested)

        reject_coordinates(segment)
        profiles = segment.get("speed_profiles")
        if not isinstance(profiles, dict) or set(profiles) != {"A", "B", "C"}:
            raise ValueError("专项速度方案必须恰好包含 A/B/C")
        expected_profile_fields = {
            "cruise_max_linear_speed_mps", "cruise_max_reverse_speed_mps",
            "cruise_max_angular_speed_rps", "approach_distance_m",
            "approach_max_linear_speed_mps", "approach_max_reverse_speed_mps",
            "approach_max_angular_speed_rps",
        }
        for name, profile in profiles.items():
            if not isinstance(profile, dict) or set(profile) != expected_profile_fields:
                raise ValueError("速度方案 {} 字段不完整".format(name))
            for key, value in profile.items():
                finite_config_number(value, "speed_profiles/{}/{}".format(name, key))
        if profiles["A"]["cruise_max_linear_speed_mps"] != 0.25 or \
                profiles["A"]["approach_max_linear_speed_mps"] != 0.25 or \
                profiles["B"]["cruise_max_linear_speed_mps"] != 0.18 or \
                profiles["B"]["approach_max_linear_speed_mps"] != 0.18 or \
                profiles["C"]["cruise_max_linear_speed_mps"] != 0.25 or \
                profiles["C"]["approach_max_linear_speed_mps"] != 0.10 or \
                profiles["C"]["approach_distance_m"] != 0.30:
            raise ValueError("A/B/C 速度方案不符合专项定义")

        route = load_yaml_mapping(ROUTE_CONFIG, "正式路线")
        labels = [
            entry.get("label") for entry in route.get("route_points", [])
            if isinstance(entry, dict)
        ]
        if labels.count("5.3") != 1 or labels.count("6.1") != 1 or \
                labels.index("5.3") >= labels.index("6.1"):
            raise ValueError("正式路线没有唯一且有序的 5.3/6.1")

        launch_text = NAVIGATION_LAUNCH.read_text(encoding="utf-8")
        logger_text = SEGMENT_TEST_LOGGER.read_text(encoding="utf-8")
        launcher_text = RUN_SCRIPT.read_text(encoding="utf-8")
        cmake_text = PACKAGE_CMAKE.read_text(encoding="utf-8")
        deploy_text = DEPLOY_SCRIPT.read_text(encoding="utf-8-sig")
        navigation_source = (
            WORKSPACE / "src" / "restaurant_3d_clean" / "src" /
            "restaurant_navigation_only.cpp"
        ).read_text(encoding="utf-8")
        for required in (
                "segment_test_5_3_6_1.yaml", "segment_test_logger.py",
                'required="$(arg segment_test)"', "segment_speed_profile"):
            if required not in launch_text:
                raise ValueError("专项 launch 缺少：{}".format(required))
        for required in (
                "--segment-test", "--speed-profile", "SEGMENT_TEST",
                "rosservice call /restaurant_navigation/start"):
            if required not in launcher_text:
                raise ValueError("统一启动器缺少专项门禁：{}".format(required))
        for required in (
                "segment_test_motion.csv", "segment_test_scan_frames.csv",
                "segment_test_summary.yaml", "SEGMENT_TEST_PASS",
                "SEGMENT_TEST_FAIL", "left_wheel_mps", "right_wheel_mps",
                'values.get("published", "").lower() == "true"'):
            if required not in logger_text:
                raise ValueError("专项日志器缺少：{}".format(required))
        for required in (
                "configureSegmentTestRoute", "segment_start_label_",
                "segment_finish_label_", "operation.clear()",
                "SEGMENT_TEST_PASS", "SEGMENT_TEST_FAIL",
                "segment_recovery_hold_timeout_s_"):
            if required not in navigation_source:
                raise ValueError("专项导航状态机缺少：{}".format(required))
        for required, text, label in (
                ("scripts/segment_test_logger.py", cmake_text, "CMake"),
                ("config/segment_test_5_3_6_1.yaml", deploy_text, "部署清单"),
                ("scripts/segment_test_logger.py", deploy_text, "部署清单")):
            if required not in text:
                raise ValueError("{}缺少专项资产：{}".format(label, required))
    except (OSError, TypeError, ValueError, yaml.YAMLError) as error:
        errors.append("5.3→6.1 专项测试链错误：{}".format(error))


def validate_navigation_calibration_chain(errors):
    """固定地图标定必须复用正式 sidecar 和路线起点，禁止旧在线建系回流。"""
    try:
        root = ET.parse(NAVIGATION_CALIBRATION_LAUNCH).getroot()
        arguments = {argument.get("name"): argument for argument in root.findall("./arg")}
        for name in ("initial_pose_x", "initial_pose_y", "initial_pose_yaw"):
            argument = arguments.get(name)
            if argument is None or argument.get("default") is not None:
                raise ValueError("navigation_calibration.launch 的 {} 必须由启动脚本显式传入".format(
                    name
                ))
        if root.find(".//node[@type='restaurant_field_frame_aligner.py']") is not None:
            raise ValueError("固定地图标定不得启动在线 field aligner")
        publisher = root.find(".//node[@type='restaurant_field_frame_publisher.py']")
        if publisher is None or publisher.get("required") != "true":
            raise ValueError("固定地图标定必须 required 启动正式 field sidecar 发布器")
        parameter_names = {
            parameter.get("name") for parameter in publisher.findall("./param")
        }
        for name in ("map_file", "report_file", "alignment_config_file"):
            if name not in parameter_names:
                raise ValueError("固定地图标定 field 发布器缺少参数 {}".format(name))

        script = NAVIGATION_CALIBRATION_SCRIPT.read_text(encoding="utf-8-sig")
        for required_text in (
                "FIELD_VALIDATOR=", "--print-initial-pose", "--navigation-only",
                'field_alignment_report_name:="$REPORT_NAME"',
                'initial_pose_x:="$INITIAL_POSE_X"',
                'initial_pose_y:="$INITIAL_POSE_Y"',
                'initial_pose_yaw:="$INITIAL_POSE_YAW"',
                "/restaurant_field_frame_publisher"):
            if required_text not in script:
                raise ValueError("四点标定启动器缺少正式坐标链：{}".format(required_text))
    except (OSError, ValueError, ET.ParseError) as error:
        errors.append("导航标定坐标链错误：{}".format(error))


def validate_mapping_runtime(errors):
    """固定 2cm 建图的计算边界、持久化诊断链和轻量 RViz。"""
    try:
        root = ET.parse(GMAPPING_LAUNCH).getroot()
        node = root.find(".//node[@name='slam_gmapping']")
        if node is None:
            raise ValueError("gmapping.launch 缺少 slam_gmapping 节点")

        def numeric_param(parent, name):
            element = parent.find("./param[@name='{}']".format(name))
            if element is None:
                raise ValueError("缺少参数 {}".format(name))
            return float(element.get("value", ""))

        expected_gmapping = {
            "delta": 0.02,
            "throttle_scans": 2.0,
            "map_update_interval": 5.0,
            "maxUrange": 3.4,
            "maxRange": 3.5,
            "kernelSize": 1.0,
            "lskip": 1.0,
            "linearUpdate": 0.08,
            "angularUpdate": 0.08,
            "particles": 12.0,
            "xmin": -4.0,
            "ymin": -4.0,
            "xmax": 4.0,
            "ymax": 4.0,
        }
        for name, expected in expected_gmapping.items():
            value = numeric_param(node, name)
            if not math.isclose(value, expected, rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("{} 必须为 {}，当前为 {}".format(name, expected, value))
        filter_node = root.find(".//node[@name='blob_lidar_filter']")
        if filter_node is None or not math.isclose(
                numeric_param(filter_node, "max_range_m"), 3.5,
                rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("建图雷达过滤上限必须为 3.5m")
        midpoint = filter_node.find("./param[@name='use_scan_midpoint_stamp']")
        if midpoint is None or midpoint.get("value", "").lower() != "true":
            raise ValueError("建图过滤激光必须使用扫描中点时间戳")
        compensation = filter_node.find(
            "./param[@name='use_imu_rotation_compensation']")
        if compensation is None or compensation.get("value", "").lower() != "true":
            raise ValueError("建图过滤激光必须启用 IMU 逐束旋转补偿")
        expected_filter_parameters = {
            "imu_yaw_sign": 1.0,
            "imu_max_gap_s": 0.08,
            "imu_max_extrapolation_s": 0.02,
            "imu_scan_wait_timeout_s": 0.12,
        }
        for name, expected in expected_filter_parameters.items():
            if not math.isclose(numeric_param(filter_node, name), expected,
                                rel_tol=0.0, abs_tol=1e-9):
                raise ValueError("建图雷达过滤参数 {} 必须为 {}".format(
                    name, expected
                ))
        imu_topic = filter_node.find("./param[@name='imu_topic']")
        imu_frame = filter_node.find("./param[@name='expected_imu_frame']")
        if imu_topic is None or imu_topic.get("value") != "/imu/data" or \
                imu_frame is None or imu_frame.get("value") != "imu_link":
            raise ValueError("建图旋转补偿必须读取 /imu/data 的 imu_link")

        session_root = ET.parse(MAPPING_SESSION_LAUNCH).getroot()
        diagnostics = session_root.find(
            ".//node[@name='restaurant_mapping_diagnostics_logger']")
        if diagnostics is None or diagnostics.get("required") != "true" or \
                diagnostics.get("type") != "mapping_diagnostics_logger.py":
            raise ValueError("建图会话必须把诊断节点设为 required")
        diagnostics_dir = diagnostics.find("./param[@name='log_dir']")
        if diagnostics_dir is None or "diagnostics_log_dir" not in \
                diagnostics_dir.get("value", ""):
            raise ValueError("诊断节点没有使用会话日志目录")
        midpoint_param = diagnostics.find(
            "./param[@name='filtered_scan_stamp_at_midpoint']")
        if midpoint_param is None or midpoint_param.get("value", "").lower() != "true":
            raise ValueError("诊断节点没有按扫描中点解释过滤激光时间戳")
        recorder = session_root.find(
            ".//node[@name='restaurant_mapping_rosbag_recorder']")
        if recorder is None or recorder.get("required") != "true":
            raise ValueError("建图会话必须启用 required rosbag")
        recorder_args = recorder.get("args", "")
        for topic in ("/cmd_vel", "/wheel_odom", "/odom", "/imu/data", "/scan",
                      "/scan_filtered", "/slam_gmapping/entropy", "/tf", "/tf_static",
                      "/map", "/rosout_agg"):
            if topic not in recorder_args.split():
                raise ValueError("建图 rosbag 缺少主题 {}".format(topic))
        if "mapping_diagnostics.rviz" not in ET.tostring(
                session_root, encoding="unicode"):
            raise ValueError("建图会话没有使用轻量 RViz 配置")
        aligner = session_root.find(
            ".//node[@name='restaurant_field_frame_aligner']")
        if aligner is None or not math.isclose(
                numeric_param(aligner, "auto_recalculate_period_s"), 20.0,
                rel_tol=0.0, abs_tol=1e-9) or not math.isclose(
                numeric_param(aligner, "publish_rate_hz"), 5.0,
                rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("建图 field 预览必须为 20 秒重算、5Hz 发布")

        start_text = MAPPING_START_SCRIPT.read_text(encoding="utf-8-sig")
        for required in (
                "logs/mapping_sessions", "diagnostics_log_dir:=", "teleop_events.csv",
                "--spin-angular", "rosparams_start.yaml", "diagnostics_console.log",
                "internal/mapping_watchdog.sh", "cleanup.complete", "stop_mapping_launch",
                "watchdog_owned_pids.csv", "record_watchdog_process",
                "trap 'exit 129' HUP"):
            if required not in start_text:
                raise ValueError("建图启动器缺少持久化诊断项：{}".format(required))
        if 'rm -rf "$SESSION_LOG_DIR"' in start_text:
            raise ValueError("成功会话日志不得被删除")

        watchdog_text = MAPPING_WATCHDOG_SCRIPT.read_text(encoding="utf-8-sig")
        for required in ("/proc/$pid/stat", "--owner-pid", "--launch-pid",
                         "--owned-pid-file", "stop_auxiliary_role teleop",
                         "kill -INT -- \"-$LAUNCH_PID\""):
            if required not in watchdog_text:
                raise ValueError("建图看门狗缺少所有权/清理项：{}".format(required))

        teleop_text = MAPPING_TELEOP_SCRIPT.read_text(encoding="utf-8-sig")
        for required in ("--spin-angular", "--event-log", "teleop_events.csv"):
            if required == "teleop_events.csv":
                continue
            if required not in teleop_text:
                raise ValueError("建图键盘节点缺少：{}".format(required))
        diagnostics_text = MAPPING_DIAGNOSTICS_SCRIPT.read_text(encoding="utf-8-sig")
        for required in ("/scan_filtered", "/wheel_odom", "/imu/data", "/proc/stat",
                         "PoseWithCovarianceStamped", "/slam_gmapping/entropy",
                         "gmapping_updates.csv", "estimated_transport_after_scan_end_s",
                         "tf_pose.csv", "system_metrics.csv", "summary.json"):
            if required not in diagnostics_text:
                raise ValueError("建图诊断器缺少：{}".format(required))

        rviz_config = yaml.safe_load(MAPPING_RVIZ.read_text(encoding="utf-8-sig"))
        manager = rviz_config.get("Visualization Manager", {})
        global_options = manager.get("Global Options", {})
        if int(global_options.get("Frame Rate", 0)) != 2:
            raise ValueError("建图 RViz 帧率必须为 2Hz")
        displays = manager.get("Displays", [])
        laser_displays = [
            display for display in displays
            if display.get("Class") == "rviz/LaserScan"
            and display.get("Topic") == "/scan_filtered"
        ]
        if len(laser_displays) != 1:
            raise ValueError("建图 RViz 必须且只能显示一份 /scan_filtered")
        laser_display = laser_displays[0]
        if laser_display.get("Color Transformer") != "FlatColor":
            raise ValueError("建图 RViz 激光必须使用单色 FlatColor，禁止强度彩虹色")
        if laser_display.get("Color") != "255; 0; 0":
            raise ValueError("建图 RViz 激光单色必须为红色")
        if int(laser_display.get("Queue Size", 0)) != 1 or \
                int(laser_display.get("Size (Pixels)", 0)) != 1:
            raise ValueError("建图 RViz 激光队列和点大小必须保持最小值 1")
        if laser_display.get("Style") != "Points" or "Size (m)" in laser_display:
            raise ValueError("建图 RViz 激光必须使用不受米制方块尺寸影响的单像素 Points")
        grid_displays = [
            display for display in displays
            if display.get("Class") == "rviz/Grid"
        ]
        if len(grid_displays) != 1 or \
                grid_displays[0].get("Color") != "150; 150; 150":
            raise ValueError("建图 RViz 网格必须使用中性灰色")
        rviz_text = MAPPING_RVIZ.read_text(encoding="utf-8-sig")
        if "/move_base/" in rviz_text:
            raise ValueError("建图 RViz 不得订阅导航 costmap/path")
        view_root = ET.parse(VIEW_NAV_LAUNCH).getroot()
        if view_root.find("./arg[@name='rviz_config']") is None or \
                view_root.find("./arg[@name='launch_prefix']") is None:
            raise ValueError("view_nav.launch 必须允许建图传入轻量配置和 nice")
        deploy_text = DEPLOY_SCRIPT.read_text(encoding="utf-8-sig")
        for required in ("scripts/internal/mapping_watchdog.sh",
                         "src/upros_lidar_filter/src/blob_lidar_filter.cpp"):
            if required not in deploy_text:
                raise ValueError("建图定向部署缺少：{}".format(required))
    except (OSError, TypeError, ValueError, ET.ParseError, yaml.YAMLError) as error:
        errors.append("GMapping/持久化诊断配置错误：{}".format(error))


def main():
    # 禁用非 ASCII 路径转义，否则中文文件名会被 Git 输出为八进制序列，
    # 从而被误判为“未跟踪”。
    tracked = set(git_output("-c", "core.quotepath=false", "ls-files"))
    errors = []
    validate_route_reference_parser(errors)
    validate_navigation_footprint_consistency(errors)
    validate_navigation_diagnostics_and_amcl(errors)
    validate_segment_test_chain(errors)
    validate_navigation_calibration_chain(errors)
    validate_manual_map_generation(errors)
    validate_mapping_runtime(errors)
    validate_w2a_base_tf_tree(errors)
    validate_orbbec_rosdep_keys(errors)
    validate_vision_tag_config(errors)
    validate_vision_guided_pick(errors)
    validate_rviz_tag_visualization(errors)
    validate_direct_do_mode(errors)
    validate_manual_arm_single_source(errors)
    validate_workspace_isolation_and_preservation(errors)
    assets = controlled_files()
    for path in sorted(assets):
        relative = relative_to_repository(path)
        if relative not in tracked:
            errors.append("未被 Git 跟踪：{}".format(relative))

    all_yaml_files = sorted(MAP_DIRECTORY.glob("*.yaml"))
    alignment_reports = [
        path for path in all_yaml_files if path.name.endswith(".field.yaml")
    ]
    map_yamls = [
        path for path in all_yaml_files if not path.name.endswith(".field.yaml")
    ]
    map_images = sorted(MAP_DIRECTORY.glob("*.pgm"))
    if not map_yamls or not map_images:
        errors.append("地图目录必须至少包含一对 .yaml/.pgm")
    referenced_images = set()
    for yaml_path in map_yamls:
        image_reference = map_image_reference(yaml_path)
        if not image_reference:
            errors.append("地图 YAML 缺少 image：{}".format(yaml_path.name))
            continue
        if os.path.isabs(image_reference) or re.match(r"^[A-Za-z]:[\\/]", image_reference):
            errors.append("地图 image 必须使用可移植的相对路径：{}".format(yaml_path.name))
            continue
        image_path = (yaml_path.parent / image_reference).resolve()
        referenced_images.add(image_path)
        if not image_path.is_file():
            errors.append("地图图像不存在：{} -> {}".format(yaml_path.name, image_reference))
        elif relative_to_repository(image_path) not in tracked:
            errors.append("地图图像未被 Git 跟踪：{}".format(relative_to_repository(image_path)))
    for image_path in map_images:
        if image_path.resolve() not in referenced_images:
            errors.append("PGM 没有对应 YAML 引用：{}".format(image_path.name))

    report_by_map_name = {
        report.name[:-len(".field.yaml")]: report for report in alignment_reports
    }
    for yaml_path in map_yamls:
        map_name = yaml_path.stem
        if map_name not in report_by_map_name:
            errors.append("地图缺少 field 坐标报告：{}.field.yaml".format(map_name))
    for map_name, report_path in sorted(report_by_map_name.items()):
        if not (MAP_DIRECTORY / (map_name + ".yaml")).is_file():
            errors.append("field 坐标报告没有对应地图：{}".format(report_path.name))
            continue
        try:
            validate_field_assets(
                MAP_DIRECTORY / (map_name + ".yaml"),
                report_path,
                require_accepted=True,
                alignment_config_file=ALIGNMENT_CONFIG,
            )
        except FieldAssetError as error:
            errors.append("field 坐标报告未通过绑定/质量检查：{} ({})".format(
                report_path.name, error
            ))

    if errors:
        print("仓库资产检查失败：", file=sys.stderr)
        for error in errors:
            print("- " + error, file=sys.stderr)
        return 1
    print(
        "仓库资产检查通过：{} 个受控文件，{} 对地图，{} 份 field 坐标报告。".format(
            len(assets), len(map_yamls), len(alignment_reports)
        )
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
