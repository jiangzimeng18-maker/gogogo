#!/usr/bin/env python3
"""统一解析导航基准点和绝对/相对路线点。"""

import math


REFERENCE_POINT_NAMES = ("cup1", "cup2", "trash1", "trash2", "bin")
ROUTE_DO_COMMANDS = ("collect_cup", "pick_trash", "drop_trash", "pick_trash_blind")
TASK_REFERENCE_NAMES_BY_DO = {
    "collect_cup": ("cup1", "cup2"),
    "pick_trash": ("trash1", "trash2"),
    "pick_trash_blind": ("trash1", "trash2"),
    "drop_trash": ("bin",),
}
MOTION_MODE_NAMES = ("normal_navigation", "precision_approach")
ROUTE_POINT_FIELDS = {
    "x", "y", "ref", "dx", "dy", "yaw_deg", "label", "do", "task_ref",
    "pause_s", "position_tolerance_m", "yaw_tolerance_deg", "timeout_s",
    "motion_mode",
}


class RouteConfigError(ValueError):
    """路线基准点或路线点格式无效。"""


def finite_number(value, label):
    if isinstance(value, bool):
        raise RouteConfigError("{}必须是有限数".format(label))
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise RouteConfigError("{}必须是有限数".format(label))
    if not math.isfinite(result):
        raise RouteConfigError("{}必须是有限数".format(label))
    return result


def _inside_field(value, maximum, label):
    if maximum is not None and not 0.0 <= value <= maximum:
        raise RouteConfigError("{}超出 field 范围 0~{}m".format(label, maximum))


def _exact_mapping(value, fields, label):
    if not isinstance(value, dict):
        raise RouteConfigError("{}必须是字典".format(label))
    expected = set(fields)
    actual = set(value)
    missing = sorted(expected - actual)
    unknown = sorted(actual - expected)
    if missing:
        raise RouteConfigError("{}缺少：{}".format(label, "、".join(missing)))
    if unknown:
        raise RouteConfigError("{}含未知字段：{}".format(label, "、".join(unknown)))
    return value


def _nonnegative_number(value, label):
    result = finite_number(value, label)
    if result < 0.0:
        raise RouteConfigError("{}不能小于 0".format(label))
    return result


def _positive_number(value, label):
    result = finite_number(value, label)
    if result <= 0.0:
        raise RouteConfigError("{}必须大于 0".format(label))
    return result


def _nonnegative_integer(value, label):
    if isinstance(value, bool) or not isinstance(value, int):
        raise RouteConfigError("{}必须是整数".format(label))
    if value < 0:
        raise RouteConfigError("{}不能小于 0".format(label))
    return value


def _positive_integer(value, label):
    result = _nonnegative_integer(value, label)
    if result == 0:
        raise RouteConfigError("{}必须大于 0".format(label))
    return result


def resolve_motion_control(configured):
    """严格校验两套运动模式，并返回只含规范数值的新字典。"""
    root = _exact_mapping(
        configured, ("default_mode", "common", "modes"), "motion_control"
    )
    default_mode = root["default_mode"]
    if default_mode not in MOTION_MODE_NAMES:
        raise RouteConfigError(
            "motion_control/default_mode 不受支持：{}".format(default_mode)
        )

    common = _exact_mapping(
        root["common"], ("action_arrival", "failure_recovery"),
        "motion_control/common",
    )
    action = _exact_mapping(
        common["action_arrival"],
        (
            "settle_s", "localization_refresh_count",
            "localization_refresh_timeout_s", "same_point_retries",
        ),
        "motion_control/common/action_arrival",
    )
    normalized_action = {
        "settle_s": _nonnegative_number(
            action["settle_s"],
            "motion_control/common/action_arrival/settle_s",
        ),
        "localization_refresh_count": _nonnegative_integer(
            action["localization_refresh_count"],
            "motion_control/common/action_arrival/localization_refresh_count",
        ),
        "localization_refresh_timeout_s": _nonnegative_number(
            action["localization_refresh_timeout_s"],
            "motion_control/common/action_arrival/localization_refresh_timeout_s",
        ),
        "same_point_retries": _nonnegative_integer(
            action["same_point_retries"],
            "motion_control/common/action_arrival/same_point_retries",
        ),
    }

    recovery = _exact_mapping(
        common["failure_recovery"],
        (
            "same_goal_retries", "backtrack_cycles", "max_backtrack_points",
            "backoff_distance_m", "backoff_speed_mps", "refresh_timeout_s",
        ),
        "motion_control/common/failure_recovery",
    )
    normalized_recovery = {
        "same_goal_retries": _nonnegative_integer(
            recovery["same_goal_retries"],
            "motion_control/common/failure_recovery/same_goal_retries",
        ),
        "backtrack_cycles": _nonnegative_integer(
            recovery["backtrack_cycles"],
            "motion_control/common/failure_recovery/backtrack_cycles",
        ),
        "max_backtrack_points": _nonnegative_integer(
            recovery["max_backtrack_points"],
            "motion_control/common/failure_recovery/max_backtrack_points",
        ),
        "backoff_distance_m": _nonnegative_number(
            recovery["backoff_distance_m"],
            "motion_control/common/failure_recovery/backoff_distance_m",
        ),
        "backoff_speed_mps": _nonnegative_number(
            recovery["backoff_speed_mps"],
            "motion_control/common/failure_recovery/backoff_speed_mps",
        ),
        "refresh_timeout_s": _nonnegative_number(
            recovery["refresh_timeout_s"],
            "motion_control/common/failure_recovery/refresh_timeout_s",
        ),
    }

    modes = _exact_mapping(
        root["modes"], MOTION_MODE_NAMES, "motion_control/modes"
    )
    normal = _exact_mapping(
        modes["normal_navigation"],
        ("executor", "goal_timeout_s", "action_limits", "approach_limits"),
        "motion_control/modes/normal_navigation",
    )
    if normal["executor"] != "move_base":
        raise RouteConfigError(
            "motion_control/modes/normal_navigation/executor 必须是 move_base"
        )
    action_limits = _exact_mapping(
        normal["action_limits"],
        (
            "max_linear_speed_mps", "max_reverse_speed_mps",
            "max_angular_speed_rps",
        ),
        "motion_control/modes/normal_navigation/action_limits",
    )
    approach_limits = _exact_mapping(
        normal["approach_limits"],
        (
            "slowdown_distance_m", "max_linear_speed_mps",
            "max_reverse_speed_mps", "max_angular_speed_rps",
        ),
        "motion_control/modes/normal_navigation/approach_limits",
    )
    normalized_normal = {
        "executor": "move_base",
        "goal_timeout_s": _positive_number(
            normal["goal_timeout_s"],
            "motion_control/modes/normal_navigation/goal_timeout_s",
        ),
        "action_limits": {
            "max_linear_speed_mps": _nonnegative_number(
                action_limits["max_linear_speed_mps"],
                "motion_control/modes/normal_navigation/action_limits/"
                "max_linear_speed_mps",
            ),
            "max_reverse_speed_mps": _nonnegative_number(
                action_limits["max_reverse_speed_mps"],
                "motion_control/modes/normal_navigation/action_limits/"
                "max_reverse_speed_mps",
            ),
            "max_angular_speed_rps": _nonnegative_number(
                action_limits["max_angular_speed_rps"],
                "motion_control/modes/normal_navigation/action_limits/"
                "max_angular_speed_rps",
            ),
        },
        "approach_limits": {
            "slowdown_distance_m": _positive_number(
                approach_limits["slowdown_distance_m"],
                "motion_control/modes/normal_navigation/approach_limits/"
                "slowdown_distance_m",
            ),
            "max_linear_speed_mps": _positive_number(
                approach_limits["max_linear_speed_mps"],
                "motion_control/modes/normal_navigation/approach_limits/"
                "max_linear_speed_mps",
            ),
            "max_reverse_speed_mps": _positive_number(
                approach_limits["max_reverse_speed_mps"],
                "motion_control/modes/normal_navigation/approach_limits/"
                "max_reverse_speed_mps",
            ),
            "max_angular_speed_rps": _positive_number(
                approach_limits["max_angular_speed_rps"],
                "motion_control/modes/normal_navigation/approach_limits/"
                "max_angular_speed_rps",
            ),
        },
    }
    if not 1.0 <= normalized_normal["goal_timeout_s"] <= 120.0:
        raise RouteConfigError(
            "normal_navigation/goal_timeout_s 必须位于 [1,120]"
        )
    if normalized_normal["approach_limits"]["slowdown_distance_m"] > 1.0:
        raise RouteConfigError("normal_navigation 末段减速距离不能大于 1m")
    for key, maximum in (
            ("max_linear_speed_mps", 0.25),
            ("max_reverse_speed_mps", 0.12),
            ("max_angular_speed_rps", 0.60)):
        if normalized_normal["approach_limits"][key] > maximum:
            raise RouteConfigError(
                "normal_navigation approach_limits/{} 超出 {}".format(
                    key, maximum
                )
            )

    precision = _exact_mapping(
        modes["precision_approach"],
        (
            "executor", "control_frequency_hz", "rotation", "translation",
            "safety",
        ),
        "motion_control/modes/precision_approach",
    )
    if precision["executor"] != "rotate_straight_rotate":
        raise RouteConfigError(
            "motion_control/modes/precision_approach/executor 必须是 "
            "rotate_straight_rotate"
        )
    rotation = _exact_mapping(
        precision["rotation"],
        (
            "proportional_gain", "min_angular_speed_rps",
            "max_angular_speed_rps", "max_angular_accel_rps2",
            "tolerance_deg", "settle_s", "timeout_s",
        ),
        "motion_control/modes/precision_approach/rotation",
    )
    normalized_rotation = {
        "proportional_gain": _nonnegative_number(
            rotation["proportional_gain"],
            "motion_control/modes/precision_approach/rotation/proportional_gain",
        ),
        "min_angular_speed_rps": _nonnegative_number(
            rotation["min_angular_speed_rps"],
            "motion_control/modes/precision_approach/rotation/"
            "min_angular_speed_rps",
        ),
        "max_angular_speed_rps": _nonnegative_number(
            rotation["max_angular_speed_rps"],
            "motion_control/modes/precision_approach/rotation/"
            "max_angular_speed_rps",
        ),
        "max_angular_accel_rps2": _nonnegative_number(
            rotation["max_angular_accel_rps2"],
            "motion_control/modes/precision_approach/rotation/"
            "max_angular_accel_rps2",
        ),
        "tolerance_deg": _nonnegative_number(
            rotation["tolerance_deg"],
            "motion_control/modes/precision_approach/rotation/tolerance_deg",
        ),
        "settle_s": _nonnegative_number(
            rotation["settle_s"],
            "motion_control/modes/precision_approach/rotation/settle_s",
        ),
        "timeout_s": _nonnegative_number(
            rotation["timeout_s"],
            "motion_control/modes/precision_approach/rotation/timeout_s",
        ),
    }
    if (normalized_rotation["min_angular_speed_rps"] >
            normalized_rotation["max_angular_speed_rps"]):
        raise RouteConfigError("precision_approach 最小角速度不能大于最大角速度")

    translation = _exact_mapping(
        precision["translation"],
        (
            "proportional_gain", "min_linear_speed_mps",
            "max_linear_speed_mps", "max_linear_accel_mps2", "heading_gain",
            "max_heading_correction_rps", "heading_abort_deg",
            "lateral_abort_m", "completion_tolerance_m", "timeout_scale",
            "timeout_margin_s",
        ),
        "motion_control/modes/precision_approach/translation",
    )
    normalized_translation = {
        "proportional_gain": _nonnegative_number(
            translation["proportional_gain"],
            "motion_control/modes/precision_approach/translation/"
            "proportional_gain",
        ),
        "min_linear_speed_mps": _nonnegative_number(
            translation["min_linear_speed_mps"],
            "motion_control/modes/precision_approach/translation/"
            "min_linear_speed_mps",
        ),
        "max_linear_speed_mps": _positive_number(
            translation["max_linear_speed_mps"],
            "motion_control/modes/precision_approach/translation/"
            "max_linear_speed_mps",
        ),
        "max_linear_accel_mps2": _nonnegative_number(
            translation["max_linear_accel_mps2"],
            "motion_control/modes/precision_approach/translation/"
            "max_linear_accel_mps2",
        ),
        "heading_gain": _nonnegative_number(
            translation["heading_gain"],
            "motion_control/modes/precision_approach/translation/heading_gain",
        ),
        "max_heading_correction_rps": _nonnegative_number(
            translation["max_heading_correction_rps"],
            "motion_control/modes/precision_approach/translation/"
            "max_heading_correction_rps",
        ),
        "heading_abort_deg": _nonnegative_number(
            translation["heading_abort_deg"],
            "motion_control/modes/precision_approach/translation/"
            "heading_abort_deg",
        ),
        "lateral_abort_m": _nonnegative_number(
            translation["lateral_abort_m"],
            "motion_control/modes/precision_approach/translation/"
            "lateral_abort_m",
        ),
        "completion_tolerance_m": _nonnegative_number(
            translation["completion_tolerance_m"],
            "motion_control/modes/precision_approach/translation/"
            "completion_tolerance_m",
        ),
        "timeout_scale": _nonnegative_number(
            translation["timeout_scale"],
            "motion_control/modes/precision_approach/translation/timeout_scale",
        ),
        "timeout_margin_s": _nonnegative_number(
            translation["timeout_margin_s"],
            "motion_control/modes/precision_approach/translation/"
            "timeout_margin_s",
        ),
    }
    if (normalized_translation["min_linear_speed_mps"] >
            normalized_translation["max_linear_speed_mps"]):
        raise RouteConfigError("precision_approach 最小线速度不能大于最大线速度")

    safety = _exact_mapping(
        precision["safety"],
        (
            "scan_stale_timeout_s", "odom_stale_timeout_s",
            "odom_jump_threshold_m", "odom_yaw_jump_threshold_deg",
            "static_path_step_m", "forward_lookahead_time_s",
            "forward_lookahead_min_m", "extra_clearance_m", "scan_range_m",
            "minimum_valid_scan_points",
        ),
        "motion_control/modes/precision_approach/safety",
    )
    normalized_safety = {
        "scan_stale_timeout_s": _nonnegative_number(
            safety["scan_stale_timeout_s"],
            "motion_control/modes/precision_approach/safety/"
            "scan_stale_timeout_s",
        ),
        "odom_stale_timeout_s": _nonnegative_number(
            safety["odom_stale_timeout_s"],
            "motion_control/modes/precision_approach/safety/"
            "odom_stale_timeout_s",
        ),
        "odom_jump_threshold_m": _nonnegative_number(
            safety["odom_jump_threshold_m"],
            "motion_control/modes/precision_approach/safety/"
            "odom_jump_threshold_m",
        ),
        "odom_yaw_jump_threshold_deg": _nonnegative_number(
            safety["odom_yaw_jump_threshold_deg"],
            "motion_control/modes/precision_approach/safety/"
            "odom_yaw_jump_threshold_deg",
        ),
        "static_path_step_m": _positive_number(
            safety["static_path_step_m"],
            "motion_control/modes/precision_approach/safety/static_path_step_m",
        ),
        "forward_lookahead_time_s": _nonnegative_number(
            safety["forward_lookahead_time_s"],
            "motion_control/modes/precision_approach/safety/"
            "forward_lookahead_time_s",
        ),
        "forward_lookahead_min_m": _nonnegative_number(
            safety["forward_lookahead_min_m"],
            "motion_control/modes/precision_approach/safety/"
            "forward_lookahead_min_m",
        ),
        "extra_clearance_m": _nonnegative_number(
            safety["extra_clearance_m"],
            "motion_control/modes/precision_approach/safety/extra_clearance_m",
        ),
        "scan_range_m": _positive_number(
            safety["scan_range_m"],
            "motion_control/modes/precision_approach/safety/scan_range_m",
        ),
        "minimum_valid_scan_points": _positive_integer(
            safety["minimum_valid_scan_points"],
            "motion_control/modes/precision_approach/safety/"
            "minimum_valid_scan_points",
        ),
    }
    return {
        "default_mode": default_mode,
        "common": {
            "action_arrival": normalized_action,
            "failure_recovery": normalized_recovery,
        },
        "modes": {
            "normal_navigation": normalized_normal,
            "precision_approach": {
                "executor": "rotate_straight_rotate",
                "control_frequency_hz": _positive_number(
                    precision["control_frequency_hz"],
                    "motion_control/modes/precision_approach/"
                    "control_frequency_hz",
                ),
                "rotation": normalized_rotation,
                "translation": normalized_translation,
                "safety": normalized_safety,
            },
        },
    }


def resolve_reference_points(configured, field_size_x=None, field_size_y=None,
                             require_complete=False):
    """校验五个物品基准点，并返回只含浮点 x/y 的新字典。"""
    if configured is None:
        if require_complete:
            raise RouteConfigError("缺少 reference_points")
        return {}
    if not isinstance(configured, dict):
        raise RouteConfigError("reference_points 必须是字典")

    configured_names = set(configured)
    expected_names = set(REFERENCE_POINT_NAMES)
    missing = sorted(expected_names - configured_names)
    unknown = sorted(configured_names - expected_names)
    if missing:
        raise RouteConfigError("reference_points 缺少：{}".format(", ".join(missing)))
    if unknown:
        raise RouteConfigError("reference_points 含未知名称：{}".format(", ".join(unknown)))

    result = {}
    for name in REFERENCE_POINT_NAMES:
        entry = configured[name]
        if not isinstance(entry, dict) or set(entry) != {"x", "y"}:
            raise RouteConfigError(
                "reference_points/{} 只允许且必须包含 x、y".format(name)
            )
        x_value = finite_number(entry["x"], "reference_points/{}/x".format(name))
        y_value = finite_number(entry["y"], "reference_points/{}/y".format(name))
        _inside_field(x_value, field_size_x, "reference_points/{}/x".format(name))
        _inside_field(y_value, field_size_y, "reference_points/{}/y".format(name))
        result[name] = {"x": x_value, "y": y_value}
    return result


def _resolve_mapping_position(entry, references, index):
    has_x = "x" in entry
    has_y = "y" in entry
    uses_relative = any(field in entry for field in ("ref", "dx", "dy"))

    if uses_relative:
        if has_x or has_y:
            raise RouteConfigError(
                "route_points[{}] 不能同时写 x/y 和 ref/dx/dy".format(index)
            )
        reference_name = entry.get("ref")
        if not isinstance(reference_name, str) or not reference_name.strip():
            raise RouteConfigError(
                "route_points[{}] 使用相对坐标时必须填写 ref".format(index)
            )
        reference_name = reference_name.strip()
        if reference_name not in references:
            raise RouteConfigError(
                "route_points[{}] 引用了不存在的基准点：{}".format(
                    index, reference_name
                )
            )
        dx_value = finite_number(entry.get("dx", 0.0),
                                 "route_points[{}]/dx".format(index))
        dy_value = finite_number(entry.get("dy", 0.0),
                                 "route_points[{}]/dy".format(index))
        reference = references[reference_name]
        return reference["x"] + dx_value, reference["y"] + dy_value

    if not has_x or not has_y:
        raise RouteConfigError(
            "route_points[{}] 必须写 x/y，或写 ref 加可选 dx/dy".format(index)
        )
    return (
        finite_number(entry["x"], "route_points[{}]/x".format(index)),
        finite_number(entry["y"], "route_points[{}]/y".format(index)),
    )


def _resolve_task_reference(entry, references, index, operation, x_value,
                            y_value):
    """解析机械臂任务对象；停车 ref 只负责坐标，不能替代 task_ref。"""
    has_task_reference = "task_ref" in entry
    if not operation:
        if has_task_reference:
            raise RouteConfigError(
                "route_points[{}] 只有填写 do 后才能填写 task_ref".format(index)
            )
        return None

    candidates = TASK_REFERENCE_NAMES_BY_DO[operation]
    if has_task_reference:
        task_reference = entry["task_ref"]
        if not isinstance(task_reference, str) or not task_reference.strip():
            raise RouteConfigError(
                "route_points[{}]/task_ref 必须是非空文本".format(index)
            )
        if task_reference not in candidates:
            raise RouteConfigError(
                "route_points[{}] 的 do: {} 只允许 task_ref 为：{}".format(
                    index, operation, "、".join(candidates)
                )
            )
    else:
        missing = [name for name in candidates if name not in references]
        if missing:
            raise RouteConfigError(
                "route_points[{}] 的 do: {} 无法推断任务对象，reference_points "
                "缺少：{}".format(index, operation, "、".join(missing))
            )
        # 未显式填写 task_ref 时，只按解析后的实际停车坐标选择最近的同类物体。
        # 候选顺序固定，因此距离完全相同时结果仍可重复；现场可用 task_ref 明确覆盖。
        task_reference = min(
            candidates,
            key=lambda name: (
                (references[name]["x"] - x_value) ** 2
                + (references[name]["y"] - y_value) ** 2,
                candidates.index(name),
            ),
        )

    if task_reference not in references:
        raise RouteConfigError(
            "route_points[{}]/task_ref 引用了不存在的任务基准点：{}".format(
                index, task_reference
            )
        )
    return task_reference


def resolve_route_points(configured, references=None, field_size_x=None,
                         field_size_y=None, motion_control=None):
    """把 route_points 解析为仅含绝对 x/y 的兼容列表，不改写输入对象。"""
    if not isinstance(configured, list) or len(configured) < 2:
        raise RouteConfigError("route_points 至少需要起点和终点")
    references = references or {}
    default_motion_mode = (
        motion_control["default_mode"] if motion_control is not None
        else "normal_navigation"
    )
    default_goal_timeout_s = (
        motion_control["modes"]["normal_navigation"]["goal_timeout_s"]
        if motion_control is not None else None
    )
    result = []

    for index, entry in enumerate(configured):
        if isinstance(entry, (list, tuple)):
            raise RouteConfigError(
                "route_points[{}] 不再支持短列表；请使用带 position_tolerance_m 和 "
                "yaw_tolerance_deg 的字典格式".format(index)
            )
        elif isinstance(entry, dict):
            if "yaw" in entry:
                raise RouteConfigError(
                    "route_points[{}] 使用了旧 yaw(rad)，请改成 yaw_deg(0~360)".format(index)
                )
            if "action" in entry:
                raise RouteConfigError(
                    "route_points[{}] 使用了旧字段 action，请改成 do".format(index)
                )
            unknown = set(entry) - ROUTE_POINT_FIELDS
            if unknown:
                raise RouteConfigError(
                    "route_points[{}] 含未知字段：{}".format(
                        index, ", ".join(sorted(str(field) for field in unknown))
                    )
                )
            x_value, y_value = _resolve_mapping_position(entry, references, index)
            if (
                "position_tolerance_m" not in entry
                or "yaw_tolerance_deg" not in entry
            ):
                raise RouteConfigError(
                    "route_points[{}] 必须逐点填写 position_tolerance_m 和 "
                    "yaw_tolerance_deg".format(index)
                )
            position_tolerance = finite_number(
                entry["position_tolerance_m"],
                "route_points[{}]/position_tolerance_m".format(index),
            )
            yaw_tolerance = finite_number(
                entry["yaw_tolerance_deg"],
                "route_points[{}]/yaw_tolerance_deg".format(index),
            )
            if "timeout_s" in entry:
                timeout_s = finite_number(
                    entry["timeout_s"],
                    "route_points[{}]/timeout_s".format(index),
                )
            elif default_goal_timeout_s is not None:
                timeout_s = default_goal_timeout_s
            else:
                raise RouteConfigError(
                    "route_points[{}] 缺少 timeout_s，且没有默认目标时限".format(
                        index
                    )
                )
            normalized = {
                "x": x_value,
                "y": y_value,
                "position_tolerance_m": position_tolerance,
                "yaw_tolerance_deg": yaw_tolerance,
                "timeout_s": timeout_s,
                "motion_mode": default_motion_mode,
            }
            if "yaw_deg" in entry:
                normalized["yaw_deg"] = finite_number(
                    entry["yaw_deg"], "route_points[{}]/yaw_deg".format(index)
                )
            if "label" in entry:
                if not isinstance(entry["label"], str) or not entry["label"].strip():
                    raise RouteConfigError(
                        "route_points[{}]/label 必须是非空文本".format(index)
                    )
                normalized["label"] = entry["label"]
            if "do" in entry:
                if not isinstance(entry["do"], str):
                    raise RouteConfigError(
                        "route_points[{}]/do 必须是文本".format(index)
                    )
                if entry["do"] and entry["do"] not in ROUTE_DO_COMMANDS:
                    raise RouteConfigError(
                        "route_points[{}]/do 不受支持：{}".format(index, entry["do"])
                    )
                normalized["do"] = entry["do"]
            operation = normalized.get("do", "")
            task_reference = _resolve_task_reference(
                entry, references, index, operation, x_value, y_value
            )
            if task_reference is not None:
                normalized["task_ref"] = task_reference
                # ref/dx/dy 只是一种停车坐标写法；task_ref 才指定机械臂对象。
                # 未写 task_ref 时按绝对停车坐标选择最近的同类物体。
            if "pause_s" in entry:
                normalized["pause_s"] = finite_number(
                    entry["pause_s"], "route_points[{}]/pause_s".format(index)
                )
            if "motion_mode" in entry:
                if not isinstance(entry["motion_mode"], str) or \
                        not entry["motion_mode"].strip():
                    raise RouteConfigError(
                        "route_points[{}]/motion_mode 必须是非空文本".format(index)
                    )
                normalized["motion_mode"] = entry["motion_mode"].strip()
        else:
            raise RouteConfigError("route_points[{}] 格式错误".format(index))

        _inside_field(x_value, field_size_x, "route_points[{}]/x".format(index))
        _inside_field(y_value, field_size_y, "route_points[{}]/y".format(index))
        if "yaw_deg" in normalized and not 0.0 <= normalized["yaw_deg"] <= 360.0:
            raise RouteConfigError(
                "route_points[{}]/yaw_deg 必须位于 0~360°".format(index)
            )
        if "pause_s" in normalized and normalized["pause_s"] < 0.0:
            raise RouteConfigError(
                "route_points[{}]/pause_s 不能小于 0".format(index)
            )
        if normalized["position_tolerance_m"] < 0.0:
            raise RouteConfigError(
                "route_points[{}]/position_tolerance_m 不能小于 0".format(index)
            )
        if normalized["yaw_tolerance_deg"] < 0.0:
            raise RouteConfigError(
                "route_points[{}]/yaw_tolerance_deg 不能小于 0".format(
                    index
                )
            )
        if normalized["timeout_s"] < 0.0:
            raise RouteConfigError(
                "route_points[{}]/timeout_s 不能小于 0；0 表示该点不设总到达时限".format(
                    index
                )
            )
        if normalized["motion_mode"] not in MOTION_MODE_NAMES:
            raise RouteConfigError(
                "route_points[{}]/motion_mode 不受支持：{}".format(
                    index, normalized["motion_mode"]
                )
            )
        if normalized["motion_mode"] == "precision_approach":
            if index == 0:
                raise RouteConfigError(
                    "route_points 第一行没有进入段，不能使用 precision_approach"
                )
            if "yaw_deg" not in normalized:
                raise RouteConfigError(
                    "route_points[{}] 使用 precision_approach 时必须填写 "
                    "yaw_deg".format(index)
                )
        result.append(normalized)
    return result
