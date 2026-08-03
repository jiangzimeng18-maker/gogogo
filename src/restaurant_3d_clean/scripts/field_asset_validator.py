#!/usr/bin/env python3
"""验证地图、field sidecar、路线字段、完整车体路径与起点的一致性。"""

import argparse
import datetime as dt
import hashlib
import json
import math
import pathlib
import re
import sys

import yaml

# rosrun 的 Catkin 包装器目录可能遮蔽真实源码；始终优先从当前源码目录导入。
SCRIPT_DIRECTORY = pathlib.Path(__file__).resolve().parent
if str(SCRIPT_DIRECTORY) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIRECTORY))
from generate_manual_field_map import (  # noqa: E402
    ALGORITHM as MANUAL_MAP_ALGORITHM,
    ManualMapError,
    validate_manual_map_assets,
)
from route_config import (  # noqa: E402
    RouteConfigError,
    resolve_motion_control,
    resolve_reference_points,
    resolve_route_points,
)


REPORT_VERSION = 2
HARD_MAX_ORIGIN_MODEL_ERROR_M = 0.10
HARD_MAX_SIDE_LENGTH_TOLERANCE_M = 0.30
HARD_MAX_YAW_MODEL_ERROR_DEGREES = 20.0
HARD_MAX_ORTHOGONALITY_ERROR_DEGREES = 10.0
SHA256_PATTERN = re.compile(r"^[0-9a-f]{64}$")
ROUTE_DO_COMMANDS = ("collect_cup", "pick_trash", "drop_trash", "pick_trash_blind")
ALIGNMENT_CONFIG_KEYS = (
    "map_frame",
    "field_frame",
    "base_frame",
    "field_size_x_m",
    "field_size_y_m",
    "expected_start_x_field",
    "expected_start_y_field",
    "expected_start_yaw_field",
    "occupied_threshold",
    "minimum_occupied_cells",
    "maximum_occupied_points",
    "minimum_side_support_cells",
    "angle_search_degrees",
    "angle_step_degrees",
    "hough_top_bin_count",
    "side_length_tolerance_m",
    "max_raw_orthogonality_error_degrees",
    "max_origin_model_error_m",
    "max_yaw_model_error_degrees",
)


class FieldAssetError(ValueError):
    """地图与 field 报告不一致或报告质量不合格。"""


def sha256_file(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def load_yaml_mapping(path, label):
    path = pathlib.Path(path).expanduser().resolve()
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise FieldAssetError("无法读取{} {}：{}".format(label, path, error))
    if not isinstance(value, dict):
        raise FieldAssetError("{}必须是 YAML 映射：{}".format(label, path))
    return path, value


def resolve_map_image(map_path, map_data):
    image_value = str(map_data.get("image", "")).strip()
    if not image_value:
        raise FieldAssetError("地图 YAML 缺少 image 字段：{}".format(map_path))
    candidate = pathlib.Path(image_value).expanduser()
    if not candidate.is_absolute():
        candidate = map_path.parent / candidate
    candidate = candidate.resolve()
    if not candidate.is_file():
        raise FieldAssetError("地图图像不存在：{}".format(candidate))
    return candidate


def source_asset_metadata(map_path):
    map_path, map_data = load_yaml_mapping(map_path, "地图 YAML")
    image_path = resolve_map_image(map_path, map_data)
    return {
        "map_yaml": map_path.name,
        "map_yaml_sha256": sha256_file(map_path),
        "map_image": image_path.name,
        "map_image_sha256": sha256_file(image_path),
    }


def finite_number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise FieldAssetError("{}必须是数值".format(label))
    result = float(value)
    if not math.isfinite(result):
        raise FieldAssetError("{}必须是有限数".format(label))
    return result


def heading_degrees_to_radians(value, label):
    """校验 0~360° 的人工航向并转换成 ROS 内部弧度。"""
    degrees = finite_number(value, label)
    if not 0.0 <= degrees <= 360.0:
        raise FieldAssetError("{}必须位于 0~360°".format(label))
    return math.radians(degrees % 360.0)


def canonical_sha256(value):
    encoded = json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def parse_utc_timestamp(value, label):
    if not isinstance(value, str) or not value.strip():
        raise FieldAssetError("{}必须是 UTC 时间文本".format(label))
    normalized = value.strip()
    if normalized.endswith("Z"):
        normalized = normalized[:-1] + "+00:00"
    try:
        parsed = dt.datetime.fromisoformat(normalized)
    except ValueError as error:
        raise FieldAssetError("{}格式无效：{}".format(label, error))
    if parsed.tzinfo is None or parsed.utcoffset() != dt.timedelta(0):
        raise FieldAssetError("{}必须带 UTC 时区".format(label))
    return parsed


def validate_field_assets(
        map_file, report_file, require_accepted=True, alignment_config_file=None):
    map_path, map_data = load_yaml_mapping(map_file, "地图 YAML")
    report_path, report = load_yaml_mapping(report_file, "field 报告")
    errors = []
    quality_violations = []

    if report.get("version") != REPORT_VERSION:
        errors.append("报告版本必须是 {}".format(REPORT_VERSION))
    status = report.get("status")
    if status not in ("accepted", "needs_review"):
        errors.append("报告状态必须是 accepted 或 needs_review")
    elif require_accepted and status != "accepted":
        errors.append("报告状态不是 accepted：{}".format(status))

    source_assets = report.get("source_assets")
    if not isinstance(source_assets, dict):
        errors.append("报告缺少 source_assets 地图指纹")
    else:
        try:
            image_path = resolve_map_image(map_path, map_data)
            expected = {
                "map_yaml": map_path.name,
                "map_yaml_sha256": sha256_file(map_path),
                "map_image": image_path.name,
                "map_image_sha256": sha256_file(image_path),
            }
            for key, value in expected.items():
                if source_assets.get(key) != value:
                    errors.append("source_assets/{} 与当前地图不一致".format(key))
        except FieldAssetError as error:
            errors.append(str(error))

    generation_algorithm = None
    generation_parameters = None
    generation = report.get("generation")
    if not isinstance(generation, dict):
        errors.append("报告缺少 generation")
    else:
        try:
            generation_algorithm = generation.get("algorithm")
            if generation_algorithm not in (
                    "outer_wall_orthogonal_v2", MANUAL_MAP_ALGORITHM):
                raise FieldAssetError("generation/algorithm 不受支持")
            parse_utc_timestamp(
                generation.get("generated_at_utc"), "generation/generated_at_utc"
            )
            parameters_sha256 = str(generation.get("parameters_sha256", "")).lower()
            if not SHA256_PATTERN.fullmatch(parameters_sha256):
                raise FieldAssetError("generation/parameters_sha256 格式无效")
            generation_parameters = generation.get("parameters")
            if not isinstance(generation_parameters, dict):
                raise FieldAssetError("generation/parameters 必须是映射")
            if canonical_sha256(generation_parameters) != parameters_sha256:
                raise FieldAssetError("generation 参数内容与 parameters_sha256 不一致")
            if generation_algorithm == "outer_wall_orthogonal_v2":
                start_reference = generation_parameters.get("start_reference_map")
                if not isinstance(start_reference, dict):
                    raise FieldAssetError("generation/parameters 缺少 start_reference_map")
                for key in ("x", "y", "yaw"):
                    finite_number(
                        start_reference.get(key),
                        "generation/parameters/start_reference_map/{}".format(key),
                    )
                if generation_parameters.get("start_reference_source") not in (
                        "captured_tf", "configured_fallback"):
                    raise FieldAssetError("generation/parameters/start_reference_source 无效")
            else:
                relative_config = generation_parameters.get("geometry_config")
                if not isinstance(relative_config, str) or not relative_config.strip():
                    raise FieldAssetError("手工地图生成参数缺少 geometry_config")
                if "\\" in relative_config:
                    raise FieldAssetError("geometry_config 必须使用可移植的正斜杠相对路径")
                relative_path = pathlib.PurePosixPath(relative_config)
                if relative_path.is_absolute() or ".." in relative_path.parts:
                    raise FieldAssetError("geometry_config 不能是绝对路径或包含 ..")
                workspace_root = next(
                    (
                        parent for parent in map_path.parents
                        if (parent / "src" / "restaurant_3d_clean").is_dir()
                    ),
                    None,
                )
                if workspace_root is None:
                    raise FieldAssetError("无法从地图路径定位 restaurant_2026_ws")
                manual_config_path = workspace_root.joinpath(*relative_path.parts).resolve()
                expected_root = workspace_root.resolve()
                try:
                    manual_config_path.relative_to(expected_root)
                except ValueError:
                    raise FieldAssetError("geometry_config 逃逸出当前工作空间")
                validate_manual_map_assets(manual_config_path, map_path, report_path)
        except (FieldAssetError, ManualMapError) as error:
            errors.append(str(error))

    if (alignment_config_file is not None and generation_parameters is not None
            and generation_algorithm == "outer_wall_orthogonal_v2"):
        try:
            _, alignment_config = load_yaml_mapping(
                alignment_config_file, "自动建系配置"
            )
            for key in ALIGNMENT_CONFIG_KEYS:
                if key not in generation_parameters:
                    raise FieldAssetError("generation/parameters 缺少 {}".format(key))
                expected = alignment_config.get(key)
                actual = generation_parameters.get(key)
                if isinstance(expected, str):
                    if actual != expected:
                        raise FieldAssetError("生成参数 {} 与当前配置不一致".format(key))
                else:
                    expected_number = finite_number(expected, "自动建系配置/{}".format(key))
                    actual_number = finite_number(actual, "generation/parameters/{}".format(key))
                    if not math.isclose(expected_number, actual_number, rel_tol=0.0, abs_tol=1e-12):
                        raise FieldAssetError("生成参数 {} 与当前配置不一致".format(key))
            if generation_parameters.get("start_reference_source") == "configured_fallback":
                start_reference = generation_parameters["start_reference_map"]
                for report_key, config_key in (
                    ("x", "start_reference_map_x"),
                    ("y", "start_reference_map_y"),
                    ("yaw", "start_heading_map_yaw"),
                ):
                    if not math.isclose(
                        finite_number(start_reference.get(report_key), "start_reference_map"),
                        finite_number(alignment_config.get(config_key), config_key),
                        rel_tol=0.0,
                        abs_tol=1e-12,
                    ):
                        raise FieldAssetError("fallback 起点参考与当前配置不一致")
        except FieldAssetError as error:
            errors.append(str(error))

    try:
        origin = report["field_origin_in_map"]
        if not isinstance(origin, dict):
            raise FieldAssetError("field_origin_in_map 必须是映射")
        origin_values = {
            key: finite_number(origin.get(key), "field_origin_in_map/{}".format(key))
            for key in ("x", "y", "yaw")
        }
    except (KeyError, FieldAssetError) as error:
        errors.append(str(error))
        origin_values = None

    if generation_algorithm == MANUAL_MAP_ALGORITHM and origin_values is not None:
        if any(abs(origin_values[key]) > 1e-12 for key in ("x", "y", "yaw")):
            errors.append("手工几何地图必须使用 field 与 map 重合的零外参")
        coordinate_definition = report.get("coordinate_definition")
        if not isinstance(coordinate_definition, dict) or \
                coordinate_definition.get("origin") != "designed_field_lower_left":
            errors.append("手工几何地图的坐标原点定义无效")

    try:
        field_size = report["field_size_m"]
        if not isinstance(field_size, dict):
            raise FieldAssetError("field_size_m 必须是映射")
        size_x = finite_number(field_size.get("x"), "field_size_m/x")
        size_y = finite_number(field_size.get("y"), "field_size_m/y")
        if size_x <= 0.0 or size_y <= 0.0:
            raise FieldAssetError("field_size_m 必须大于零")
        if generation_parameters is not None:
            for value, key in ((size_x, "field_size_x_m"), (size_y, "field_size_y_m")):
                if not math.isclose(
                    value,
                    finite_number(generation_parameters.get(key), "generation/parameters/{}".format(key)),
                    rel_tol=0.0,
                    abs_tol=1e-9,
                ):
                    raise FieldAssetError("field_size_m 与生成参数不一致")
    except (KeyError, FieldAssetError) as error:
        errors.append(str(error))
        size_x = size_y = None

    quality = report.get("quality")
    if not isinstance(quality, dict):
        errors.append("报告缺少 quality")
    else:
        try:
            limits = quality.get("acceptance_limits")
            if not isinstance(limits, dict):
                raise FieldAssetError("quality 缺少 acceptance_limits")
            side_limit = finite_number(
                limits.get("side_length_tolerance_m"),
                "quality/acceptance_limits/side_length_tolerance_m",
            )
            origin_limit = finite_number(
                limits.get("max_origin_model_error_m"),
                "quality/acceptance_limits/max_origin_model_error_m",
            )
            yaw_limit = finite_number(
                limits.get("max_yaw_model_error_degrees"),
                "quality/acceptance_limits/max_yaw_model_error_degrees",
            )
            orthogonality_limit = finite_number(
                limits.get("max_raw_orthogonality_error_degrees"),
                "quality/acceptance_limits/max_raw_orthogonality_error_degrees",
            )
            if not 0.0 < side_limit <= HARD_MAX_SIDE_LENGTH_TOLERANCE_M:
                raise FieldAssetError("报告边长误差上限超过软件硬上限")
            if not 0.0 < origin_limit <= HARD_MAX_ORIGIN_MODEL_ERROR_M:
                raise FieldAssetError("报告原点误差上限超过软件硬上限")
            if not 0.0 < yaw_limit <= HARD_MAX_YAW_MODEL_ERROR_DEGREES:
                raise FieldAssetError("报告航向误差上限超过软件硬上限")
            if not 0.0 < orthogonality_limit <= HARD_MAX_ORTHOGONALITY_ERROR_DEGREES:
                raise FieldAssetError("报告正交误差上限超过软件硬上限")

            if generation_parameters is not None:
                for limit_key, parameter_key, limit_value in (
                    ("side_length_tolerance_m", "side_length_tolerance_m", side_limit),
                    ("max_origin_model_error_m", "max_origin_model_error_m", origin_limit),
                    ("max_yaw_model_error_degrees", "max_yaw_model_error_degrees", yaw_limit),
                    ("max_raw_orthogonality_error_degrees", "max_raw_orthogonality_error_degrees", orthogonality_limit),
                ):
                    parameter_value = finite_number(
                        generation_parameters.get(parameter_key),
                        "generation/parameters/{}".format(parameter_key),
                    )
                    if not math.isclose(limit_value, parameter_value, rel_tol=0.0, abs_tol=1e-12):
                        raise FieldAssetError(
                            "quality/acceptance_limits/{} 与生成参数不一致".format(limit_key)
                        )

            measured = report.get("measured_size_m")
            if not isinstance(measured, dict):
                raise FieldAssetError("报告缺少 measured_size_m")
            measured_x = finite_number(measured.get("x"), "measured_size_m/x")
            measured_y = finite_number(measured.get("y"), "measured_size_m/y")
            model_error = finite_number(
                quality.get("start_model_origin_error_m"),
                "quality/start_model_origin_error_m",
            )
            yaw_error = finite_number(
                quality.get("start_model_yaw_error_degrees"),
                "quality/start_model_yaw_error_degrees",
            )
            orthogonality_error = abs(finite_number(
                report.get("raw_orthogonality_error_degrees"),
                "raw_orthogonality_error_degrees",
            ))
            handedness = finite_number(quality.get("handedness"), "quality/handedness")
            if size_x is not None and abs(measured_x - size_x) > side_limit:
                quality_violations.append("x 边长偏差超过上限")
            if size_y is not None and abs(measured_y - size_y) > side_limit:
                quality_violations.append("y 边长偏差超过上限")
            if model_error > origin_limit:
                quality_violations.append(
                    "起点模型误差 {:.6f}m 超过报告上限 {:.6f}m".format(
                        model_error, origin_limit
                    )
                )
            if abs(yaw_error) > yaw_limit:
                quality_violations.append("起点航向模型误差超过上限")
            if orthogonality_error > orthogonality_limit:
                quality_violations.append("原始墙方向正交误差超过上限")
            if handedness < 0.99:
                quality_violations.append("field 坐标不是合格的右手正交系")
            reasons = quality.get("reasons")
            if not isinstance(reasons, list) or not all(
                    isinstance(reason, str) and reason.strip() for reason in reasons):
                raise FieldAssetError("quality/reasons 必须是非空文本列表或空列表")
            if status == "accepted" and reasons:
                raise FieldAssetError("accepted 报告不能保留 quality/reasons")
            if status == "needs_review" and not reasons:
                raise FieldAssetError("needs_review 报告必须记录 quality/reasons")
        except FieldAssetError as error:
            errors.append(str(error))

    try:
        map_resolution = finite_number(map_data.get("resolution"), "地图 resolution")
        report_resolution = finite_number(report.get("map_resolution_m"), "map_resolution_m")
        if not math.isclose(map_resolution, report_resolution, rel_tol=0.0, abs_tol=1e-12):
            raise FieldAssetError("map_resolution_m 与当前地图不一致")
        occupied_count = report.get("occupied_cell_count")
        if isinstance(occupied_count, bool) or not isinstance(occupied_count, int) or occupied_count <= 0:
            raise FieldAssetError("occupied_cell_count 必须是正整数")
    except FieldAssetError as error:
        errors.append(str(error))

    if report.get("map_frame") != "map" or report.get("field_frame") != "field":
        errors.append("报告坐标帧必须是 map -> field")
    if status == "accepted" and quality_violations:
        errors.extend(quality_violations)
    elif require_accepted:
        errors.extend(quality_violations)

    if errors:
        raise FieldAssetError("；".join(errors))
    return {
        "map_path": map_path,
        "report_path": report_path,
        "report": report,
        "origin": origin_values,
        "field_size_x": size_x,
        "field_size_y": size_y,
        "quality_violations": quality_violations,
    }


def resolved_route_configuration(route, require_reference_points=True):
    field_size_x = finite_number(route.get("field_size_x_m"), "field_size_x_m")
    field_size_y = finite_number(route.get("field_size_y_m"), "field_size_y_m")
    try:
        motion_control = resolve_motion_control(route.get("motion_control"))
        references = resolve_reference_points(
            route.get("reference_points"),
            field_size_x,
            field_size_y,
            require_complete=require_reference_points,
        )
        points = resolve_route_points(
            route.get("route_points"), references, field_size_x, field_size_y,
            motion_control,
        )
    except RouteConfigError as error:
        raise FieldAssetError(str(error))
    return motion_control, references, points


def load_route_start(route_file):
    _, route = load_yaml_mapping(route_file, "路线配置")
    _, _, points = resolved_route_configuration(route)
    first = points[0]
    if isinstance(first, dict):
        if "yaw" in first:
            raise FieldAssetError("路线起点使用了旧 yaw(rad)，请改成 yaw_deg(0~360)")
        if "x" not in first or "y" not in first or "yaw_deg" not in first:
            start = None
        else:
            start = {
                "x": finite_number(first["x"], "路线起点/x"),
                "y": finite_number(first["y"], "路线起点/y"),
                "yaw": heading_degrees_to_radians(
                    first["yaw_deg"], "路线起点/yaw_deg"
                ),
            }
    elif isinstance(first, list) and len(first) == 3:
        start = {
            "x": finite_number(first[0], "路线起点/x"),
            "y": finite_number(first[1], "路线起点/y"),
            "yaw": heading_degrees_to_radians(first[2], "路线起点/yaw_deg"),
        }
    else:
        start = None
    if not isinstance(start, dict):
        raise FieldAssetError("route_points 第一项必须是带 yaw_deg 的起点")
    return start


def field_to_map(field_pose, origin):
    cosine = math.cos(origin["yaw"])
    sine = math.sin(origin["yaw"])
    return {
        "x": origin["x"] + cosine * field_pose["x"] - sine * field_pose["y"],
        "y": origin["y"] + sine * field_pose["x"] + cosine * field_pose["y"],
        "yaw": math.atan2(
            math.sin(origin["yaw"] + field_pose["yaw"]),
            math.cos(origin["yaw"] + field_pose["yaw"]),
        ),
    }


def read_pgm(path):
    data = pathlib.Path(path).read_bytes()
    index = 0

    def token():
        nonlocal index
        while True:
            while index < len(data) and data[index] in b" \t\r\n":
                index += 1
            if index < len(data) and data[index:index + 1] == b"#":
                while index < len(data) and data[index:index + 1] not in (b"\r", b"\n"):
                    index += 1
                continue
            break
        start = index
        while index < len(data) and data[index] not in b" \t\r\n":
            index += 1
        return data[start:index]

    magic = token()
    width = int(token())
    height = int(token())
    maximum = int(token())
    if magic != b"P5" or maximum != 255 or width <= 0 or height <= 0:
        raise FieldAssetError("只支持最大值 255 的二进制 PGM(P5)：{}".format(path))
    if data[index:index + 2] == b"\r\n":
        index += 2
    elif index < len(data) and data[index] in b" \t\r\n":
        index += 1
    else:
        raise FieldAssetError("PGM 头后缺少空白分隔符：{}".format(path))
    pixels = data[index:index + width * height]
    if len(pixels) != width * height:
        raise FieldAssetError("PGM 像素长度错误：{}".format(path))
    return width, height, pixels


def circle_intersects_cell(center_x, center_y, radius, cell_x, cell_y, resolution):
    """判断圆形 footprint 是否与一个地图栅格闭区域相交。"""
    nearest_x = max(cell_x, min(center_x, cell_x + resolution))
    nearest_y = max(cell_y, min(center_y, cell_y + resolution))
    delta_x = center_x - nearest_x
    delta_y = center_y - nearest_y
    return delta_x * delta_x + delta_y * delta_y <= radius * radius + 1e-12


def validate_route_footprint(map_file, report_result, route_file):
    map_path, map_data = load_yaml_mapping(map_file, "地图 YAML")
    _, route = load_yaml_mapping(route_file, "路线配置")
    route_size_x = finite_number(route.get("field_size_x_m"), "field_size_x_m")
    route_size_y = finite_number(route.get("field_size_y_m"), "field_size_y_m")
    if "localization_jump_threshold_rad" in route or "start_yaw_tolerance_rad" in route:
        raise FieldAssetError("路线配置仍含旧 *_rad 航向门限，请改成 *_deg")
    obsolete_global_tolerances = {
        "start_pose_tolerance_m", "start_yaw_tolerance_deg",
        "action_goal_position_tolerance_m", "action_goal_yaw_tolerance_deg",
    }
    present_obsolete = sorted(obsolete_global_tolerances.intersection(route))
    if present_obsolete:
        raise FieldAssetError(
            "路线配置仍含全局容差 {}；请把位置/航向容差写入每个 route_points 点".format(
                ", ".join(present_obsolete)
            )
        )
    jump_threshold_deg = finite_number(
        route.get("localization_jump_threshold_deg"),
        "localization_jump_threshold_deg",
    )
    if jump_threshold_deg < 0.0:
        raise FieldAssetError("localization_jump_threshold_deg 不能小于 0")
    if not math.isclose(
            route_size_x, report_result["field_size_x"], rel_tol=0.0, abs_tol=1e-9
    ) or not math.isclose(
            route_size_y, report_result["field_size_y"], rel_tol=0.0, abs_tol=1e-9
    ):
        raise FieldAssetError("路线 field 尺寸与 sidecar 不一致")
    image_path = resolve_map_image(map_path, map_data)
    width, height, pixels = read_pgm(image_path)
    resolution = finite_number(map_data.get("resolution"), "地图 resolution")
    map_origin = map_data.get("origin")
    if not isinstance(map_origin, list) or len(map_origin) != 3:
        raise FieldAssetError("地图 origin 必须是 [x,y,yaw]")
    origin_x, origin_y, origin_yaw = [finite_number(value, "地图 origin") for value in map_origin]
    occupied_threshold = int(route.get("occupied_threshold", 50))
    map_occupied_threshold = finite_number(map_data.get("occupied_thresh", 0.65), "occupied_thresh")
    map_free_threshold = finite_number(map_data.get("free_thresh", 0.196), "free_thresh")
    negate = int(map_data.get("negate", 0))
    blocked = set()
    for row in range(height):
        for column in range(width):
            color = pixels[row * width + column]
            occupancy_probability = color / 255.0 if negate else (255 - color) / 255.0
            if occupancy_probability > map_occupied_threshold:
                occupancy = 100
            elif occupancy_probability < map_free_threshold:
                occupancy = 0
            else:
                occupancy = -1
            if occupancy < 0 or occupancy >= occupied_threshold:
                blocked.add((column, height - 1 - row))

    footprint_model = route.get("footprint_model")
    if footprint_model != "circular":
        raise FieldAssetError("footprint_model 必须是 circular")
    footprint_radius = finite_number(
        route.get("footprint_radius_m"), "footprint_radius_m"
    )
    margin = finite_number(route.get("footprint_safety_margin_m"), "footprint_safety_margin_m")
    radius = footprint_radius + margin
    if footprint_radius <= 0.0 or margin < 0.0 or not math.isfinite(radius):
        raise FieldAssetError("圆形 footprint 半径或安全余量无效")
    motion_control, _, points = resolved_route_configuration(route)

    parsed = []
    for index, entry in enumerate(points):
        if isinstance(entry, dict):
            if "yaw" in entry:
                raise FieldAssetError(
                    "route_points[{}] 使用了旧 yaw(rad)，请改成 yaw_deg(0~360)".format(
                        index
                    )
                )
            allowed_fields = {
                "x", "y", "yaw_deg", "label", "do", "task_ref", "pause_s",
                "position_tolerance_m", "yaw_tolerance_deg", "timeout_s",
                "motion_mode",
            }
            unknown_fields = set(entry) - allowed_fields
            if "action" in entry:
                raise FieldAssetError(
                    "route_points[{}] 使用了旧字段 action，请改成 do".format(index)
                )
            if unknown_fields:
                raise FieldAssetError(
                    "route_points[{}] 含未知字段：{}；只允许坐标、航向、逐点容差、"
                    "motion_mode、label、do、pause_s".format(
                        index, ", ".join(sorted(str(field) for field in unknown_fields))
                    )
                )
            field_x = finite_number(entry.get("x"), "route_points/x")
            field_y = finite_number(entry.get("y"), "route_points/y")
            has_yaw = "yaw_deg" in entry
            yaw = heading_degrees_to_radians(
                entry.get("yaw_deg", 0.0), "route_points/yaw_deg"
            )
            label_value = entry.get("label", "point_{:02d}".format(index))
            operation_value = entry.get("do", "")
            if not isinstance(label_value, str) or not label_value.strip():
                raise FieldAssetError("route_points[{}] label 必须是非空文本".format(index))
            if not isinstance(operation_value, str):
                raise FieldAssetError("route_points[{}] do 必须是文本".format(index))
            label = label_value
            operation = operation_value
            pause_s = finite_number(entry.get("pause_s", 0.0), "route_points/pause_s")
            position_tolerance_m = finite_number(
                entry.get("position_tolerance_m"),
                "route_points/position_tolerance_m",
            )
            yaw_tolerance_deg = finite_number(
                entry.get("yaw_tolerance_deg"),
                "route_points/yaw_tolerance_deg",
            )
            timeout_s = finite_number(
                entry.get("timeout_s"), "route_points/timeout_s"
            )
            motion_mode = entry["motion_mode"]
        elif isinstance(entry, list):
            raise FieldAssetError(
                "route_points[{}] 不再支持缺少逐点容差和时限的短列表".format(index)
            )
        else:
            raise FieldAssetError("route_points[{}] 格式错误".format(index))
        if index == 0 and not has_yaw:
            raise FieldAssetError("路线起点必须填写 yaw_deg")
        if operation and operation not in ROUTE_DO_COMMANDS:
            raise FieldAssetError(
                "route_points[{}] do 指令不受支持：{}".format(index, operation)
            )
        if index == 0 and operation:
            raise FieldAssetError("路线起点只用于定位检查，不能配置 do")
        if operation and not has_yaw:
            raise FieldAssetError(
                "route_points[{}] 带 do 时必须填写固定 yaw_deg".format(index)
            )
        if not 0.0 <= field_x <= route_size_x or not 0.0 <= field_y <= route_size_y:
            raise FieldAssetError("route_points[{}] 超出 field 范围".format(index))
        if pause_s < 0.0:
            raise FieldAssetError("route_points[{}] pause_s 无效".format(index))
        if position_tolerance_m < 0.0:
            raise FieldAssetError(
                "route_points[{}] position_tolerance_m 无效".format(index)
            )
        if yaw_tolerance_deg < 0.0:
            raise FieldAssetError(
                "route_points[{}] yaw_tolerance_deg 无效".format(index)
            )
        if timeout_s < 0.0:
            raise FieldAssetError(
                "route_points[{}] timeout_s 无效".format(index)
            )
        if not has_yaw:
            previous = parsed[-1]
            delta_x = field_x - previous[0]
            delta_y = field_y - previous[1]
            yaw = previous[2] if math.hypot(delta_x, delta_y) < 1e-6 else \
                math.atan2(delta_y, delta_x)
        parsed.append((field_x, field_y, yaw, label, motion_mode))
    def footprint_clear(field_x, field_y, field_yaw, label,
                        additional_margin_m=0.0):
        map_pose = field_to_map(
            {"x": field_x, "y": field_y, "yaw": field_yaw}, report_result["origin"]
        )
        map_cosine = math.cos(origin_yaw)
        map_sine = math.sin(origin_yaw)
        delta_x = map_pose["x"] - origin_x
        delta_y = map_pose["y"] - origin_y
        center_x = map_cosine * delta_x + map_sine * delta_y
        center_y = -map_sine * delta_x + map_cosine * delta_y
        checked_radius = radius + additional_margin_m
        min_x = math.floor((center_x - checked_radius) / resolution)
        max_x = math.floor((center_x + checked_radius) / resolution)
        min_y = math.floor((center_y - checked_radius) / resolution)
        max_y = math.floor((center_y + checked_radius) / resolution)
        for cell_y in range(min_y, max_y + 1):
            for cell_x in range(min_x, max_x + 1):
                if not circle_intersects_cell(
                    center_x, center_y, checked_radius,
                    cell_x * resolution, cell_y * resolution, resolution
                ):
                    continue
                if not 0 <= cell_x < width or not 0 <= cell_y < height:
                    raise FieldAssetError("{} 的完整圆形 footprint 超出地图".format(label))
                if (cell_x, cell_y) in blocked:
                    raise FieldAssetError(
                        "{} 的完整圆形 footprint 与阻塞栅格 ({},{}) 相交".format(
                            label, cell_x, cell_y
                        )
                    )

    for current in parsed:
        footprint_clear(*current[:4])

    precision = motion_control["modes"]["precision_approach"]
    sample_step = precision["safety"]["static_path_step_m"]
    precision_extra_clearance = precision["safety"]["extra_clearance_m"]
    for index, current in enumerate(parsed):
        if current[4] != "precision_approach":
            continue
        previous = parsed[index - 1]
        delta_x = current[0] - previous[0]
        delta_y = current[1] - previous[1]
        distance = math.hypot(delta_x, delta_y)
        heading = previous[2] if distance < 1e-12 else math.atan2(delta_y, delta_x)
        segments = max(1, int(math.ceil(distance / sample_step)))
        for sample_index in range(segments + 1):
            ratio = sample_index / float(segments)
            footprint_clear(
                previous[0] + ratio * delta_x,
                previous[1] + ratio * delta_y,
                heading,
                "{} precision 直线 {:.3f}m".format(
                    current[3], ratio * distance
                ),
                precision_extra_clearance,
            )
    return len(parsed)


def parse_arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", required=True, type=pathlib.Path, help="地图 YAML")
    parser.add_argument("--report", required=True, type=pathlib.Path, help="field sidecar")
    parser.add_argument(
        "--alignment-config", type=pathlib.Path,
        help="生成 sidecar 使用的自动建系配置；提供后会核对参数指纹",
    )
    parser.add_argument("--route-config", type=pathlib.Path, help="用于计算 AMCL 初值的路线 YAML")
    parser.add_argument(
        "--print-initial-pose", action="store_true",
        help="只输出供 ROS launch 使用的 map x、y、内部弧度 yaw",
    )
    parser.add_argument("--allow-needs-review", action="store_true", help="诊断时允许非 accepted 状态")
    parser.add_argument(
        "--navigation-only", action="store_true",
        help="兼容旧启动命令；完整与仅导航模式现在都允许任意合法 do 顺序和数量",
    )
    return parser.parse_args()


def main():
    arguments = parse_arguments()
    try:
        result = validate_field_assets(
            arguments.map,
            arguments.report,
            require_accepted=not arguments.allow_needs_review,
            alignment_config_file=arguments.alignment_config,
        )
        if arguments.print_initial_pose:
            if arguments.route_config is None:
                raise FieldAssetError("--print-initial-pose 必须同时提供 --route-config")
            validate_route_footprint(
                arguments.map,
                result,
                arguments.route_config,
            )
            pose = field_to_map(load_route_start(arguments.route_config), result["origin"])
            print("{:.9f} {:.9f} {:.9f}".format(pose["x"], pose["y"], pose["yaw"]))
        else:
            if result["quality_violations"]:
                print(
                    "field 资产结构与哈希验证通过，但质量仍需复核：{}".format(
                        "；".join(result["quality_violations"])
                    )
                )
            else:
                print("field 资产验证通过：{} <-> {}".format(result["map_path"], result["report_path"]))
        return 0
    except FieldAssetError as error:
        print("field 资产验证失败：{}".format(error), file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
