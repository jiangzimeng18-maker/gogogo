#!/usr/bin/env python3
"""从中文几何配置生成正式 1cm ROS 地图、field sidecar，并可校验现有资产。"""

import argparse
import datetime as dt
import hashlib
import json
import math
import os
import pathlib
import tempfile

import yaml


ALGORITHM = "manual_field_geometry_v1"
REPORT_VERSION = 2


class ManualMapError(ValueError):
    """手工地图参数或生成资产不一致。"""


def _finite_number(value, label, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ManualMapError("{}必须是数值".format(label))
    result = float(value)
    if not math.isfinite(result):
        raise ManualMapError("{}必须是有限数".format(label))
    if positive and result <= 0.0:
        raise ManualMapError("{}必须大于零".format(label))
    return result


def _integer(value, label, minimum=0, maximum=255):
    if isinstance(value, bool) or not isinstance(value, int):
        raise ManualMapError("{}必须是整数".format(label))
    if not minimum <= value <= maximum:
        raise ManualMapError("{}必须位于 {}~{}".format(label, minimum, maximum))
    return value


def _mapping(value, label):
    if not isinstance(value, dict):
        raise ManualMapError("{}必须是 YAML 映射".format(label))
    return value


def sha256_bytes(content):
    return hashlib.sha256(content).hexdigest()


def sha256_file(path):
    digest = hashlib.sha256()
    with pathlib.Path(path).open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def canonical_sha256(value):
    content = json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    return sha256_bytes(content)


def load_geometry_config(config_path):
    path = pathlib.Path(config_path).expanduser().resolve()
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ManualMapError("无法读取手工地图配置 {}：{}".format(path, error))
    data = _mapping(data, "手工地图配置")
    if data.get("version") != 1:
        raise ManualMapError("手工地图配置 version 必须是 1")

    map_config = _mapping(data.get("map"), "map")
    field = _mapping(data.get("field"), "field")
    obstacles = _mapping(data.get("obstacles"), "obstacles")
    corridor = _mapping(obstacles.get("corridor_board"), "corridor_board")
    table = _mapping(obstacles.get("table"), "table")
    trash_bin = _mapping(obstacles.get("trash_bin"), "trash_bin")
    limits = _mapping(data.get("quality_limits"), "quality_limits")

    normalized = {
        "version": 1,
        "map": {
            "resolution_m": _finite_number(
                map_config.get("resolution_m"), "map/resolution_m", positive=True
            ),
            "margin_m": _finite_number(
                map_config.get("margin_m"), "map/margin_m", positive=True
            ),
            "unknown_value": _integer(map_config.get("unknown_value"), "map/unknown_value"),
            "free_value": _integer(map_config.get("free_value"), "map/free_value"),
            "occupied_value": _integer(
                map_config.get("occupied_value"), "map/occupied_value"
            ),
            "occupied_thresh": _finite_number(
                map_config.get("occupied_thresh"), "map/occupied_thresh", positive=True
            ),
            "free_thresh": _finite_number(
                map_config.get("free_thresh"), "map/free_thresh", positive=True
            ),
        },
        "field": {
            "size_x_m": _finite_number(field.get("size_x_m"), "field/size_x_m", True),
            "size_y_m": _finite_number(field.get("size_y_m"), "field/size_y_m", True),
        },
        "obstacles": {
            "board_thickness_m": _finite_number(
                obstacles.get("board_thickness_m"), "obstacles/board_thickness_m", True
            ),
            "corridor_board": {
                "min_x_m": _finite_number(corridor.get("min_x_m"), "corridor/min_x_m"),
                "max_x_m": _finite_number(corridor.get("max_x_m"), "corridor/max_x_m"),
                "center_y_m": _finite_number(
                    corridor.get("center_y_m"), "corridor/center_y_m"
                ),
            },
            "table": {
                "min_x_m": _finite_number(table.get("min_x_m"), "table/min_x_m"),
                "max_x_m": _finite_number(table.get("max_x_m"), "table/max_x_m"),
                "min_y_m": _finite_number(table.get("min_y_m"), "table/min_y_m"),
                "max_y_m": _finite_number(table.get("max_y_m"), "table/max_y_m"),
            },
            "trash_bin": {
                "center_x_m": _finite_number(
                    trash_bin.get("center_x_m"), "trash_bin/center_x_m"
                ),
                "center_y_m": _finite_number(
                    trash_bin.get("center_y_m"), "trash_bin/center_y_m"
                ),
                "radius_m": _finite_number(
                    trash_bin.get("radius_m"), "trash_bin/radius_m", True
                ),
            },
        },
        "quality_limits": {
            key: _finite_number(limits.get(key), "quality_limits/{}".format(key), True)
            for key in (
                "side_length_tolerance_m",
                "max_origin_model_error_m",
                "max_yaw_model_error_degrees",
                "max_raw_orthogonality_error_degrees",
            )
        },
    }
    _validate_geometry(normalized)
    return path, normalized


def _validate_geometry(config):
    map_config = config["map"]
    field = config["field"]
    obstacles = config["obstacles"]
    resolution = map_config["resolution_m"]
    if resolution > 0.02:
        raise ManualMapError("手工正式地图分辨率不得粗于 0.02m/格")
    if not 0.0 < map_config["free_thresh"] < map_config["occupied_thresh"] < 1.0:
        raise ManualMapError("free_thresh 和 occupied_thresh 次序无效")
    if len({
            map_config["unknown_value"], map_config["free_value"],
            map_config["occupied_value"]}) != 3:
        raise ManualMapError("未知、空闲、占据像素值必须互不相同")
    occupancy = {
        name: (255.0 - map_config[name]) / 255.0
        for name in ("unknown_value", "free_value", "occupied_value")
    }
    if occupancy["occupied_value"] <= map_config["occupied_thresh"]:
        raise ManualMapError("occupied_value 经过 map_server 换算后没有达到占据阈值")
    if occupancy["free_value"] >= map_config["free_thresh"]:
        raise ManualMapError("free_value 经过 map_server 换算后没有低于空闲阈值")
    if not (map_config["free_thresh"] <= occupancy["unknown_value"] <=
            map_config["occupied_thresh"]):
        raise ManualMapError("unknown_value 经过 map_server 换算后不在未知区间")

    size_x = field["size_x_m"]
    size_y = field["size_y_m"]
    margin = map_config["margin_m"]
    for length, label in (
            (size_x + 2.0 * margin, "地图宽度"),
            (size_y + 2.0 * margin, "地图高度")):
        cell_count = length / resolution
        if not math.isclose(cell_count, round(cell_count), rel_tol=0.0, abs_tol=1e-9):
            raise ManualMapError("{}不能被分辨率整除".format(label))

    corridor = obstacles["corridor_board"]
    table = obstacles["table"]
    trash_bin = obstacles["trash_bin"]
    if not 0.0 <= corridor["min_x_m"] < corridor["max_x_m"] <= size_x:
        raise ManualMapError("走廊挡板 x 范围越界")
    if not 0.0 < corridor["center_y_m"] < size_y:
        raise ManualMapError("走廊挡板 y 坐标越界")
    if not (0.0 <= table["min_x_m"] < table["max_x_m"] <= size_x and
            0.0 <= table["min_y_m"] < table["max_y_m"] <= size_y):
        raise ManualMapError("餐桌范围越界")
    if not (trash_bin["radius_m"] <= trash_bin["center_x_m"] <=
            size_x - trash_bin["radius_m"] and
            trash_bin["radius_m"] <= trash_bin["center_y_m"] <=
            size_y - trash_bin["radius_m"]):
        raise ManualMapError("垃圾桶圆超出场地")


def _in_range(value, minimum, maximum):
    return minimum <= value < maximum


def _is_occupied(x_m, y_m, config):
    field = config["field"]
    obstacles = config["obstacles"]
    thickness = obstacles["board_thickness_m"]
    size_x = field["size_x_m"]
    size_y = field["size_y_m"]
    half_board = thickness / 2.0

    outer_board = (
        _in_range(x_m, -thickness, 0.0)
        and _in_range(y_m, -thickness, size_y + thickness)
    ) or (
        _in_range(x_m, size_x, size_x + thickness)
        and _in_range(y_m, -thickness, size_y + thickness)
    ) or (
        _in_range(y_m, -thickness, 0.0)
        and _in_range(x_m, -thickness, size_x + thickness)
    ) or (
        _in_range(y_m, size_y, size_y + thickness)
        and _in_range(x_m, -thickness, size_x + thickness)
    )

    corridor = obstacles["corridor_board"]
    corridor_board = (
        _in_range(x_m, corridor["min_x_m"], corridor["max_x_m"])
        and _in_range(
            y_m,
            corridor["center_y_m"] - half_board,
            corridor["center_y_m"] + half_board,
        )
    )
    table = obstacles["table"]
    table_obstacle = (
        _in_range(x_m, table["min_x_m"], table["max_x_m"])
        and _in_range(y_m, table["min_y_m"], table["max_y_m"])
    )
    trash_bin = obstacles["trash_bin"]
    bin_obstacle = math.hypot(
        x_m - trash_bin["center_x_m"], y_m - trash_bin["center_y_m"]
    ) <= trash_bin["radius_m"]
    return outer_board or corridor_board or table_obstacle or bin_obstacle


def build_pgm(config):
    map_config = config["map"]
    field = config["field"]
    resolution = map_config["resolution_m"]
    margin = map_config["margin_m"]
    origin_x = -margin
    origin_y = -margin
    width = int(round((field["size_x_m"] + 2.0 * margin) / resolution))
    height = int(round((field["size_y_m"] + 2.0 * margin) / resolution))
    rows = []
    occupied_count = 0
    for cell_y in range(height):
        y_m = origin_y + (cell_y + 0.5) * resolution
        row = bytearray()
        for cell_x in range(width):
            x_m = origin_x + (cell_x + 0.5) * resolution
            inside_field = (
                0.0 <= x_m < field["size_x_m"]
                and 0.0 <= y_m < field["size_y_m"]
            )
            value = map_config["free_value"] if inside_field else map_config["unknown_value"]
            if _is_occupied(x_m, y_m, config):
                value = map_config["occupied_value"]
                occupied_count += 1
            row.append(value)
        rows.append(bytes(row))
    header = "P5\n# 2026 restaurant manual field map\n{} {}\n255\n".format(
        width, height
    ).encode("ascii")
    return header + b"".join(reversed(rows)), width, height, occupied_count


def build_map_yaml(config, image_name):
    map_config = config["map"]
    margin = map_config["margin_m"]
    return (
        "# 由 generate_manual_field_map.py 生成；禁止只修改 resolution。\n"
        "image: {}\n"
        "resolution: {:.6f}\n"
        "origin: [{:.6f}, {:.6f}, 0.000000]\n"
        "negate: 0\n"
        "occupied_thresh: {:.6f}\n"
        "free_thresh: {:.6f}\n"
    ).format(
        image_name,
        map_config["resolution_m"],
        -margin,
        -margin,
        map_config["occupied_thresh"],
        map_config["free_thresh"],
    ).encode("utf-8")


def _workspace_relative_config(config_path):
    resolved = pathlib.Path(config_path).resolve()
    for parent in (resolved.parent, *resolved.parents):
        if (parent / "src" / "restaurant_3d_clean").is_dir():
            return parent, resolved.relative_to(parent).as_posix()
    raise ManualMapError("配置文件不在 restaurant_2026_ws 工作空间内")


def build_generation_parameters(config_path, config):
    _, relative_config = _workspace_relative_config(config_path)
    obstacles = config["obstacles"]
    limits = config["quality_limits"]
    return {
        "geometry_config": relative_config,
        "geometry_config_sha256": sha256_file(config_path),
        "map_frame": "map",
        "field_frame": "field",
        "field_size_x_m": config["field"]["size_x_m"],
        "field_size_y_m": config["field"]["size_y_m"],
        "map_resolution_m": config["map"]["resolution_m"],
        "map_margin_m": config["map"]["margin_m"],
        "board_thickness_m": obstacles["board_thickness_m"],
        "corridor_board": dict(obstacles["corridor_board"]),
        "table": dict(obstacles["table"]),
        "trash_bin": dict(obstacles["trash_bin"]),
        "side_length_tolerance_m": limits["side_length_tolerance_m"],
        "max_origin_model_error_m": limits["max_origin_model_error_m"],
        "max_yaw_model_error_degrees": limits["max_yaw_model_error_degrees"],
        "max_raw_orthogonality_error_degrees": limits[
            "max_raw_orthogonality_error_degrees"
        ],
    }


def _utc_text(value=None):
    if value is None:
        value = dt.datetime.now(dt.timezone.utc)
    if value.tzinfo is None or value.utcoffset() != dt.timedelta(0):
        raise ManualMapError("生成时间必须使用 UTC 时区")
    return value.astimezone(dt.timezone.utc).replace(microsecond=0).isoformat().replace(
        "+00:00", "Z"
    )


def build_sidecar(config_path, config, map_path, pgm_path, occupied_count,
                  generated_at_utc=None):
    parameters = build_generation_parameters(config_path, config)
    limits = config["quality_limits"]
    field = config["field"]
    report = {
        "version": REPORT_VERSION,
        "status": "accepted",
        "map_frame": "map",
        "field_frame": "field",
        "source_assets": {
            "map_yaml": map_path.name,
            "map_yaml_sha256": sha256_file(map_path),
            "map_image": pgm_path.name,
            "map_image_sha256": sha256_file(pgm_path),
        },
        "generation": {
            "algorithm": ALGORITHM,
            "generated_at_utc": _utc_text(generated_at_utc),
            "parameters_sha256": canonical_sha256(parameters),
            "parameters": parameters,
        },
        "coordinate_definition": {
            "origin": "designed_field_lower_left",
            "x_axis_endpoint": [field["size_x_m"], 0.0],
            "y_axis_endpoint": [0.0, field["size_y_m"]],
            "opposite_corner": [field["size_x_m"], field["size_y_m"]],
        },
        "field_origin_in_map": {"x": 0.0, "y": 0.0, "yaw": 0.0},
        "field_size_m": {"x": field["size_x_m"], "y": field["size_y_m"]},
        "measured_size_m": {"x": field["size_x_m"], "y": field["size_y_m"]},
        "raw_wall_yaw_rad": {"x": 0.0, "y": math.pi / 2.0},
        "corrected_wall_yaw_rad": {"x": 0.0, "y": math.pi / 2.0},
        "raw_orthogonality_error_degrees": 0.0,
        "map_resolution_m": config["map"]["resolution_m"],
        "occupied_cell_count": occupied_count,
        "quality": {
            "acceptance_limits": dict(limits),
            "origin_to_start_distance_m": 0.0,
            "model_corner_distance_m": 0.0,
            "start_model_origin_error_m": 0.0,
            "start_model_yaw_error_degrees": 0.0,
            "handedness": 1.0,
            "reasons": [],
        },
        "detected_corners_map": [
            {"index": 0, "x": 0.0, "y": 0.0},
            {"index": 1, "x": field["size_x_m"], "y": 0.0},
            {"index": 2, "x": 0.0, "y": field["size_y_m"]},
            {"index": 3, "x": field["size_x_m"], "y": field["size_y_m"]},
        ],
        "notes": [
            "本报告验证手工几何与生成文件一致性，不代表雷达对实物的测量验收。",
            "正式导航前仍须在 RViz 中检查实时 LaserScan 与静态障碍重合。",
        ],
    }
    return (
        "# 由 generate_manual_field_map.py 生成；禁止手工修改哈希或 accepted 状态。\n"
        + yaml.safe_dump(report, allow_unicode=True, sort_keys=False)
    ).encode("utf-8")


def _atomic_write(path, content):
    path = pathlib.Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=".{}-".format(path.name), dir=str(path.parent)
    )
    try:
        with os.fdopen(descriptor, "wb") as target:
            target.write(content)
            target.flush()
            os.fsync(target.fileno())
        os.replace(temporary_name, path)
    except Exception:
        try:
            os.unlink(temporary_name)
        except OSError:
            pass
        raise


def generate_assets(config_path, output_prefix, generated_at_utc=None):
    config_path, config = load_geometry_config(config_path)
    prefix = pathlib.Path(output_prefix).expanduser().resolve()
    map_path = prefix.with_suffix(".yaml")
    pgm_path = prefix.with_suffix(".pgm")
    report_path = prefix.with_suffix(".field.yaml")
    pgm_content, width, height, occupied_count = build_pgm(config)
    yaml_content = build_map_yaml(config, pgm_path.name)
    _atomic_write(pgm_path, pgm_content)
    _atomic_write(map_path, yaml_content)
    report_content = build_sidecar(
        config_path, config, map_path, pgm_path, occupied_count, generated_at_utc
    )
    _atomic_write(report_path, report_content)
    return {
        "map": map_path,
        "image": pgm_path,
        "report": report_path,
        "width": width,
        "height": height,
        "occupied_count": occupied_count,
    }


def validate_manual_map_assets(config_path, map_path, report_path=None):
    config_path, config = load_geometry_config(config_path)
    map_path = pathlib.Path(map_path).expanduser().resolve()
    prefix = map_path.with_suffix("")
    pgm_path = prefix.with_suffix(".pgm")
    if report_path is None:
        report_path = prefix.with_suffix(".field.yaml")
    report_path = pathlib.Path(report_path).expanduser().resolve()
    expected_pgm, width, height, occupied_count = build_pgm(config)
    expected_yaml = build_map_yaml(config, pgm_path.name)
    try:
        actual_pgm = pgm_path.read_bytes()
        actual_yaml = map_path.read_bytes()
        report = yaml.safe_load(report_path.read_text(encoding="utf-8-sig"))
    except (OSError, UnicodeError, yaml.YAMLError) as error:
        raise ManualMapError("无法读取手工地图资产：{}".format(error))
    if actual_pgm != expected_pgm:
        raise ManualMapError("{} 与当前几何配置生成的栅格不一致".format(pgm_path))
    if actual_yaml != expected_yaml:
        raise ManualMapError("{} 与当前几何配置生成的 YAML 不一致".format(map_path))
    if not isinstance(report, dict):
        raise ManualMapError("field sidecar 必须是 YAML 映射")
    generation = report.get("generation")
    if not isinstance(generation, dict) or generation.get("algorithm") != ALGORITHM:
        raise ManualMapError("field sidecar 不是手工几何生成报告")
    expected_parameters = build_generation_parameters(config_path, config)
    if generation.get("parameters") != expected_parameters:
        raise ManualMapError("field sidecar 参数与当前几何配置不一致")
    if generation.get("parameters_sha256") != canonical_sha256(expected_parameters):
        raise ManualMapError("field sidecar 参数哈希不一致")
    if report.get("occupied_cell_count") != occupied_count:
        raise ManualMapError("field sidecar 占据栅格数量不一致")
    return {
        "width": width,
        "height": height,
        "occupied_count": occupied_count,
        "resolution_m": config["map"]["resolution_m"],
    }


def default_paths():
    script_path = pathlib.Path(__file__).resolve()
    package_root = script_path.parent.parent
    workspace = package_root.parent.parent
    return (
        package_root / "config" / "manual_field_map_2026.yaml",
        workspace / "src" / "upros_navigation" / "maps" / "restaurant_2026",
    )


def parse_arguments():
    default_config, default_prefix = default_paths()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=pathlib.Path, default=default_config,
                        help="手工场地几何 YAML")
    parser.add_argument("--output-prefix", type=pathlib.Path, default=default_prefix,
                        help="输出前缀；默认生成 restaurant_2026.yaml/.pgm/.field.yaml")
    parser.add_argument("--check", action="store_true",
                        help="只校验现有文件，不修改任何资产")
    return parser.parse_args()


def main():
    arguments = parse_arguments()
    try:
        if arguments.check:
            map_path = arguments.output_prefix.with_suffix(".yaml")
            report_path = arguments.output_prefix.with_suffix(".field.yaml")
            result = validate_manual_map_assets(arguments.config, map_path, report_path)
            print(
                "手工地图校验通过：{}×{}，{:.3f}m/格，占据栅格 {} 个。".format(
                    result["width"], result["height"], result["resolution_m"],
                    result["occupied_count"]
                )
            )
        else:
            result = generate_assets(arguments.config, arguments.output_prefix)
            print(
                "已生成正式手工地图：{}×{}，地图={}，sidecar={}".format(
                    result["width"], result["height"], result["map"], result["report"]
                )
            )
        return 0
    except ManualMapError as error:
        print("手工地图生成/校验失败：{}".format(error), file=os.sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
