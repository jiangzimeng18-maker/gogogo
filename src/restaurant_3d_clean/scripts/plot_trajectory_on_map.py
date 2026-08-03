#!/usr/bin/env python3
"""把按顺序给出的若干轨迹点以冷色到暖色叠加到地图上。"""

import argparse
import base64
import binascii
import csv
import html
import json
import math
import os
import re
import struct
import sys
import tempfile
import zlib

import yaml


COLOR_STOPS = (
    (0.00, (37, 99, 235)),   # 冷：蓝
    (0.34, (6, 182, 212)),   # 冷：青
    (0.67, (250, 204, 21)),  # 暖：黄
    (1.00, (220, 38, 38)),   # 暖：红
)


def finite_number(value):
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def svg_escape(value):
    return html.escape(str(value), quote=True)


def interpolate_color(progress):
    progress = min(1.0, max(0.0, float(progress)))
    for index in range(1, len(COLOR_STOPS)):
        right_at, right_color = COLOR_STOPS[index]
        left_at, left_color = COLOR_STOPS[index - 1]
        if progress <= right_at:
            ratio = (progress - left_at) / (right_at - left_at)
            channels = tuple(
                round(left + (right - left) * ratio)
                for left, right in zip(left_color, right_color)
            )
            return "#{:02x}{:02x}{:02x}".format(*channels)
    return "#{:02x}{:02x}{:02x}".format(*COLOR_STOPS[-1][1])


def png_chunk(chunk_type, payload):
    body = chunk_type + payload
    return struct.pack(">I", len(payload)) + body + struct.pack(">I", binascii.crc32(body) & 0xFFFFFFFF)


def grayscale_png(width, height, pixels):
    if len(pixels) != width * height:
        raise ValueError("PGM 像素数量与宽高不一致")
    scanlines = b"".join(
        b"\x00" + pixels[row * width : (row + 1) * width]
        for row in range(height)
    )
    return (
        b"\x89PNG\r\n\x1a\n"
        + png_chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
        + png_chunk(b"IDAT", zlib.compress(scanlines, 9))
        + png_chunk(b"IEND", b"")
    )


def read_pgm_token(data, offset):
    length = len(data)
    while offset < length:
        if data[offset] in b" \t\r\n":
            offset += 1
            continue
        if data[offset] == ord("#"):
            newline = data.find(b"\n", offset)
            offset = length if newline < 0 else newline + 1
            continue
        break
    start = offset
    while offset < length and data[offset] not in b" \t\r\n#":
        offset += 1
    if start == offset:
        raise ValueError("PGM 文件头不完整")
    return data[start:offset], offset


def read_pgm(path):
    with open(path, "rb") as source:
        data = source.read()
    magic, offset = read_pgm_token(data, 0)
    width_token, offset = read_pgm_token(data, offset)
    height_token, offset = read_pgm_token(data, offset)
    maximum_token, offset = read_pgm_token(data, offset)
    width, height, maximum = int(width_token), int(height_token), int(maximum_token)
    if magic not in (b"P2", b"P5") or width <= 0 or height <= 0 or not 0 < maximum <= 65535:
        raise ValueError("只支持有效的 P2/P5 PGM 地图")

    if magic == b"P2":
        values = []
        for _index in range(width * height):
            token, offset = read_pgm_token(data, offset)
            values.append(round(int(token) * 255.0 / maximum))
        return width, height, bytes(values)

    # 二进制 PGM 的 maxval 后必须有一个空白分隔符；CRLF 视为一个分隔符。
    if offset >= len(data) or data[offset] not in b" \t\r\n":
        raise ValueError("PGM 文件头和像素之间缺少分隔符")
    if data[offset : offset + 2] == b"\r\n":
        offset += 2
    else:
        offset += 1
    bytes_per_sample = 1 if maximum < 256 else 2
    payload = data[offset : offset + width * height * bytes_per_sample]
    if len(payload) != width * height * bytes_per_sample:
        raise ValueError("PGM 像素数据长度不足")
    if bytes_per_sample == 1 and maximum == 255:
        return width, height, payload
    if bytes_per_sample == 1:
        return width, height, bytes(round(value * 255.0 / maximum) for value in payload)
    values = struct.unpack(">{}H".format(width * height), payload)
    return width, height, bytes(round(value * 255.0 / maximum) for value in values)


def image_dimensions(path, data):
    extension = os.path.splitext(path)[1].lower()
    if extension == ".png":
        if data[:8] != b"\x89PNG\r\n\x1a\n" or len(data) < 24:
            raise ValueError("PNG 地图文件无效")
        return struct.unpack(">II", data[16:24])
    if extension in (".jpg", ".jpeg"):
        offset = 2
        while data[:2] == b"\xff\xd8" and offset + 4 <= len(data):
            if data[offset] != 0xFF:
                offset += 1
                continue
            marker = data[offset + 1]
            offset += 2
            if marker in (0xD8, 0xD9):
                continue
            if offset + 2 > len(data):
                break
            segment_length = struct.unpack(">H", data[offset : offset + 2])[0]
            if marker in tuple(range(0xC0, 0xC4)) + tuple(range(0xC5, 0xC8)) + tuple(range(0xC9, 0xCC)) + tuple(range(0xCD, 0xD0)):
                if offset + 7 > len(data):
                    break
                height, width = struct.unpack(">HH", data[offset + 3 : offset + 7])
                return width, height
            offset += segment_length
        raise ValueError("无法读取 JPEG 地图尺寸")
    raise ValueError("直接输入图片时只支持 PGM、PNG、JPG/JPEG")


def encode_map_image(path):
    extension = os.path.splitext(path)[1].lower()
    if extension == ".pgm":
        width, height, pixels = read_pgm(path)
        data = grayscale_png(width, height, pixels)
        mime = "image/png"
    else:
        with open(path, "rb") as source:
            data = source.read()
        width, height = image_dimensions(path, data)
        mime = "image/png" if extension == ".png" else "image/jpeg"
    encoded = base64.b64encode(data).decode("ascii")
    return width, height, "data:{};base64,{}".format(mime, encoded)


def load_yaml(path):
    with open(path, "r", encoding="utf-8") as source:
        value = yaml.safe_load(source)
    if not isinstance(value, dict):
        raise ValueError("YAML 顶层必须是映射")
    return value


def load_map(map_path):
    map_path = os.path.abspath(os.path.expanduser(map_path))
    extension = os.path.splitext(map_path)[1].lower()
    metadata = None
    image_path = map_path
    if extension in (".yaml", ".yml"):
        metadata = load_yaml(map_path)
        image_name = metadata.get("image")
        if not image_name:
            raise ValueError("地图 YAML 缺少 image 字段")
        image_path = os.path.abspath(os.path.join(os.path.dirname(map_path), os.path.expanduser(str(image_name))))
    if not os.path.isfile(image_path):
        raise FileNotFoundError("地图图片不存在：{}".format(image_path))
    width, height, data_uri = encode_map_image(image_path)

    if metadata is not None:
        resolution = finite_number(metadata.get("resolution"))
        origin = metadata.get("origin")
        if resolution is None or resolution <= 0:
            raise ValueError("地图 YAML 的 resolution 必须为正数")
        if not isinstance(origin, (list, tuple)) or len(origin) < 3:
            raise ValueError("地图 YAML 的 origin 必须包含 x、y、yaw")
        origin = tuple(finite_number(value) for value in origin[:3])
        if any(value is None for value in origin):
            raise ValueError("地图 YAML 的 origin 含有非有限数")
    else:
        resolution, origin = None, None
    return {
        "source": map_path,
        "image": image_path,
        "width": width,
        "height": height,
        "data_uri": data_uri,
        "resolution": resolution,
        "origin": origin,
    }


def default_field_report(map_path):
    """ROS 地图默认使用同目录、同名的 .field.yaml sidecar。"""

    absolute = os.path.abspath(os.path.expanduser(map_path))
    stem, extension = os.path.splitext(absolute)
    if extension.lower() not in (".yaml", ".yml"):
        return None
    return stem + ".field.yaml"


def load_field_transform(path, map_path=None):
    path = path or (default_field_report(map_path) if map_path else None)
    if not path:
        raise ValueError("field 坐标必须显式提供 --field-report")
    path = os.path.abspath(os.path.expanduser(path))
    if not os.path.isfile(path):
        raise FileNotFoundError("field 坐标报告不存在：{}".format(path))
    config = load_yaml(path)
    transform = config.get("field_origin_in_map")
    if not isinstance(transform, dict):
        raise ValueError("field 坐标报告缺少 field_origin_in_map")
    values = tuple(finite_number(transform.get(key)) for key in ("x", "y", "yaw"))
    if any(value is None for value in values):
        raise ValueError("field_origin_in_map 必须含有限的 x、y、yaw")
    return values, path


def choose_coordinate_columns(fieldnames, requested_frame, map_has_metrics):
    names = {name.strip().lower(): name for name in fieldnames if name}
    candidates = []
    if requested_frame in ("auto", "field"):
        candidates.append(("field", "field_x", "field_y"))
    if requested_frame in ("auto", "map"):
        candidates.append(("map", "map_x", "map_y"))
    if requested_frame in ("auto", "pixel"):
        candidates.extend((
            ("pixel", "pixel_x", "pixel_y"),
            ("pixel", "px", "py"),
        ))
    for frame, x_name, y_name in candidates:
        if x_name in names and y_name in names:
            return frame, names[x_name], names[y_name]
    if "x" in names and "y" in names:
        frame = requested_frame
        if frame == "auto":
            frame = "field" if map_has_metrics else "pixel"
        return frame, names["x"], names["y"]
    raise ValueError("点文件找不到可用坐标列；支持 field_x/y、map_x/y、pixel_x/y、px/py 或 x/y")


def point_label(row, index):
    lowered = {str(key).strip().lower(): value for key, value in row.items()}
    for key in ("label", "name", "point"):
        value = lowered.get(key)
        if value is not None and str(value).strip():
            return str(value).strip()
    return str(index + 1)


def points_from_dicts(rows, requested_frame, map_has_metrics, declared_frame=None):
    if not rows:
        raise ValueError("点文件中没有数据")
    fieldnames = []
    for row in rows:
        for key in row:
            if key not in fieldnames:
                fieldnames.append(key)
    effective_frame = requested_frame
    if effective_frame == "auto" and declared_frame in ("field", "map", "pixel"):
        effective_frame = declared_frame
    frame, x_column, y_column = choose_coordinate_columns(fieldnames, effective_frame, map_has_metrics)
    points = []
    for index, row in enumerate(rows):
        x_value = finite_number(row.get(x_column))
        y_value = finite_number(row.get(y_column))
        if x_value is None or y_value is None:
            continue
        points.append({"x": x_value, "y": y_value, "label": point_label(row, index)})
    if not points:
        raise ValueError("点文件中没有有限的二维坐标")
    return points, frame


def load_json_points(path, requested_frame, map_has_metrics):
    with open(path, "r", encoding="utf-8-sig") as source:
        payload = json.load(source)
    declared_frame = None
    if isinstance(payload, dict):
        declared_frame = str(payload.get("frame", "")).lower()
        payload = payload.get("points")
    if not isinstance(payload, list):
        raise ValueError("JSON 应为点数组，或包含 points 数组的对象")
    rows = []
    for index, item in enumerate(payload):
        if isinstance(item, dict):
            rows.append(item)
        elif isinstance(item, (list, tuple)) and len(item) >= 2:
            rows.append({"x": item[0], "y": item[1], "label": item[2] if len(item) >= 3 else index + 1})
        else:
            raise ValueError("JSON 第 {} 个点格式无效".format(index + 1))
    return points_from_dicts(rows, requested_frame, map_has_metrics, declared_frame)


def split_text_line(line):
    if "," in line:
        return next(csv.reader([line], skipinitialspace=True))
    if "\t" in line:
        return [part.strip() for part in line.split("\t")]
    return re.split(r"\s+", line.strip())


def load_text_points(path, requested_frame, map_has_metrics):
    with open(path, "r", encoding="utf-8-sig") as source:
        lines = [line.strip() for line in source if line.strip() and not line.lstrip().startswith("#")]
    if not lines:
        raise ValueError("点文件为空")
    first = [part.strip() for part in split_text_line(lines[0])]
    known_headers = {"x", "y", "field_x", "field_y", "map_x", "map_y", "pixel_x", "pixel_y", "px", "py"}
    has_header = bool(known_headers.intersection(part.lower() for part in first))
    if has_header:
        headers = first
        rows = []
        for line in lines[1:]:
            values = split_text_line(line)
            rows.append({headers[index]: value for index, value in enumerate(values[: len(headers)])})
        return points_from_dicts(rows, requested_frame, map_has_metrics)

    frame = requested_frame
    if frame == "auto":
        frame = "field" if map_has_metrics else "pixel"
    points = []
    for index, line in enumerate(lines):
        values = split_text_line(line)
        if len(values) < 2:
            raise ValueError("第 {} 行不足两个坐标".format(index + 1))
        x_value, y_value = finite_number(values[0]), finite_number(values[1])
        if x_value is None or y_value is None:
            raise ValueError("第 {} 行坐标不是有限数".format(index + 1))
        points.append({"x": x_value, "y": y_value, "label": values[2] if len(values) >= 3 else str(index + 1)})
    return points, frame


def load_points(path, requested_frame, map_has_metrics):
    extension = os.path.splitext(path)[1].lower()
    if extension == ".json":
        return load_json_points(path, requested_frame, map_has_metrics)
    return load_text_points(path, requested_frame, map_has_metrics)


def parse_inline_points(values, requested_frame, map_has_metrics):
    frame = requested_frame
    if frame == "auto":
        frame = "field" if map_has_metrics else "pixel"
    points = []
    for index, value in enumerate(values or []):
        parts = next(csv.reader([value], skipinitialspace=True))
        if len(parts) < 2:
            raise ValueError("--point 必须是 x,y 或 x,y,标签：{}".format(value))
        x_value, y_value = finite_number(parts[0]), finite_number(parts[1])
        if x_value is None or y_value is None:
            raise ValueError("--point 坐标必须为有限数：{}".format(value))
        points.append({"x": x_value, "y": y_value, "label": parts[2].strip() if len(parts) >= 3 else str(index + 1)})
    return points, frame


def field_to_map(x_value, y_value, transform):
    origin_x, origin_y, yaw = transform
    cosine, sine = math.cos(yaw), math.sin(yaw)
    return origin_x + cosine * x_value - sine * y_value, origin_y + sine * x_value + cosine * y_value


def map_to_pixel(x_value, y_value, map_data):
    origin_x, origin_y, origin_yaw = map_data["origin"]
    delta_x, delta_y = x_value - origin_x, y_value - origin_y
    cosine, sine = math.cos(origin_yaw), math.sin(origin_yaw)
    local_x = cosine * delta_x + sine * delta_y
    local_y = -sine * delta_x + cosine * delta_y
    return local_x / map_data["resolution"], map_data["height"] - local_y / map_data["resolution"]


def project_points(points, frame, map_data, field_transform=None):
    projected = []
    for point in points:
        x_value, y_value = point["x"], point["y"]
        if frame == "field":
            x_value, y_value = field_to_map(x_value, y_value, field_transform)
            pixel_x, pixel_y = map_to_pixel(x_value, y_value, map_data)
        elif frame == "map":
            pixel_x, pixel_y = map_to_pixel(x_value, y_value, map_data)
        else:
            pixel_x, pixel_y = x_value, y_value
        projected.append(dict(point, pixel_x=pixel_x, pixel_y=pixel_y))
    return projected


def route_distance(points, frame):
    distance = sum(
        math.hypot(right["x"] - left["x"], right["y"] - left["y"])
        for left, right in zip(points, points[1:])
    )
    return distance, "px" if frame == "pixel" else "m"


def clamp_control_point(anchor, control, maximum_distance):
    delta_x = control[0] - anchor[0]
    delta_y = control[1] - anchor[1]
    distance = math.hypot(delta_x, delta_y)
    if distance <= maximum_distance or distance <= 1e-12:
        return control
    scale = maximum_distance / distance
    return anchor[0] + delta_x * scale, anchor[1] + delta_y * scale


def smooth_curve_segments(points, smoothing=0.85):
    """把穿过全部点的 Catmull-Rom 切线转换为受限三次贝塞尔分段。"""
    if len(points) < 2:
        return []
    positions = [(point["pixel_x"], point["pixel_y"]) for point in points]
    tangents = []
    for index, current in enumerate(positions):
        if index == 0:
            tangent = (positions[1][0] - current[0], positions[1][1] - current[1])
        elif index == len(positions) - 1:
            tangent = (current[0] - positions[index - 1][0], current[1] - positions[index - 1][1])
        else:
            tangent = (
                (positions[index + 1][0] - positions[index - 1][0]) / 2.0,
                (positions[index + 1][1] - positions[index - 1][1]) / 2.0,
            )
        tangents.append(tangent)

    segments = []
    for index, (start, end) in enumerate(zip(positions, positions[1:])):
        segment_length = math.hypot(end[0] - start[0], end[1] - start[1])
        maximum_control = segment_length * 0.45
        first_control = (
            start[0] + tangents[index][0] * smoothing / 3.0,
            start[1] + tangents[index][1] * smoothing / 3.0,
        )
        second_control = (
            end[0] - tangents[index + 1][0] * smoothing / 3.0,
            end[1] - tangents[index + 1][1] * smoothing / 3.0,
        )
        first_control = clamp_control_point(start, first_control, maximum_control)
        second_control = clamp_control_point(end, second_control, maximum_control)
        segments.append((start, first_control, second_control, end))
    return segments


def render_svg(
    map_data,
    points,
    frame,
    title,
    show_labels=True,
    line_width=None,
    point_radius=None,
    straight=False,
    crop_to_trajectory=False,
    show_legend=True,
    show_points=True,
):
    width, height = map_data["width"], map_data["height"]
    view_x, view_y, view_width, view_height = 0.0, 0.0, float(width), float(height)
    if crop_to_trajectory and points:
        crop_margin = max(8.0, min(width, height) * 0.04)
        minimum_x = min(point["pixel_x"] for point in points) - crop_margin
        maximum_x = max(point["pixel_x"] for point in points) + crop_margin
        minimum_y = min(point["pixel_y"] for point in points) - crop_margin
        maximum_y = max(point["pixel_y"] for point in points) + crop_margin
        view_x = max(0.0, minimum_x)
        view_y = max(0.0, minimum_y)
        maximum_x = min(float(width), maximum_x)
        maximum_y = min(float(height), maximum_y)
        view_width = max(1.0, maximum_x - view_x)
        view_height = max(1.0, maximum_y - view_y)

    display_width = min(1600, max(900, width))
    display_height = round(view_height * display_width / view_width)
    base_size = max(1.0, min(width, height))
    line_width = line_width or max(2.0, base_size / 170.0)
    point_radius = point_radius or max(3.5, base_size / 115.0)
    label_size = max(9.0, base_size / 45.0)
    legend_width = min(width * 0.38, max(130.0, base_size * 0.52))
    legend_height = max(10.0, base_size / 38.0)
    margin = max(12.0, base_size / 30.0)
    distance, unit = route_distance(points, frame)
    box_width = legend_width + 2 * margin
    box_height = legend_height + 5.3 * margin
    legend_candidates = (
        (margin, margin),
        (width - margin - box_width, margin),
        (margin, height - margin - box_height),
        (width - margin - box_width, height - margin - box_height),
    )

    def legend_overlap_score(candidate):
        left, top = candidate
        padding = point_radius * 2.5
        overlap_count = sum(
            left - padding <= point["pixel_x"] <= left + box_width + padding
            and top - padding <= point["pixel_y"] <= top + box_height + padding
            for point in points
        )
        center_x, center_y = left + box_width / 2.0, top + box_height / 2.0
        nearest = min(
            (math.hypot(point["pixel_x"] - center_x, point["pixel_y"] - center_y) for point in points),
            default=float("inf"),
        )
        return overlap_count, -nearest

    legend_x, legend_y = min(legend_candidates, key=legend_overlap_score)

    definitions = [
        '<linearGradient id="time-legend" x1="0" y1="0" x2="1" y2="0">',
        *(
            '<stop offset="{:.0f}%" stop-color="{}"/>'.format(at * 100, interpolate_color(at))
            for at, _color in COLOR_STOPS
        ),
        "</linearGradient>",
    ]
    segment_count = max(1, len(points) - 1)
    for index, (left, right) in enumerate(zip(points, points[1:])):
        start_progress = index / segment_count
        end_progress = (index + 1) / segment_count
        definitions.append(
            '<linearGradient id="segment-{0}" gradientUnits="userSpaceOnUse" x1="{1:.3f}" y1="{2:.3f}" x2="{3:.3f}" y2="{4:.3f}">'
            '<stop offset="0%" stop-color="{5}"/><stop offset="100%" stop-color="{6}"/></linearGradient>'.format(
                index, left["pixel_x"], left["pixel_y"], right["pixel_x"], right["pixel_y"],
                interpolate_color(start_progress), interpolate_color(end_progress)
            )
        )

    content = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="{0:.3f} {1:.3f} {2:.3f} {3:.3f}" width="{4}" height="{5}" role="img" aria-label="{6}">'.format(view_x, view_y, view_width, view_height, display_width, display_height, svg_escape(title)),
        "<defs>{}</defs>".format("".join(definitions)),
        '<image x="0" y="0" width="{}" height="{}" preserveAspectRatio="none" href="{}"/>'.format(width, height, map_data["data_uri"]),
    ]

    curve_segments = smooth_curve_segments(points)
    for index, (left, right) in enumerate(zip(points, points[1:])):
        if straight:
            geometry = '<line x1="{:.3f}" y1="{:.3f}" x2="{:.3f}" y2="{:.3f}"'.format(
                left["pixel_x"], left["pixel_y"], right["pixel_x"], right["pixel_y"]
            )
        else:
            start, first_control, second_control, end = curve_segments[index]
            geometry = '<path d="M {:.3f} {:.3f} C {:.3f} {:.3f}, {:.3f} {:.3f}, {:.3f} {:.3f}" fill="none"'.format(
                start[0], start[1], first_control[0], first_control[1],
                second_control[0], second_control[1], end[0], end[1]
            )
        content.append(
            '{} stroke="url(#segment-{})" stroke-width="{:.3f}" stroke-linecap="round" stroke-linejoin="round"/>'.format(
                geometry, index, line_width
            )
        )

    denominator = max(1, len(points) - 1)
    label_boxes = []
    for index, point in enumerate(points):
        color = interpolate_color(index / denominator)
        tooltip = "{}: ({:.4f}, {:.4f}) [{}]".format(point["label"], point["x"], point["y"], frame)
        if show_points:
            content.append(
                '<circle cx="{:.3f}" cy="{:.3f}" r="{:.3f}" fill="{}" stroke="#ffffff" stroke-width="{:.3f}"><title>{}</title></circle>'.format(
                    point["pixel_x"], point["pixel_y"], point_radius, color, max(1.2, point_radius / 3.0), svg_escape(tooltip)
                )
            )
        if show_labels:
            estimated_width = max(label_size, len(str(point["label"])) * label_size * 0.95)
            gap = point_radius * 1.45
            far_gap = gap + label_size * 1.6
            candidates = (
                (point["pixel_x"] + gap, point["pixel_y"] - gap * 0.35, "start"),
                (point["pixel_x"] + gap, point["pixel_y"] + gap + label_size, "start"),
                (point["pixel_x"] - gap, point["pixel_y"] - gap * 0.35, "end"),
                (point["pixel_x"] - gap, point["pixel_y"] + gap + label_size, "end"),
                (point["pixel_x"], point["pixel_y"] - gap, "middle"),
                (point["pixel_x"], point["pixel_y"] + gap + label_size, "middle"),
                (point["pixel_x"], point["pixel_y"] - far_gap, "middle"),
                (point["pixel_x"], point["pixel_y"] + far_gap + label_size, "middle"),
                (point["pixel_x"] + gap, point["pixel_y"] - far_gap, "start"),
                (point["pixel_x"] + gap, point["pixel_y"] + far_gap + label_size, "start"),
            )

            def label_candidate(candidate):
                text_x, text_y, anchor = candidate
                if anchor == "start":
                    left = text_x
                elif anchor == "end":
                    left = text_x - estimated_width
                else:
                    left = text_x - estimated_width / 2.0
                box = (left, text_y - label_size, left + estimated_width, text_y + label_size * 0.25)
                outside = max(0.0, -box[0]) + max(0.0, -box[1]) + max(0.0, box[2] - width) + max(0.0, box[3] - height)
                collisions = sum(
                    box[0] < other[2] and box[2] > other[0] and box[1] < other[3] and box[3] > other[1]
                    for other in label_boxes
                )
                covered_points = sum(
                    box[0] - point_radius <= other["pixel_x"] <= box[2] + point_radius
                    and box[1] - point_radius <= other["pixel_y"] <= box[3] + point_radius
                    for other in points
                )
                return collisions * 10000 + covered_points * 1000 + outside * 1000, box

            _score, (text_x, text_y, text_anchor), label_box = min(
                (score, candidate, box) for candidate in candidates for score, box in (label_candidate(candidate),)
            )
            label_boxes.append(label_box)
            content.append(
                '<text x="{:.3f}" y="{:.3f}" text-anchor="{}" font-family="system-ui, sans-serif" font-size="{:.3f}" font-weight="700" fill="#111827" stroke="#ffffff" stroke-width="{:.3f}" paint-order="stroke">{}</text>'.format(
                    text_x, text_y, text_anchor, label_size, max(2.0, label_size / 4.0), svg_escape(point["label"])
                )
            )

    if show_legend:
        content.extend((
            '<rect x="{0:.3f}" y="{1:.3f}" width="{2:.3f}" height="{3:.3f}" rx="{4:.3f}" fill="#ffffff" fill-opacity="0.86" stroke="#374151" stroke-opacity="0.35"/>'.format(legend_x, legend_y, box_width, box_height, margin / 2.0),
            '<text x="{0:.3f}" y="{1:.3f}" font-family="system-ui, sans-serif" font-size="{2:.3f}" font-weight="700" fill="#111827">{3}</text>'.format(legend_x + margin, legend_y + 1.25 * margin, label_size, svg_escape(title)),
            '<rect x="{0:.3f}" y="{1:.3f}" width="{2:.3f}" height="{3:.3f}" fill="url(#time-legend)" rx="{4:.3f}"/>'.format(legend_x + margin, legend_y + 1.75 * margin, legend_width, legend_height, legend_height / 2.0),
            '<text x="{0:.3f}" y="{1:.3f}" font-family="system-ui, sans-serif" font-size="{2:.3f}" fill="#1f2937">开始 · 冷</text>'.format(legend_x + margin, legend_y + 2.65 * margin + legend_height, label_size * 0.82),
            '<text x="{0:.3f}" y="{1:.3f}" text-anchor="end" font-family="system-ui, sans-serif" font-size="{2:.3f}" fill="#1f2937">结束 · 暖</text>'.format(legend_x + margin + legend_width, legend_y + 2.65 * margin + legend_height, label_size * 0.82),
            '<text x="{0:.3f}" y="{1:.3f}" font-family="system-ui, sans-serif" font-size="{2:.3f}" fill="#374151">{3} 个点 · {4:.2f} {5} · {6} 坐标</text>'.format(legend_x + margin, legend_y + 4.15 * margin + legend_height, label_size * 0.78, len(points), distance, unit, svg_escape(frame)),
        ))
    content.append("</svg>")
    return "\n".join(content) + "\n"


def default_output(points_path):
    if points_path:
        base = os.path.splitext(os.path.abspath(points_path))[0]
        return base + "_trajectory.svg"
    return os.path.abspath("trajectory_on_map.svg")


def write_atomic(path, content):
    destination = os.path.abspath(os.path.expanduser(path))
    os.makedirs(os.path.dirname(destination), exist_ok=True)
    temporary = destination + ".tmp"
    with open(temporary, "w", encoding="utf-8", newline="\n") as output:
        output.write(content)
    os.replace(temporary, destination)
    return destination


def run_self_test():
    with tempfile.TemporaryDirectory() as directory:
        pgm_path = os.path.join(directory, "map.pgm")
        yaml_path = os.path.join(directory, "map.yaml")
        report_path = os.path.join(directory, "map.field.yaml")
        points_path = os.path.join(directory, "points.csv")
        with open(pgm_path, "wb") as output:
            output.write(b"P5\n# self test\n10 10\n255\n" + bytes(range(100)))
        with open(yaml_path, "w", encoding="utf-8") as output:
            output.write("image: map.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n")
        with open(report_path, "w", encoding="utf-8") as output:
            output.write("field_origin_in_map: {x: 0.0, y: 0.0, yaw: 0.0}\n")
        with open(points_path, "w", encoding="utf-8", newline="\n") as output:
            output.write(
                "elapsed_s,tf_valid,map_x,map_y,field_x,field_y,point\n"
                "0.0,true,0.1,0.1,0.1,0.1,A\n"
                "0.2,false,,,,,无效TF\n"
                "0.4,true,0.5,0.5,0.5,0.5,B\n"
                "0.6,true,0.9,0.9,0.9,0.9,C\n"
            )
        map_data = load_map(yaml_path)
        points, frame = load_points(points_path, "auto", True)
        transform, _path = load_field_transform(None, yaml_path)
        projected = project_points(points, frame, map_data, transform)
        if abs(projected[0]["pixel_x"] - 1.0) > 1e-9 or abs(projected[0]["pixel_y"] - 9.0) > 1e-9:
            raise AssertionError("field/map/像素投影自检失败")
        document = render_svg(map_data, projected, frame, "自检")
        straight_document = render_svg(map_data, projected, frame, "直线自检", straight=True)
        cropped_document = render_svg(
            map_data, projected, frame, "裁切自检",
            straight=True, crop_to_trajectory=True, show_legend=False, show_points=False,
        )
        if "segment-0" not in document or "#2563eb" not in document or "#dc2626" not in document:
            raise AssertionError("冷暖渐变 SVG 自检失败")
        if '<path d="M ' not in document or " C " not in document or "<line x1=" not in straight_document:
            raise AssertionError("平滑曲线/直线切换自检失败")
        if "开始 · 冷" in cropped_document or 'viewBox="0 0 ' in cropped_document or "<circle " in cropped_document:
            raise AssertionError("轨迹裁切/隐藏图例/隐藏采样点自检失败")
        raw_map = load_map(pgm_path)
        pixel_points, pixel_frame = parse_inline_points(["1,2,像素点"], "auto", False)
        raw_projected = project_points(pixel_points, pixel_frame, raw_map)
        if pixel_frame != "pixel" or raw_projected[0]["pixel_x"] != 1.0 or raw_projected[0]["pixel_y"] != 2.0:
            raise AssertionError("普通图片像素坐标自检失败")
    print("轨迹地图绘制自检通过")
    return 0


def build_parser():
    parser = argparse.ArgumentParser(
        description="把 n 个有序点叠加到地图，轨迹颜色按时间/顺序由冷变暖",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""点文件示例：
  field_x,field_y,label
  0.57,0.55,走廊1
  0.57,0.96,走廊2

也可重复传入：--point 0.57,0.55,走廊1 --point 0.57,0.96,走廊2
""",
    )
    parser.add_argument("map", nargs="?", help="ROS 地图 YAML，或直接输入 PGM/PNG/JPG 图片")
    parser.add_argument("points", nargs="?", help="CSV/JSON/TXT 点文件；可改用重复 --point")
    parser.add_argument("--point", action="append", default=[], metavar="X,Y[,LABEL]", help="追加一个有序点，可重复")
    parser.add_argument("--frame", choices=("auto", "field", "map", "pixel"), default="auto", help="输入点坐标系；默认按列名自动判断")
    parser.add_argument(
        "--field-report", "--route-config", dest="field_report",
        help="field_origin_in_map 所在的 .field.yaml；默认使用地图同名 sidecar。"
             "--route-config 仅作为旧命令兼容别名",
    )
    parser.add_argument("--output", "-o", help="输出自包含 SVG")
    parser.add_argument("--title", default="轨迹路线（冷 → 暖）", help="图内标题")
    parser.add_argument("--hide-labels", action="store_true", help="不显示每个点的标签")
    parser.add_argument("--straight", action="store_true", help="使用直线连接；默认使用穿过全部点的平滑曲线")
    parser.add_argument("--line-width", type=float, help="轨迹线宽，单位为地图像素")
    parser.add_argument("--point-radius", type=float, help="点半径，单位为地图像素")
    parser.add_argument("--crop-to-trajectory", action="store_true", help="裁切到轨迹附近，便于查看大面积未知地图中的实际运动")
    parser.add_argument("--hide-legend", action="store_true", help="隐藏图内标题和冷暖图例")
    parser.add_argument("--hide-points", action="store_true", help="隐藏逐帧采样圆点，只保留轨迹线；适合高频密集轨迹")
    parser.add_argument("--self-test", action="store_true", help="运行无 ROS 依赖的内置自检")
    return parser


def main():
    arguments = build_parser().parse_args()
    try:
        if arguments.self_test:
            return run_self_test()
        if not arguments.map:
            raise ValueError("必须提供地图 YAML/图片")
        if not arguments.points and not arguments.point:
            raise ValueError("必须提供点文件或至少一个 --point")
        if arguments.line_width is not None and (not math.isfinite(arguments.line_width) or arguments.line_width <= 0):
            raise ValueError("--line-width 必须为正有限数")
        if arguments.point_radius is not None and (not math.isfinite(arguments.point_radius) or arguments.point_radius <= 0):
            raise ValueError("--point-radius 必须为正有限数")

        map_data = load_map(arguments.map)
        map_has_metrics = map_data["resolution"] is not None
        file_points, file_frame = ([], None)
        if arguments.points:
            file_points, file_frame = load_points(arguments.points, arguments.frame, map_has_metrics)
        inline_points, inline_frame = parse_inline_points(arguments.point, arguments.frame, map_has_metrics)
        frame = file_frame or inline_frame
        if file_frame and inline_points and file_frame != inline_frame:
            raise ValueError("点文件与 --point 推断出的坐标系不一致")
        points = file_points + inline_points

        if frame in ("field", "map") and not map_has_metrics:
            raise ValueError("field/map 坐标必须配合含 resolution/origin 的 ROS 地图 YAML")
        field_transform = None
        report_path = None
        if frame == "field":
            field_transform, report_path = load_field_transform(
                arguments.field_report, arguments.map
            )
        projected = project_points(points, frame, map_data, field_transform)
        outside = sum(
            point["pixel_x"] < 0 or point["pixel_x"] > map_data["width"]
            or point["pixel_y"] < 0 or point["pixel_y"] > map_data["height"]
            for point in projected
        )
        document = render_svg(
            map_data,
            projected,
            frame,
            arguments.title,
            show_labels=not arguments.hide_labels,
            line_width=arguments.line_width,
            point_radius=arguments.point_radius,
            straight=arguments.straight,
            crop_to_trajectory=arguments.crop_to_trajectory,
            show_legend=not arguments.hide_legend,
            show_points=not arguments.hide_points,
        )
        destination = write_atomic(arguments.output or default_output(arguments.points), document)
        distance, unit = route_distance(points, frame)
        curve_mode = "直线" if arguments.straight else "平滑曲线"
        print("已绘制 {} 个点，累计点间直线距离 {:.3f} {}，坐标系 {}，连接方式 {}。".format(len(points), distance, unit, frame, curve_mode))
        print("输出：{}".format(destination))
        if report_path:
            print("field 变换：{}".format(report_path))
        if outside:
            print("警告：{} 个点投影到地图图片范围外，请核对坐标系或标定变换。".format(outside), file=sys.stderr)
        return 0
    except Exception as error:
        print("绘制轨迹失败：{}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
