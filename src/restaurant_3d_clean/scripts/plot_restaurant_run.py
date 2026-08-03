#!/usr/bin/env python3
"""根据运行日志生成自包含的时间-地点-动作报告。"""

import argparse
import csv
import html
import json
import math
import os
import sys


def safe_float(value, default=None):
    try:
        result = float(value)
        return result if math.isfinite(result) else default
    except (TypeError, ValueError):
        return default


def load_json(path, default):
    try:
        with open(path, "r", encoding="utf-8") as source:
            return json.load(source)
    except (OSError, ValueError):
        return default


def load_csv(path):
    rows = []
    try:
        with open(path, "r", newline="", encoding="utf-8") as source:
            rows.extend(csv.DictReader(source))
    except OSError:
        pass
    return rows


def default_log_root():
    script_directory = os.path.dirname(os.path.realpath(__file__))
    workspace_root = os.path.abspath(os.path.join(script_directory, "..", "..", ".."))
    return os.path.join(workspace_root, "logs", "restaurant_2026_runs")


def resolve_run_directory(value):
    path = os.path.abspath(os.path.expanduser(value or default_log_root()))
    if os.path.isfile(os.path.join(path, "trajectory.csv")):
        return path
    latest_file = os.path.join(path, "LATEST")
    if os.path.isfile(latest_file):
        with open(latest_file, "r", encoding="ascii") as source:
            run_id = source.readline().strip()
        candidate = os.path.join(path, run_id)
        if os.path.isfile(os.path.join(candidate, "trajectory.csv")):
            return candidate
    latest_link = os.path.join(path, "latest")
    if os.path.isfile(os.path.join(latest_link, "trajectory.csv")):
        return os.path.realpath(latest_link)
    raise FileNotFoundError("trajectory.csv not found in run directory or log root: {}".format(path))


def fmt(value, digits=2, suffix=""):
    number = safe_float(value)
    return "—" if number is None else ("{:.{}f}".format(number, digits) + suffix)


def field_heading_degrees(row):
    """读取新版度数日志，并兼容旧版 field_yaw 弧度列。"""
    degrees = safe_float(row.get("field_yaw_deg"))
    if degrees is not None:
        return degrees % 360.0
    radians = safe_float(row.get("field_yaw"))
    return None if radians is None else math.degrees(radians) % 360.0


def decimate(rows, limit=2500):
    if len(rows) <= limit:
        return rows
    stride = int(math.ceil(len(rows) / float(limit)))
    result = rows[::stride]
    if result[-1] is not rows[-1]:
        result.append(rows[-1])
    return result


def valid_positions(rows):
    result = []
    for row in rows:
        x_value = safe_float(row.get("field_x"))
        y_value = safe_float(row.get("field_y"))
        elapsed = safe_float(row.get("elapsed_s"))
        if x_value is not None and y_value is not None and elapsed is not None:
            result.append((elapsed, x_value, y_value, row))
    return result


def svg_escape(value):
    return html.escape(str(value), quote=True)


def field_map_svg(positions, events, metadata, width=720, height=650):
    frame = metadata.get("coordinate_frame", {})
    size_x = safe_float(frame.get("size_x_m"), 3.0)
    size_y = safe_float(frame.get("size_y_m"), 3.0)
    padding = 58.0
    scale = min((width - 2 * padding) / size_x, (height - 2 * padding) / size_y)
    plot_width = size_x * scale
    plot_height = size_y * scale
    left = padding
    bottom = height - padding

    def project(x_value, y_value):
        return left + x_value * scale, bottom - y_value * scale

    parts = [
        '<svg class="field-map" viewBox="0 0 {} {}" role="img" aria-label="场地轨迹，左下角为原点">'.format(
            width, height
        ),
        '<rect class="field-bg" x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}"/>'.format(
            left, bottom - plot_height, plot_width, plot_height
        ),
    ]
    for tick in range(int(math.floor(size_x)) + 1):
        px, _ = project(tick, 0)
        parts.append('<line class="grid" x1="{0:.2f}" y1="{1:.2f}" x2="{0:.2f}" y2="{2:.2f}"/>'.format(px, bottom, bottom - plot_height))
        parts.append('<text class="tick" x="{:.2f}" y="{:.2f}">{}</text>'.format(px, bottom + 24, tick))
    for tick in range(int(math.floor(size_y)) + 1):
        _, py = project(0, tick)
        parts.append('<line class="grid" x1="{0:.2f}" y1="{1:.2f}" x2="{2:.2f}" y2="{1:.2f}"/>'.format(left, py, left + plot_width))
        parts.append('<text class="tick tick-y" x="{:.2f}" y="{:.2f}">{}</text>'.format(left - 20, py + 5, tick))

    # 官方场地元素仅作示意；日志坐标和坐标轴按实际数值绘制。
    if size_x >= 3.0 and size_y >= 3.0:
        corridor_y = project(0, 0.8)[1]
        parts.append('<rect class="corridor" x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}"/>'.format(left, corridor_y, plot_width, bottom - corridor_y))
        wall_start = project(1.0, 0.8)
        wall_end = project(3.0, 0.8)
        parts.append('<line class="wall" x1="{:.2f}" y1="{:.2f}" x2="{:.2f}" y2="{:.2f}"/>'.format(wall_start[0], wall_start[1], wall_end[0], wall_end[1]))
        table_a = project(1.0, 2.1)
        table_b = project(1.4, 1.8)
        parts.append('<rect class="table" x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}"/>'.format(table_a[0], table_a[1], table_b[0] - table_a[0], table_b[1] - table_a[1]))
        start_a = project(2.5, 0.5)
        start_b = project(3.0, 0.0)
        parts.append('<rect class="start-zone" x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}"/>'.format(start_a[0], start_a[1], start_b[0] - start_a[0], start_b[1] - start_a[1]))

    route_points = metadata.get("route_points", [])
    for point in route_points:
        x_value = safe_float(point.get("x"))
        y_value = safe_float(point.get("y"))
        if x_value is None or y_value is None:
            continue
        px, py = project(x_value, y_value)
        parts.append('<circle class="route-point" cx="{:.2f}" cy="{:.2f}" r="4"><title>{}</title></circle>'.format(px, py, svg_escape(point.get("name", "point"))))

    sampled = decimate(positions)
    if sampled:
        points = " ".join("{:.2f},{:.2f}".format(*project(item[1], item[2])) for item in sampled)
        parts.append('<polyline class="trajectory" points="{}"/>'.format(points))
        start_x, start_y = project(sampled[0][1], sampled[0][2])
        end_x, end_y = project(sampled[-1][1], sampled[-1][2])
        parts.append('<circle class="start-mark" cx="{:.2f}" cy="{:.2f}" r="7"/><text class="mark-label" x="{:.2f}" y="{:.2f}">开始</text>'.format(start_x, start_y, start_x + 10, start_y - 10))
        parts.append('<rect class="end-mark" x="{:.2f}" y="{:.2f}" width="12" height="12"/><text class="mark-label" x="{:.2f}" y="{:.2f}">结束</text>'.format(end_x - 6, end_y - 6, end_x + 10, end_y + 18))

        next_label = 0.0
        for elapsed, x_value, y_value, _row in sampled:
            if elapsed + 1e-6 < next_label:
                continue
            px, py = project(x_value, y_value)
            parts.append('<text class="time-label" x="{:.2f}" y="{:.2f}">{:.0f}s</text>'.format(px + 6, py + 14, elapsed))
            next_label += 30.0

    for event_number, event in enumerate(events, 1):
        event_type = event.get("event_type", "")
        if event_type not in {"NAV_START", "ACTION_START", "ROUTE_START", "ROUTE_END", "FAIL"}:
            continue
        x_value = safe_float(event.get("field_x"))
        y_value = safe_float(event.get("field_y"))
        if x_value is None or y_value is None:
            continue
        px, py = project(x_value, y_value)
        title = "{} {} {}".format(event_type, event.get("point", ""), event.get("action", ""))
        parts.append('<g><circle class="event-mark" cx="{:.2f}" cy="{:.2f}" r="8"><title>{}</title></circle><text class="event-number" x="{:.2f}" y="{:.2f}">{}</text></g>'.format(px, py, svg_escape(title), px, py + 4, event_number))

    parts.extend(
        (
            '<line class="axis" x1="{0:.2f}" y1="{1:.2f}" x2="{2:.2f}" y2="{1:.2f}"/>'.format(left, bottom, left + plot_width + 22),
            '<line class="axis" x1="{0:.2f}" y1="{1:.2f}" x2="{0:.2f}" y2="{2:.2f}"/>'.format(left, bottom, bottom - plot_height - 22),
            '<text class="axis-label" x="{:.2f}" y="{:.2f}">+x / m</text>'.format(left + plot_width + 25, bottom + 5),
            '<text class="axis-label" x="{:.2f}" y="{:.2f}">+y / m</text>'.format(left - 14, bottom - plot_height - 30),
            "</svg>",
        )
    )
    return "".join(parts)


def time_position_svg(positions, size_x, size_y, width=920, height=300):
    if not positions:
        return '<div class="empty">没有有效 TF 位姿样本。</div>'
    padding_left, padding_right, padding_top, padding_bottom = 58.0, 24.0, 20.0, 46.0
    duration = max(positions[-1][0], 1.0)
    maximum = max(size_x, size_y, 0.1)

    def project(elapsed, value):
        x_value = padding_left + elapsed / duration * (width - padding_left - padding_right)
        y_value = padding_top + (maximum - value) / maximum * (height - padding_top - padding_bottom)
        return x_value, y_value

    sampled = decimate(positions)
    x_points = " ".join("{:.2f},{:.2f}".format(*project(item[0], item[1])) for item in sampled)
    y_points = " ".join("{:.2f},{:.2f}".format(*project(item[0], item[2])) for item in sampled)
    parts = ['<svg class="time-plot" viewBox="0 0 {} {}" role="img" aria-label="时间与 field x y 坐标">'.format(width, height)]
    for index in range(5):
        value = maximum * index / 4.0
        _x, y_pixel = project(0, value)
        parts.append('<line class="grid" x1="{:.2f}" y1="{:.2f}" x2="{:.2f}" y2="{:.2f}"/>'.format(padding_left, y_pixel, width - padding_right, y_pixel))
        parts.append('<text class="tick tick-y" x="{:.2f}" y="{:.2f}">{:.1f}</text>'.format(padding_left - 20, y_pixel + 5, value))
    for index in range(6):
        elapsed = duration * index / 5.0
        x_pixel, _y = project(elapsed, 0)
        parts.append('<line class="grid" x1="{:.2f}" y1="{:.2f}" x2="{:.2f}" y2="{:.2f}"/>'.format(x_pixel, padding_top, x_pixel, height - padding_bottom))
        parts.append('<text class="tick" x="{:.2f}" y="{:.2f}">{:.0f}s</text>'.format(x_pixel, height - 18, elapsed))
    parts.append('<polyline class="x-line" points="{}"/>'.format(x_points))
    parts.append('<polyline class="y-line" points="{}"/>'.format(y_points))
    parts.append('<text class="legend x-legend" x="{}" y="18">field x</text>'.format(width - 150))
    parts.append('<text class="legend y-legend" x="{}" y="18">field y</text>'.format(width - 78))
    parts.append('<text class="axis-label" x="10" y="18">m</text></svg>')
    return "".join(parts)


def event_class(event_type):
    if event_type.startswith("NAV"):
        return "nav"
    if event_type.startswith("ACTION") or event_type.startswith("ALIGN") or event_type.startswith("ARM"):
        return "action"
    if event_type in {"FAIL", "RECOVER"}:
        return "failure"
    if event_type.startswith("ROUTE"):
        return "route"
    return "system"


def action_timeline_svg(events, duration, width=920, height=110):
    if not events:
        return '<div class="empty">没有动作事件。</div>'
    duration = max(duration, 1.0)
    left, right, top, bar_height = 42.0, 18.0, 24.0, 42.0
    usable = width - left - right
    parts = ['<svg class="action-timeline" viewBox="0 0 {} {}" role="img" aria-label="时间动作状态条">'.format(width, height)]
    for index, event in enumerate(events):
        start = safe_float(event.get("elapsed_s"), 0.0)
        end = duration if index + 1 == len(events) else safe_float(events[index + 1].get("elapsed_s"), duration)
        start = max(0.0, min(start, duration))
        end = max(start, min(end, duration))
        x_value = left + start / duration * usable
        rect_width = max(1.0, (end - start) / duration * usable)
        label = "{} {} {}".format(event.get("event_type", ""), event.get("point", ""), event.get("action", "")).strip()
        parts.append('<rect class="timeline-segment {}" x="{:.2f}" y="{:.2f}" width="{:.2f}" height="{:.2f}"><title>{}</title></rect>'.format(event_class(event.get("event_type", "")), x_value, top, rect_width, bar_height, svg_escape(label)))
        if rect_width > 70:
            parts.append('<text class="timeline-label" x="{:.2f}" y="{:.2f}">{}</text>'.format(x_value + 4, top + 26, svg_escape(event.get("point") or event.get("event_type", ""))))
    for index in range(6):
        elapsed = duration * index / 5.0
        x_value = left + elapsed / duration * usable
        parts.append('<text class="tick" x="{:.2f}" y="94">{:.0f}s</text>'.format(x_value, elapsed))
    parts.append("</svg>")
    return "".join(parts)


def build_report(run_dir):
    metadata = load_json(os.path.join(run_dir, "metadata.json"), {})
    summary = load_json(os.path.join(run_dir, "summary.json"), {})
    trajectory = load_csv(os.path.join(run_dir, "trajectory.csv"))
    events = load_csv(os.path.join(run_dir, "events.csv"))
    rosout = load_csv(os.path.join(run_dir, "rosout.csv"))
    positions = valid_positions(trajectory)
    duration = safe_float(summary.get("duration_s"))
    if duration is None:
        duration = positions[-1][0] if positions else 0.0
    frame = metadata.get("coordinate_frame", {})
    size_x = safe_float(frame.get("size_x_m"), 3.0)
    size_y = safe_float(frame.get("size_y_m"), 3.0)

    event_rows = []
    for index, event in enumerate(events, 1):
        event_rows.append(
            "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}, {}</td></tr>".format(
                index,
                fmt(event.get("elapsed_s"), 2, "s"),
                html.escape(event.get("event_type", "")),
                html.escape(event.get("point", "")),
                html.escape(event.get("action", "")),
                fmt(event.get("field_x"), 3),
                fmt(event.get("field_y"), 3),
            )
        )

    one_second_samples = []
    next_second = 0.0
    for row in trajectory:
        elapsed = safe_float(row.get("elapsed_s"))
        if elapsed is None or elapsed + 1e-6 < next_second:
            continue
        one_second_samples.append(row)
        next_second = math.floor(elapsed) + 1.0
    if trajectory and (not one_second_samples or one_second_samples[-1] is not trajectory[-1]):
        one_second_samples.append(trajectory[-1])
    sample_rows = []
    for row in one_second_samples:
        status = "{} / {} / {}".format(
            row.get("event_type", ""), row.get("point", ""), row.get("action", "")
        ).strip(" / ")
        command = "v={}, w={}".format(
            fmt(row.get("cmd_linear_x_mps"), 3), fmt(row.get("cmd_angular_z_rps"), 3)
        )
        sample_rows.append(
            "<tr><td>{}</td><td>{}, {}, {}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td></tr>".format(
                fmt(row.get("elapsed_s"), 2, "s"),
                fmt(row.get("field_x"), 3),
                fmt(row.get("field_y"), 3),
                fmt(field_heading_degrees(row), 3, "°"),
                html.escape(row.get("nearest_point", "")),
                fmt(row.get("nearest_point_distance_m"), 3, "m"),
                html.escape(command),
                html.escape(status),
            )
        )

    diagnostic_rows = []
    important_rosout = [
        row for row in rosout if row.get("level_name") in {"WARN", "ERROR", "FATAL"}
    ]
    for row in important_rosout[-500:]:
        source = "{}:{} {}".format(
            row.get("file", ""), row.get("line", ""), row.get("function", "")
        ).strip()
        diagnostic_rows.append(
            "<tr><td>{}</td><td class=\"level-{}\">{}</td><td>{}</td><td>{}</td><td>{}</td></tr>".format(
                fmt(row.get("elapsed_s"), 2, "s"),
                html.escape(row.get("level_name", "").lower()),
                html.escape(row.get("level_name", "")),
                html.escape(row.get("node", "")),
                html.escape(row.get("message", "")),
                html.escape(source),
            )
        )
    if not diagnostic_rows:
        diagnostic_rows.append('<tr><td colspan="5">本次记录中没有 ROS WARN / ERROR / FATAL。</td></tr>')

    run_id = metadata.get("run_id", os.path.basename(run_dir))
    title = "餐厅赛项运行复盘 — {}".format(run_id)
    metrics = (
        ("运行模式", metadata.get("run_mode", "—")),
        ("持续时间", fmt(duration, 2, "s")),
        ("采样里程", fmt(summary.get("sampled_path_length_m"), 3, "m")),
        ("有效位姿", "{} / {}".format(len(positions), len(trajectory))),
        ("TF 丢失", str(summary.get("tf_failure_count", "—"))),
        ("定位跳变 >0.5m", str(summary.get("localization_jump_count_over_0_5m", "—"))),
        ("越界样本", str(summary.get("out_of_bounds_sample_count", "—"))),
        ("ROS 警告", str(summary.get("ros_warning_count", "—"))),
        ("ROS 错误/致命", str(summary.get("ros_error_or_fatal_count", "—"))),
        ("结束状态", summary.get("terminal_status", "运行中或非正常结束")),
    )
    metric_html = "".join(
        '<div class="metric"><span>{}</span><strong>{}</strong></div>'.format(
            html.escape(str(label)), html.escape(str(value))
        )
        for label, value in metrics
    )

    document = """<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title}</title>
<style>
:root{{--bg:#f7f8fb;--panel:#fff;--text:#172033;--muted:#59657a;--border:#d8deea;--grid:#cbd3df;--route:#94a3b8;--track:#1565c0;--x:#1565c0;--y:#d84315;--action:#7e57c2;--nav:#00897b;--failure:#c62828;--warning:#a15c00;--system:#78909c;--start:#2e7d32;--start-zone:#fff2b2;--corridor:#e8eef7;--table:#e1bee7}}
@media(prefers-color-scheme:dark){{:root{{--bg:#10131a;--panel:#171c26;--text:#e7ebf3;--muted:#aab4c5;--border:#344055;--grid:#344055;--route:#7d899d;--track:#64b5f6;--x:#64b5f6;--y:#ff8a65;--action:#b39ddb;--nav:#4db6ac;--failure:#ef5350;--warning:#ffb74d;--system:#90a4ae;--start:#81c784;--start-zone:#5a4914;--corridor:#202a3a;--table:#4b2c55}}}}
*{{box-sizing:border-box}} body{{margin:0;background:var(--bg);color:var(--text);font:14px/1.55 system-ui,-apple-system,"Segoe UI",sans-serif}} main{{max-width:1120px;margin:auto;padding:24px}} h1{{font-size:22px;margin:0 0 4px}} h2{{font-size:17px;margin:28px 0 8px}} .sub{{color:var(--muted)}} .metrics{{display:grid;grid-template-columns:repeat(auto-fit,minmax(150px,1fr));gap:8px;margin:18px 0}} .metric{{background:var(--panel);border:1px solid var(--border);border-radius:8px;padding:10px}} .metric span{{display:block;color:var(--muted);font-size:12px}} .metric strong{{font-weight:600}} .panel{{background:var(--panel);border:1px solid var(--border);border-radius:10px;padding:12px;overflow:hidden}} svg{{display:block;width:100%;height:auto}} .field-bg{{fill:var(--panel);stroke:var(--text);stroke-width:2}} .grid{{stroke:var(--grid);stroke-width:1;stroke-dasharray:3 5}} .corridor{{fill:var(--corridor)}} .wall{{stroke:var(--text);stroke-width:7}} .table{{fill:var(--table);stroke:var(--action);stroke-width:1.5}} .start-zone{{fill:var(--start-zone);stroke:var(--text);stroke-width:1}} .route-point{{fill:var(--panel);stroke:var(--route);stroke-width:2}} .trajectory{{fill:none;stroke:var(--track);stroke-width:3;stroke-linejoin:round;stroke-linecap:round}} .start-mark{{fill:var(--start)}} .end-mark{{fill:var(--failure)}} .event-mark{{fill:var(--panel);stroke:var(--action);stroke-width:2}} .event-number,.mark-label,.time-label,.axis-label,.tick,.legend,.timeline-label{{fill:var(--text);font-size:11px}} .event-number{{text-anchor:middle;font-size:9px}} .tick{{text-anchor:middle;fill:var(--muted)}} .tick-y{{text-anchor:end}} .axis{{stroke:var(--text);stroke-width:2}} .x-line,.y-line{{fill:none;stroke-width:2.5}} .x-line{{stroke:var(--x)}} .y-line{{stroke:var(--y)}} .x-legend{{fill:var(--x)}} .y-legend{{fill:var(--y)}} .timeline-segment.nav{{fill:var(--nav)}} .timeline-segment.action{{fill:var(--action)}} .timeline-segment.failure{{fill:var(--failure)}} .timeline-segment.route{{fill:var(--track)}} .timeline-segment.system{{fill:var(--system)}} .timeline-label{{fill:#fff}} .level-warn{{color:var(--warning);font-weight:600}} .level-error,.level-fatal{{color:var(--failure);font-weight:600}} .empty{{padding:30px;text-align:center;color:var(--muted)}} .table-wrap{{overflow:auto;max-height:520px}} table{{border-collapse:collapse;width:100%;font-size:12px}} th,td{{padding:7px 8px;border-bottom:1px solid var(--border);text-align:left;white-space:nowrap}} th{{position:sticky;top:0;background:var(--panel)}} code{{font-family:ui-monospace,monospace}} @media(max-width:600px){{main{{padding:12px}}}}
</style>
</head>
<body><main>
<h1>{title}</h1>
<div class="sub">field 坐标：左下角原点，向右 +x，向上 +y；生成自 <code>{run_dir}</code></div>
<div class="metrics">{metrics}</div>
<h2>场地轨迹</h2><div class="panel">{field_map}</div>
<h2>时间—位置</h2><div class="panel">{time_plot}</div>
<h2>时间—动作</h2><div class="panel">{timeline}</div>
<h2>动作事件表</h2><div class="panel table-wrap"><table><thead><tr><th>#</th><th>时间</th><th>类型</th><th>点位</th><th>动作</th><th>field x, y</th></tr></thead><tbody>{event_rows}</tbody></table></div>
<h2>每秒时间—地点—动作</h2><div class="panel table-wrap"><table><thead><tr><th>时间</th><th>field x, y, yaw_deg</th><th>最近点</th><th>距离</th><th>速度命令</th><th>状态/点位/动作</th></tr></thead><tbody>{sample_rows}</tbody></table></div>
<h2>ROS 警告与错误</h2><div class="panel table-wrap"><table><thead><tr><th>时间</th><th>级别</th><th>节点</th><th>消息</th><th>源码位置</th></tr></thead><tbody>{diagnostic_rows}</tbody></table></div>
</main></body></html>
""".format(
        title=html.escape(title),
        run_dir=html.escape(run_dir),
        metrics=metric_html,
        field_map=field_map_svg(positions, events, metadata),
        time_plot=time_position_svg(positions, size_x, size_y),
        timeline=action_timeline_svg(events, duration),
        event_rows="".join(event_rows),
        sample_rows="".join(sample_rows),
        diagnostic_rows="".join(diagnostic_rows),
    )
    return document


def main():
    parser = argparse.ArgumentParser(description="生成餐厅赛项时间—地点—动作复盘报告")
    parser.add_argument(
        "run",
        nargs="?",
        help="单次日志目录；省略时使用当前工作空间 logs/restaurant_2026_runs/LATEST",
    )
    parser.add_argument("--output", help="输出 HTML；默认写入该日志目录/run_report.html")
    arguments = parser.parse_args()
    try:
        run_dir = resolve_run_directory(arguments.run)
        destination = os.path.abspath(arguments.output or os.path.join(run_dir, "run_report.html"))
        document = build_report(run_dir)
        temporary = destination + ".tmp"
        with open(temporary, "w", encoding="utf-8", newline="\n") as output:
            output.write(document)
        os.replace(temporary, destination)
        print(destination)
        return 0
    except Exception as error:
        print("生成运行报告失败：{}".format(error), file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
