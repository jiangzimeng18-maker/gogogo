#!/usr/bin/env python3
"""计算所有路段移动参数并生成 movement_plan.yaml"""
import math
import yaml

# 路点定义 (label, x, y, yaw_deg, operation)
points = [
    ("1.1", 2.70, 0.40, 180, "start"),
    ("1.2", 1.00, 0.40, 180, None),
    ("1.3", 0.60, 0.80,  90, None),
    ("2.1", 1.19, 1.33,  90, None),
    ("2.2", 1.19, 1.60,  75, "collect_cup"),
    ("3.1", 1.19, 1.50, 105, "pick_trash"),
    ("3.2", 1.50, 1.50,  90, None),   # bin - 0.45y
    ("3.3", 1.50, 1.62,  90, "drop_trash"),
    ("4.1", 2.10, 1.80,  45, None),
    ("4.2", 2.10, 2.10, 135, None),
    ("5.1", 1.19, 2.57, 180, None),
    ("5.2", 1.19, 2.38, 285, "collect_cup"),
    ("6.1", 1.19, 2.40, 255, "pick_trash"),
    ("6.2", 1.50, 2.40, 270, None),   # bin + 0.45y
    ("6.3", 1.50, 2.28, 270, "drop_trash"),
    ("7.1", 0.60, 2.28, 270, None),
    ("7.2", 0.60, 0.80, 270, None),
    ("7.3", 1.00, 0.40,   0, None),
    ("7.4", 2.75, 0.40,   0, "finish"),
]

# precision_approach 速度参数
speed_config = {
    "rotation": {
        "p_gain": 1.8,
        "min_rps": 0.2,
        "max_rps": 0.5,
        "max_accel_rps2": 1.0,
        "tolerance_deg": 2.0,
        "settle_s": 0.15,
        "timeout_s": 8.0,
    },
    "translation": {
        "p_gain": 1.0,
        "min_mps": 0.02,
        "max_mps": 0.2,
        "max_accel_mps2": 0.16,
        "completion_tolerance_m": 0.015,
    },
}

segments = []
total_rotation_deg = 0.0
total_distance_m = 0.0

for i in range(len(points) - 1):
    a_label, ax, ay, ayaw, aop = points[i]
    b_label, bx, by, byaw, bop = points[i + 1]

    # 从 A 到 B 的方向
    dx = bx - ax
    dy = by - ay
    bearing_deg = math.degrees(math.atan2(dy, dx))
    distance = math.hypot(dx, dy)

    # 旋转1: 从 A 的 yaw 转到面向 B 的方向
    rot1 = bearing_deg - ayaw
    # 标准化到 [-180, 180]
    while rot1 > 180: rot1 -= 360
    while rot1 < -180: rot1 += 360

    # 旋转2: 到达 B 后转到 B 的 yaw
    rot2 = byaw - bearing_deg
    while rot2 > 180: rot2 -= 360
    while rot2 < -180: rot2 += 360

    # 旋转时间估算 (最坏情况：最小角速度 0.2 rad/s)
    rot1_rad = abs(math.radians(rot1))
    rot2_rad = abs(math.radians(rot2))
    rot1_time = rot1_rad / 0.40  # 假设平均角速度 ~0.40 rad/s
    rot2_time = rot2_rad / 0.40

    # 平移时间估算
    # 加速到 0.2m/s 需 0.2/0.16=1.25s, 距离=0.125m
    # 如果距离足够长，匀速时间 = (distance-0.25)/0.2
    if distance > 0.25:
        trans_time = 1.25 * 2 + (distance - 0.25) / 0.2
    else:
        # 短距离: 全程三角形加速-减速
        trans_time = 2 * math.sqrt(distance / 0.16)

    total_time_est = rot1_time + rot2_time + trans_time + 0.3  # +settle

    total_rotation_deg += abs(rot1) + abs(rot2)
    total_distance_m += distance

    segments.append({
        "from": a_label,
        "to": b_label,
        "operation": aop or bop or "transit",
        "from_pos": f"({ax:.2f}, {ay:.2f}) yaw={ayaw}°",
        "to_pos": f"({bx:.2f}, {by:.2f}) yaw={byaw}°",
        "rotation_1_deg": round(rot1, 1),
        "rotation_1_dir": "右转" if rot1 < 0 else "左转",
        "rotation_1_time_s": round(rot1_time, 2),
        "straight_distance_m": round(distance, 3),
        "straight_time_s": round(trans_time, 2),
        "rotation_2_deg": round(rot2, 1),
        "rotation_2_dir": "右转" if rot2 < 0 else "左转",
        "rotation_2_time_s": round(rot2_time, 2),
        "estimated_segment_time_s": round(total_time_est, 1),
    })

summary = {
    "move_plan": {
        "description": "全路线 precision_approach 模式 — 旋转→直走→旋转",
        "mode": "precision_approach (全部19个路点)",
        "total_rotation_deg": round(total_rotation_deg, 1),
        "total_straight_distance_m": round(total_distance_m, 3),
        "total_segments": len(segments),
    },
    "speed_parameters": speed_config,
    "segments": segments,
    "manipulation_points": [
        {"label": "2.2", "operation": "collect_cup", "tag_id": 1},
        {"label": "3.1", "operation": "pick_trash", "tag_id": 2},
        {"label": "3.3", "operation": "drop_trash", "location": "bin - 0.33y"},
        {"label": "5.2", "operation": "collect_cup", "tag_id": 1},
        {"label": "6.1", "operation": "pick_trash", "tag_id": 2},
        {"label": "6.3", "operation": "drop_trash", "location": "bin + 0.33y"},
    ],
}

print(yaml.dump(summary, allow_unicode=True, sort_keys=False, width=120))
