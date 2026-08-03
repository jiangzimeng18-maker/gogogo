#!/usr/bin/env python3
"""从经过地图哈希验证的 sidecar 发布唯一 map -> field 静态 TF。"""

import json
import math
import os
import sys

import rospy
import tf2_ros
from geometry_msgs.msg import Point, TransformStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

# Catkin 的 devel/lib 中是可执行包装器，不能把同名包装器当作普通模块导入。
# 包装器执行源码时会保留真实 __file__，因此优先从当前源码目录加载验证器。
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from field_asset_validator import FieldAssetError, validate_field_assets


def point(x_value, y_value, z_value=0.0):
    return Point(x=x_value, y=y_value, z=z_value)


def build_markers(size_x, size_y):
    stamp = rospy.Time.now()
    markers = MarkerArray()

    border = Marker()
    border.header.frame_id = "field"
    border.header.stamp = stamp
    border.ns = "verified_field_border"
    border.id = 0
    border.type = Marker.LINE_LIST
    border.action = Marker.ADD
    border.pose.orientation.w = 1.0
    border.scale.x = 0.035
    border.color.r = 0.1
    border.color.g = 0.85
    border.color.b = 0.1
    border.color.a = 1.0
    border.points = [
        point(0.0, 0.0, 0.04), point(size_x, 0.0, 0.04),
        point(size_x, 0.0, 0.04), point(size_x, size_y, 0.04),
        point(size_x, size_y, 0.04), point(0.0, size_y, 0.04),
        point(0.0, size_y, 0.04), point(0.0, 0.0, 0.04),
    ]
    markers.markers.append(border)

    axes = Marker()
    axes.header.frame_id = "field"
    axes.header.stamp = stamp
    axes.ns = "verified_field_axes"
    axes.id = 0
    axes.type = Marker.LINE_LIST
    axes.action = Marker.ADD
    axes.pose.orientation.w = 1.0
    axes.scale.x = 0.035
    axes.color.r = 1.0
    axes.color.g = 1.0
    axes.color.b = 1.0
    axes.color.a = 1.0
    axes.points = [
        point(0.0, 0.0, 0.07), point(0.55, 0.0, 0.07),
        point(0.0, 0.0, 0.07), point(0.0, 0.55, 0.07),
    ]
    markers.markers.append(axes)

    labels = [
        (0.12, 0.10, "O (0,0)"),
        (size_x - 0.16, 0.10, "X ({:.0f},0)".format(size_x)),
        (0.14, size_y - 0.10, "Y (0,{:.0f})".format(size_y)),
        (size_x - 0.18, size_y - 0.10, "XY"),
        (0.60, 0.10, "+x"),
        (0.10, 0.60, "+y"),
    ]
    for marker_id, (x_value, y_value, text_value) in enumerate(labels):
        label = Marker()
        label.header.frame_id = "field"
        label.header.stamp = stamp
        label.ns = "verified_field_labels"
        label.id = marker_id
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position = point(x_value, y_value, 0.12)
        label.pose.orientation.w = 1.0
        label.scale.z = 0.11
        label.color.r = 1.0
        label.color.g = 0.95
        label.color.b = 0.25
        label.color.a = 1.0
        label.text = text_value
        markers.markers.append(label)
    return markers


def main():
    rospy.init_node("restaurant_field_frame_publisher")
    map_file = rospy.get_param("~map_file")
    report_file = rospy.get_param("~report_file")
    alignment_config_file = rospy.get_param("~alignment_config_file")
    try:
        validated = validate_field_assets(
            map_file,
            report_file,
            require_accepted=True,
            alignment_config_file=alignment_config_file,
        )
    except FieldAssetError as error:
        rospy.logfatal("拒绝发布 field TF：%s", error)
        return 2

    origin = validated["origin"]
    transform = TransformStamped()
    transform.header.stamp = rospy.Time.now()
    transform.header.frame_id = "map"
    transform.child_frame_id = "field"
    transform.transform.translation.x = origin["x"]
    transform.transform.translation.y = origin["y"]
    transform.transform.translation.z = 0.0
    transform.transform.rotation.z = math.sin(origin["yaw"] / 2.0)
    transform.transform.rotation.w = math.cos(origin["yaw"] / 2.0)
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(transform)

    result_publisher = rospy.Publisher(
        "/restaurant_field_alignment/result", String, queue_size=1, latch=True
    )
    marker_publisher = rospy.Publisher(
        "/restaurant_field_alignment/markers", MarkerArray, queue_size=1, latch=True
    )
    result_publisher.publish(
        String(data=json.dumps({
            "status": "accepted",
            "source": "verified_sidecar",
            "map_file": str(validated["map_path"]),
            "report_file": str(validated["report_path"]),
            "field_origin_in_map": origin,
        }, ensure_ascii=False, sort_keys=True))
    )
    marker_publisher.publish(
        build_markers(validated["field_size_x"], validated["field_size_y"])
    )
    rospy.loginfo(
        "已从哈希匹配的 sidecar 发布唯一 map -> field：origin=(%.6f, %.6f), yaw=%.6f",
        origin["x"], origin["y"], origin["yaw"],
    )
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
