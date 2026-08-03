#!/usr/bin/env python3
"""以固定 5Hz 把机器人底盘中心转换为统一 field x/y 并广播。"""

import math
import sys
import time


def map_to_field(map_x, map_y, origin_x, origin_y, origin_yaw):
    """把 map 平面坐标转换为左下角原点、右 +x、上 +y 的 field 坐标。"""
    dx = map_x - origin_x
    dy = map_y - origin_y
    cosine = math.cos(origin_yaw)
    sine = math.sin(origin_yaw)
    return cosine * dx + sine * dy, -sine * dx + cosine * dy


def self_test():
    field_x, field_y = map_to_field(1.40, -1.15, 2.75, 0.25, math.pi)
    if abs(field_x - 1.35) > 1e-9 or abs(field_y - 1.40) > 1e-9:
        raise AssertionError("map -> field 转换自检失败")
    print("5Hz field 位置发布器自检通过")
    return 0


def required_finite_param(rospy, name):
    if not rospy.has_param(name):
        raise ValueError("缺少参数：{}".format(name))
    value = float(rospy.get_param(name))
    if not math.isfinite(value):
        raise ValueError("参数不是有限数：{}".format(name))
    return value


def run_ros_node():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PointStamped

    rospy.init_node("restaurant_field_position_publisher")
    origin_x = required_finite_param(rospy, "~field_origin_in_map/x")
    origin_y = required_finite_param(rospy, "~field_origin_in_map/y")
    origin_yaw = required_finite_param(rospy, "~field_origin_in_map/yaw")
    publish_hz = float(rospy.get_param("~publish_hz", 5.0))
    max_tf_age_s = float(rospy.get_param("~max_tf_age_s", 1.0))
    startup_tf_grace_s = float(rospy.get_param("~startup_tf_grace_s", 5.0))
    if not math.isfinite(publish_hz) or publish_hz <= 0.0 or publish_hz > 20.0:
        raise ValueError("~publish_hz 必须位于 (0, 20]")
    if not math.isfinite(max_tf_age_s) or max_tf_age_s <= 0.0 or max_tf_age_s > 5.0:
        raise ValueError("~max_tf_age_s 必须位于 (0, 5]")
    if (
        not math.isfinite(startup_tf_grace_s)
        or startup_tf_grace_s < 0.0
        or startup_tf_grace_s > 30.0
    ):
        raise ValueError("~startup_tf_grace_s 必须位于 [0, 30]")

    map_frame = str(rospy.get_param("~map_frame", "map")).strip()
    base_frame = str(rospy.get_param("~base_frame", "base_footprint")).strip()
    topic = str(rospy.get_param("~position_topic", "/restaurant_navigation/field_position")).strip()
    if not map_frame or not base_frame or not topic:
        raise ValueError("坐标系和位置话题不能为空")

    publisher = rospy.Publisher(topic, PointStamped, queue_size=20)
    tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
    _listener = tf2_ros.TransformListener(tf_buffer)
    rate = rospy.Rate(publish_hz)
    last_transform_stamp = rospy.Time(0)
    startup_started_at = time.monotonic()
    received_valid_transform = False
    rospy.loginfo("Broadcasting field x/y at %.3f Hz on %s", publish_hz, topic)

    while not rospy.is_shutdown():
        try:
            transform = tf_buffer.lookup_transform(
                map_frame, base_frame, rospy.Time(0), rospy.Duration(0.05)
            )
            now = rospy.Time.now()
            if transform.header.stamp.is_zero():
                raise ValueError("TF 时间戳为零")
            age_s = (now - transform.header.stamp).to_sec()
            if not math.isfinite(age_s) or age_s < -0.5 or age_s > max_tf_age_s:
                raise ValueError("TF 已陈旧：{:.3f}s".format(age_s))
            if transform.header.stamp <= last_transform_stamp:
                raise ValueError("TF 时间戳没有递增")
            field_x, field_y = map_to_field(
                transform.transform.translation.x,
                transform.transform.translation.y,
                origin_x,
                origin_y,
                origin_yaw,
            )
            message = PointStamped()
            message.header.stamp = transform.header.stamp
            message.header.frame_id = "field"
            message.point.x = field_x
            message.point.y = field_y
            message.point.z = 0.0
            publisher.publish(message)
            last_transform_stamp = transform.header.stamp
            received_valid_transform = True
        except Exception as error:  # TF 异常类型随 ROS 发行版变化。
            # map/amcl 在启动初期晚于本节点数百毫秒出现属于正常依赖顺序。
            # 宽限期内只记 INFO；曾成功取得 TF 或持续超时后才升级为 WARN。
            still_starting = (
                not received_valid_transform
                and time.monotonic() - startup_started_at < startup_tf_grace_s
            )
            if still_starting:
                rospy.loginfo_throttle(2.0, "waiting for initial field TF: %s", error)
            else:
                rospy.logwarn_throttle(2.0, "field position unavailable: %s", error)
        rate.sleep()
    return 0


if __name__ == "__main__":
    if "--self-test" in sys.argv:
        raise SystemExit(self_test())
    raise SystemExit(run_ros_node())
