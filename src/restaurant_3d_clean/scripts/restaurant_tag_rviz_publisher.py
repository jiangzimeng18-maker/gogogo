#!/usr/bin/env python3
"""把 AprilTag 解算位姿投影成 RViz 地图中的短红线。"""

import math

import rospy
import tf2_geometry_msgs  # noqa: F401  注册 PoseStamped 的 TF2 转换。
import tf2_ros
from apriltag_ros.msg import AprilTagDetectionArray
from geometry_msgs.msg import Point, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


def finite_positive_param(name, default, minimum, maximum):
    """读取有界正数参数，配置错误时直接拒绝启动。"""
    value = float(rospy.get_param(name, default))
    if not math.isfinite(value) or not minimum <= value <= maximum:
        raise ValueError(
            "{} 必须位于 [{}, {}]".format(name, minimum, maximum)
        )
    return value


def first_finite_positive(values):
    """返回消息中的第一个有效尺寸；单标签消息通常只有一个值。"""
    for value in values:
        value = float(value)
        if math.isfinite(value) and value > 0.0:
            return value
    return None


def first_tag_id(values):
    """当前赛项使用单标签；bundle 消息只取第一个 ID 作可视化编号。"""
    if not values:
        return None
    value = int(values[0])
    if value < 0:
        return None
    return value


def projected_tag_x_axis(orientation):
    """把二维码局部 x 轴投影到 field 平面，得到地图红线方向。"""
    x_value = float(orientation.x)
    y_value = float(orientation.y)
    z_value = float(orientation.z)
    w_value = float(orientation.w)
    norm = math.sqrt(
        x_value * x_value
        + y_value * y_value
        + z_value * z_value
        + w_value * w_value
    )
    if not math.isfinite(norm) or norm < 1e-9:
        return 1.0, 0.0
    x_value /= norm
    y_value /= norm
    z_value /= norm
    w_value /= norm

    # 四元数旋转矩阵第一列就是局部 +x 在 field 中的方向。
    field_x = 1.0 - 2.0 * (y_value * y_value + z_value * z_value)
    field_y = 2.0 * (x_value * y_value + w_value * z_value)
    projected_norm = math.hypot(field_x, field_y)
    if not math.isfinite(projected_norm) or projected_norm < 1e-6:
        return 1.0, 0.0
    return field_x / projected_norm, field_y / projected_norm


class RestaurantTagRvizPublisher:
    """按每帧检测更新短红线；丢码后由 Marker lifetime 自动清除。"""

    def __init__(self):
        self.target_frame = str(rospy.get_param("~target_frame", "field")).strip()
        self.detections_topic = str(
            rospy.get_param("~detections_topic", "/tag_detections")
        ).strip()
        self.marker_topic = str(
            rospy.get_param("~marker_topic", "/restaurant_vision/tag_markers")
        ).strip()
        if not self.target_frame or not self.detections_topic or not self.marker_topic:
            raise ValueError("target_frame、detections_topic 和 marker_topic 不能为空")

        # detection.size 是实际参与位姿解算的 8 格边长；纸面外黑框为 12 格。
        self.outer_size_scale = finite_positive_param(
            "~outer_to_detection_size_scale", 1.5, 1.0, 3.0
        )
        self.default_outer_size_m = finite_positive_param(
            "~default_outer_size_m", 0.05, 0.02, 0.20
        )
        self.line_width_m = finite_positive_param(
            "~line_width_m", 0.018, 0.002, 0.05
        )
        self.marker_z_m = finite_positive_param(
            "~marker_z_m", 0.08, 0.001, 1.0
        )
        self.marker_lifetime_s = finite_positive_param(
            "~marker_lifetime_s", 0.60, 0.10, 3.0
        )
        self.tf_timeout_s = finite_positive_param(
            "~tf_timeout_s", 0.10, 0.01, 1.0
        )

        self.tf_buffer = tf2_ros.Buffer(cache_time=rospy.Duration(10.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.publisher = rospy.Publisher(
            self.marker_topic, MarkerArray, queue_size=1
        )
        self.subscriber = rospy.Subscriber(
            self.detections_topic,
            AprilTagDetectionArray,
            self.detections_callback,
            queue_size=1,
        )

    def detection_pose(self, message, detection):
        """保留检测原时间戳，把二维码中心位姿变换到 field。"""
        pose = PoseStamped()
        pose.header = detection.pose.header
        if not pose.header.frame_id:
            pose.header = message.header
        pose.pose = detection.pose.pose.pose
        if not pose.header.frame_id:
            raise ValueError("二维码检测缺少 frame_id")
        return self.tf_buffer.transform(
            pose,
            self.target_frame,
            rospy.Duration(self.tf_timeout_s),
        )

    def camera_origin_pose(self, message, detection):
        """把同一检测时刻的相机光心原点变换到 field。"""
        origin = PoseStamped()
        origin.header = detection.pose.header
        if not origin.header.frame_id:
            origin.header = message.header
        if not origin.header.frame_id:
            raise ValueError("二维码检测缺少相机 frame_id")
        origin.pose.orientation.w = 1.0
        return self.tf_buffer.transform(
            origin,
            self.target_frame,
            rospy.Duration(self.tf_timeout_s),
        )

    def build_line_marker(self, tag_id, detection, field_pose):
        """在二维码中心的地面投影处绘制与码面横边同向的红线。"""
        detection_size = first_finite_positive(detection.size)
        line_length = (
            detection_size * self.outer_size_scale
            if detection_size is not None
            else self.default_outer_size_m
        )
        line_length = min(0.20, max(0.02, line_length))
        direction_x, direction_y = projected_tag_x_axis(field_pose.pose.orientation)
        half_length = 0.5 * line_length
        center_x = float(field_pose.pose.position.x)
        center_y = float(field_pose.pose.position.y)

        marker = Marker()
        marker.header.frame_id = self.target_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "vision_tag_ground_line"
        marker.id = tag_id
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = self.line_width_m
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration(self.marker_lifetime_s)
        marker.frame_locked = False
        marker.points = [
            Point(
                x=center_x - direction_x * half_length,
                y=center_y - direction_y * half_length,
                z=self.marker_z_m,
            ),
            Point(
                x=center_x + direction_x * half_length,
                y=center_y + direction_y * half_length,
                z=self.marker_z_m,
            ),
        ]
        return marker

    def build_camera_marker(self, tag_id, camera_pose):
        """在地图中标出本帧真正用于解算的相机光心。"""
        marker = Marker()
        marker.header.frame_id = self.target_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "vision_camera_optical_center"
        marker.id = tag_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(camera_pose.pose.position.x)
        marker.pose.position.y = float(camera_pose.pose.position.y)
        marker.pose.position.z = self.marker_z_m
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.025
        marker.color.r = 0.0
        marker.color.g = 0.85
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration(self.marker_lifetime_s)
        marker.frame_locked = False
        return marker

    def build_camera_to_tag_ray(self, tag_id, camera_pose, field_pose):
        """画出相机光心到二维码中心的二维投影，直接暴露外参是否正确。"""
        marker = Marker()
        marker.header.frame_id = self.target_frame
        marker.header.stamp = rospy.Time.now()
        marker.ns = "vision_camera_to_tag_ray"
        marker.id = tag_id
        marker.type = Marker.LINE_LIST
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.006
        marker.color.r = 1.0
        marker.color.g = 0.75
        marker.color.b = 0.0
        marker.color.a = 0.9
        marker.lifetime = rospy.Duration(self.marker_lifetime_s)
        marker.frame_locked = False
        marker.points = [
            Point(
                x=float(camera_pose.pose.position.x),
                y=float(camera_pose.pose.position.y),
                z=self.marker_z_m,
            ),
            Point(
                x=float(field_pose.pose.position.x),
                y=float(field_pose.pose.position.y),
                z=self.marker_z_m,
            ),
        ]
        return marker

    def detections_callback(self, message):
        markers = MarkerArray()
        seen_ids = set()
        for detection in message.detections:
            tag_id = first_tag_id(detection.id)
            if tag_id is None or tag_id in seen_ids:
                continue
            try:
                field_pose = self.detection_pose(message, detection)
                camera_pose = self.camera_origin_pose(message, detection)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException, ValueError) as error:
                rospy.logwarn_throttle(
                    2.0,
                    "二维码位姿暂时无法变换到 %s：%s",
                    self.target_frame,
                    error,
                )
                continue
            if not all(math.isfinite(value) for value in (
                    field_pose.pose.position.x,
                    field_pose.pose.position.y,
                    field_pose.pose.position.z,
                    camera_pose.pose.position.x,
                    camera_pose.pose.position.y,
                    camera_pose.pose.position.z)):
                rospy.logwarn_throttle(2.0, "二维码 field 位姿包含非有限数")
                continue
            markers.markers.extend([
                self.build_line_marker(tag_id, detection, field_pose),
                self.build_camera_marker(tag_id, camera_pose),
                self.build_camera_to_tag_ray(tag_id, camera_pose, field_pose),
            ])
            seen_ids.add(tag_id)
        self.publisher.publish(markers)


def main():
    rospy.init_node("restaurant_tag_rviz_publisher")
    try:
        RestaurantTagRvizPublisher()
    except (KeyError, TypeError, ValueError) as error:
        rospy.logfatal("二维码 RViz 可视化配置无效：%s", error)
        return 2
    rospy.loginfo("二维码图像框与 field 红线可视化已就绪")
    rospy.spin()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
