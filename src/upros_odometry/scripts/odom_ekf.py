#!/usr/bin/env python3
"""把 EKF 位姿桥接为导航使用的 /odom，并拒绝无效或倒退时间戳。"""

import math

import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

class OdomEKF():
    def __init__(self):
        # 初始化融合里程计消息桥节点。
        rospy.init_node('odom_ekf', anonymous=False)

        # 输出 nav_msgs/Odometry，供导航和建图使用。
        self.ekf_pub = rospy.Publisher('output', Odometry, queue_size=5)
        self.current_twist = None
        self.current_twist_stamp = None
        self.wheel_odom_timeout_s = float(rospy.get_param('~wheel_odom_timeout_s', 0.5))
        if not math.isfinite(self.wheel_odom_timeout_s) or not 0.05 <= self.wheel_odom_timeout_s <= 5.0:
            raise ValueError('~wheel_odom_timeout_s must be within [0.05, 5.0] seconds')

        # 立即订阅两路输入；同步等待会掩盖启动故障，而在订阅后再初始化状态
        # 可能覆盖第一条有效轮式里程计消息。
        rospy.Subscriber('input', PoseWithCovarianceStamped, self.pub_ekf_odom, queue_size=5)
        rospy.Subscriber('/wheel_odom', Odometry, self.update_twist, queue_size=5)

        rospy.loginfo("Publishing combined odometry")

    @staticmethod
    def _finite(values):
        return all(math.isfinite(value) for value in values)

    def update_twist(self, msg):
        twist = msg.twist.twist
        if not self._finite((twist.linear.x, twist.linear.y, twist.linear.z,
                             twist.angular.x, twist.angular.y, twist.angular.z)):
            rospy.logwarn_throttle(2.0, "Dropping non-finite wheel odometry twist")
            return
        stamp = msg.header.stamp
        if stamp.is_zero():
            rospy.logwarn_throttle(2.0, "Dropping wheel odometry with a zero timestamp")
            return
        if self.current_twist_stamp is not None and stamp <= self.current_twist_stamp:
            rospy.logwarn_throttle(2.0, "Dropping non-increasing wheel odometry timestamp")
            return
        self.current_twist = msg.twist
        self.current_twist_stamp = stamp

    def pub_ekf_odom(self, msg):
        if self.current_twist is None:
            return
        now = rospy.Time.now()
        age_s = (now - self.current_twist_stamp).to_sec()
        if (not math.isfinite(age_s) or age_s < -0.5 or
                age_s > self.wheel_odom_timeout_s):
            rospy.logwarn_throttle(2.0, "Wheel odometry twist is stale; suppressing /odom")
            return

        pose = msg.pose.pose
        orientation = pose.orientation
        if not self._finite((pose.position.x, pose.position.y, pose.position.z,
                             orientation.x, orientation.y, orientation.z, orientation.w)):
            rospy.logwarn_throttle(2.0, "Dropping non-finite EKF pose")
            return

        odom = Odometry()
        odom.header = msg.header
        odom.header.frame_id = 'odom_combined'
        odom.child_frame_id = 'base_footprint'
        odom.pose = msg.pose
        odom.twist = self.current_twist

        self.ekf_pub.publish(odom)

if __name__ == '__main__':
    try:
        OdomEKF()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    except Exception as e:
        rospy.logerr("Unhandled exception: %s", str(e))
