#!/usr/bin/env python3
"""A tiny planar Go2 base simulator for learning move_base without hardware."""

import math
import threading

import rospy
import tf
import tf2_ros
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class FakeGo2Base:
    def __init__(self):
        self.cmd_topic = rospy.get_param("~cmd_topic", "/cmd_vel")
        self.odom_topic = rospy.get_param("~odom_topic", "/odom")
        self.odom_frame = rospy.get_param("~odom_frame", "odom")
        self.base_frame = rospy.get_param("~base_frame", "base_footprint")
        self.publish_tf = rospy.get_param("~publish_tf", True)
        self.rate = rospy.get_param("~rate", 50.0)
        self.cmd_timeout = rospy.Duration(rospy.get_param("~cmd_timeout", 0.5))

        self.max_linear_x = abs(rospy.get_param("~max_linear_x", 0.6))
        self.max_linear_y = abs(rospy.get_param("~max_linear_y", 0.3))
        self.max_angular_z = abs(rospy.get_param("~max_angular_z", 1.0))

        self.lock = threading.Lock()
        self.cmd = Twist()
        self.last_cmd_time = rospy.Time(0)
        self.last_step_time = rospy.Time.now()

        self.x = rospy.get_param("~initial_x", 0.0)
        self.y = rospy.get_param("~initial_y", 0.0)
        self.yaw = rospy.get_param("~initial_yaw", 0.0)

        self.odom_pub = rospy.Publisher(self.odom_topic, Odometry, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self.cmd_sub = rospy.Subscriber(self.cmd_topic, Twist, self.cmd_cb, queue_size=1)

        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate), self.timer_cb)
        rospy.loginfo("fake_go2_base listening on %s and publishing %s", self.cmd_topic, self.odom_topic)

    def cmd_cb(self, msg):
        limited = Twist()
        limited.linear.x = max(-self.max_linear_x, min(self.max_linear_x, msg.linear.x))
        limited.linear.y = max(-self.max_linear_y, min(self.max_linear_y, msg.linear.y))
        limited.angular.z = max(-self.max_angular_z, min(self.max_angular_z, msg.angular.z))
        with self.lock:
            self.cmd = limited
            self.last_cmd_time = rospy.Time.now()

    def timer_cb(self, _event):
        now = rospy.Time.now()
        with self.lock:
            cmd = self.cmd
            if now - self.last_cmd_time > self.cmd_timeout:
                cmd = Twist()

            dt = max((now - self.last_step_time).to_sec(), 0.0)
            self.last_step_time = now

            cos_yaw = math.cos(self.yaw)
            sin_yaw = math.sin(self.yaw)
            self.x += (cos_yaw * cmd.linear.x - sin_yaw * cmd.linear.y) * dt
            self.y += (sin_yaw * cmd.linear.x + cos_yaw * cmd.linear.y) * dt
            self.yaw = wrap_angle(self.yaw + cmd.angular.z * dt)

            x, y, yaw = self.x, self.y, self.yaw

        quat = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
        self.publish_odom(now, x, y, quat, cmd)
        if self.publish_tf:
            self.publish_transform(now, x, y, quat)

    def publish_odom(self, stamp, x, y, quat, cmd):
        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.x = quat[0]
        msg.pose.pose.orientation.y = quat[1]
        msg.pose.pose.orientation.z = quat[2]
        msg.pose.pose.orientation.w = quat[3]
        msg.twist.twist = cmd
        msg.pose.covariance[0] = 0.02
        msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.05
        msg.twist.covariance[0] = 0.05
        msg.twist.covariance[7] = 0.05
        msg.twist.covariance[35] = 0.10
        self.odom_pub.publish(msg)

    def publish_transform(self, stamp, x, y, quat):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.odom_frame
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = x
        transform.transform.translation.y = y
        transform.transform.rotation.x = quat[0]
        transform.transform.rotation.y = quat[1]
        transform.transform.rotation.z = quat[2]
        transform.transform.rotation.w = quat[3]
        self.tf_broadcaster.sendTransform(transform)


def main():
    rospy.init_node("fake_go2_base")
    FakeGo2Base()
    rospy.spin()


if __name__ == "__main__":
    main()
