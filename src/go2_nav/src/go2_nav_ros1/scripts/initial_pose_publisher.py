#!/usr/bin/env python3
"""Publish an initial AMCL pose from parameters."""

import math

import rospy
import tf
from geometry_msgs.msg import PoseWithCovarianceStamped


def main():
    rospy.init_node("initial_pose_publisher")

    frame_id = rospy.get_param("~frame_id", "map")
    topic = rospy.get_param("~topic", "/initialpose")
    x = rospy.get_param("~x", 0.0)
    y = rospy.get_param("~y", 0.0)
    yaw = rospy.get_param("~yaw", 0.0)
    repeats = rospy.get_param("~repeats", 5)
    rate_hz = rospy.get_param("~rate", 2.0)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = frame_id
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    quat = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
    msg.pose.pose.orientation.x = quat[0]
    msg.pose.pose.orientation.y = quat[1]
    msg.pose.pose.orientation.z = quat[2]
    msg.pose.pose.orientation.w = quat[3]
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = math.radians(15.0) ** 2

    pub = rospy.Publisher(topic, PoseWithCovarianceStamped, queue_size=1, latch=True)
    rate = rospy.Rate(rate_hz)
    rospy.sleep(0.5)
    for _ in range(repeats):
        msg.header.stamp = rospy.Time.now()
        pub.publish(msg)
        rate.sleep()
    rospy.loginfo("published initial pose x=%.2f y=%.2f yaw=%.2f rad", x, y, yaw)


if __name__ == "__main__":
    main()
