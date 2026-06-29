#!/usr/bin/env python3
"""Republish a Go2 driver into the standard ROS1 navigation topic names."""

import copy

import rospy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


class Relay:
    def __init__(self, msg_type, in_topic, out_topic, callback=None):
        self.in_topic = in_topic
        self.out_topic = out_topic
        self.callback = callback
        self.publisher = None
        self.subscriber = None

        if not in_topic or not out_topic:
            return
        if in_topic == out_topic:
            rospy.loginfo("standard interface: %s already standard; relay skipped", in_topic)
            return

        self.publisher = rospy.Publisher(out_topic, msg_type, queue_size=10)
        self.subscriber = rospy.Subscriber(in_topic, msg_type, self.cb, queue_size=10)
        rospy.loginfo("standard interface relay: %s -> %s", in_topic, out_topic)

    def cb(self, msg):
        out = copy.deepcopy(msg)
        if self.callback:
            out = self.callback(out)
        self.publisher.publish(out)


class Go2StandardInterface:
    def __init__(self):
        self.scan_frame = rospy.get_param("~scan_frame", "")
        self.odom_frame = rospy.get_param("~odom_frame", "")
        self.base_frame = rospy.get_param("~base_frame", "")

        if rospy.get_param("~relay_scan", True):
            Relay(
                LaserScan,
                rospy.get_param("~scan_in", "/scan_raw"),
                rospy.get_param("~scan_out", "/scan"),
                self.fix_scan,
            )

        if rospy.get_param("~relay_odom", True):
            Relay(
                Odometry,
                rospy.get_param("~odom_in", "/odom_raw"),
                rospy.get_param("~odom_out", "/odom"),
                self.fix_odom,
            )

        if rospy.get_param("~relay_cmd_vel", True):
            Relay(
                Twist,
                rospy.get_param("~cmd_vel_in", "/cmd_vel"),
                rospy.get_param("~cmd_vel_out", "/go2/cmd_vel"),
            )

    def fix_scan(self, msg):
        if self.scan_frame:
            msg.header.frame_id = self.scan_frame
        return msg

    def fix_odom(self, msg):
        if self.odom_frame:
            msg.header.frame_id = self.odom_frame
        if self.base_frame:
            msg.child_frame_id = self.base_frame
        return msg


def main():
    rospy.init_node("go2_standard_interface")
    Go2StandardInterface()
    rospy.spin()


if __name__ == "__main__":
    main()
