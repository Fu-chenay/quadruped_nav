#!/usr/bin/env python3
"""Limit and watchdog geometry_msgs/Twist commands before they reach Go2."""

import copy
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


def clamp(value, low, high):
    return max(low, min(high, value))


def approach(current, target, max_delta):
    if target > current:
        return min(target, current + max_delta)
    if target < current:
        return max(target, current - max_delta)
    return current


class CmdVelSafetyFilter:
    def __init__(self):
        self.input_topic = rospy.get_param("~input_topic", "/cmd_vel_nav")
        self.output_topic = rospy.get_param("~output_topic", "/cmd_vel")
        self.enable_topic = rospy.get_param("~enable_topic", "/go2_nav/enable")

        self.max_linear_x = abs(rospy.get_param("~max_linear_x", 0.35))
        self.max_reverse_x = abs(rospy.get_param("~max_reverse_x", 0.15))
        self.max_linear_y = abs(rospy.get_param("~max_linear_y", 0.0))
        self.max_angular_z = abs(rospy.get_param("~max_angular_z", 0.6))

        self.max_accel_x = abs(rospy.get_param("~max_accel_x", 0.35))
        self.max_accel_y = abs(rospy.get_param("~max_accel_y", 0.5))
        self.max_accel_z = abs(rospy.get_param("~max_accel_z", 0.6))

        self.deadman_timeout = rospy.Duration(rospy.get_param("~deadman_timeout", 0.5))
        self.publish_rate = rospy.get_param("~publish_rate", 20.0)
        self.require_enable = rospy.get_param("~require_enable", False)
        self.enabled = not self.require_enable

        self.lock = threading.Lock()
        self.target = Twist()
        self.current = Twist()
        self.last_input_time = rospy.Time(0)
        self.last_update_time = rospy.Time.now()

        self.pub = rospy.Publisher(self.output_topic, Twist, queue_size=1)
        self.sub = rospy.Subscriber(self.input_topic, Twist, self.cmd_cb, queue_size=1)
        if self.require_enable:
            self.enable_sub = rospy.Subscriber(self.enable_topic, Bool, self.enable_cb, queue_size=1)

        period = rospy.Duration(1.0 / self.publish_rate)
        self.timer = rospy.Timer(period, self.timer_cb)
        rospy.loginfo("cmd_vel safety filter: %s -> %s", self.input_topic, self.output_topic)

    def enable_cb(self, msg):
        with self.lock:
            self.enabled = msg.data

    def limit_twist(self, msg):
        limited = Twist()
        limited.linear.x = clamp(msg.linear.x, -self.max_reverse_x, self.max_linear_x)
        limited.linear.y = clamp(msg.linear.y, -self.max_linear_y, self.max_linear_y)
        limited.angular.z = clamp(msg.angular.z, -self.max_angular_z, self.max_angular_z)
        return limited

    def cmd_cb(self, msg):
        with self.lock:
            self.target = self.limit_twist(msg)
            self.last_input_time = rospy.Time.now()

    def timer_cb(self, _event):
        now = rospy.Time.now()
        with self.lock:
            target = copy.deepcopy(self.target)
            if (now - self.last_input_time) > self.deadman_timeout or not self.enabled:
                target = Twist()

            dt = max((now - self.last_update_time).to_sec(), 0.0)
            self.last_update_time = now

            self.current.linear.x = approach(
                self.current.linear.x, target.linear.x, self.max_accel_x * dt
            )
            self.current.linear.y = approach(
                self.current.linear.y, target.linear.y, self.max_accel_y * dt
            )
            self.current.angular.z = approach(
                self.current.angular.z, target.angular.z, self.max_accel_z * dt
            )
            output = copy.deepcopy(self.current)

        self.pub.publish(output)


def main():
    rospy.init_node("cmd_vel_safety_filter")
    CmdVelSafetyFilter()
    rospy.spin()


if __name__ == "__main__":
    main()
