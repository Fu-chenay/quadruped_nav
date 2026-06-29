#!/usr/bin/env python3
"""Simple ROS topic heartbeat checker for a navigation bringup."""

import threading

import rospy


class TopicWatchdog:
    def __init__(self):
        self.topics = rospy.get_param("~topics", ["/scan", "/odom", "/tf", "/cmd_vel"])
        self.timeout = rospy.Duration(rospy.get_param("~timeout", 1.0))
        self.report_rate = rospy.get_param("~report_rate", 1.0)
        self.lock = threading.Lock()
        self.last_seen = {topic: rospy.Time(0) for topic in self.topics}
        self.subscribers = [
            rospy.Subscriber(topic, rospy.AnyMsg, self.make_cb(topic), queue_size=1)
            for topic in self.topics
        ]
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.report_rate), self.report)

    def make_cb(self, topic):
        def cb(_msg):
            with self.lock:
                self.last_seen[topic] = rospy.Time.now()

        return cb

    def report(self, _event):
        now = rospy.Time.now()
        stale = []
        ok = []
        with self.lock:
            for topic, stamp in self.last_seen.items():
                if stamp == rospy.Time(0) or now - stamp > self.timeout:
                    stale.append(topic)
                else:
                    ok.append(topic)

        if stale:
            rospy.logwarn_throttle(2.0, "missing or stale topics: %s", ", ".join(stale))
        else:
            rospy.loginfo_throttle(5.0, "all watched topics alive: %s", ", ".join(ok))


def main():
    rospy.init_node("topic_watchdog")
    TopicWatchdog()
    rospy.spin()


if __name__ == "__main__":
    main()
