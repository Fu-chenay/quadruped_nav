#!/usr/bin/env python3
"""Send a YAML list of waypoints to move_base."""

import math

import actionlib
import rospy
import tf
import yaml
from actionlib_msgs.msg import GoalStatus
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal


def load_waypoints():
    waypoint_file = rospy.get_param("~waypoint_file", "")
    if waypoint_file:
        with open(waypoint_file, "r", encoding="utf-8") as handle:
            data = yaml.safe_load(handle) or {}
        return data.get("waypoints", data)
    return rospy.get_param("~waypoints", [])


def goal_from_waypoint(waypoint, frame_id):
    goal = MoveBaseGoal()
    goal.target_pose.header.frame_id = waypoint.get("frame_id", frame_id)
    goal.target_pose.header.stamp = rospy.Time.now()
    goal.target_pose.pose.position.x = float(waypoint["x"])
    goal.target_pose.pose.position.y = float(waypoint["y"])
    yaw = float(waypoint.get("yaw", 0.0))
    quat = tf.transformations.quaternion_from_euler(0.0, 0.0, yaw)
    goal.target_pose.pose.orientation.x = quat[0]
    goal.target_pose.pose.orientation.y = quat[1]
    goal.target_pose.pose.orientation.z = quat[2]
    goal.target_pose.pose.orientation.w = quat[3]
    return goal


def main():
    rospy.init_node("waypoint_nav")
    frame_id = rospy.get_param("~frame_id", "map")
    action_name = rospy.get_param("~move_base_action", "move_base")
    timeout = rospy.Duration(rospy.get_param("~goal_timeout", 90.0))
    pause = rospy.Duration(rospy.get_param("~pause_between_goals", 1.0))
    loop = rospy.get_param("~loop", False)
    stop_on_failure = rospy.get_param("~stop_on_failure", True)

    waypoints = load_waypoints()
    if not waypoints:
        raise rospy.ROSException("no waypoints provided")

    client = actionlib.SimpleActionClient(action_name, MoveBaseAction)
    rospy.loginfo("waiting for %s action server", action_name)
    client.wait_for_server()

    while not rospy.is_shutdown():
        for index, waypoint in enumerate(waypoints):
            name = waypoint.get("name", "waypoint_%d" % (index + 1))
            rospy.loginfo("sending goal %s: x=%.2f y=%.2f yaw=%.1f deg",
                          name, waypoint["x"], waypoint["y"],
                          math.degrees(waypoint.get("yaw", 0.0)))
            client.send_goal(goal_from_waypoint(waypoint, frame_id))
            finished = client.wait_for_result(timeout)
            if not finished:
                client.cancel_goal()
                rospy.logwarn("goal %s timed out", name)
                if stop_on_failure:
                    return
            elif client.get_state() != GoalStatus.SUCCEEDED:
                rospy.logwarn("goal %s failed with state %s", name, client.get_state())
                if stop_on_failure:
                    return
            else:
                rospy.loginfo("goal %s reached", name)
            rospy.sleep(pause)
        if not loop:
            return


if __name__ == "__main__":
    main()
