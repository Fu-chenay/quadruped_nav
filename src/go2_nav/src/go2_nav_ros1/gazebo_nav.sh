#!/bin/bash

echo "Killing all ROS processes..."
pkill -9 -f "roscore\|roslaunch\|rosmaster\|rosout\|rviz\|move_base\|amcl\|map_server\|fake_\|gzserver\|gzclient" 2>/dev/null
sleep 2

export ROS_HOME=/home/fuchenaty/go2_ws/.ros
source /opt/ros/noetic/setup.bash
source /home/fuchenaty/go2_ws/devel/setup.bash

echo "Starting Gazebo world..."
roslaunch go2_nav_ros1 go2_gazebo.launch &
sleep 10

echo "Starting navigation..."
roslaunch go2_nav_ros1 navigation.launch use_robot_description:=false &
sleep 5

echo "Starting rviz..."
roslaunch go2_nav_ros1 rviz.launch

wait
