cmake_minimum_required(VERSION 3.0.2)
project(go2_nav_ros1)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  geometry_msgs
  move_base_msgs
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf
  tf2_ros
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/cmd_vel_safety_filter.py
  scripts/fake_go2_base.py
  scripts/fake_laser_scan.py
  scripts/go2_standard_interface.py
  scripts/initial_pose_publisher.py
  scripts/topic_watchdog.py
  scripts/waypoint_nav.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY
  config
  docs
  launch
  maps
  rviz
  urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
