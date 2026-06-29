# Unitree Go2 real-robot notes

This package is intentionally based on standard ROS1 navigation topics:

- `/scan`: `sensor_msgs/LaserScan`
- `/odom`: `nav_msgs/Odometry`
- `/tf`: at least `odom -> base_footprint` and `base_footprint -> base_link`
- `/cmd_vel`: `geometry_msgs/Twist`

Go2's official high-level ecosystem is commonly ROS2/DDS based. For a ROS1 Noetic course, keep the navigation stack in ROS1 and bridge only standard message topics. If the Go2-side driver publishes custom Unitree messages, write the custom conversion on the ROS2 or vendor-driver side, then expose the four standard topics above.

Recommended first real-robot checklist:

1. Put Go2 in a stable walking or stand mode supported by your driver.
2. Keep the robot lifted or on a stand for the first `/cmd_vel` test.
3. Verify `rostopic echo /odom`, `rostopic hz /scan`, and `rosrun tf tf_echo odom base_footprint`.
4. Run `roslaunch go2_nav_ros1 safety_filter.launch input_topic:=/cmd_vel_raw output_topic:=/cmd_vel`.
5. Send tiny commands first: `rostopic pub -r 5 /cmd_vel_raw geometry_msgs/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'`.
6. Stop with `Ctrl-C`, then verify `/cmd_vel` becomes zero within 0.5 s.

If your LiDAR publishes a point cloud instead of a 2D scan, start:

```bash
roslaunch go2_nav_ros1 cloud_to_scan.launch cloud_topic:=/points_raw scan_topic:=/scan
```

Tune `min_height` and `max_height` so the projected scan sees walls and furniture legs but ignores the floor.
