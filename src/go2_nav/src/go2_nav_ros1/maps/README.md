# Maps

`demo_empty.yaml` is only for first-run testing with `fake_go2_base.py`.

For a real indoor lab, create a map with:

```bash
roslaunch go2_nav_ros1 mapping.launch
rosrun teleop_twist_keyboard teleop_twist_keyboard.py cmd_vel:=/cmd_vel_raw
rosrun map_server map_saver -f ~/go2_maps/lab
```

Then start localization and navigation with:

```bash
roslaunch go2_nav_ros1 navigation.launch map_file:=$HOME/go2_maps/lab.yaml
```
