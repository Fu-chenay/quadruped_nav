# go2_nav_ros1 项目运行完整指南

## 一、项目架构总览

```
                   ┌─────────────────────────────────┐
                   │         RViz 可视化              │
                   │  rviz.launch (go2_nav.rviz)      │
                   │  显示：地图/机器人/激光/粒子/路径  │
                   └──────────┬──────────────────────┘
                              │ 订阅话题
    ┌─────────────────────────┼─────────────────────────┐
    │                         │                         │
    ▼                         ▼                         ▼
┌──────────┐          ┌──────────────┐          ┌──────────┐
│  /scan   │          │    AMCL      │          │ move_base│
│ 激光数据  │          │  定位节点     │          │ 导航规划  │
└────┬─────┘          └──────┬───────┘          └────┬─────┘
     │                       │                       │
     │    ┌──────────────────┴───────────────┐       │
     │    │       TF 变换树                   │       │
     │    │  map → odom → base_footprint     │       │
     │    │         → base_link → lidar_link │       │
     │    └──────────────────────────────────┘       │
     │                                               │
     ▼                                               ▼
┌──────────┐                                   ┌──────────┐
│  /map    │                                   │ /cmd_vel │
│ 静态地图  │                                   │ 速度指令  │
└──────────┘                                   └────┬─────┘
                                                    │
                                                    ▼
                                           ┌──────────────────┐
                                           │  fake_go2_base    │
                                           │  仿真底盘 → /odom │
                                           └──────────────────┘
```

---

## 二、三大 Launch 文件详解

### 1️⃣ `fake_bringup.launch` — 仿真底层

**作用：** 模拟机器人硬件层，提供传感器数据和执行机构接口。

```xml
<launch>
  <!-- 静态 TF：map → odom（确保 RViz 能显示地图） -->
  <node pkg="tf2_ros" type="static_transform_publisher" name="map_odom_bridge"
        args="0 0 0 0 0 0 map odom"/>

  <!-- 仿真底盘：订阅 /cmd_vel，积分计算位置，发布 /odom + TF -->
  <node pkg="go2_nav_ros1" type="fake_go2_base.py" name="fake_go2_base"/>

  <!-- 仿真激光雷达：用地图做射线追踪，发布 /scan -->
  <node pkg="go2_nav_ros1" type="fake_laser_scan.py" name="fake_laser_scan"/>
</launch>
```

**启动后提供的输出：**

| 输出话题/数据 | 说明 |
|-------------|------|
| `/odom` | 里程计（机器人位置 x, y, yaw） |
| `/scan` | 激光雷达数据（360° 障碍物距离） |
| `/tf` | `odom → base_footprint` 动态变换 |
| `/tf_static` | `map → odom` 静态变换 |

---

### 2️⃣ `navigation.launch` — 导航算法栈

**作用：** 加载地图、定位、路径规划，是整套系统的"大脑"。

```xml
<launch>
  <!-- 机器人模型描述 → robot_state_publisher 发布各关节 TF -->
  <include file="robot_description.launch"/>

  <!-- 额外确保 lidar_link 存在 -->
  <node pkg="tf2_ros" type="static_transform_publisher" name="lidar_link_bridge"
        args="0.25 0 0.33 0 0 0 base_link lidar_link"/>

  <!-- 加载 pgm 地图文件 -->
  <node pkg="map_server" type="map_server" name="map_server"/>

  <!-- AMCL 蒙特卡洛定位：用 /scan + /odom + /map 估算机器人位姿 -->
  <node pkg="amcl" type="amcl" name="amcl"/>

  <!-- move_base 导航核心：全局规划 + 局部规划 + 恢复行为 -->
  <node pkg="move_base" type="move_base" name="move_base"/>

  <!-- 安全限速：限制 /cmd_vel_nav → /cmd_vel 的速度 -->
  <node pkg="go2_nav_ros1" type="cmd_vel_safety_filter.py"/>
</launch>
```

**启动后提供的输出：**

| 输出话题/数据 | 说明 |
|-------------|------|
| `/map` | 静态地图（加载自 pgm 文件） |
| `/amcl_pose` | AMCL 定位结果位姿 |
| `/particlecloud` | AMCL 粒子云（绿色箭头） |
| `/move_base/NavfnROS/plan` | 全局路径（绿色线） |
| `/move_base/DWAPlannerROS/local_plan` | 局部路径（蓝色线） |
| `/move_base_simple/goal` | 导航目标点接口（被 2D Nav Goal 使用） |
| `/cmd_vel_nav` → 限速后 → `/cmd_vel` | 最终速度指令 |

**加载的配置文件：**

| 文件 | 作用 |
|------|------|
| `config/costmap_common_params.yaml` | 机器人 footprint、障碍物层、膨胀层参数 |
| `config/global_costmap_params.yaml` | 全局 costmap 参数（静态地图 + 膨胀） |
| `config/local_costmap_params.yaml` | 局部 costmap 参数（滚动窗口 4m×4m） |
| `config/dwa_local_planner_params.yaml` | DWA 速度采样、目标容差等 |
| `config/amcl_params.yaml` | AMCL 粒子数、更新策略 |
| `config/move_base_params.yaml` | 规划频率、恢复行为策略 |

---

### 3️⃣ `rviz.launch` — 可视化界面

**作用：** 启动 RViz 并加载预配置的显示布局。

```xml
<launch>
  <node pkg="rviz" type="rviz" name="rviz"
        args="-d $(find go2_nav_ros1)/rviz/go2_nav.rviz"/>
</launch>
```

**预配置的显示项：**

| 显示项 | 话题 | 颜色 | 说明 |
|--------|------|------|------|
| `Grid` | — | 灰色 | 地面网格 |
| `Map` | `/map` | 黑白 | 静态地图 |
| `RobotModel` | `robot_description` | 灰色 | 机器人 3D 模型 |
| `TF` | `/tf` | 多种 | 坐标系箭头 |
| `LaserScan` | `/scan` | 蓝色 | 激光点云 |
| `ParticleCloud` | `/particlecloud` | 绿色 | AMCL 定位粒子 |
| `Global Plan` | `/move_base/NavfnROS/plan` | 绿色 | 全局规划路径 |
| `Local Plan` | `/move_base/DWAPlannerROS/local_plan` | 蓝色 | 局部规划路径 |

---

## 三、完整启动步骤

### 准备（只需做一次）

```bash
cd /home/heu401/nav_robot_dog
source /opt/ros/noetic/setup.bash
catkin_make
```

### 启动（开 3 个终端，按顺序）

**终端 1 — 仿真底层：**

```bash
export ROS_HOME=/home/heu401/nav_robot_dog/.ros
source /opt/ros/noetic/setup.bash
source ~/nav_robot_dog/devel/setup.bash
roslaunch go2_nav_ros1 fake_bringup.launch
```

> ✅ 完成后：`fake_go2_base` 发布 `/odom`，`fake_laser_scan` 发布 `/scan`

---

**终端 2 — 导航算法栈：**

```bash
export ROS_HOME=/home/heu401/nav_robot_dog/.ros
source /opt/ros/noetic/setup.bash
source ~/nav_robot_dog/devel/setup.bash
roslaunch go2_nav_ros1 navigation.launch
```

> ✅ 完成后：`map_server` 加载地图，`amcl` 定位，`move_base` 开始规划

---

**终端 3 — RViz 可视化：**

```bash
export ROS_HOME=/home/heu401/nav_robot_dog/.ros
source /opt/ros/noetic/setup.bash
source ~/nav_robot_dog/devel/setup.bash
roslaunch go2_nav_ros1 rviz.launch
```

> ✅ 完成后：RViz 显示地图、机器人、激光、粒子

---

### 在 RViz 中的操作

| 步骤 | 操作 | 现象 |
|------|------|------|
| ① 初始化位姿 | 点击 **2D Pose Estimate**（快捷键 P）→ 在地图上点击并拖拽方向 | AMCL 开始发布 `map→odom` TF，绿色粒子云出现并收敛 |
| ② 发导航目标 | 点击 **2D Nav Goal**（快捷键 G）→ 在地图上点击并拖拽方向 | 绿色全局路径出现，底盘运动，沿途避障 |

---

## 四、每个阶段结束后确认的状态

### 启动 fake_bringup 后 🟢

```bash
rosnode list
# 应该看到：
#   /fake_go2_base     (仿真底盘)
#   /fake_laser_scan   (仿真激光)
#   /map_odom_bridge   (map→odom 桥)

rostopic list | grep -E "/(odom|scan|tf)"
# 应该看到：
#   /odom         ← 里程计数据 ✅
#   /scan         ← 激光数据 ✅
#   /tf           ← odom→base_footprint ✅
#   /tf_static    ← map→odom ✅

rostopic echo /odom -n 1   # 应有数值
rostopic echo /scan -n 1   # 应有 ranges 数据
```

### 启动 navigation 后 🟢

```bash
rosnode list
# 新增节点：
#   /robot_state_publisher   (URDF TF 发布)
#   /lidar_link_bridge       (lidar_link 桥)
#   /map_server              (地图加载)
#   /amcl                    (定位)
#   /move_base               (导航)
#   /cmd_vel_safety_filter   (速度限幅)

rostopic list | grep -E "/(map|amcl|particlecloud|cmd_vel)"
# 应该看到：
#   /map           ← 静态地图 ✅
#   /amcl_pose     ← 定位位姿 ✅
#   /particlecloud ← 粒子云 ✅
#   /cmd_vel       ← 速度指令 ✅
```

### 启动 RViz 后 🟢

- 没有 `Unknown frame map` 或 `Frame [lidar_link] does not exist` 等报错
- **Map** 显示加载的室内地图
- **RobotModel** 在设置初始位姿后出现
- **LaserScan** 蓝色激光点 360° 环绕机器人
- **ParticleCloud** 绿色箭头粒子呈现并收敛

---

## 五、接入外部传感器或仿真环境

### 替换原则

当前系统中只有两个"模拟"节点，替换它们即可接入真实传感器或其他仿真：

```
需要替换的部分：
┌────────────────────────────────────────────┐
│  ① fake_go2_base          →  真实底盘驱动   │
│     发布 /odom + TF        或 其他仿真器     │
├────────────────────────────────────────────┤
│  ② fake_laser_scan        →  真实激光驱动   │
│     发布 /scan             或 其他仿真器     │
└────────────────────────────────────────────┘
```

导航栈只依赖 **4 个标准 ROS 话题接口**，不关心数据来源：

| 接口 | 类型 | 由谁发布 |
|------|------|---------|
| `/scan` | `sensor_msgs/LaserScan` | 激光雷达（真实或仿真） |
| `/odom` | `nav_msgs/Odometry` | 里程计（底盘或仿真） |
| `/tf` | `tf2_msgs/TFMessage` | 里程计发布 `odom→base_footprint` |
| `/cmd_vel` | `geometry_msgs/Twist` | move_base 发出，底盘执行 |

**替换方案：关掉 fake 节点，启动你自己的节点，保证发布这 4 个话题即可。**

---

### 场景 A：接入 wpr_simulation 仿真

[wpr_simulation](https://github.com/6-robot/wpr_simulation) 是一个 ROS 仿真包，包含差速底盘、激光雷达等。

#### 步骤

**① 安装 wpr_simulation：**

```bash
sudo apt install ros-noetic-wpr-simulation
```

**② 修改 `fake_bringup.launch`，替换为 wpr_simulation：**

```xml
<launch>
  <!-- 替代 fake_go2_base + fake_laser_scan -->
  <!-- wpr_simulation 的仿真世界（包含底盘 + 激光 + 地图） -->
  <include file="$(find wpr_simulation)/launch/wpr_simulation.launch"/>

  <!-- 仍然需要 map→odom 桥 -->
  <node pkg="tf2_ros" type="static_transform_publisher" name="map_odom_bridge"
        args="0 0 0 0 0 0 map odom"/>
</launch>
```

**③ 检查 wpr_simulation 发布的话题：**

```bash
rostopic list
# 确认有：
#   /scan       ← 激光数据
#   /odom       ← 里程计
#   /tf         ← odom→base_footprint
#   /cmd_vel    ← 速度指令（仿真器自动订阅执行）
```

**④ 检查 TF 树是否匹配：**

```bash
rosrun tf tf_echo map base_footprint
```

导航栈期望的 TF 链：`map → odom → base_footprint → base_link → lidar_link`

如果 wpr_simulation 使用不同的 frame 名称，在 `navigation.launch` 中重映射：

```xml
<arg name="odom_frame" default="odom"/>
<arg name="base_frame" default="base_footprint"/>
```

**⑤ 如果 frame 名称不匹配，用静态 TF 桥接：**

```xml
<!-- 例：wpr_simulation 使用 base_link 作为底盘，但导航期望 base_footprint -->
<node pkg="tf2_ros" type="static_transform_publisher"
      args="0 0 0.20 0 0 0 base_link base_footprint"/>
```

---

### 场景 B：接入真实激光雷达

**① 安装雷达驱动（例：RPLIDAR）：**

```bash
sudo apt install ros-noetic-rplidar-ros
```

**② 修改 `fake_bringup.launch`：**

```xml
<launch>
  <!-- 用真实激光替代 fake_laser_scan -->
  <node pkg="rplidar_ros" type="rplidarNode" name="rplidar_node">
    <param name="serial_port" value="/dev/ttyUSB0"/>
    <remap from="scan" to="/scan"/>
  </node>

  <!-- 真实底盘驱动（发布 /odom + /tf） -->
  <node pkg="go2_nav_ros1" type="fake_go2_base.py" name="fake_go2_base"/>

  <!-- 仍然需要 map→odom 桥 -->
  <node pkg="tf2_ros" type="static_transform_publisher" name="map_odom_bridge"
        args="0 0 0 0 0 0 map odom"/>
</launch>
```

---

### 场景 C：雷达输出点云（非 LaserScan）

如果你的雷达输出 `/points_raw`（点云 `PointCloud2`），需要加一个转换节点：

```xml
<include file="$(find go2_nav_ros1)/launch/cloud_to_scan.launch">
  <arg name="cloud_topic" value="/points_raw"/>
  <arg name="scan_topic" value="/scan"/>
</include>
```

该 launch 会启动 `pointcloud_to_laserscan` 节点，将点云转成标准 `sensor_msgs/LaserScan`。

---

### 场景 D：Go2 真机驱动在 ROS2

如果 Go2 的 Unitree 驱动在 ROS2 中运行：

```
ROS2 端 (unitree_ros2)           ROS1 端 (本导航包)
┌──────────────┐               ┌──────────────────┐
│  /scan       │──ros1_bridge──│  /scan           │
│  /odom       │──ros1_bridge──│  /odom           │
│  /cmd_vel    │──ros1_bridge──│  /cmd_vel        │
│  /tf         │──ros1_bridge──│  /tf             │
└──────────────┘               └──────────────────┘
```

用 `ros1_bridge` 桥接标准消息，**不要直传 Unitree 自定义消息**。

---

### 替换检查清单

| 检查项 | 命令 | 预期 |
|--------|------|------|
| `/scan` 有发布者 | `rostopic info /scan` | 不是 `fake_laser_scan`，而是你的驱动 |
| `/odom` 有发布者 | `rostopic info /odom` | 不是 `fake_go2_base`，而是你的底盘 |
| TF 树完整 | `rosrun tf view_frames` | `map→odom→base_footprint→base_link→lidar_link` |
| frame 名称匹配 | `rosrun tf tf_echo map lidar_link` | 有正常变换 |
| move_base 正常工作 | 在 RViz 中发 2D Nav Goal | 路径规划成功，机器人运动 |
