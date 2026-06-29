# go2_nav_ros1 系统架构与调参指南

## 一、Python 脚本总览

本项目共有 **6 个 Python 脚本**，按功能分为三类：

```
仿真层                     适配层                     应用层
┌──────────────┐    ┌────────────────────┐    ┌───────────────┐
│fake_go2_base │    │go2_standard_      │    │waypoint_nav   │
│.py           │    │interface.py       │    │.py            │
│  ├─仿真底盘   │    │  ├─话题转发/重映射  │    │  ├─航点巡航   │
│  └─发布/odom │    │  └─frame_id 修正   │    │  └─actionlib  │
│              │    │                    │    │               │
│fake_laser_   │    │cmd_vel_safety_    │    │initial_pose_  │
│scan.py       │    │filter.py           │    │publisher.py  │
│  ├─仿真激光   │    │  ├─速度限幅        │    │  ├─预设初始位姿│
│  └─射线追踪   │    │  └─加速度平滑      │    │  └─批量发布   │
│              │    │                    │    │               │
│              │    │topic_watchdog.py  │    │               │
│              │    │  ├─话题心跳监控    │    │               │
│              │    │  └─超时告警        │    │               │
└──────────────┘    └────────────────────┘    └───────────────┘
```

---

### 1. `fake_go2_base.py` — 仿真底盘

**节点名：** `/fake_go2_base`

**核心功能：** 模拟一个差速机器人底盘的完整运动学模型。

**数据流：**

```
订阅：/cmd_vel  (geometry_msgs/Twist)   ← move_base 发出的速度指令
                                          │
                     ┌────────────────────┘
                     ▼
           ┌─────────────────────┐
           │  运动学积分 (50Hz)   │
           │  x += vx*cos(yaw)*dt│
           │  y += vx*sin(yaw)*dt│
           │  yaw += wz*dt       │
           └─────────┬───────────┘
                     │
          ┌──────────┴──────────┐
          ▼                     ▼
  发布：/odom            发布：/tf
  (nav_msgs/Odometry)   (odom→base_footprint)
```

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~cmd_topic` | `/cmd_vel` | 订阅的速度话题 |
| `~odom_topic` | `/odom` | 发布的里程计话题名 |
| `~odom_frame` | `odom` | 里程计坐标系 ID |
| `~base_frame` | `base_footprint` | 机器人基座坐标系 ID |
| `~publish_tf` | `true` | 是否发布 TF（odom→base_footprint） |
| `~rate` | 50.0 | 控制循环频率（Hz） |
| `~cmd_timeout` | 0.5 | 速度指令超时时间（秒） |
| `~max_linear_x` | 0.6 | 最大前进速度（m/s） |
| `~max_linear_y` | 0.3 | 最大横向速度（m/s） |
| `~max_angular_z` | 1.0 | 最大角速度（rad/s） |
| `~initial_x` | 0.0 | 初始位置 x（m） |
| `~initial_y` | 0.0 | 初始位置 y（m） |
| `~initial_yaw` | 0.0 | 初始朝向（rad） |

**关键实现细节：**

- 使用 `threading.Lock` 保证 `cmd_cb`（回调线程）和 `timer_cb`（定时器线程）间的线程安全
- 50Hz 定时器触发运动学积分
- `cmd_timeout` 机制：超过 0.5 秒未收到新指令则自动停车
- `/odom` 消息中填充协方差矩阵，模拟真实传感器的噪声水平

---

### 2. `fake_laser_scan.py` — 仿真激光雷达

**节点名：** `/fake_laser_scan`

**核心功能：** 对静态地图做射线追踪，模拟 360° 激光雷达数据。

**数据流：**

```
订阅：/map  (nav_msgs/OccupancyGrid)   ← map_server 发布的静态地图
       /tf                              ← 获取 lidar_link 在 map 中的位姿
                                          │
                     ┌────────────────────┘
                     ▼
           ┌─────────────────────┐
           │   Bresenham 射线追踪  │
           │  从 lidar_link 位置   │
           │  向 360° 发射射线     │
           │  与地图障碍物碰撞检测  │
           └─────────┬───────────┘
                     ▼
  发布：/scan  (sensor_msgs/LaserScan)   ← 模拟的激光数据
```

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~frame_id` | `lidar_link` | 激光雷达坐标系 ID |
| `~map_frame` | `map` | 地图坐标系 ID |
| `~rate` | 10.0 | 激光发布频率（Hz） |
| `~angle_min` | `-π` | 扫描起始角度（rad） |
| `~angle_max` | `π` | 扫描结束角度（rad） |
| `~angle_increment` | `π/180` | 角度分辨率（1°/束） |
| `~range_min` | 0.1 | 最小探测距离（m） |
| `~range_max` | 30.0 | 最大探测距离（m） |

**关键实现细节：**

- `raycast()` 函数从机器人位置沿射线方向逐像素步进，遇到地图中 `>65` 的占据像素则返回距离
- 步长 = `resolution * 0.5`，即每半步检测一次
- 未知区域（`<0`）的像素跳过，射线继续前进
- 未接收到 `/map` 或 TF 查找失败时，发布全 `inf` 的安全数据
- 360° 共 361 束激光（`π/180` 增量的精度）

---

### 3. `cmd_vel_safety_filter.py` — 速度安全过滤器

**节点名：** `/cmd_vel_safety_filter`

**核心功能：** 对导航输出的速度指令做限幅和加速度平滑，防止机器人高速撞墙。

**数据流：**

```
订阅：/cmd_vel_nav  (geometry_msgs/Twist)   ← move_base 产生的速度
                    ┌─ 可选：/go2_nav/enable (std_msgs/Bool)
                    │
                    ▼
           ┌────────────────────────────┐
           │  安全过滤器 (20Hz)          │
           │  ① 限幅：max_linear_x 等    │
           │  ② 死开关：超时/使能信号     │
           │  ③ 加速度平滑：梯形逼近      │
           └──────────┬─────────────────┘
                      ▼
  发布：/cmd_vel  (geometry_msgs/Twist)   ← 过滤后的安全速度
```

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~input_topic` | `/cmd_vel_nav` | 输入速度话题 |
| `~output_topic` | `/cmd_vel` | 输出速度话题 |
| `~enable_topic` | `/go2_nav/enable` | 使能开关话题 |
| `~max_linear_x` | 0.45 | 最大前进速度（m/s） |
| `~max_reverse_x` | 0.15 | 最大后退速度（m/s） |
| `~max_linear_y` | 0.0 | 最大横向速度（m/s） |
| `~max_angular_z` | 0.8 | 最大角速度（rad/s） |
| `~max_accel_x` | 0.5 | 最大线加速度（m/s²） |
| `~max_accel_y` | 0.5 | 最大横向加速度（m/s²） |
| `~max_accel_z` | 1.0 | 最大角加速度（rad/s²） |
| `~deadman_timeout` | 0.5 | 死开关超时（秒） |
| `~publish_rate` | 20.0 | 输出频率（Hz） |
| `~require_enable` | `false` | 是否需外部使能信号 |

**关键实现细节：**

- 三层安全机制：**限幅 → 死开关 → 加速度平滑**
- 限幅：`linear.x` 限制在 `[-max_reverse_x, max_linear_x]`
- 加速度平滑：使用 `approach()` 函数做梯形逼近，`delta = max_accel * dt`
- 20Hz 定时器持续发布，确保底盘始终收到指令
- 线程安全：所有共享数据通过 `self.lock` 保护

---

### 4. `go2_standard_interface.py` — Go2 真机接口适配

**节点名：** `/go2_standard_interface`

**核心功能：** 将非标准话题名的真机数据转发为标准话题名，同时修正 frame_id。

**数据流：**

```
真机驱动发布                本节点                   导航包订阅
┌──────────────┐    ┌──────────────┐    ┌──────────────┐
│/scan_raw     │───→│   Relay 转发  │───→│/scan         │
│(LaserScan)   │    │  + frame_id  │    │              │
├──────────────┤    │  修正         │    ├──────────────┤
│/odom_raw     │───→│              │───→│/odom         │
│(Odometry)    │    │              │    │              │
├──────────────┤    │              │    ├──────────────┤
│/cmd_vel      │←───│              │←───│/go2/cmd_vel  │
│(Twist)       │    │              │    │(给真机)       │
└──────────────┘    └──────────────┘    └──────────────┘
```

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~scan_in` | `/scan_raw` | 原始激光话题 |
| `~scan_out` | `/scan` | 标准激光话题 |
| `~odom_in` | `/odom_raw` | 原始里程计话题 |
| `~odom_out` | `/odom` | 标准里程计话题 |
| `~cmd_vel_in` | `/cmd_vel` | 标准速度话题 |
| `~cmd_vel_out` | `/go2/cmd_vel` | 真机速度话题 |
| `~scan_frame` | `""` | 强制激光 frame_id |
| `~odom_frame` | `""` | 强制里程计 frame_id |
| `~base_frame` | `""` | 强制 base frame_id |

---

### 5. `topic_watchdog.py` — 话题心跳监控

**节点名：** `/topic_watchdog`

**核心功能：** 监控关键话题的心跳，超时未收到数据时输出告警。

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~topics` | ["/scan","/odom","/tf","/cmd_vel"] | 监控的话题列表 |
| `~timeout` | 1.0 | 超时阈值（秒） |
| `~report_rate` | 1.0 | 告警报告频率（Hz） |

---

### 6. `waypoint_nav.py` — 航点巡航

**节点名：** `/waypoint_nav`

**核心功能：** 从 YAML 文件读取航点列表，依次发送给 move_base 执行巡航任务。

**数据流：**

```
       ┌────────────────────────┐
       │  waypoints_lab.yaml    │
       │  ┌──────────────────┐  │
       │  │ name: start      │  │
       │  │ x: 1.0  y: 0.0  │  │
       │  │ yaw: 0.0         │  │
       │  ├──────────────────┤  │
       │  │ name: left_side  │  │
       │  │ x: 1.0  y: 1.0  │  │
       │  │ yaw: 1.57        │  │
       │  └──────────────────┘  │
       └───────────┬────────────┘
                   ▼
         ┌─────────────────────┐
         │  waypoint_nav.py    │
         │  ActionLib Client   │
         │  move_base 客户端    │
         └──────────┬──────────┘
                    │  MoveBaseAction
                    ▼
         ┌─────────────────────┐
         │  move_base          │
         │  ActionLib Server   │
         └─────────────────────┘
```

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~waypoint_file` | config/waypoints_lab.yaml | 航点文件路径 |
| `~frame_id` | `map` | 航点所在坐标系 |
| `~move_base_action` | `move_base` | Action 服务器名 |
| `~goal_timeout` | 90.0 | 单个航点超时（秒） |
| `~pause_between_goals` | 1.0 | 航点间暂停（秒） |
| `~loop` | `false` | 是否循环巡航 |
| `~stop_on_failure` | `true` | 失败是否停止 |

**航点 YAML 文件格式 (`config/waypoints_lab.yaml`)：**

```yaml
waypoints:
  - name: start_front
    x: 1.0
    y: 0.0
    yaw: 0.0
  - name: left_side
    x: 1.0
    y: 1.0
    yaw: 1.57
  - name: return
    x: 0.0
    y: 0.0
    yaw: 3.14
```

---

### 7. `initial_pose_publisher.py` — 初始位姿发布器

**节点名：** `/initial_pose_publisher`

**核心功能：** 启动时自动发布 AMCL 初始位姿（无需人工点击 2D Pose Estimate）。

**参数表：**

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `~frame_id` | `map` | 位姿所在坐标系 |
| `~topic` | `/initialpose` | 发布的 AMCL 位姿话题 |
| `~x` | 0.0 | 初始位姿 x（m） |
| `~y` | 0.0 | 初始位姿 y（m） |
| `~yaw` | 0.0 | 初始朝向（rad） |
| `~repeats` | 5 | 重复发布次数 |
| `~rate` | 2.0 | 发布频率 |

---

## 二、系统架构全景图

### 完整节点-话题-数据流图

```
┌─────────────────────────────────────────────────────────────────────┐
│                        终端 1: fake_bringup.launch                   │
│                                                                     │
│  ┌──────────────────┐    ┌──────────────────┐    ┌───────────────┐  │
│  │  fake_go2_base    │    │  fake_laser_scan  │    │map_odom_bridge│  │
│  │  (Python)         │    │  (Python)         │    │(static TF)    │  │
│  │                   │    │                   │    │               │  │
│  │  Sub: /cmd_vel    │    │  Sub: /map        │    │  map → odom   │  │
│  │  Pub: /odom       │    │  Sub: /tf         │    │  (恒等变换)    │  │
│  │  Pub: /tf         │    │  Pub: /scan       │    │               │  │
│  │  (50Hz)           │    │  (10Hz)           │    │               │  │
│  └────────┬──────────┘    └────────┬──────────┘    └───────────────┘  │
│           │                       │                                   │
└───────────┼───────────────────────┼───────────────────────────────────┘
            │                       │
            ▼                       ▼
┌─────────────────────────────────────────────────────────────────────┐
│                        终端 2: navigation.launch                     │
│                                                                     │
│  ┌────────────┐  ┌──────┐  ┌──────────────────┐  ┌───────────────┐  │
│  │map_server  │  │ AMCL │  │   move_base       │  │robot_state_   │  │
│  │            │  │      │  │                   │  │publisher      │  │
│  │Pub: /map   │  │Pub:  │  │ Sub: /scan /map   │  │               │  │
│  │            │  │/amcl │  │ Pub: /cmd_vel_nav  │  │Pub: /tf       │  │
│  │            │  │_pose │  │ Action: move_base  │  │(URDF 关节)    │  │
│  │            │  │/parti│  │                   │  │               │  │
│  │            │  │cleclo│  │ Global Planner:   │  │               │  │
│  │            │  │ud    │  │   Navfn (A*)      │  │  base_link →  │  │
│  │            │  │      │  │ Local Planner:    │  │  lidar_link   │  │
│  │            │  │      │  │   DWA             │  │  imu_link     │  │
│  └─────┬──────┘  └──┬───┘  └────────┬──────────┘  └───────┬───────┘  │
│        │            │               │                      │          │
└────────┼────────────┼───────────────┼──────────────────────┼──────────┘
         │            │               │                      │
         ▼            ▼               ▼                      ▼
┌─────────────────────────────────────────────────────────────────────┐
│                  终端 3: rviz.launch (可视化)                         │
│                                                                     │
│  ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐ ┌────┐         │
│  │Grid│ │Map │ │RF 2│ │TF  │ │LS  │ │PC  │ │GP  │ │LP  │         │
│  └────┘ └────┘ └────┘ └────┘ └────┘ └────┘ └────┘ └────┘         │
│                                                                     │
│  RF: RobotModel     LS: LaserScan     PC: ParticleCloud            │
│  GP: Global Plan    LP: Local Plan                                  │
└─────────────────────────────────────────────────────────────────────┘
```

### 完整 TF 变换树

```
map (静态，map_odom_bridge)
 └─→ odom (动态，fake_go2_base 的 /tf)
      └─→ base_footprint (静态，robot_state_publisher 的 /tf_static)
           └─→ base_link (静态，robot_state_publisher 的 /tf_static)
                ├─→ lidar_link (静态，lidar_link_bridge)
                └─→ imu_link (静态，robot_state_publisher)
```

### 完整话题列表

| 话题 | 类型 | 发布者 | 订阅者 | 说明 |
|------|------|--------|--------|------|
| `/scan` | `sensor_msgs/LaserScan` | `fake_laser_scan` | AMCL, move_base | 激光雷达数据 |
| `/odom` | `nav_msgs/Odometry` | `fake_go2_base` | AMCL, move_base | 里程计 |
| `/tf` | `tf2_msgs/TFMessage` | fake_go2_base, robot_state_publisher | AMCL, move_base, RViz | 动态变换 |
| `/tf_static` | `tf2_msgs/TFMessage` | robot_state_publisher, map_odom_bridge | AMCL, move_base, RViz | 静态变换 |
| `/map` | `nav_msgs/OccupancyGrid` | `map_server` | fake_laser_scan, AMCL, move_base, RViz | 静态地图 |
| `/cmd_vel_nav` | `geometry_msgs/Twist` | `move_base` | `cmd_vel_safety_filter` | 原始导航速度 |
| `/cmd_vel` | `geometry_msgs/Twist` | `cmd_vel_safety_filter` | `fake_go2_base` | 过滤后速度 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | RViz 2D Pose Estimate | AMCL | 初始位姿设定 |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | RViz 2D Nav Goal | `move_base` | 导航目标 |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL | RViz | AMCL 位姿估计 |
| `/particlecloud` | `geometry_msgs/PoseArray` | AMCL | RViz | 定位粒子云 |
| `/move_base/NavfnROS/plan` | `nav_msgs/Path` | move_base | RViz | 全局规划路径 |
| `/move_base/DWAPlannerROS/local_plan` | `nav_msgs/Path` | move_base | RViz | 局部规划路径 |
| `/move_base/goal` | `move_base_msgs/MoveBaseActionGoal` | waypoint_nav | move_base | Action 目标 |

---

## 三、配置参数系统详解

### 目录结构

```
config/
├── costmap_common_params.yaml     # 全局共用 costmap 参数
├── global_costmap_params.yaml     # 全局 costmap 参数
├── local_costmap_params.yaml      # 局部 costmap 参数
├── dwa_local_planner_params.yaml  # DWA 局部规划器参数
├── move_base_params.yaml          # move_base 核心参数
├── amcl_params.yaml               # AMCL 定位参数
├── gmapping_params.yaml           # gmapping 建图参数
├── ekf.yaml                       # 扩展卡尔曼滤波融合参数
└── waypoints_lab.yaml             # 航点定义文件
```

---

## 四、ROS1 导航全套调参秘籍

> 以下参数可在相应 yaml 文件中调整，修改后重启 `navigation.launch` 生效。

### 4.1 速度与运动学参数

**文件：** `config/dwa_local_planner_params.yaml`

| 参数 | 当前值 | 调小效果 | 调大效果 | 实验场景 |
|------|--------|---------|---------|---------|
| `max_vel_x` | 0.45 | 更慢但更安全 | 更快但有冲出地图风险 | 走廊 vs 空旷大厅 |
| `min_vel_x` | 0.0 | — | 越大转弯越少 | 狭窄通道 |
| `max_vel_theta` | 0.8 | 转弯柔和 | 转弯灵敏 | 急弯 vs 缓弯 |
| `min_vel_theta` | 0.05 | 转弯可能中途停滞 | 避免小角度振荡 | 接近目标时 |
| `acc_lim_x` | 0.5 | 加速慢，运动平滑 | 加速快，启停突兀 | 防打滑实验 |
| `acc_lim_theta` | 0.8 | 旋转启动缓慢 | 旋转响应迅速 | 原地调头 |

**推荐实验：**

```bash
# 体验"慢速安全模式"
max_vel_x: 0.2
max_vel_theta: 0.3
acc_lim_x: 0.2

# 体验"快速模式"
max_vel_x: 0.6
max_vel_theta: 1.2
acc_lim_x: 0.8
```

---

### 4.2 目标到达判断

**文件：** `config/dwa_local_planner_params.yaml`

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `xy_goal_tolerance` | 0.25 m | 到达目标点的位置容差 |
| `yaw_goal_tolerance` | 0.40 rad (23°) | 到达目标点的朝向容差 |
| `latch_xy_goal_tolerance` | `true` | 到达后是否锁定位置判断 |

**实验：**

```yaml
# 精准到达（严格）
xy_goal_tolerance: 0.10
yaw_goal_tolerance: 0.10

# 宽松到达（快速）
xy_goal_tolerance: 0.40
yaw_goal_tolerance: 0.60
```

---

### 4.3 DWA 规划器权重

**文件：** `config/dwa_local_planner_params.yaml`

三个核心权重决定机器人行为风格：

```
总代价 = path_distance_bias × 路径跟随代价
       + goal_distance_bias  × 目标趋近代价
       + occdist_scale       × 障碍物避让代价
```

| 参数 | 当前值 | 调小效果 | 调大效果 |
|------|--------|---------|---------|
| `path_distance_bias` | 24.0 | 路径跟随减弱，会抄近路 | 死贴路径，拐弯僵硬 |
| `goal_distance_bias` | 24.0 | 到目标前磨蹭 | 直奔目标，可能忽略路径 |
| `occdist_scale` | 0.5 | 离墙很近才避让 | 离墙很远就绕行 |

**典型组合实验：**

```yaml
# 贴墙走（路径优先）
path_distance_bias: 40.0
goal_distance_bias: 15.0
occdist_scale: 0.3

# 避障优先（安全第一）
path_distance_bias: 15.0
goal_distance_bias: 15.0
occdist_scale: 1.5

# 直奔目标（效率优先）
path_distance_bias: 10.0
goal_distance_bias: 35.0
occdist_scale: 0.5
```

---

### 4.4 模拟参数（DWA 前向预测）

**文件：** `config/dwa_local_planner_params.yaml`

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `sim_time` | 1.5 s | 前向模拟的时间长度 |
| `vx_samples` | 8 | 线速度采样数 |
| `vtheta_samples` | 32 | 角速度采样数 |
| `sim_granularity` | 0.025 m | 模拟轨迹的步长 |

**实验：**

```yaml
# 短视快速响应
sim_time: 0.8
vx_samples: 6
vtheta_samples: 20

# 长视平稳规划
sim_time: 2.5
vx_samples: 12
vtheta_samples: 40
```

> `sim_time` 越长，DWA 越有"远见"，但计算量也越大。

---

### 4.5 Costmap 配置

#### 机器人 footprint

**文件：** `config/costmap_common_params.yaml`

```yaml
footprint: [[0.38, 0.24], [0.38, -0.24], [-0.38, -0.24], [-0.38, 0.24]]
footprint_padding: 0.04
```

- `footprint`：机器人外轮廓的四个顶点坐标 [x, y]（米）
- `footprint_padding`：额外安全边距（米）

**调整方法：** 增大 padding 会让机器人离障碍物更远，减小可以通过更窄的通道。

#### 障碍物层

**文件：** `config/costmap_common_params.yaml`

```yaml
obstacle_layer:
  obstacle_range: 3.0      # 标记障碍物的最大距离（米）
  raytrace_range: 3.5      # 清除障碍物的最大距离（米）
```

| 参数 | 调小 | 调大 |
|------|------|------|
| `obstacle_range` | 只探测近距离障碍 | 能探测远距离障碍 |
| `raytrace_range` | 清除范围小 | 清除范围大 |

> `raytrace_range` 应 ≥ `obstacle_range`，否则障碍物不会被正确清除。

#### 膨胀层

**文件：** `config/costmap_common_params.yaml`

```yaml
inflation_layer:
  inflation_radius: 0.45     # 障碍物膨胀半径（米）
  cost_scaling_factor: 5.0  # 代价衰减因子
```

**实验：**

```yaml
# 大膨胀（远离障碍物，通过性差）
inflation_radius: 0.8
cost_scaling_factor: 3.0

# 小膨胀（贴墙走，通过性好）
inflation_radius: 0.25
cost_scaling_factor: 8.0
```

---

### 4.6 局部 costmap

**文件：** `config/local_costmap_params.yaml`

```yaml
width: 4.0         # 局部地图宽度（米）
height: 4.0        # 局部地图高度（米）
resolution: 0.05   # 分辨率（米/像素）
update_frequency: 10.0   # 更新频率（Hz）
publish_frequency: 5.0   # 发布频率（Hz）
```

| 参数 | 调小 | 调大 |
|------|------|------|
| `update_frequency` | CPU 负载低但对动态障碍物反应慢 | CPU 负载高但反应灵敏 |
| `width` / `height` | 只看近处，转弯急 | 看得远，规划平滑 |

---

### 4.7 Global Planner

**文件：** `config/move_base_params.yaml`

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `planner_frequency` | 1.0 Hz | 全局重规划频率 |
| `controller_frequency` | 10.0 Hz | 局部控制频率 |
| `oscillation_timeout` | 10.0 s | 振荡超时，超时触发恢复行为 |
| `oscillation_distance` | 0.2 m | 振荡检测距离阈值 |
| `recovery_behavior_enabled` | `true` | 是否允许恢复行为 |

**oscillation（振荡）相关参数实验：**

```yaml
# 快速放弃振荡（允许机器人做恢复旋转）
oscillation_timeout: 5.0
oscillation_distance: 0.15

# 容忍振荡（机器人会尝试更久）
oscillation_timeout: 15.0
oscillation_distance: 0.3
```

#### 恢复行为

当 move_base 检测到振荡或规划失败时，依次执行：

```
① 清除局部 costmap 的障碍物层，尝试重规划
② 原地旋转清障，尝试重规划
③ 清除全局 costmap 的障碍物层，尝试重规划
④ 全部失败 → 通知客户端
```

---

### 4.8 AMCL 定位参数

**文件：** `config/amcl_params.yaml`

#### 粒子滤波核心参数

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `min_particles` | 300 | 最小粒子数 |
| `max_particles` | 1500 | 最大粒子数 |
| `kld_err` | 0.05 | KLD 采样误差 |
| `kld_z` | 0.99 | KLD 置信水平 |
| `resample_interval` | 1 | 重采样间隔（每次更新） |

**实验：**

```yaml
# 高精度定位（粒子多，CPU 高）
min_particles: 500
max_particles: 3000
kld_err: 0.01

# 快速定位（粒子少，CPU 低）
min_particles: 100
max_particles: 500
kld_err: 0.10
```

#### 激光模型参数

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `laser_model_type` | `likelihood_field` | 激光模型（likelihood_field / beam） |
| `laser_z_hit` | 0.95 | 命中概率权重 |
| `laser_z_short` | 0.05 | 短测量概率权重 |
| `laser_z_max` | 0.05 | 最大测量概率权重 |
| `laser_z_rand` | 0.05 | 随机测量概率权重 |
| `laser_sigma_hit` | 0.20 | 命中高斯噪声标准差 |

> `laser_z_hit` + `laser_z_short` + `laser_z_max` + `laser_z_rand` ≈ 1.0

**实验：**

```yaml
# 信任激光（定位精确但对激光噪声敏感）
laser_z_hit: 0.98
laser_z_short: 0.01
laser_z_max: 0.005
laser_z_rand: 0.005
laser_sigma_hit: 0.15

# 容忍噪声（定位模糊但稳定）
laser_z_hit: 0.85
laser_z_short: 0.05
laser_z_max: 0.05
laser_z_rand: 0.05
laser_sigma_hit: 0.30
```

#### 里程计模型参数

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `odom_model_type` | `omni` | 里程计模型（omni / diff / diff-corrected） |
| `odom_alpha1` | 0.10 | 旋转-旋转噪声 |
| `odom_alpha2` | 0.10 | 旋转-平移噪声 |
| `odom_alpha3` | 0.15 | 平移-平移噪声 |
| `odom_alpha4` | 0.10 | 平移-旋转噪声 |
| `odom_alpha5` | 0.15 | 平移-平移噪声（仅 omni） |

**实验：**

```yaml
# 信任里程计（粒子收紧）
odom_alpha1: 0.02
odom_alpha2: 0.02
odom_alpha3: 0.02
odom_alpha4: 0.02
odom_alpha5: 0.02

# 不信任里程计（粒子发散）
odom_alpha1: 0.20
odom_alpha2: 0.20
odom_alpha3: 0.30
odom_alpha4: 0.20
odom_alpha5: 0.20
```

---

### 4.9 Gmapping 建图参数

**文件：** `config/gmapping_params.yaml`

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `particles` | 40 | Rao-Blackwellized 粒子数 |
| `linearUpdate` | 0.20 m | 最小位移触发扫描匹配 |
| `angularUpdate` | 0.10 rad | 最小旋转触发扫描匹配 |
| `map_update_interval` | 2.0 s | 地图更新间隔 |
| `maxUrange` | 8.0 m | 激光最大可用距离 |
| `delta` | 0.05 m | 地图分辨率 |

**实验：**

```yaml
# 快速建图（精度低）
particles: 20
linearUpdate: 0.50
angularUpdate: 0.25
delta: 0.10

# 高精度建图（慢）
particles: 80
linearUpdate: 0.10
angularUpdate: 0.05
delta: 0.025
```

---

### 4.10 安全过滤器参数

**文件：** `launch/safety_filter.launch` 中的 `<arg>` 参数

| 参数 | 当前值 | 说明 |
|------|--------|------|
| `max_linear_x` | 0.45 m/s | 最大前进速度 |
| `max_reverse_x` | 0.15 m/s | 最大后退速度 |
| `max_angular_z` | 0.8 rad/s | 最大角速度 |
| `require_enable` | `false` | 是否需外部使能 |

---

## 五、调参策略速查表

### 问题 → 调什么

| 现象 | 要调的参数 | 方向 |
|------|-----------|------|
| 机器人走太慢 | `max_vel_x`, `max_vel_trans` | ↑ |
| 转弯太急 | `max_vel_theta` ↓, `acc_lim_theta` ↓ | ↓ |
| 到目标前振荡 | `yaw_goal_tolerance` ↑, `xy_goal_tolerance` ↑ | ↑ |
| 离墙太近 | `inflation_radius` ↑, `footprint_padding` ↑ | ↑ |
| 离墙太远过不去 | `inflation_radius` ↓, `footprint_padding` ↓ | ↓ |
| 全局路径绕远路 | `goal_distance_bias` ↑, `path_distance_bias` ↓ | 平衡 |
| 甩来甩去不直走 | `path_distance_bias` ↑, `occdist_scale` ↓ | 路径优先 |
| 粒子发散定位不准 | `odom_alpha1~5` ↓, `laser_sigma_hit` ↓ | 信任传感器 |
| 粒子太少定位不稳 | `min_particles` ↑ `max_particles` ↑ | ↑ |
| 一启动就报 "oscillation" | `oscillation_timeout` ↑, `oscillation_distance` ↑ | ↑ |
| 避障太晚 | `obstacle_range` ↑, `occdist_scale` ↑ | ↑ |
| 终点微调不停 | `latch_xy_goal_tolerance: false` | 改为 false |

### 快速调试流程

```
问题现象
    │
    ▼
是速度问题吗？
  ├─ 太快/太慢 → 调 max_vel_x / min_vel_x
  ├─ 转弯太猛 → 调 max_vel_theta / acc_lim_theta
  └─ 其他     → 继续
    │
    ▼
是避障问题吗？
  ├─ 离墙太近 → 调 inflation_radius / footprint_padding
  ├─ 离墙太远 → 调 inflation_radius / footprint_padding
  ├─ 避障太晚 → 调 obstacle_range / occdist_scale
  └─ 其他     → 继续
    │
    ▼
是路径规划问题吗？
  ├─ 路线绕远路 → 调 goal_distance_bias vs path_distance_bias
  ├─ 路线穿墙  → 调 static_layer / 重建地图
  └─ 其他     → 继续
    │
    ▼
是定位问题吗？
  ├─ 粒子发散   → 调 odom_alpha 系（↓信任里程计）
  ├─ 定位跳跃   → 调 laser_sigma_hit / laser_z_hit
  └─ 其他     → 检查 TF 树
```

---

## 六、修改配置后的操作

每次修改 yaml 参数后：

```bash
# 只需要重启 navigation.launch（不需要重启 fake_bringup）
rosnode kill /map_server /amcl /move_base /cmd_vel_safety_filter
roslaunch go2_nav_ros1 navigation.launch
```

修改 Python 脚本后：

```bash
# 需要重新编译
cd /home/heu401/nav_robot_dog
catkin_make

# 重启对应 launch
rosnode kill /fake_go2_base /fake_laser_scan
# 或全部重启
```
