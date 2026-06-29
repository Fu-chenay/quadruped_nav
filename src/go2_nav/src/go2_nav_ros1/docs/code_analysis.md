# go2_nav_ros1 核心算法分析：自研代码 vs 系统调用

## 一、总览：哪些是自己写的，哪些是系统自带的

```
项目代码 (go2_nav_ros1)
│
├── 自研代码 (7 个 Python 脚本 + 9 个配置文件 + 3 个 launch + 1 个 xacro + 1 个 rviz)
│   ├── scripts/*.py         → Python 节点，本项目自主研发
│   ├── config/*.yaml        → 参数配置文件，本项目编写
│   ├── launch/*.launch      → 启动文件，本项目组织
│   ├── urdf/*.urdf.xacro    → 机器人模型，本项目定义
│   ├── rviz/go2_nav.rviz    → RViz 显示配置，本项目设置
│   └── maps/*.pgm/.yaml     → 地图文件，用户提供
│
└── 系统依赖 (通过 apt install ros-noetic-xxx 安装)
    ├── move_base            → C++ 二进制 → 导航核心调度
    ├── amcl                 → C++ 二进制 → 蒙特卡洛定位
    ├── map_server           → C++ 二进制 → 地图服务
    ├── navfn                → C++ 共享库(.so) → 全局规划器 (插件)
    ├── dwa_local_planner    → C++ 共享库(.so) → 局部规划器 (插件)
    ├── costmap_2d           → C++ 共享库(.so) → 代价地图 (插件)
    ├── robot_state_publisher → C++ 二进制 → URDF 关节 TF 发布
    ├── tf2_ros              → C++/Python 库 → 坐标变换
    ├── xacro                → Python 工具 → URDF 宏处理器
    └── slam_gmapping        → C++ 二进制 → 建图 (可选)
```

### 代码量对比

| 类别 | 文件数 | 语言 | 行数约 |
|------|--------|------|--------|
| 自研 Python | 7 个脚本 | Python 3 | ~550 行 |
| 自研 launch/config | 16 个文件 | XML/YAML | ~280 行 |
| 系统核心算法 | 6 个包 | C++ | >100,000 行 |
| 系统工具 | 4 个包 | C++/Python | >50,000 行 |

> **本项目自研约 800 行代码，复用了超过 15 万行 ROS 系统库代码。**

---

## 二、哪些是自研代码

### 2.1 完整自研清单

| 文件 | 类型 | 行数 | 语言 | 功能概要 |
|------|------|------|------|---------|
| `scripts/fake_go2_base.py` | ROS 节点 (Python) | 120 | Python 3 | 仿真底盘运动学 |
| `scripts/fake_laser_scan.py` | ROS 节点 (Python) | 131 | Python 3 | 仿真激光射线追踪 |
| `scripts/cmd_vel_safety_filter.py` | ROS 节点 (Python) | 100 | Python 3 | 速度限幅安全过滤器 |
| `scripts/go2_standard_interface.py` | ROS 节点 (Python) | 80 | Python 3 | 真机话题适配转发 |
| `scripts/topic_watchdog.py` | ROS 节点 (Python) | 53 | Python 3 | 话题心跳监控 |
| `scripts/waypoint_nav.py` | ROS 节点 (Python) | 80 | Python 3 | 航点巡航 ActionLib 客户端 |
| `scripts/initial_pose_publisher.py` | ROS 节点 (Python) | 46 | Python 3 | 初始位姿自动发布 |
| `urdf/go2_nav_base.urdf.xacro` | 机器人描述 | 64 | Xacro | Go2 机器人 3D 模型定义 |
| `config/*.yaml` (9个) | 配置文件 | ~180 | YAML | 导航参数配置 |
| `launch/*.launch` (12个) | 启动文件 | ~150 | XML | 节点组织编排 |

### 2.2 自研代码的核心算法

#### `fake_go2_base.py` — 运动学积分（自己实现）

```python
# 核心：差速底盘运动学模型
# 每次接收到 /cmd_vel，进行运动学积分：
#   x += (vx * cos(yaw) - vy * sin(yaw)) * dt
#   y += (vx * sin(yaw) + vy * cos(yaw)) * dt
#   yaw += wz * dt
#
# 然后发布：
#   /odom (nav_msgs/Odometry)  — 位置 + 速度 + 协方差
#   /tf   (odom → base_footprint)
```

#### `fake_laser_scan.py` — 射线追踪（自己实现）

```python
# 核心：对静态地图做 Bresenham 式逐像素碰撞检测
# 1. 订阅 /map (OccupancyGrid) 获取栅格地图
# 2. 通过 TF 获取 lidar_link 在 map 中的位姿
# 3. 对 360° 每个方向发射射线：
#     从机器人位置开始，沿射线方向每次步进 0.5 像素
#     检测所在像素的地图占用值
#     如果 > 65（表示有障碍物），返回该距离
# 4. 发布 /scan (sensor_msgs/LaserScan)
```

#### `cmd_vel_safety_filter.py` — 速度过滤（自己实现）

```python
# 三层安全机制：
# ① 限幅：clamp() — 将速度限制在安全范围内
# ② 死开关：超时未收到指令 → 自动停车
# ③ 加速度平滑：approach() — 梯形速度逼近
#   current = approach(current, target, max_accel * dt)
```

---

## 三、哪些是系统自带的

### 3.1 系统自带包完整清单

| 包名 | 安装来源 | 二进制形式 | 功能 |
|------|---------|-----------|------|
| `move_base` | `ros-noetic-navigation` | `lib/move_base/move_base` (ELF 可执行文件) | 导航行为调度器 |
| `amcl` | `ros-noetic-amcl` | `lib/amcl/amcl` (ELF 可执行文件) | 自适应蒙特卡洛定位 |
| `map_server` | `ros-noetic-map-server` | `lib/map_server/map_server` (ELF 可执行文件) | 地图加载与保存 |
| `navfn` | `ros-noetic-navfn` | `lib/libnavfn.so` (共享库插件) | A* 全局路径规划 |
| `dwa_local_planner` | `ros-noetic-dwa-local-planner` | `lib/libdwa_local_planner.so` (共享库插件) | DWA 局部路径规划 |
| `costmap_2d` | `ros-noetic-navigation` | `lib/libcostmap_2d.so` (共享库插件) | 代价地图（含 StaticLayer / ObstacleLayer / InflationLayer） |
| `global_planner` | `ros-noetic-navfn` | `lib/libglobal_planner.so` (共享库插件) | 备选全局规划器 |
| `base_local_planner` | `ros-noetic-navigation` | `lib/libtrajectory_planner_ros.so` (共享库插件) | 备选局部规划器 |
| `robot_state_publisher` | `ros-noetic-robot-state-publisher` | `lib/robot_state_publisher/robot_state_publisher` (ELF 可执行文件) | URDF 关节状态发布 |
| `tf2_ros` | `ros-noetic-tf2-ros` | C++ 库 + Python 工具 | 坐标变换框架 |
| `xacro` | `ros-noetic-xacro` | Python 工具 (`/usr/bin/xacro`) | URDF 宏处理器 |

---

## 四、系统自带的为什么可以直接用

### 4.1 答案：通过 "apt install 二进制包" 安装的预编译代码

```bash
# 安装命令
sudo apt install ros-noetic-navigation \
                 ros-noetic-amcl \
                 ros-noetic-navfn \
                 ros-noetic-dwa-local-planner
```

**安装后系统中有三类产物：**

| 类型 | 路径 | 示例 | 说明 |
|------|------|------|------|
| **ELF 可执行文件** | `/opt/ros/noetic/lib/<pkg>/` | `/opt/ros/noetic/lib/move_base/move_base` | C++ 编译成的机器码，可直接运行 |
| **共享库 (.so)** | `/opt/ros/noetic/lib/` | `/opt/ros/noetic/lib/libnavfn.so` | C++ 编译成的动态链接库，按需加载 |
| **头文件 (.h)** | `/opt/ros/noetic/include/` | `/opt/ros/noetic/include/amcl/pf/pf.h` | 可供二次开发的 C++ API 声明 |

**文件类型验证：**

```bash
$ file /opt/ros/noetic/lib/move_base/move_base
ELF 64-bit LSB shared object, x86-64, dynamically linked, stripped

$ file /opt/ros/noetic/lib/libdwa_local_planner.so
ELF 64-bit LSB shared object, x86-64, dynamically linked, stripped
```

> 结论：这些是 **预编译好的二进制文件**，不是 Python 脚本，不是源代码，也不是需要编译的中间代码。

### 4.2 为什么不提供源码也能用

因为 ROS 采用了 **二进制分发** 策略：

```
开发者 (ROS 社区)
    │ 编写 C++ 源代码 (如 move_base.cpp, amcl.cpp)
    │
    ▼
编译为机器码
    │ g++ move_base.cpp -o move_base (ELF 格式)
    │ g++ -fPIC -shared navfn.cpp -o libnavfn.so (共享库)
    │
    ▼
打包为 .deb (Debian 包)
    │ ros-noetic-navigation_1.17.3-1_amd64.deb
    │
    ▼
apt install 安装
    │ 解压到 /opt/ros/noetic/lib/ /opt/ros/noetic/share/
    │
    ▼
用户使用
    可执行文件 + .so 库 + .h 头文件 + .xml 描述文件
```

**ELF 二进制文件的特点是：**
- 包含了所有编译后的 CPU 指令
- 操作系统可以**直接加载执行**，不需要编译器
- 只跟 CPU 架构有关（x86-64），跟编程语言无关
- `.so` 共享库可以被多个程序共享内存加载

### 4.3 源码在哪

如果需要查看或修改源码：

```bash
# 方法 1：GitHub 直接查看
# move_base: https://github.com/ros-planning/navigation/tree/noetic-devel/move_base
# amcl:      https://github.com/ros-planning/navigation/tree/noetic-devel/amcl
# navfn:     https://github.com/ros-planning/navigation/tree/noetic-devel/navfn

# 方法 2：apt 只安装了头文件（用于编译）
ls /opt/ros/noetic/include/move_base/   # .h 头文件（C++ API 声明）
ls /opt/ros/noetic/include/amcl/        # .h 头文件

# 方法 3：apt source 获取完整源码
apt source ros-noetic-move-base         # 下载 .dsc + .tar.gz 源码包
```

---

## 五、系统自带节点是怎么调用的

### 5.1 调用形式：ROS Launch + XML `<node>` 标签

在 [navigation.launch](file:///home/heu401/nav_robot_dog/src/go2_nav_ros1/launch/navigation.launch) 中：

```xml
<!-- 方式 1：直接调二进制可执行文件 -->
<node pkg="move_base" type="move_base" name="move_base" output="screen">
  <!--
    ROS 在启动时执行：
    /opt/ros/noetic/lib/move_base/move_base
    等价于在终端运行：
    rosrun move_base move_base
  -->
</node>

<node pkg="map_server" type="map_server" name="map_server"
      args="$(arg map_file)" output="screen"/>
<!--
  执行：
  /opt/ros/noetic/lib/map_server/map_server map.yaml
-->

<node pkg="amcl" type="amcl" name="amcl" output="screen"/>
<!--
  执行：
  /opt/ros/noetic/lib/amcl/amcl
-->
```

**launch 文件的本质：** 一个 XML 格式的进程管理器，调用 `roslaunch` 命令后，系统会：

```
roslaunch 解析 XML
    │
    ├─→ 为每个 <node> fork 一个子进程
    ├─→ 执行 /opt/ros/noetic/lib/<pkg>/<type> 可执行文件
    ├─→ 加载 <rosparam> 配置文件到 ROS 参数服务器
    ├─→ 建立节点间的 Topic 连接
    └─→ 监控节点的存活状态（如果挂了自动重启）
```

### 5.2 调用链：从 launch 到进程到内存

```
roslaunch go2_nav_ros1 navigation.launch
    │
    ▼
roslaunch 解析 XML，创建以下进程：
    │
    ├─ process[map_server]:    fork + exec("/opt/ros/noetic/lib/map_server/map_server")
    │     ↓ 内存中加载
    │     map_server 读取 map.pgm → 发布 /map 话题
    │
    ├─ process[amcl]:          fork + exec("/opt/ros/noetic/lib/amcl/amcl")
    │     ↓ 内存中加载
    │     amcl 订阅 /scan /odom /map /initialpose → 发布 /amcl_pose /particlecloud /tf(map→odom)
    │
    ├─ process[move_base]:     fork + exec("/opt/ros/noetic/lib/move_base/move_base")
    │     ↓ 内存中加载
    │     move_base 启动后：
    │       ① 读取参数（全局/局部规划器选型）
    │       ② 通过 pluginlib 动态加载 .so 共享库：
    │           dlopen("libnavfn.so")      → NavfnROS 全局规划器
    │           dlopen("libdwa_local_planner.so") → DWAPlannerROS 局部规划器
    │           dlopen("libcostmap_2d.so") → costmap_2d::StaticLayer / ObstacleLayer / InflationLayer
    │       ③ 启动 ActionLib 服务器（接收航点目标）
    │       ④ 开始规划循环：全局规划 → 局部规划 → 发布 /cmd_vel_nav
    │
    └─ process[cmd_vel_safety_filter]:  exec("cmd_vel_safety_filter.py")
          ↓ 内存中加载
          Python 解释器执行 .py 脚本
```

---

## 六、Plugin 插件机制详解

### 6.1 什么是 ROS Plugin

ROS Plugin 是一种 **运行时动态加载** 的机制，允许 move_base 在**不修改代码**的情况下，切换不同的规划算法。

```
类比：就像电脑的 USB 接口
      ┌────────┐
      │ 电脑    │  ← move_base
      │ USB 口  │  ← pluginlib 接口
      ├────────┤
      │ 鼠标    │  ← Navfn (全局规划器)
      │ 键盘    │  ← DWA (局部规划器)
      │ 硬盘    │  ← GlobalPlanner (备选)
      └────────┘
```

### 6.2 插件系统架构

```
move_base 进程
    │
    ├─ nav_core::BaseGlobalPlanner 接口 (C++ 抽象类)
    │     │
    │     ├─ 实际加载：navfn::NavfnROS (来自 libnavfn.so)
    │     │     │
    │     │     └─ 注册文件：/opt/ros/noetic/share/navfn/bgp_plugin.xml
    │     │           <class name="navfn/NavfnROS"
    │     │                  type="navfn::NavfnROS"
    │     │                  base_class_type="nav_core::BaseGlobalPlanner"/>
    │     │
    │     └─ 备选：global_planner::GlobalPlanner (来自 libglobal_planner.so)
    │
    ├─ nav_core::BaseLocalPlanner 接口 (C++ 抽象类)
    │     │
    │     ├─ 实际加载：dwa_local_planner::DWAPlannerROS (来自 libdwa_local_planner.so)
    │     │     │
    │     │     └─ 注册文件：blp_plugin.xml
    │     │
    │     └─ 备选：base_local_planner::TrajectoryPlannerROS (来自 Trajectory Rollout)
    │
    └─ costmap_2d::Layer 接口 (C++ 抽象类)
          │
          ├─ costmap_2d::StaticLayer     → 加载静态地图
          ├─ costmap_2d::ObstacleLayer   → 激光障碍物检测
          └─ costmap_2d::InflationLayer  → 障碍物膨胀
```

### 6.3 加载流程（运行时）

```cpp
// move_base 启动时执行以下伪代码：

// 1. 从参数服务器读取规划器选型
std::string global_planner = "navfn/NavfnROS";      // move_base_params.yaml 配置
std::string local_planner  = "dwa_local_planner/DWAPlannerROS";

// 2. pluginlib 类加载器
pluginlib::ClassLoader<nav_core::BaseGlobalPlanner> gp_loader("nav_core", "BaseGlobalPlanner");
pluginlib::ClassLoader<nav_core::BaseLocalPlanner>  lp_loader("nav_core", "BaseLocalPlanner");

// 3. 运行时动态加载 .so 共享库
//    相当于执行 dlopen("libnavfn.so") 和 dlsym()
boost::shared_ptr<nav_core::BaseGlobalPlanner> gp = gp_loader.createInstance(global_planner);
boost::shared_ptr<nav_core::BaseLocalPlanner>  lp = lp_loader.createInstance(local_planner);

// 4. 调用纯虚函数接口（多态）
gp->initialize("NavfnROS", &tf, &global_costmap);   // 初始化全局规划器
lp->initialize("DWAPlannerROS", &tf, &local_costmap); // 初始化局部规划器

// 5. 规划循环中调用
gp->makePlan(start, goal, plan);    // 调用 NavfnROS::makePlan() → A* 算法
lp->computeVelocityCommands(cmd);   // 调用 DWAPlannerROS::computeVelocityCommands() → DWA 算法
```

### 6.4 插件机制示意图

```
磁盘 (.so 文件)                   内存 (进程地址空间)
┌──────────────┐               ┌──────────────────┐
│ libnavfn.so  │──dlopen()──→  │ NavfnROS 代码段   │
│ (C++ 机器码)  │               │ A* 算法实例       │
└──────────────┘               └──────────────────┘
                                    ↑ 继承/实现
┌──────────────┐               ┌──────────────────┐
│ libdwa_local_│──dlopen()──→  │ DWAPlannerROS     │
│ planner.so   │               │ DWA 算法实例       │
└──────────────┘               └──────────────────┘
                                    ↑ 继承/实现
┌──────────────┐               ┌──────────────────┐
│ libcostmap_  │──dlopen()──→  │ StaticLayer       │
│ 2d.so        │               │ ObstacleLayer     │
└──────────────┘               │ InflationLayer    │
                               └──────────────────┘
```

---

## 七、系统自带的核心算法详解

### 7.1 AMCL — 自适应蒙特卡洛定位

**安装位置：** `/opt/ros/noetic/lib/amcl/amcl`

**核心算法：** 粒子滤波（Particle Filter / KLD-Sampling）

```
输入：/scan (激光) + /odom (里程计) + /map (静态地图) + /initialpose (初始位姿)
                    │
                    ▼
         ┌─────────────────────┐
         │  ① 初始化粒子群       │  初始：300~1500 个粒子均匀散布
         │  ② 运动模型预测       │  用里程计更新每个粒子的位姿（加入噪声）
         │  ③ 激光观测更新       │  每个粒子计算与激光扫描的匹配度 → 权重
         │  ④ 重采样            │  KLD 自适应：高权重粒子被复制，低权重被淘汰
         │  ⑤ 位姿估计          │  所有粒子的加权平均 → /amcl_pose
         └─────────┬───────────┘
                    │
           输出：/amcl_pose + /particlecloud + /tf(map→odom)
```

**内部库：**
```bash
/opt/ros/noetic/lib/
├── libamcl_map.so          # 地图模型
├── libamcl_pf.so           # 粒子滤波器核心
└── libamcl_sensors.so      # 激光/里程计传感器模型
```

### 7.2 Navfn — A* 全局路径规划

**安装位置：** `/opt/ros/noetic/lib/libnavfn.so`

**核心算法：** A* 搜索 + 势场导航函数

```
输入：全局 costmap + 起点 + 终点
                    │
                    ▼
         ┌─────────────────────┐
         │  ① 将 costmap 转换为  │
         │     2D 代价栅格       │  障碍物区域 = 高代价，空地 = 低代价
         │  ② A* 搜索最优路径    │  f(n) = g(n) + h(n)
         │     - g(n): 起点到 n  │  曼哈顿距离/欧几里得距离
         │     - h(n): n 到终点  │  启发式搜索
         │  ③ 路径平滑           │  去除锯齿，连接成平滑路径
         └─────────┬───────────┘
                    │
           输出：/move_base/NavfnROS/plan (nav_msgs/Path)
```

### 7.3 DWA Local Planner — 动态窗口法

**安装位置：** `/opt/ros/noetic/lib/libdwa_local_planner.so`

**核心算法：** 动态窗口法（Dynamic Window Approach）

```
输入：全局路径 + 局部 costmap + 机器人当前速度
                    │
                    ▼
         ┌─────────────────────────────────────┐
         │  ① 速度采样                         │
         │     在 (vx, vy, wz) 空间中均匀采样    │  8 × 1 × 32 = 256 组速度
         │     只保留可达速度（受加速度限制）       │  动态窗口
         │  ② 前向模拟                          │
         │     对每组速度模拟 1.5 秒的运动轨迹     │  sim_time
         │  ③ 代价评估                          │
         │     - 路径跟随代价 (path_distance)     │  权重 24.0
         │     - 目标趋近代价 (goal_distance)      │  权重 24.0
         │     - 障碍物避让代价 (occdist)          │  权重 0.5
         │  ④ 选最优                            │
         │     选择总代价最小的速度指令             │
         └─────────┬───────────────────────────┘
                    │
           输出：/cmd_vel_nav (geometry_msgs/Twist)
```

**DWA 代价函数公式：**

```
总代价 = path_distance_bias × 路径跟随代价
       + goal_distance_bias  × 目标趋近代价
       + occdist_scale       × 障碍物避让代价

路径跟随代价 = 模拟轨迹与全局路径的最大偏差距离
目标趋近代价 = 模拟轨迹终点到目标点的距离
障碍物避让代价 = 模拟轨迹上距离最近障碍物的距离 (越近代价越高)
```

### 7.4 Costmap 2D — 代价地图

**安装位置：** `/opt/ros/noetic/lib/libcostmap_2d.so`

**核心功能：** 将地图 + 传感器数据 → 带代价的栅格地图

```
三个图层叠加：

 ① StaticLayer (静态地图层)
    读取 /map → 已知障碍物

 ② ObstacleLayer (障碍物层)
    订阅 /scan → 激光检测到的动态障碍物
    marking: 在有障碍物的地方标记为占据
    clearing: 在激光穿过的区域清除障碍物

 ③ InflationLayer (膨胀层)
    对每个障碍物向外膨胀 inflation_radius 米
    从内到外代价递减（指数衰减）
    cost_scaling_factor 控制衰减速度

    代价编码：
    0      ← 自由空间
    1~97   ← 膨胀区域（越靠近障碍物越高）
    98~125 ← 内切圆区域（机器人不可通行）
    255    ← 占据（障碍物本体）
```

---

## 八、move_base 启动一整套导航流程

### 8.1 move_base 的定位

**move_base 本身不是规划器，不是定位器，不是地图。它是一个调度中心。**

```
                    ┌──────────────┐
                    │  move_base    │
                    │  (调度器)      │
                    └──────┬───────┘
          ┌────────────────┼────────────────┐
          ▼                ▼                ▼
   ┌────────────┐   ┌────────────┐   ┌────────────┐
   │ Global     │   │ Local      │   │ Costmap    │
   │ Planner    │   │ Planner    │   │ Layers     │
   │ (Navfn A*) │   │ (DWA)      │   │ (Static/   │
   │            │   │            │   │  Obstacle/ │
   │            │   │            │   │  Inflation)│
   └────────────┘   └────────────┘   └────────────┘
```

### 8.2 一次完整导航的执行流程

```
① 用户在 RViz 中点击 "2D Nav Goal"
    │
    ▼
② move_base 接收到 Action Goal (PoseStamped)
    │
    ▼
③ move_base 调用 Global Planner（Navfn）
    ├─ 从 /map 获取全局 costmap
    ├─ 从 AMCL 获取当前位姿（map→base_footprint TF）
    ├─ A* 搜索从起点到终点的最优路径
    └─ 发布 /move_base/NavfnROS/plan (绿色路径线)
    │
    ▼
④ move_base 将全局路径传给 Local Planner（DWA）
    ├─ 从 /scan 获取局部 costmap（滚动窗口 4m×4m）
    ├─ 速度采样：8(vx) × 32(wz) = 256 组候选速度
    ├─ 前向模拟每组速度 1.5 秒
    ├─ 在每组轨迹上计算代价
    ├─ 选择总代价最小的速度
    └─ 发布 /cmd_vel_nav
    │
    ▼
⑤ cmd_vel_safety_filter 限幅 + 平滑
    └─ 发布 /cmd_vel
    │
    ▼
⑥ fake_go2_base (仿真底盘) 执行
    ├─ 运动学积分：更新位置 (x, y, yaw)
    └─ 发布 /odom + /tf(odom→base_footprint)
    │
    ▼
⑦ 循环 ②~⑥ (move_base 控制循环 10Hz)
    ├─ 每一步检查障碍物（如果路径被堵，重新全局规划）
    ├─ 每一步更新局部规划（平滑跟踪全局路径）
    └─ 直到机器人到达目标点容差范围内
    │
    ▼
⑧ move_base 返回 SUCCESS → RViz 显示"到达"
```

---

## 九、决策树：哪些需要自己写，哪些不用

### 9.1 无需自己写的（系统已提供）

| 功能 | 系统包 | 原因 |
|------|--------|------|
| 路径规划 A* | navfn | 标准全局规划算法，学术界通用 |
| 动态窗口法 | dwa_local_planner | 标准局部规划算法 |
| 蒙特卡洛定位 | amcl | 标准定位算法，ROS 黄金标准 |
| 代价地图 | costmap_2d | 鲁棒且可配置 |
| 地图加载 | map_server | 标准地图 I/O |
| 坐标变换 | tf2_ros | 核心通信框架 |
| URDF 发布 | robot_state_publisher | 标准 TF 发布工具 |

### 9.2 需要自己写的（本项目示例）

| 功能 | 本项目的实现 | 为什么需要写 |
|------|-------------|-------------|
| 底盘仿真 | fake_go2_base.py | 没有真机时模拟运动学 |
| 激光仿真 | fake_laser_scan.py | 没有真激光时用地图模拟 |
| 速度安全过滤 | cmd_vel_safety_filter.py | 真机安全需求的定制逻辑 |
| 话题适配 | go2_standard_interface.py | 连接非标准话题名的驱动 |
| 航点巡航 | waypoint_nav.py | 应用层业务逻辑 |
| 初始位姿预设 | initial_pose_publisher.py | 自动化测试场景 |
| 心跳监控 | topic_watchdog.py | 系统诊断需求 |
| 机器人 URDF | go2_nav_base.urdf.xacro | Go2 机器人几何模型 |
| 参数配置 | config/*.yaml | 针对本实验环境的调参 |

### 9.3 核心原则

```
需要自己写的情况
    │
    ├─ 硬件驱动：不同品牌的传感器/底盘驱动不同
    │    例：RPLIDAR 驱动 vs 思岚激光驱动 vs 镭神驱动
    │
    ├─ 应用逻辑：用户的上层需求各不相同
    │    例：航点巡航、多目标调度、巡检路线
    │
    ├─ 安全策略：不同机器人的安全限制不同
    │    例：速度限幅、急停按钮、区域禁行
    │
    └─ 仿真模拟：没有真机时需要模拟
         例：fake_go2_base, fake_laser_scan

不需要自己写的情况
    │
    ├─ 标准算法：已经被验证过千万次的算法
    │    例：A* 搜索、DWA 规划、粒子滤波
    │
    ├─ 核心框架：ROS 的基础通信/调度设施
    │    例：TF 坐标变换、ActionLib、参数服务器
    │
    └─ 工具链：标准的数据处理工具
         例：map_server、robot_state_publisher
```

---

## 十、总结

```
┌─────────────────────────────────────────────────────────────┐
│                    go2_nav_ros1 项目全景                      │
├─────────────────────────────────────────────────────────────┤
│                                                              │
│  自研代码 (≈ 800 行)         系统代码 (≈ 150,000 行)          │
│  ┌──────────────────┐        ┌────────────────────────┐     │
│  │ Python 节点        │        │ C++ 二进制 + .so 库    │     │
│  │                   │        │                        │     │
│  │ 仿真底盘           │        │ move_base (调度器)      │     │
│  │ 仿真激光           │        │   ├─ Navfn (A*, .so)  │     │
│  │ 安全过滤器         │        │   ├─ DWA (动态窗口, .so)│     │
│  │ 真机适配器         │        │   └─ costmap_2d (.so) │     │
│  │ 航点巡航           │        │ amcl (粒子滤波)        │     │
│  │ 初始位姿           │        │ map_server (地图加载)   │     │
│  │ 心跳监控           │        │ robot_state_publisher │     │
│  │                   │        │ tf2_ros (坐标变换)      │     │
│  │ 配置文件           │        │ xacro (宏处理器)        │     │
│  │ launch/urdf/rviz  │        │                        │     │
│  └──────────────────┘        └────────────────────────┘     │
│                                                              │
│  调用方式：                     调用方式：                    │
│  rosrun <pkg> <script.py>       roslaunch 启动 ELF 可执行    │
│  Python 解释器执行              文件，插件通过 dlopen()       │
│                                 动态加载 .so 共享库           │
│                                                              │
└─────────────────────────────────────────────────────────────┘
```

### 关键结论

1. **move_base 是系统自带的，不需要自己编写。** 它是 ROS navigation 栈的核心调度器，通过 `apt install ros-noetic-navigation` 安装为预编译的 ELF 二进制文件。

2. **系统自带的包直接以二进制形式使用。** 不是 Python 脚本，不是需要编译的源码，而是 `.so` 共享库和 ELF 可执行文件，操作系统可以直接加载运行。

3. **本项目的 7 个 Python 脚本 ≠ 导航核心算法。** 这些脚本只负责仿真、安全过滤、界面适配等外围功能。核心路径规划、定位、地图算法全部由系统包提供。

4. **插件机制让算法可替换。** move_base 通过 pluginlib 动态加载规划器，想换算法只需要改参数 `base_global_planner` 和 `base_local_planner` 的字符串即可，不需要改代码、不需要重新编译。
