# smart_car_ws — 智能小车 ROS 2 工作区

基于 **ROS 2 Humble** 的阿克曼（前轮转向）智能小车软件栈，跑在 NVIDIA Jetson（Tegra）上，涵盖底盘驱动、遥控、激光雷达、SLAM 建图 / 定位、视觉跟随五个模块。

---

## 目录

- [硬件与平台](#硬件与平台)
- [软件架构](#软件架构)
- [TF 树与数据流](#tf-树与数据流)
- [目录结构](#目录结构)
- [依赖安装](#依赖安装)
- [编译](#编译)
- [运行](#运行)
- [话题一览](#话题一览)
- [关键参数说明](#关键参数说明)
- [注意事项 / 踩坑](#注意事项--踩坑)

---

## 硬件与平台

| 项目 | 说明 |
|------|------|
| 主控 | NVIDIA Jetson（Linux 5.15-tegra），Ubuntu 22.04 + ROS 2 Humble |
| 底盘 | 阿克曼转向小车，STM32 下位机，串口 115200 8N1 |
| 底盘串口 | `/dev/ttyUSB0` 或 udev 固定名 `/dev/stm32` |
| 激光雷达 | LDROBOT LD14，串口 `/dev/ttyTHS1`（Jetson UART）|
| 相机 | USB 相机（视觉跟随用）|

> 底盘与 STM32 的串口协议：下发 `$WZ,vx,wz#`，反馈 `$DATA,VL,VR,VX,WZ,ALPHA#`（右转为正）。

---

## 软件架构

工作区由 4 个 ROS 2 包组成：

| 包 | 职责 | 主要节点 / 文件 |
|----|------|-----------------|
| `car_base` | 底盘驱动 + 轮式里程计 | `car_base_node`（串口、阿克曼里程计、`/odom` + TF）|
| `car_teleop` | 手柄 / 键盘遥控 | `joy_teleop_node`、`keyboard_teleop_node` |
| `car_slam` | 激光雷达驱动 + SLAM/定位配置 | `lidar_node`（LD14 → `/scan`）、slam_toolbox / AMCL / map_server 配置与 launch |
| `car_vision` | 视觉目标跟随 | `vision_follow_node`（订阅 `/vision/target` → 发布 `/cmd_vel`）|

### TF 树与数据流

```
map ──(AMCL)──> odom ──(car_base_node)──> base_link ──(lidar_node 静态)──> laser_frame
```

- `car_base_node` 发布 **`odom → base_link`**（动态，来自轮式里程计）。
- `lidar_node` 发布 **`base_link → laser_frame`**（静态，目前与 base_link 重合）。
- SLAM 建图时由 **slam_toolbox** 发布 **`map → odom`**；已知地图定位时由 **AMCL** 发布 **`map → odom`**。

核心话题流：

```
手柄/键盘 ──/cmd_vel──> car_base_node ──串口──> STM32
LD14 ──串口──> lidar_node ──/scan──> slam_toolbox / AMCL ──/map──> RViz
相机 ──检测脚本──>/vision/target──> vision_follow_node ──/cmd_vel──> car_base_node
```

---

## 目录结构

```
smart_car_ws/
├── src/
│   ├── car_base/
│   │   ├── src/car_base_node.cpp        # 串口 + 轮式里程计 + /odom + TF
│   │   └── src/template_cpp_node.cpp    # 模板（可忽略）
│   ├── car_teleop/
│   │   ├── src/keyboard_teleop_node.cpp # 键盘遥控
│   │   ├── src/joy_teleop_node.cpp      # 手柄遥控
│   │   └── launch/teleop.launch.py      # 一键启动遥控 + 底盘
│   ├── car_slam/
│   │   ├── src/lidar_node.cpp           # LD14 驱动，发布 /scan + 静态 TF
│   │   ├── launch/localization.launch.py# 已知地图定位一键启动
│   │   ├── config/slam.yaml             # slam_toolbox 建图参数
│   │   ├── config/amcl.yaml             # AMCL 定位参数
│   │   ├── config/map_server.yaml       # map_server 参数
│   │   ├── map/                         # 已保存的栅格地图
│   │   ├── rviz/                        # RViz 配置（slam / localization）
│   │   └── vendor/ldlidar_sl_sdk/       # LD14 官方 SDK（已收编进本仓库）
│   └── car_vision/
│       ├── msg/Target.msg               # 自定义目标检测消息
│       ├── src/vision_follow_node.cpp   # 视觉跟随控制
│       └── launch/follow.launch.py      # 检测 + 跟随 + 底盘一键启动
└── README.md
```

---

## 依赖安装

```bash
# 遥控手柄
sudo apt install ros-humble-joy xterm

# SLAM 建图
sudo apt install ros-humble-slam-toolbox

# 已知地图定位（map_server / AMCL / lifecycle_manager）
sudo apt install ros-humble-navigation2
```

> `car_slam/vendor/ldlidar_sl_sdk` 是 LD14 官方 SDK 源码，已直接收编进本仓库（不是 submodule），clone 后可直接编译，无需额外下载。

---

## 编译

```bash
cd ~/smart_car_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 运行

### 1. 遥控（手柄 / 键盘）

```bash
# 手柄（默认）
ros2 launch car_teleop teleop.launch.py

# 键盘
ros2 launch car_teleop teleop.launch.py control_mode:=keyboard

# 指定底盘串口
ros2 launch car_teleop teleop.launch.py serial_port:=/dev/ttyUSB0
```

- 手柄：左摇杆上下 = 前进/后退，右摇杆左右 = 转向；按住使能键才动。
- 键盘：`W/S` 调速，`A/D` 调转角，`R` 回正，`空格/X` 停车，`Q`/`Ctrl+C` 停车退出（需图形环境，会在 xterm 独立窗口运行）。

### 2. 只跑雷达，在 RViz 看 `/scan`

```bash
# 终端1：底盘（提供 odom + TF）
ros2 run car_base car_base_node --ros-args -p serial_port:=/dev/ttyUSB0

# 终端2：雷达
ros2 run car_slam lidar_node --ros-args -p serial_port:=/dev/ttyTHS1

# 终端3：RViz，Fixed Frame 选 odom，添加 LaserScan
rviz2
```

### 3. SLAM 建图

```bash
# 终端1：底盘
ros2 run car_base car_base_node --ros-args -p serial_port:=/dev/ttyUSB0

# 终端2：雷达
ros2 run car_slam lidar_node --ros-args -p serial_port:=/dev/ttyTHS1

# 终端3：slam_toolbox 建图（参数在 car_slam/config/slam.yaml）
ros2 run slam_toolbox async_slam_toolbox_node \
  --ros-args --params-file $(ros2 pkg prefix car_slam)/share/car_slam/config/slam.yaml

# 终端4：RViz（可用 car_slam/rviz/slam.rviz）
rviz2 -d $(ros2 pkg prefix car_slam)/share/car_slam/rviz/slam.rviz

# 遥控小车走一圈后，保存地图
ros2 run nav2_map_server map_saver_cli -f ~/map
```

### 4. 已知地图定位（AMCL）

```bash
ros2 launch car_slam localization.launch.py

# 换地图 / 换串口 / 底盘已在别处启动
ros2 launch car_slam localization.launch.py map:=/绝对路径/map.yaml
ros2 launch car_slam localization.launch.py lidar_port:=/dev/ttyTHS1 serial_port:=/dev/stm32
ros2 launch car_slam localization.launch.py launch_base:=false
```

启动后在 RViz 里用 **「2D Pose Estimate」** 给机器人一个初始位姿，AMCL 即开始收敛。

### 5. 视觉跟随

```bash
ros2 launch car_vision follow.launch.py
```

> ⚠️ 注意：`car_vision/launch/follow.launch.py` 里的检测脚本路径和 venv 是**机器相关的绝对路径**（`/home/longrunfan/car_vision/...`），换机器前需按实际情况修改。

---

## 话题一览

| 话题 | 类型 | 方向（相对节点）| 说明 |
|------|------|----------------|------|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | car_base 订阅 | 速度指令 |
| `/odom` | `nav_msgs/msg/Odometry` | car_base 发布 | 里程计 |
| `/scan` | `sensor_msgs/msg/LaserScan` | lidar_node 发布 | 激光扫描 |
| `/car/velocity` | `geometry_msgs/msg/TwistStamped` | car_base 发布 | 实测速度 |
| `/car/left_wheel_speed` | `std_msgs/msg/Float64` | car_base 发布 | 左轮速 |
| `/car/right_wheel_speed` | `std_msgs/msg/Float64` | car_base 发布 | 右轮速 |
| `/car/steering_angle` | `std_msgs/msg/Float64` | car_base 发布 | 转向角 |
| `/car/distance` | `std_msgs/msg/Float64` | car_base 发布 | 累计路程 |
| `/joy` | `sensor_msgs/msg/Joy` | joy_node 发布 | 手柄原始数据 |
| `/vision/target` | `car_vision/msg/Target` | 检测脚本发布 | 目标检测结果 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | map_server / slam_toolbox 发布 | 栅格地图 |

TF：`map → odom → base_link → laser_frame`（其中 `map→odom` 由 AMCL 或 slam_toolbox 发布）。

---

## 关键参数说明

### `car_base_node`
- `serial_port`：底盘串口，默认 `/dev/ttyUSB0`，建议用 udev 固定成 `/dev/stm32`。

### `lidar_node`
- `serial_port`：雷达串口，默认 `/dev/ttyTHS1`。
- `frame_id`：雷达坐标系名，默认 `laser_frame`。
- `bins`：一圈角度分格数，默认 360。
- `range_min` / `range_max`：有效距离范围（米），默认 0.05 / 8.0。
- `angle_offset_deg`：雷达安装角偏移（度）。

### `vision_follow_node`
- `target_depth`：期望跟随距离（米）。
- `kp_linear` / `ki_linear` / `kd_linear`：深度 PID。
- `kp_angular` / `ki_angular` / `kd_angular`：横向偏移 PID。
- `max_speed` / `max_angular`：线速度 / 角速度上限。
- `target_timeout`：目标丢失多久停车（秒）。

---

## 注意事项 / 踩坑

- **串口权限**：雷达和底盘串口需要当前用户在 `dialout` 组，否则 `lidar_node` / `car_base_node` 启动会因无法访问设备而报错。
- **雷达型号**：`lidar_node` 目前按 **LD14** 初始化（`LDType::LD_14`），不要直接拿去启动 LD14P。
- **`use_sim_time`**：实物车务必保持 `false`（`lidar_node` 会在 `use_sim_time=true` 时直接报错退出）。
- **TF 链必须完整**：RViz / SLAM 需要 `map → odom → base_link → laser_frame` 全通，缺任何一段都会出现 "No transform" 或点云对不齐。
- **`laser_frame` 目前与 `base_link` 重合**：雷达实际安装位置确定后，需在 `lidar_node` 里修改 `base_link → laser_frame` 静态变换的偏移量。
- **里程计是轮式推算**：`car_base_node` 的 `odom` 会随打滑漂移，建图/定位时靠 scan matching（slam_toolbox / AMCL）校正。
- **`.gitignore`**：`build/`、`install/`、`log/`、`*.pgm`、`*.yaml` 已忽略；`car_slam/map/` 里保存的地图是**已跟踪文件**（定位默认用到）。

---

## License

MIT（各包内 LICENSE 以 package.xml 为准）。
