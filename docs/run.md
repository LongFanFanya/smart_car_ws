# 编译、验证与实车运行

[项目首页](../README.md) · [实车记录](experiments.md) · [导航调优笔记](../阿克曼小车导航调优总结.md)

## 先验证视觉控制器

在 Ubuntu 22.04、ROS 2 Humble Desktop 环境中执行。只构建 `car_vision` 即可验证消息到控制的链路。此处用 ROS 2 命令行模拟目标，运行 C++ 控制器，不需要检测模型。

```bash
git clone https://github.com/LongFanFanya/smart_car_ws.git
cd smart_car_ws
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions
colcon build --symlink-install --packages-select car_vision
source install/setup.bash
ros2 interface show car_vision/msg/Target
```

以下三个终端都从工作区根目录开始。演示将订阅和发布话题分别重映射到 `/demo/target` 和 `/demo/cmd_vel`，避免影响真实底盘。

**终端 A**　明确设置 1 m 的跟随距离，与项目的 [follow.launch.py](../src/car_vision/launch/follow.launch.py) 一致。直接运行节点而不传参数时默认值为 0.2 m。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 run car_vision vision_follow_node --ros-args \
  -r /vision/target:=/demo/target -r /cmd_vel:=/demo/cmd_vel \
  -p target_depth:=1.0 -p target_timeout:=0.5
```

**终端 B**　观察计算出的线速度和角速度。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /demo/cmd_vel
```

**终端 C**　以 10 Hz 发送一个偏离中心、距离 1.6 m 的目标。几秒后按 Ctrl+C 停止发布。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic pub -r 10 /demo/target car_vision/msg/Target \
  '{found: true, confidence: 0.9, center_x: 384.0, center_y: 240.0, offset_x: 0.2, width: 60.0, height: 140.0, depth: 1.6}'
```

预期终端 B 先显示零速，收到目标后 `linear.x` 逐步增大，`angular.z` 出现转向修正。停止发布超过 0.5 s 后，两个输出逐渐回到零。超时阈值标记开始减速的时刻，完全停下还需要时间。将 `offset_x` 改为负值并重新启动实验，可比较角速度符号。

## 完整工作区

在已安装 ROS 2 Humble Desktop、已初始化 rosdep 的系统上，从工作区根目录执行。以下安装项覆盖遥控、建图、定位、导航和地图编辑工具。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install ros-humble-joy xterm ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup python3-pil python3-yaml
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 pkg executables car_base
ros2 pkg executables car_slam
```

预期包含 `car_base_node` 和 `lidar_node`。后续每个新终端都要先加载 ROS 2 和工作区。LD14 的 [SDK 源码](../src/car_slam/vendor/ldlidar_sl_sdk) 随仓库提供，由 CMake 编译成静态库。

## 实车文件清单

仓库中的启动脚本按下表查找资源。当前公开版本缺少以下板端文件。完成编译后，可先独立运行底盘、遥控、雷达和上面的视觉控制演示。

| 运行目标 | 需要提供的文件 |
| --- | --- |
| [建图](../src/car_slam/launch/slam.launch.py) | `src/car_slam/config/slam.yaml` |
| [定位](../src/car_slam/launch/localization.launch.py) | `config/amcl.yaml`、`config/map_server.yaml`，以及地图 YAML 和指向的图像。这里的 config 位于 `src/car_slam/` |
| [导航](../src/car_slam/launch/navigation.launch.py) | 定位所需资源及 `src/car_slam/config/nav2_params.yaml`。在 BT Navigator 中选择安装后的 [阿克曼行为树](../src/car_slam/config/navigate_to_pose_ackermann.xml)，规划器和控制器 ID 分别对应 `GridBased` 和 `FollowPath` |
| [相机跟随](../src/car_vision/launch/follow.launch.py) | 外部 `follow_target.py`、检测与深度模型、匹配的 Python 环境。启动文件当前指向 `~/car_vision/.venv_depth26` 和 `~/car_vision/scripts` 对应的板端绝对路径，移植时修改文件顶部常量及设备参数 |

[地图目录](../src/car_slam/map) 中的 PNG 用于查看或编辑。重新部署需保留正确的分辨率、原点和占用阈值，或自行建图保存 YAML 与图像。补充参数文件后重新构建 `car_slam` 并加载工作区。

## 实车启动顺序

**底盘和雷达**　串口权限需允许当前用户读写。驱动使用 115200 8N1 连接 STM32。先核对 USB 设备名及雷达安装方向，再分别启动两个节点。

```bash
# 终端 A
ros2 run car_base car_base_node --ros-args -p serial_port:=/dev/ttyUSB0
# 终端 B
ros2 run car_slam lidar_node --ros-args -p serial_port:=/dev/ttyTHS1
# 终端 C，逐项检查，持续输出的命令用 Ctrl+C 退出
ros2 topic hz /scan
ros2 topic info /odom -v
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_frame
```

雷达节点按 LD14 初始化，默认 360 格、0.05–8.0 m 过滤范围。静态变换默认零平移，需与安装外参核对。里程计发布 `odom → base_link`，雷达节点发布 `base_link → laser_frame`。建图或定位时再由 SLAM Toolbox 或 AMCL 提供 `map → odom`。

**遥控**　[遥控启动文件](../src/car_teleop/launch/teleop.launch.py) 默认 `launch_base:=false`。以下命令按场景选一条。键盘模式使用 xterm，W/S 调速，A/D 转向，R 回正，空格停车。手柄默认按住使能键才运动。

```bash
# 已有底盘节点
ros2 launch car_teleop teleop.launch.py control_mode:=joy launch_base:=false
# 单独使用键盘遥控，同时启动底盘
ros2 launch car_teleop teleop.launch.py control_mode:=keyboard launch_base:=true serial_port:=/dev/ttyUSB0
```

**建图**　补齐参数后，先关闭独立启动的底盘与雷达，再由建图启动文件统一管理。遥控只发布速度。完成后保存地图。

```bash
# 终端 A
ros2 launch car_slam slam.launch.py serial_port:=/dev/ttyUSB0 lidar_port:=/dev/ttyTHS1
# 终端 B
ros2 launch car_teleop teleop.launch.py launch_base:=false
# 终端 C
ros2 run nav2_map_server map_saver_cli -f "$HOME/map"
```

**定位和导航**　停止建图与遥控。导航启动文件已经包含定位，以下两条按需选一条。先通过 RViz 的 2D Pose Estimate 给出初始位姿，检查激光与墙线对齐后，在导航模式用 Nav2 Goal 下发单个目标。

```bash
ros2 launch car_slam localization.launch.py map:="$HOME/map.yaml" serial_port:=/dev/ttyUSB0
ros2 launch car_slam navigation.launch.py map:="$HOME/map.yaml" serial_port:=/dev/ttyUSB0
```

**视觉跟随**　停止导航与其他底盘实例，确认外部脚本可以在指定解释器内导入 ROS 2 与自定义消息，再执行 `ros2 launch car_vision follow.launch.py`。此入口包含检测、控制和底盘，默认目标为 `bottle`。实车前先核对相机是否镜像，以及正负偏移与实际转向的关系。

## 联调信号速查

| 话题 | 类型 | 用途 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 用 `ros2 topic info /cmd_vel -v` 确认当前控制来源 |
| `/odom` | `nav_msgs/msg/Odometry` | 根据反馈速度推算的位姿，检查是否有多个发布者 |
| `/car/velocity` | `geometry_msgs/msg/TwistStamped` | 对比实际反馈和速度指令 |
| `/car/left_wheel_speed`、`/car/right_wheel_speed`、`/car/steering_angle`、`/car/distance` | `std_msgs/msg/Float64` | 左右轮速、转向角、累计路程 |
| `/scan`、`/map` | `sensor_msgs/msg/LaserScan`、`nav_msgs/msg/OccupancyGrid` | 检查障碍物与地图是否对齐 |
| `/vision/target` | `car_vision/msg/Target` | 目标有效性、偏移、框和深度估计 |
| `/joy` | `sensor_msgs/msg/Joy` | 手柄轴与按钮映射 |

在工作区根目录执行以下命令可记录导航过程。脚本以全局路径末点估算到目标的直线距离，和沿路径的剩余距离可能不同。

```bash
python3 src/car_slam/scripts/nav_monitor.py --hz 10 --csv /tmp/nav.csv
```
