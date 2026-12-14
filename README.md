# 阿克曼小车实车导航与视觉跟随

**ROS 2 Humble · C++17 · NVIDIA Jetson Orin Nano Super · STM32 · LD14**

在室内工位间给小车指定一个地图目标，车要绕开通道里的障碍物，还要遵守前轮转向底盘的曲率限制。另一组实验用相机识别水瓶，根据目标偏移和深度估计控制小车靠近。

**[观看 25 秒实车演示](docs/media/rover-demo.mp4)**　·　[下载 MP4](https://raw.githubusercontent.com/LongFanFanya/smart_car_ws/main/docs/media/rover-demo.mp4)　·　[实验记录与结果](docs/experiments.md)　·　[编译与无车演示](docs/run.md)　·　[导航调优笔记](阿克曼小车导航调优总结.md)

[![小车从通道中绕过障碍物，右侧为 RViz 代价地图](docs/media/avoidance.gif)](docs/media/rover-demo.mp4)

*左侧为实车，右侧为同一场景的 RViz 录屏，两路独立剪辑。该次录屏的 [Nav2 反馈从 active 变为 reached](docs/media/sparse.jpg)。*

## 实车验证

| 场景 | 观察结果 | 查看依据 |
| --- | --- | --- |
| 激光建图 | 遥控采集 LD14 扫描与轮式里程计，逐步形成房间边界和工位轮廓 | [三个建图时刻](docs/media/mapping.jpg) |
| 指定地图航点 | RViz 显示剩余 0.34 m，随后反馈 `reached` | [导航状态](docs/media/goal.jpg) |
| 通道绕障 | 小车从单个障碍物旁绕过，导航反馈 `reached` | [实车与代价地图](docs/media/avoidance.gif) |
| 密集障碍 | 实拍中车身穿过窄处，录屏最终为 `aborted`，保留作恢复行为分析 | [恢复次数与状态](docs/media/dense.jpg) |
| 视觉引导 | 检测水瓶，画面显示目标框、水平偏移和深度估计，实车向目标靠近 | [视觉演示](docs/media/vision.gif) |

## 关键实现

**1. 把 ROS 速度指令变成底盘能执行的运动**　[串口与里程计源码](src/car_base/src/car_base_node.cpp)

`car_base_node` 在 ROS 左转为正和固件右转为正之间转换。它先将线速度限制在 ±0.8 m/s，再根据轴距 144 mm、轮距 162 mm 和右前轮转角约束限制曲率。线速度接近零时，角速度也归零。节点每 50 ms 下发一次指令，超过 300 ms 未收到新指令后发送零速。

里程计用底盘反馈的线速度和角速度做圆弧积分。小转角采用近似式，长于 0.3 s 的反馈空档跳过积分，避免用一帧速度推算整段丢失的运动。

**2. 让导航恢复动作适应阿克曼底盘**　[行为树 XML](src/car_slam/config/navigate_to_pose_ackermann.xml) · [导航监视器](src/car_slam/scripts/nav_monitor.py)

前轮转向小车无法原地旋转。项目调试采用 Smac Hybrid-A* 的 Reeds–Shepp 搜索和 Regulated Pure Pursuit 路径跟踪。定制行为树移除了原地旋转，保留清理代价地图、等待和倒车。监视脚本将定位、路径终点、速度和动作状态写入 CSV，便于区分规划失败、控制停滞与恢复重试。

**3. 把视觉感知与运动控制分开**　[目标消息](src/car_vision/msg/Target.msg) · [C++ 跟随控制器](src/car_vision/src/vision_follow_node.cpp)

外部 Python 检测程序发布 `/vision/target`。C++ 节点对深度和水平偏移进行低通滤波，再分别计算前进速度和角速度。控制周期为 50 ms，目标丢失或消息超过 0.5 s 未更新时，控制器将目标速度置零，按变化率限制减速。

[![水瓶跟随实拍和检测窗口，绿色框为识别结果，竖线标出画面中心](docs/media/vision.gif)](docs/experiments.md)

## 系统结构

```mermaid
flowchart LR
    L["LD14 雷达"] -->|/scan| M["SLAM Toolbox 建图"]
    M -->|保存地图| A["地图服务与 AMCL 定位"]
    L -->|/scan| A
    A -->|map → odom| N["Nav2 规划与跟踪"]
    L -->|/scan| N
    C["相机与外部检测程序"] -->|/vision/target| V["视觉跟随"]
    N -->|/cmd_vel| B["car_base_node"]
    V -->|/cmd_vel| B
    J["手柄或键盘"] -->|/cmd_vel| B
    B <-->|UART| S["STM32 轮速闭环与转向"]
    B -->|里程计与 TF| M
    B -->|里程计与 TF| N
```

导航、视觉跟随和遥控分别运行。它们共享 `/cmd_vel`，当前工作区没有自动仲裁或巡航到视觉跟随的自动切换。

| ROS 2 包 | 代码入口 |
| --- | --- |
| [car_base](src/car_base) | [串口分帧、曲率限幅、轮式里程计与 TF](src/car_base/src/car_base_node.cpp) |
| [car_slam](src/car_slam) | [LD14 驱动封装](src/car_slam/src/lidar_node.cpp) · [建图](src/car_slam/launch/slam.launch.py) · [定位](src/car_slam/launch/localization.launch.py) · [导航](src/car_slam/launch/navigation.launch.py) |
| [car_vision](src/car_vision) | [Target.msg](src/car_vision/msg/Target.msg) · [跟随控制](src/car_vision/src/vision_follow_node.cpp) · [启动配置](src/car_vision/launch/follow.launch.py) |
| [car_teleop](src/car_teleop) | [手柄](src/car_teleop/src/joy_teleop_node.cpp) · [键盘](src/car_teleop/src/keyboard_teleop_node.cpp) |

## 如何复现

[运行指南](docs/run.md) 提供编译、模拟目标输入、串口联调和实车启动步骤。仅用 ROS 2 Humble 就能测试视觉控制器如何响应目标出现和丢失，无需相机、GPU 或底盘。

本仓库包含 ROS 2 工作区、[LDROBOT SDK](src/car_slam/vendor/ldlidar_sl_sdk)、行为树和实车演示。完整实车运行还需要板端的导航参数、地图元数据、检测与深度脚本，以及 STM32 固件。具体文件见[运行清单](docs/run.md#实车文件清单)。
