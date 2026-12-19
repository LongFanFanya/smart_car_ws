# 阿克曼智能小车｜STM32 底盘控制、ROS 2 导航与视觉跟随

**[整车任务与检查指南](src/car_llm/README.md)** · [本版检查记录](docs/mission-check.md) · [Mac 离线检查](Check-Car.command) · [部署到 Jetson](Deploy-Jetson.command)

**[全图搜索交互预览](docs/sweep.html)** · 在 Mac 运行 `./car sweep` 后，用浏览器打开 `log/sweep.html`。Jetson 完成定位后，在整车终端输入 `/sweep` 自动选点找物，或用 `/survey` 只遍历观察点。两者都无需预先登记地点。预览按静态地图估算，真实通行和识别效果待测。

新增中文多站任务、手柄接管与停车保护。在仓库根目录执行 `./car demo` 可回放“门口找瓶子 → 窗边复查 → 未发现返航”。本版整车联动尚待 Jetson 和实车验证。下方实拍来自原有分项实验。

**ROS 2 Humble · C++17 · NVIDIA Jetson Orin Nano Super · STM32F103RC / C · LD14**

Jetson 根据激光雷达和轮式里程计建图、定位、规划绕障路径，STM32 以 200 Hz 调节左右后轮速度。两端通过串口交换运动指令和实测轮速。另一组实验用相机识别水瓶，根据目标偏移和深度估计控制小车靠近。

**[多障碍避障全程实拍](docs/media/multi-obstacle.mp4)**　·　[STM32 工程与串口协议](firmware/README.md)　·　**[观看 25 秒实车演示](docs/media/rover-demo.mp4)**　·　[实验记录与结果](docs/experiments.md)　·　[编译与无车演示](docs/run.md)　·　[导航调优笔记](阿克曼小车导航调优总结.md)

| 多障碍避障 · 实车视角 | 单障碍绕行 · 实车与 RViz |
| :---: | :---: |
| [![小车绕过后方障碍物，在纸箱和前方黑色障碍物之间穿行](docs/media/multi-obstacle.gif)](docs/media/multi-obstacle.mp4) | [![实车绕过单个障碍物与 RViz 代价地图对照](docs/media/avoidance.gif)](docs/media/rover-demo.mp4) |
| [下载 40 秒原速实拍](https://raw.githubusercontent.com/LongFanFanya/smart_car_ws/main/docs/media/multi-obstacle.mp4) · 动图为 2.5 倍速 | [查看 Nav2 到达反馈](docs/media/sparse.jpg) · 实拍与录屏独立剪辑 |

## 实车验证

| 场景 | 观察结果 | 查看依据 |
| --- | --- | --- |
| 激光建图 | 遥控采集 LD14 扫描与轮式里程计，逐步形成房间边界和工位轮廓 | [三个建图时刻](docs/media/mapping.jpg) |
| 指定地图航点 | RViz 显示剩余 0.34 m，随后反馈 `reached` | [导航状态](docs/media/goal.jpg) |
| 通道绕障 | 小车从单个障碍物旁绕过，导航反馈 `reached` | [实车与代价地图](docs/media/avoidance.gif) |
| 多障碍避障 | 实拍中车身穿过窄处，另一段同场景录屏显示 7 次恢复后中止 | [全程实拍](docs/media/multi-obstacle.mp4) · [单独录屏的终态](docs/media/dense.jpg) |
| 视觉引导 | 检测水瓶，画面显示目标框、水平偏移和深度估计，实车向目标靠近 | [视觉演示](docs/media/vision.gif) |

## 关键实现

**1. 把 ROS 速度指令变成底盘能执行的运动**　[串口与里程计源码](src/car_base/src/car_base_node.cpp)

`car_base_node` 在 ROS 左转为正和固件右转为正之间转换。它先将线速度限制在 ±0.8 m/s，再根据轴距 144 mm、轮距 162 mm 和右前轮转角约束限制曲率。线速度接近零时，角速度也归零。节点每 50 ms 下发一次指令，超过 300 ms 未收到新指令后发送零速。

里程计用底盘反馈的线速度和角速度做圆弧积分。小转角采用近似式，长于 0.3 s 的反馈空档跳过积分，避免用一帧速度推算整段丢失的运动。

**2. 用编码器反馈修正两侧电机输出**　[STM32 主程序](firmware/smart_vehicle/Core/Src/main.c) · [增量式 PID](firmware/smart_vehicle/bsp/bsp_PID.c) · [接线与协议](firmware/README.md)

以 0.20 m/s 前进、向右转 0.20 rad/s 时，外侧左轮目标为 0.2162 m/s，内侧右轮为 0.1838 m/s。固件分别用两台电机的前馈模型计算初始 PWM，再由 TIM5 每 5 ms 读取编码器、按轮速误差修正输出。UART4 每 50 ms 回传两轮实测速度、车体速度、角速度和右前轮指令角。

**3. 让导航恢复动作适应阿克曼底盘**　[行为树 XML](src/car_slam/config/navigate_to_pose_ackermann.xml) · [导航监视器](src/car_slam/scripts/nav_monitor.py)

前轮转向小车无法原地旋转。项目调试采用 Smac Hybrid-A* 的 Reeds–Shepp 搜索和 Regulated Pure Pursuit 路径跟踪。定制行为树移除了原地旋转，保留清理代价地图、等待和倒车。监视脚本将定位、路径终点、速度和动作状态写入 CSV，便于区分规划失败、控制停滞与恢复重试。

**4. 把视觉感知与运动控制分开**　[目标消息](src/car_vision/msg/Target.msg) · [C++ 跟随控制器](src/car_vision/src/vision_follow_node.cpp)

外部 Python 检测程序发布 `/vision/target`。C++ 节点对深度做中值滤波，并对深度和水平偏移做低通滤波。距离误差决定前进速度，Pure Pursuit 根据目标位置计算转向。控制器每 50 ms 更新，收到丢失信号后逐步减速，超过 0.5 s 没有有效目标则直接输出零速。

[![水瓶跟随实拍和检测窗口，绿色框为识别结果，竖线标出画面中心](docs/media/vision.gif)](docs/experiments.md)

## 原有分项实验的系统结构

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

分项启动文件共享 `/cmd_vel`，应分别运行。整车模式通过 [car_llm](src/car_llm/README.md) 隔离各路速度，实施仲裁和停车后切换。

| 模块 | 代码入口 |
| --- | --- |
| [STM32 固件](firmware/README.md) | [Keil 工程](firmware/smart_vehicle/MDK-ARM/smart_vehicle.uvprojx) · [串口与运动学](firmware/smart_vehicle/Core/Src/main.c) · [电机、编码器与舵机](firmware/smart_vehicle/bsp) |
| [car_base](src/car_base) | [串口分帧、曲率限幅、轮式里程计与 TF](src/car_base/src/car_base_node.cpp) |
| [car_slam](src/car_slam) | [LD14 驱动封装](src/car_slam/src/lidar_node.cpp) · [建图](src/car_slam/launch/slam.launch.py) · [定位](src/car_slam/launch/localization.launch.py) · [导航](src/car_slam/launch/navigation.launch.py) |
| [car_vision](src/car_vision) | [Target.msg](src/car_vision/msg/Target.msg) · [跟随控制](src/car_vision/src/vision_follow_node.cpp) · [启动配置](src/car_vision/launch/follow.launch.py) |
| [car_teleop](src/car_teleop) | [手柄](src/car_teleop/src/joy_teleop_node.cpp) · [键盘](src/car_teleop/src/keyboard_teleop_node.cpp) |

## 如何复现

[运行指南](docs/run.md) 提供编译、模拟目标输入、串口联调和实车启动步骤。仅用 ROS 2 Humble 就能测试视觉控制器如何响应目标出现和丢失，无需相机、GPU 或底盘。

仓库包含 [STM32 固件](firmware/README.md)、ROS 2 工作区、[LDROBOT SDK](src/car_slam/vendor/ldlidar_sl_sdk)、[导航配置](src/car_slam/config)和[示例地图](src/car_slam/map)。相机实车跟随另需板端检测脚本、模型和 Python 环境，详见[运行清单](docs/run.md#实车文件清单)。
