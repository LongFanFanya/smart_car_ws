# STM32F103RC 阿克曼底盘

[项目首页](../README.md) · [实车联调](../docs/run.md) · [主程序](smart_vehicle/Core/Src/main.c) · [Jetson 串口节点](../src/car_base/src/car_base_node.cpp)

Jetson 负责感知、规划和里程计。STM32 通过 UART4 接收运动指令，计算左右后轮速度和右前轮转角，每 5 ms 用编码器反馈修正电机 PWM，每 50 ms 回传一次底盘状态。LD14 直接接 Jetson，由 [lidar_node](../src/car_slam/src/lidar_node.cpp) 发布 `/scan`。

## 编译与接线

1. 使用 Keil µVision 5 打开 [smart_vehicle.uvprojx](smart_vehicle/MDK-ARM/smart_vehicle.uvprojx)，选择 `smart_vehicle`。原工程使用 Arm Compiler 5.06 update 5、Keil STM32F1xx_DFP 2.2.0 和 ARM CMSIS 4.5.0。芯片为 STM32F103RCTx。
2. 选择 Rebuild，检查生成的 `MDK-ARM/smart_vehicle/smart_vehicle.hex`，再用与板卡匹配的下载器烧录。若要调整外设，打开 [CubeMX 工程](smart_vehicle/smart_vehicle.ioc)，原配置使用 STM32Cube FW_F1 V1.8.7。仓库已包含该目标需要的 HAL、CMSIS 和启动文件。ROS 2 的 colcon 会跳过本目录。
3. 初次联调架空驱动轮。使用匹配板端电平的 3.3 V TTL 串口，STM32 PC10（TX）接上位机 RX，PC11（RX）接上位机 TX，双方 GND 相连。设置 **115200、8N1、无流控**。串口助手和 `car_base_node` 每次只运行一个。
4. 先观察静止状态帧，再发送停车帧，确认左右轮与方向。使用 ROS 2 时按[实车启动顺序](../docs/run.md#实车启动顺序)检查反馈。

## UART4 协议

ASCII 字符串以 `$` 开始、以 `#` 结束，无需换行。下发只选一种格式，建议 20 Hz 刷新。表中示例均按固件坐标书写，前进为正，右转为正。

| 方向 | 帧示例 | 含义 |
| --- | --- | --- |
| 下发 | `$WZ,0.200,0.000#` | 车体中心速度 0.20 m/s，直行 |
| 下发 | `$WZ,0.200,0.200#` | 前进 0.20 m/s，右转角速度 0.20 rad/s |
| 下发 | `$ALPHA,0.200,-0.150#` | 前进 0.20 m/s，右前轮向左偏 0.15 rad |
| 停车 | `$WZ,0.000,0.000#` | 两轮目标速度为零，转向回中 |
| 回传 | `$DATA,0.216,0.184,0.200,0.198,0.155#` | 模拟数据，依次为 VL、VR、VX、WZ、ALPHA，保留三位小数 |

`VL`、`VR` 为编码器测得的左、右后轮速度（m/s）。`VX = (VL + VR) / 2`，`WZ = (VL - VR) / 0.162`（rad/s）。`ALPHA` 是发给右前轮的目标角（rad），车辆没有独立舵角传感器。ROS 2 采用左转为正，`car_base_node` 下发时对角速度取反，回传时对角速度和舵角取反。

### 速度、转向和超时

| 约束 | 执行位置 | 联调时要注意的事 |
| --- | --- | --- |
| 线速度 ±0.8 m/s | Jetson 的 `cmdVelCallback` | 这是 ROS 联调限速。直接发串口帧时，固件不会替你限制到这个范围 |
| 右前轮转角 ±0.32 rad（约 ±18.3°） | STM32 的 `Vehicle_SetMotion`、`Vehicle_AlphaToWz` | [舵机驱动](smart_vehicle/bsp/bsp_servo.h)的标定范围为 −0.49 至 +0.32 rad，运动接口采用更窄的范围 |
| 电机 PWM ±7199 | [电机驱动](smart_vehicle/bsp/bsp_motor.h) | 这是 PWM 计数上限，无法据此保证负载下的最高车速 |
| 超过 300 ms 没有更新 | Jetson 与 STM32 分别计时 | Jetson 收不到新 `/cmd_vel` 就下发零速。STM32 在收到首条有效命令后，若串口失联超过 300 ms，便将运动目标清零 |

**直接使用串口时**，请发送有限数值，并沿用 ROS 侧的速度和曲率约束。停车请同时将 Vx、Wz 置零。原始 WZ 接口先分配两轮速度再限制舵角，单独把 Vx 置零仍可能让两轮反向运转。需要直接指定转角时优先使用 ALPHA 帧。

## 从指令到轮速闭环

以 `$WZ,0.200,0.200#` 为例，轮距为 0.162 m，轴距为 0.144 m。右转时左轮走外圈，目标速度更高。

```text
左后轮 A = Vx + 0.081 × Wz = 0.2162 m/s
右后轮 B = Vx − 0.081 × Wz = 0.1838 m/s
右前轮角 = atan(0.144 / (Vx / Wz − 0.081)) ≈ 0.155 rad
```

ALPHA 模式先用 `Wz = Vx / (0.144 / tan(Alpha) + 0.081)` 换算，再走同一套控制逻辑。近零转角按直行处理。WZ 模式的角速度上限随线速度和转向方向变化，详见 [ROS 曲率限幅](../src/car_base/src/car_base_node.cpp)。

1. [主循环](smart_vehicle/Core/Src/main.c)从环形缓冲区取出 UART4 字节并组帧。每条有效命令都会重设前馈 PWM 并清空两轮 PID 误差历史。
2. [编码器](smart_vehicle/bsp/bsp_encoder.h)按每轮 1560 计数、直径 85 mm 换算轮速。TIM5 每 5 ms 更新一次，左右轮分别执行[增量式 PID](smart_vehicle/bsp/bsp_PID.c)。
3. 前馈斜率从 65 mm 车轮实测值按 65/85 缩放，A、B 分别取 5078.7400 和 5069.6492。换轮后需重新实测，并同步检查 PID 增量系数。
4. [舵机驱动](smart_vehicle/bsp/bsp_servo.c)将右前轮目标角换算为脉宽。MPU6050 初始化代码保留，当前轮速控制没有启用航向补偿。

## 排查

- **能收到 DATA，电机只动一下**　检查发送频率和帧尾。串口助手只发一次会触发超时停车。
- **右转时里程计显示左转**　先看原始帧是否 VL 大于 VR，再检查 ROS 中角速度是否为负，避免重复取反。
- **里程计有数据却没有激光扫描**　分别检查底盘串口和 Jetson 雷达串口，运行 `ros2 topic hz /scan` 确认雷达驱动在发布。

第三方代码随附 [HAL 许可](smart_vehicle/Drivers/STM32F1xx_HAL_Driver/LICENSE.txt)、[CMSIS 许可](smart_vehicle/Drivers/CMSIS/LICENSE.txt)和 [STM32F1 设备头许可](smart_vehicle/Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt)。
