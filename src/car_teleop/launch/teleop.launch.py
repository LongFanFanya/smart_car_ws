"""小车一键启动：手柄 / 键盘 → 底盘。

节点链（control_mode=joy，默认）：
    joy_node  (/joy)  →  joy_teleop_node  (/cmd_vel)  →  car_base_node  (串口 → STM32)

节点链（control_mode=keyboard）：
    keyboard_teleop_node  (/cmd_vel)  →  car_base_node  (串口 → STM32)

用法：
    ros2 launch car_teleop teleop.launch.py                          # 默认手柄
    ros2 launch car_teleop teleop.launch.py control_mode:=keyboard   # 键盘控制
    ros2 launch car_teleop teleop.launch.py serial_port:=/dev/ttyUSB0
    ros2 launch car_teleop teleop.launch.py enable_button:=4        # 换手柄时改
    ros2 launch car_teleop teleop.launch.py speed_sign:=-1.0        # 前后反了

手柄按键编号（Switch Pro / hid-nintendo 实测）：
    0=A 1=B 2=X 3=Y 4=截图 5=L(LB) 6=R(RB) 7=ZL 8=ZR
    9=- 10=+ 11=HOME 12=左摇杆按下 13=右摇杆按下
    轴：0=左X 1=左Y 2=右X 3=右Y 4=十字X 5=十字Y
    默认：左摇杆上下 = 前进/后退速度；右摇杆左右 = 转向角

键盘说明：
    键盘节点通过 xterm 在独立窗口运行（需要图形环境，DISPLAY 存在）。
    W/S 调速度，A/D 调转角，R 回正，空格/X 停车，Q/Ctrl+C 停车退出。
    无图形环境（纯 SSH 远程）时，请另开一个终端手动运行键盘节点：
        ros2 run car_teleop keyboard_teleop_node
    底盘仍由本 launch 启动（control_mode:=keyboard）。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    arg = LaunchConfiguration

    declared_arguments = [
        DeclareLaunchArgument(
            "control_mode", default_value="joy",
            choices=["joy", "keyboard"],
            description="控制方式：joy=手柄，keyboard=键盘"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/stm32",
            description="底盘串口。固定名优先（udev 规则 /dev/stm32），也可用 /dev/ttyUSB0 或 "
                        "/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"),
        DeclareLaunchArgument(
            "launch_base", default_value="false",
            description="是否启动底盘 car_base_node；底盘已在别处（如定位）启动时设为 false"),

        # ---- 手柄参数 ----
        DeclareLaunchArgument(
            "device_id", default_value="0",
            description="手柄序号，对应 /dev/input/jsN 的 N"),
        DeclareLaunchArgument(
            "enable_button", default_value="5",
            description="使能键（按住才能动）。Switch Pro: 5=L。Xbox: 4=LB"),
        DeclareLaunchArgument(
            "stop_button", default_value="1",
            description="急停键。Switch Pro: 1=B"),
        DeclareLaunchArgument(
            "axis_speed", default_value="1", description="速度轴，左摇杆上下（0=左X 1=左Y 2=右X 3=右Y）"),
        DeclareLaunchArgument(
            "axis_steering", default_value="2", description="转向轴，右摇杆左右（2=右X）"),
        DeclareLaunchArgument(
            "joy_timeout", default_value="0.30", description="多久没收到 /joy 就停车（秒）"),
        DeclareLaunchArgument(
            "speed_sign", default_value="1.0", description="前后反了就填 -1.0"),
        DeclareLaunchArgument(
            "steering_sign", default_value="1.0", description="左右反了就填 -1.0"),
        DeclareLaunchArgument(
            "joy_deadzone", default_value="0.05", description="joy_node 自身死区（比 max/deadzone 小）"),
        DeclareLaunchArgument(
            "autorepeat_rate", default_value="20.0", description="joy_node 重复发布频率 Hz"),

        # ---- 键盘参数 ----
        DeclareLaunchArgument(
            "speed_step", default_value="0.05", description="键盘：每次 W/S 调整的速度步长 m/s"),
        DeclareLaunchArgument(
            "alpha_step", default_value="0.04", description="键盘：每次 A/D 调整的转角步长 rad"),
        DeclareLaunchArgument(
            "input_timeout", default_value="2.0", description="键盘：多久没按键就停车（秒）"),

        # ---- 手柄 / 键盘共用 ----
        DeclareLaunchArgument(
            "max_speed", default_value="0.25", description="最大线速度 m/s"),
        DeclareLaunchArgument(
            "max_alpha", default_value="0.32", description="最大转向角 rad"),
        DeclareLaunchArgument(
            "deadzone", default_value="0.10", description="手柄：摇杆中心死区"),
    ]

    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        parameters=[{
            "device_id": ParameterValue(arg("device_id"), value_type=int),
            "deadzone": ParameterValue(arg("joy_deadzone"), value_type=float),
            "autorepeat_rate": ParameterValue(arg("autorepeat_rate"), value_type=float),
        }],
    )

    joy_teleop_node = Node(
        package="car_teleop",
        executable="joy_teleop_node",
        name="joy_teleop_node",
        output="screen",
        parameters=[{
            "axis_speed": ParameterValue(arg("axis_speed"), value_type=int),
            "axis_steering": ParameterValue(arg("axis_steering"), value_type=int),
            "enable_button": ParameterValue(arg("enable_button"), value_type=int),
            "stop_button": ParameterValue(arg("stop_button"), value_type=int),
            "max_speed": ParameterValue(arg("max_speed"), value_type=float),
            "max_alpha": ParameterValue(arg("max_alpha"), value_type=float),
            "deadzone": ParameterValue(arg("deadzone"), value_type=float),
            "joy_timeout": ParameterValue(arg("joy_timeout"), value_type=float),
            "speed_sign": ParameterValue(arg("speed_sign"), value_type=float),
            "steering_sign": ParameterValue(arg("steering_sign"), value_type=float),
        }],
    )

    keyboard_teleop_node = Node(
        package="car_teleop",
        executable="keyboard_teleop_node",
        name="keyboard_teleop_node",
        # launch 会把节点 stdin 重定向到 /dev/null，键盘节点读不到按键。
        # 用 xterm 开独立窗口，让键盘节点拿到一个真正的交互终端。
        prefix="xterm -e",
        output="screen",
        parameters=[{
            "max_speed": ParameterValue(arg("max_speed"), value_type=float),
            "speed_step": ParameterValue(arg("speed_step"), value_type=float),
            "max_alpha": ParameterValue(arg("max_alpha"), value_type=float),
            "alpha_step": ParameterValue(arg("alpha_step"), value_type=float),
            "input_timeout": ParameterValue(arg("input_timeout"), value_type=float),
        }],
    )

    car_base_node = Node(
        package="car_base",
        executable="car_base_node",
        name="car_base_node",
        output="screen",
        condition=IfCondition(arg("launch_base")),
        parameters=[{
            "serial_port": arg("serial_port"),
        }],
    )

    def choose_nodes(context):
        mode = arg("control_mode").perform(context)

        if mode == "joy":
            return [joy_node, joy_teleop_node, car_base_node]

        if mode == "keyboard":
            return [keyboard_teleop_node, car_base_node]

        raise RuntimeError(
            f"未知 control_mode: '{mode}'（可选 joy 或 keyboard）")

    return LaunchDescription(declared_arguments + [
        OpaqueFunction(function=choose_nodes),
    ])
