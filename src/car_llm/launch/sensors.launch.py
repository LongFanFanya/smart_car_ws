"""沿用 follow.launch.py 的实机检测器，只按需启动底盘和 LD14。"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    actions = []
    if arg("camera") == "true":
        for name in ("python", "script"):
            if not Path(arg(name)).is_file():
                raise RuntimeError(f"未找到 {arg(name)}，请指定 {name}:=绝对路径")
        actions.append(ExecuteProcess(
            cmd=[arg("python"), arg("script"), "--mode", "camera", "--source", arg("source"),
                 "--target", arg("target"), "--conf", "0.2"], output="screen"))
    if arg("lidar") == "true":
        actions.append(Node(package="car_slam", executable="lidar_node", output="screen",
                            parameters=[{"serial_port": arg("lidar_port")}]))
    if arg("base") == "true":
        # 专用速度通道，原有遥控、Nav2 的 /cmd_vel 不接入此实例。
        actions.append(Node(package="car_base", executable="car_base_node", output="screen",
                            remappings=[("/cmd_vel", "/car_llm/base_cmd")],
                            parameters=[{"serial_port": arg("serial_port")}]))
    return actions


def generate_launch_description():
    folder = Path.home() / "car_vision"
    defaults = {"python": str(folder / ".venv_depth26/bin/python3"),
                "script": str(folder / "scripts/follow_target.py"), "source": "0",
                "serial_port": "/dev/ttyUSB0", "lidar_port": "/dev/ttyTHS1"}
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    for k, v in (("camera", "true"), ("base", "false"), ("lidar", "false")):
        args.append(DeclareLaunchArgument(k, default_value=v, choices=["true", "false"]))
    args.append(DeclareLaunchArgument("target", default_value="bottle", choices=["bottle","chair"]))
    return LaunchDescription(args + [OpaqueFunction(function=start)])
