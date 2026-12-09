"""SLAM 建图一键启动：slam_toolbox + 雷达驱动 + 底盘里程计 + RViz。

TF 链（建图时 map→odom 由 slam_toolbox 发布）：
    map ──(slam_toolbox)──> odom ──(car_base_node)──> base_link ──(lidar_node, 静态)──> laser_frame

用法：
    ros2 launch car_slam slam.launch.py
    ros2 launch car_slam slam.launch.py lidar_port:=/dev/ttyTHS1 serial_port:=/dev/stm32
    ros2 launch car_slam slam.launch.py launch_base:=false   # 底盘已在别处启动
    ros2 launch car_slam slam.launch.py launch_rviz:=false   # 不开 RViz

建图完成后保存地图（另开终端，机器人停在原地）：
    ros2 run nav2_map_server map_saver_cli -f ~/map
    生成 ~/map.pgm 与 ~/map.yaml，两个文件放一起，之后定位用 localization.launch.py 加载。

前提（需先安装）：
    sudo apt install ros-humble-slam-toolbox
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("car_slam")

    slam_params = os.path.join(pkg_share, "config", "slam.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "slam.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="是否使用仿真时间（实物车保持 false）"),
        DeclareLaunchArgument(
            "launch_base", default_value="true",
            description="是否顺带启动底盘里程计 car_base_node"),
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/stm32",
            description="底盘串口（仅 launch_base:=true 时生效）"),
        DeclareLaunchArgument(
            "lidar_port", default_value="/dev/ttyTHS1",
            description="激光雷达串口"),
        DeclareLaunchArgument(
            "launch_rviz", default_value="true",
            description="是否启动 RViz 可视化"),

        # 1) slam_toolbox：订阅 /scan + TF，发布 /map + map→odom（建图模式）
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[
                slam_params,
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),

        # 2) 激光雷达驱动：发布 /scan + base_link→laser_frame 静态 TF
        Node(
            package="car_slam",
            executable="lidar_node",
            name="lidar_node",
            output="screen",
            parameters=[{
                "serial_port": LaunchConfiguration("lidar_port"),
            }],
        ),

        # 3) 底盘里程计：发布 /odom + odom→base_link TF（可选）
        Node(
            package="car_base",
            executable="car_base_node",
            name="car_base_node",
            output="screen",
            condition=IfCondition(LaunchConfiguration("launch_base")),
            parameters=[{
                "serial_port": LaunchConfiguration("serial_port"),
            }],
        ),

        # 4) RViz：Fixed Frame 已配成 map，显示 /scan 与 /map（可选）
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ])
