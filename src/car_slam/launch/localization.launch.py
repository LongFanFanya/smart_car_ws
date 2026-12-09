"""已知地图定位一键启动：map_server + AMCL + 雷达驱动 + 底盘里程计 + RViz。

TF 链：
    map ──(AMCL)──> odom ──(car_base_node)──> base_link ──(lidar_node, 静态)──> laser_frame

用法：
    ros2 launch car_slam localization.launch.py
    ros2 launch car_slam localization.launch.py map:=/绝对路径/map.yaml
    ros2 launch car_slam localization.launch.py launch_base:=false   # 底盘已在别处启动
    ros2 launch car_slam localization.launch.py launch_rviz:=false   # 不自动开 RViz

启动后在 RViz 里用 "2D Pose Estimate" 给机器人一个初始位姿，AMCL 就会开始收敛。

前提（需先安装）：
    sudo apt install ros-humble-navigation2
    提供 nav2_amcl / nav2_map_server / nav2_lifecycle_manager。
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

    default_map = os.path.join(pkg_share, "map", "map_1796660080.yaml")
    amcl_params = os.path.join(pkg_share, "config", "amcl.yaml")
    map_server_params = os.path.join(pkg_share, "config", "map_server.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "localization.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=default_map,
            description="已保存地图的 map.yaml 绝对路径"),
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
            description="是否自动启动 RViz"),

        # 1) 地图服务器：加载保存的地图，发布 /map
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                map_server_params,
                {
                    "yaml_filename": LaunchConfiguration("map"),
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                },
            ],
        ),

        # 2) AMCL：已知地图定位，发布 map→odom
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            output="screen",
            parameters=[
                amcl_params,
                {"use_sim_time": ParameterValue(use_sim_time, value_type=bool)},
            ],
        ),

        # 3) 生命周期管理器：自动 configure + activate 上面两个生命周期节点
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_localization",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "autostart": True,
                "node_names": ["map_server", "amcl"],
            }],
        ),

        # 4) 激光雷达驱动：发布 /scan + base_link→laser_frame 静态 TF
        Node(
            package="car_slam",
            executable="lidar_node",
            name="lidar_node",
            output="screen",
            parameters=[{
                "serial_port": LaunchConfiguration("lidar_port"),
            }],
        ),

        # 5) 底盘里程计：发布 /odom + odom→base_link TF（可选）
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

        # 6) RViz：加载预配置好的 localization.rviz
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ])
