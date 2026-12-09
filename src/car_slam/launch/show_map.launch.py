"""只看地图 + RViz 读坐标：map_server + 静态 TF + RViz（不带激光/底盘/AMCL）。

用途：手动画禁行区之前，打开地图看障碍，鼠标悬停读 map 坐标（底部状态栏 x/y）。

用法：
    ros2 launch car_slam show_map.launch.py
    ros2 launch car_slam show_map.launch.py map:=/绝对路径/map.yaml

读坐标两种方式：
    1) 鼠标悬停在地图上，RViz 底部状态栏显示 x: ... y: ...（map 系，米）。
    2) 顶部工具栏选 "Measure"（卷尺图标），点击两点量距离。
把坐标填进 config/keepout_zones.yaml，再跑 scripts/draw_into_map.py 烘焙进地图。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("car_slam")

    default_map = os.path.join(pkg_share, "map", "map_1796660080.yaml")
    map_server_params = os.path.join(pkg_share, "config", "map_server.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "map_view.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "map", default_value=default_map,
            description="已保存地图的 map.yaml 绝对路径"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="是否使用仿真时间（实物车保持 false）"),

        # 1) 地图服务器：加载地图，发布 /map（frame_id=map）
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

        # 2) 生命周期管理器：自动 configure + activate map_server
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map",
            output="screen",
            parameters=[{
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "autostart": True,
                "node_names": ["map_server"],
            }],
        ),

        # 3) 静态 TF：map -> base_link 恒等，让 RViz 认 map 这个固定坐标系、状态栏能显示坐标
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="static_tf_map_base",
            output="screen",
            arguments=["--frame-id", "map", "--child-frame-id", "base_link"],
        ),

        # 4) RViz：加载只含地图的配置，TopDownOrtho 俯视图
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
        ),
    ])
