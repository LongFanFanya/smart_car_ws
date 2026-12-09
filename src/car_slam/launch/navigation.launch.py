"""单目标点导航一键启动：定位 + Nav2 导航栈 + RViz。

= 定位部分（复用 localization.launch.py）=
    map_server + AMCL + 雷达驱动 + 底盘里程计（含各自 TF）

= 导航部分（本脚本新增）=
    planner_server  全局规划（NavFn）
    controller_server 路径跟踪（RPP，阿克曼）
    bt_navigator    行为树（导航动作入口）
    behavior_server 恢复行为（spin/backup/wait/...）
    waypoint_follower 途经点跟随（下一步遍历用）
    lifecycle_manager_navigation 自动 activate 以上节点

用法：
    ros2 launch car_slam navigation.launch.py

启动后：
    1. RViz 里先用 "2D Pose Estimate" 给初始位姿让 AMCL 收敛
    2. 用 "Nav2 Goal" 工具点一个目标点，车就开始规划+跟踪
"""

import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_share = get_package_share_directory("car_slam")

    nav2_params = os.path.join(pkg_share, "config", "nav2_params.yaml")
    rviz_config = os.path.join(pkg_share, "rviz", "navigation.rviz")

    # 定位部分：复用 localization.launch.py（只关掉它自带的 RViz，
    # 这里用 navigation.rviz 统一显示导航图层）。
    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "localization.launch.py")
        ),
        launch_arguments={"launch_rviz": "false"}.items(),
    )

    return LaunchDescription([
        localization_launch,

        # ---- Nav2 导航栈（共用一个 nav2_params.yaml，各取自己那节）----
        Node(
            package="nav2_planner",
            executable="planner_server",
            name="planner_server",
            output="screen",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_controller",
            executable="controller_server",
            name="controller_server",
            output="screen",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            name="behavior_server",
            output="screen",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            name="bt_navigator",
            output="screen",
            parameters=[nav2_params],
        ),
        Node(
            package="nav2_waypoint_follower",
            executable="waypoint_follower",
            name="waypoint_follower",
            output="screen",
            parameters=[nav2_params],
        ),

        # 导航侧生命周期管理器：自动 configure + activate 上面这些节点
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[nav2_params],
        ),

        # RViz：加载预配置的导航视图（含 Nav2 Goal 工具、代价地图、路径）
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
        ),
    ])
