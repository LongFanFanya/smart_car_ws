"""Humble 整车启动。只启动一套设备，底盘与 Nav2 均使用独立通道。"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, Shutdown)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def option(k):
        return LaunchConfiguration(k).perform(context)

    slam = Path(get_package_share_directory("car_slam"))
    params = str(slam / "config/nav2_params.yaml")
    bt = str(slam / "config/navigate_to_pose_ackermann.xml")
    mapping = option("mapping") == "true"
    include_file = "slam.launch.py" if mapping else "localization.launch.py"
    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(slam / "launch" / include_file)),
        launch_arguments={"map":option("map"), "launch_base":"false",
                          "launch_rviz":"false", "lidar_port":option("lidar_port")}.items())]
    actions.append(Node(package="car_base", executable="car_base_node",
                        parameters=[{"serial_port": option("serial_port")}],
                        remappings=[("/cmd_vel", "/car_llm/base_cmd")],
                        on_exit=Shutdown(reason="底盘节点退出")))
    # RViz 的 /goal_pose 仅用来标记候选位置。它不能向本导航器提交目标。
    servers = [("nav2_planner","planner_server"), ("nav2_controller","controller_server"),
                          ("nav2_behaviors","behavior_server"), ("nav2_bt_navigator","bt_navigator"),
                          ("nav2_waypoint_follower","waypoint_follower"),
                          ("nav2_lifecycle_manager","lifecycle_manager_navigation")]
    for package, name in ([] if mapping else servers):
        overrides = []
        if name == "planner_server":
            # 1 / 1.90 m⁻¹，兼顾实际转向上限。
            overrides.append({"GridBased.minimum_turning_radius":.53})
        if name == "bt_navigator":
            overrides.append({"default_nav_to_pose_bt_xml":bt})
        if name == "controller_server":
            overrides.append({"goal_checker.yaw_goal_tolerance":.4,
                              "FollowPath.regulated_linear_scaling_min_speed":.09})
        actions.append(Node(package=package, name=name,
            executable="lifecycle_manager" if name.startswith("lifecycle") else name,
            parameters=[params]+overrides,
            remappings=[("/cmd_vel","/car_llm/nav_cmd"), ("/goal_pose","/car_llm/unused_goal"),
                        ("/navigate_to_pose","/car_llm/navigate_to_pose")],
            on_exit=Shutdown(reason=name+" stopped")))
    if not mapping and option("camera") == "true":
        for k in ("python","script"):
            if not Path(option(k)).is_file():
                raise RuntimeError("缺少板端检测文件 "+option(k))
        actions.append(ExecuteProcess(cmd=[option("python"),option("script"),
            "--mode","camera","--source",option("source"),"--target",option("target"),"--conf","0.2"],
            cwd=str(Path(option("script")).parent.parent),
            on_exit=Shutdown(reason="检测器退出")))
    if option("joy") == "true":
        actions += [
            Node(package="joy", executable="joy_node", parameters=[{"autorepeat_rate":20.0}]),
            Node(package="car_teleop", executable="joy_teleop_node",
                 parameters=[{"enable_button":int(option("enable")), "stop_button":1, "max_speed":.15,
                              "axis_speed":1, "axis_steering":2}],
                 remappings=[("/cmd_vel","/car_llm/manual_cmd")])]
    if option("rviz") == "true":
        view = slam/"rviz/slam.rviz" if mapping else Path(get_package_share_directory("car_llm"))/"launch/mission.rviz"
        actions.append(Node(package="rviz2", executable="rviz2",
            arguments=["-d",str(view)]))
    return actions


def generate_launch_description():
    root = Path.home()/"car_vision"
    defaults = {"map":str(Path(get_package_share_directory("car_slam"))/"map/map_1796660080.yaml"),
                "serial_port":"/dev/stm32", "lidar_port":"/dev/ttyTHS1",
                "python":str(root/".venv_depth26/bin/python3"), "script":str(root/"scripts/follow_target.py"),
                "source":"0", "enable":"5"}
    args = [DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]
    args += [DeclareLaunchArgument(k, default_value="true", choices=["true","false"])
             for k in ("camera","joy","rviz")]
    args.append(DeclareLaunchArgument("mapping",default_value="false",choices=["true","false"]))
    args.append(DeclareLaunchArgument("target", default_value="bottle", choices=["bottle","chair"]))
    return LaunchDescription(args+[OpaqueFunction(function=start)])
