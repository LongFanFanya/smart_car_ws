from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

# venv 里的 python 解释器：直接调用等价于先 activate 再 python3
VENV_PYTHON = '/home/longrunfan/car_vision/.venv_depth26/bin/python3'
DETECT_SCRIPT = '/home/longrunfan/car_vision/scripts/follow_target.py'


def generate_launch_description():
    # 1) 目标检测 + 深度（发布 /vision/target，含目标中心深度）
    detector = ExecuteProcess(
        cmd=[
            VENV_PYTHON,
            DETECT_SCRIPT,
            '--mode', 'camera',
            '--source', '0',
            '--target', 'bottle',   # 改成你要跟踪的类别
            '--conf', '0.2',
        ],
        output='screen',
    )

    # 2) 视觉跟随（订阅 /vision/target，发布 /cmd_vel）
    vision_follow = Node(
        package='car_vision',
        executable='vision_follow_node',
        name='vision_follow_node',
        output='screen',
        parameters=[{
            'target_depth': 0.5,         # 保持的距离（米）
            'depth_deadband': 0.05,      # 距离死区：±0.05m 内不动作
            'angular_deadband': 0.08,    # 偏移死区：±0.08 内不转（抑制摇头）
            'max_speed': 0.5,
            'max_acceleration': 0.3,     # 加速更快逼近目标
            # 电机（深度误差 -> 线速度）增量式 PID
            'kp_linear': 0.5,
            'ki_linear': 0.08,
            'kd_linear': 0.01,
            # 舵机：比例 + 边缘反打，曲率 = kp_angular*offset + kp_edge*offset/(1-|offset|)
            'kp_angular': 0.8,           # 基础转向增益
            'kp_edge': 0.3,              # 边缘反打强度，越大越早把目标拽回来
            'max_curvature': 0.8,        # 最大转向曲率 1/m（底盘上限约 1.94）
            'min_speed_ratio': 0.3,      # 目标偏到画面边缘时保留的最低速度比例（用于蠕行转向）
            'filter_alpha': 0.4,         # 低通系数，越小越平滑、响应越慢
            'target_timeout': 0.5,
        }],
    )

    # 3) 底盘（订阅 /cmd_vel，驱动电机）
    car_base = Node(
        package='car_base',
        executable='car_base_node',
        name='car_base_node',
        output='screen',
        parameters=[{
            'serial_port': '/dev/ttyUSB0',   # 改成实际串口号
        }],
    )

    return LaunchDescription([
        detector,
        vision_follow,
        car_base,
    ])
