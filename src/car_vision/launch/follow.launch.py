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
            'target_depth': 1.0,
            'depth_deadband': 0.05,
            'max_speed': 0.28,
            'kp_linear': 0.2,
            'kp_angular': 0.5,      # 方向反了就改成 -0.5
            'max_angular': 0.6,
            'filter_alpha': 0.3,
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
