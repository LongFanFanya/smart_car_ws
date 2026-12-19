"""ROS 2 节点：读指令 -> 结构化解析 -> 分发到真实底盘功能。

执行路径：
  navigate  -> Nav2 /navigate_to_pose 动作（place 经 config.PLACE_POSES 查表得 pose）
  approach  -> 发布 /vision/target_class 切换检测目标 + 设置 vision_follow_node 的 target_depth
  find      -> 发布 /vision/target_class（只检测；运动禁用待 vision_follow_node 加开关）
  stop      -> 取消 Nav2 目标 + 向 /cmd_vel 发零速
  clarify / unsupported -> 日志回复（未来接 TTS）

依赖 car_vision 的 follow_target.py 订阅 /vision/target_class 才能运行时切换目标；
该改动未完成前，此话题无订阅者，发布不会报错。
本节点在实车上运行前需：navigation.launch.py（navigate/stop 依赖）与视觉跟随（approach/find 依赖）。
"""
import math
import select
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import String
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import SetParameters

from . import config, dispatcher, ollama_client
from . import parser as task_parser
from .actions import Actions


class RosActions(Actions):
    """在真实 ROS 接口上执行动作，持有 LlmNode 引用以访问发布器/客户端。"""

    def __init__(self, node):
        self.node = node

    def navigate(self, place, distance=None):
        if distance:
            self.node.get_logger().warn(
                f"navigate 停靠偏移 {distance}m 暂未实现，将直达 {place}")
        pose = config.PLACE_POSES.get(place)
        if pose is None:
            self.node.get_logger().error(
                f"地点 {place} 没有位姿，请在 config.PLACE_POSES 配置")
            return
        self.node.send_nav_goal(place, *pose)

    def approach(self, target, distance):
        self.node.set_target(target)
        self.node.set_follow_depth(distance)
        self.node.get_logger().info(f"approach：目标 {target}，停靠距离 {distance}m")

    def find(self, target):
        self.node.set_target(target)
        self.node.get_logger().info(f"find：只识别 {target}，不靠近（待加运动禁用开关）")

    def stop(self):
        self.node.cancel_nav()
        self.node.publish_zero_velocity()
        self.node.get_logger().info("stop：已取消导航并停止")

    def clarify(self):
        self.node.get_logger().info("clarify：请补充地点/目标或停靠距离")

    def unsupported(self):
        self.node.get_logger().info("unsupported：暂不支持该任务")


class LlmNode(Node):
    def __init__(self):
        super().__init__("car_llm")
        self.actions = RosActions(self)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", QoSProfile(depth=1))
        self.target_pub = self.create_publisher(String, "/vision/target_class", 10)

        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.param_client = self.create_client(
            SetParameters, "/vision_follow_node/set_parameters")

    # ---- 各动作的 ROS 原语 ----
    def send_nav_goal(self, place, x, y, yaw):
        if not self.nav_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error(
                "导航动作服务 /navigate_to_pose 不可用（先启动 navigation.launch.py？）")
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f"发送导航目标：{place} ({x:.2f},{y:.2f},{yaw:.2f})")
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(self._nav_goal_response_cb)

    def _nav_goal_response_cb(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn("导航目标被拒绝")
            return
        self.get_logger().info("导航目标已接受，执行中")

    def set_target(self, target):
        self.target_pub.publish(String(data=target))

    def set_follow_depth(self, depth):
        if not self.param_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("vision_follow_node 参数服务不可用，跳过距离设置")
            return
        req = SetParameters.Request()
        req.parameters = [Parameter("target_depth", value=float(depth)).to_parameter_msg()]
        future = self.param_client.call_async(req)
        future.add_done_callback(
            lambda f: self.get_logger().info(f"target_depth 已设为 {depth}m"))

    def cancel_nav(self):
        if self.nav_client.server_is_ready():
            self.nav_client.cancel_all_goals_async()

    def publish_zero_velocity(self):
        self.cmd_pub.publish(Twist())

    # ---- 主处理：一次指令 -> 一次执行 ----
    def handle(self, text):
        try:
            result, _ = ollama_client.ask(text)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f"调用 Ollama 失败：{exc}")
            return
        try:
            task = task_parser.parse_task(result)
        except (ValueError, TypeError, KeyError) as exc:
            self.get_logger().warn(f"解析未通过：{exc}")
            self.get_logger().warn(f"模型原文 {ollama_client.answer_text(result)!r}")
            return
        self.get_logger().info(f"指令 -> {task}")
        dispatcher.dispatch(task, self.actions)


def main(argv=None):
    rclpy.init(args=argv)
    node = LlmNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    print(f"car_llm 就绪（模型 {config.MODEL}）。输入指令，exit 退出。")
    try:
        while rclpy.ok():
            # 非阻塞读 stdin，空档给 executor 处理 action/参数回调。
            if select.select([sys.stdin], [], [], 0.1)[0]:
                line = sys.stdin.readline()
                if not line:
                    break
                text = line.strip()
                if text.lower() in ("exit", "quit"):
                    break
                if text:
                    node.handle(text)
            executor.spin_once(timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
