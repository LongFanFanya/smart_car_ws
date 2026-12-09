#!/usr/bin/env python3
"""
后台监视导航关键信号，定位“到了目标还拐弯 / 撞墙 / aborted / 走走停停”等问题。

纯被动监听，不控制车，随时 Ctrl-C 停止，不会干扰导航。
只订阅标准消息类型（geometry_msgs / nav_msgs / action_msgs），不碰 nav2 action 内部类型，
因此不会因为消息类型问题而崩溃。

监听：
  /amcl_pose                      机器人在地图里的位姿（AMCL 估计）
  /plan                           全局路径（最后一点就是目标点）
  /cmd_vel                        控制器下发给底盘的速度
  /navigate_to_pose/_action/status 导航动作状态（执行中/成功/中止…）

计算：
  dist_to_goal   到目标剩余距离（用 /plan 终点 + 机器人位姿算）
  angle_to_goal  目标在车头坐标系里的方位角（0=正前方，+左，-右）
  yaw_error      目标朝向 vs 车头朝向（goal_checker 判定的量）

输出：
  1) 终端实时打印一行关键量
  2) 同时写 CSV（默认 /tmp/nav_monitor_<时间戳>.csv）
  3) 实时预警：到点还转、冲过头、动作中止

用法：
  source /opt/ros/humble/setup.bash
  python3 nav_monitor.py                 # 默认 5Hz
  python3 nav_monitor.py --hz 10 --csv /tmp/nav.csv
"""

import argparse
import csv
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from action_msgs.msg import GoalStatusArray


STATUS_NAMES = {
    0: "UNKNOWN", 1: "ACCEPTED", 2: "EXECUTING", 3: "CANCELING",
    4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED",
}


def yaw_from_quat(q):
    """四元数 -> 绕 z 轴的偏航角，范围 [-pi, pi]。"""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_pi(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class NavMonitor(Node):
    def __init__(self, hz, csv_path):
        super().__init__("nav_monitor")

        self.robot = None        # (x, y, yaw) 来自 /amcl_pose
        self.goal = None         # (x, y, yaw) 来自 /plan 最后一点
        self.cmd = None          # (vx, wz) 来自 /cmd_vel
        self.plan_points = None  # 路径点数
        self.status = None       # (code, text)

        # 只订阅标准类型
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._guard(self.on_amcl), 10)
        self.create_subscription(Twist, "/cmd_vel", self._guard(self.on_cmd), 10)
        self.create_subscription(Path, "/plan", self._guard(self.on_plan), 10)
        self.create_subscription(
            GoalStatusArray, "/navigate_to_pose/_action/status",
            self._guard(self.on_status), 10)

        self.csv = open(csv_path, "w", newline="")
        self.writer = csv.writer(self.csv)
        self.writer.writerow([
            "t", "robot_x", "robot_y", "robot_yaw_deg",
            "goal_x", "goal_y", "goal_yaw_deg",
            "dist_to_goal", "angle_to_goal_deg", "yaw_error_deg",
            "cmd_vx", "cmd_wz", "action_status", "plan_points",
        ])
        self.csv.flush()

        self.t0 = time.time()
        self._prev_dist = None
        self.timer = self.create_timer(1.0 / hz, self.tick)
        self.get_logger().info(f"监视已启动，CSV -> {csv_path}")

    # 回调包一层保护：任何一条消息异常都只打印警告，不让脚本退出。
    def _guard(self, fn):
        def wrapper(msg):
            try:
                fn(msg)
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn(f"处理消息出错（忽略）：{e}")
        return wrapper

    # ---- 回调 ----
    def on_amcl(self, m):
        p = m.pose.pose.position
        self.robot = (p.x, p.y, yaw_from_quat(m.pose.pose.orientation))

    def on_cmd(self, m):
        self.cmd = (m.linear.x, m.angular.z)

    def on_plan(self, m):
        self.plan_points = len(m.poses)
        if m.poses:
            last = m.poses[-1].pose
            self.goal = (last.position.x, last.position.y,
                         yaw_from_quat(last.orientation))

    def on_status(self, m):
        if m.status_list:
            st = m.status_list[-1]
            self.status = (st.status, st.text)

    # ---- 主循环 ----
    def tick(self):
        t = time.time() - self.t0
        if self.robot is None:
            print(f"[{t:6.2f}s] 等待 /amcl_pose ...（导航/定位还没起？）")
            return

        rx, ry, ryaw = self.robot
        gx = gy = gyaw = None
        if self.goal:
            gx, gy, gyaw = self.goal
        vx, wz = self.cmd if self.cmd else (0.0, 0.0)
        code, text = self.status if self.status else (-1, "-")

        # 到目标距离 / 方位角 / 朝向误差（都由 plan 终点 + 机器人位姿算）
        dist = ang = yaw_err = None
        if gx is not None:
            dist = math.hypot(gx - rx, gy - ry)
            ang = math.degrees(wrap_pi(math.atan2(gy - ry, gx - rx) - ryaw))
        if gyaw is not None:
            yaw_err = math.degrees(wrap_pi(gyaw - ryaw))

        status_str = f"{code}:{STATUS_NAMES.get(code, '?')}"

        gx_s = f"{gx:6.3f}" if gx is not None else "  -   "
        gy_s = f"{gy:6.3f}" if gy is not None else "  -   "
        dist_s = f"{dist:6.3f}" if dist is not None else "  -   "
        ang_s = f"{ang:7.1f}" if ang is not None else "   -   "
        yawerr_s = f"{yaw_err:7.1f}" if yaw_err is not None else "   -   "
        print(
            f"[{t:6.2f}s] pos=({rx:6.3f},{ry:6.3f},{math.degrees(ryaw):7.1f}°) "
            f"goal=({gx_s},{gy_s}) dist={dist_s} ang={ang_s}° "
            f"yawErr={yawerr_s}° cmd=({vx:+.3f},{wz:+.3f}) "
            f"act={status_str}"
        )

        self.writer.writerow([
            f"{t:.2f}", f"{rx:.3f}", f"{ry:.3f}", f"{math.degrees(ryaw):.1f}",
            f"{gx:.3f}" if gx is not None else "",
            f"{gy:.3f}" if gy is not None else "",
            f"{math.degrees(gyaw):.1f}" if gyaw is not None else "",
            f"{dist:.3f}" if dist is not None else "",
            f"{ang:.1f}" if ang is not None else "",
            f"{yaw_err:.1f}" if yaw_err is not None else "",
            f"{vx:.3f}", f"{wz:.3f}", status_str,
            self.plan_points if self.plan_points is not None else "",
        ])
        self.csv.flush()

        # ---- 实时预警 ----
        if code == 6:
            print(f"  ⚠ 动作已 ABORTED，原因：{text!r}")
        if dist is not None and dist < 0.30 and abs(wz) > 0.05:
            print("  ⚠ 已到点(<0.3m)却还在转(wz 非零) —— 疑似 yaw 未判定到达")
        if self._prev_dist is not None and dist is not None:
            if dist > self._prev_dist + 0.08 and self._prev_dist < 0.6:
                print("  ⚠ 距离目标突然变大 —— 疑似冲过头 / 被推离")
        self._prev_dist = dist

    def destroy_node(self):
        try:
            self.csv.close()
        finally:
            super().destroy_node()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--hz", type=float, default=5.0,
                        help="刷新频率（默认 5）")
    parser.add_argument("--csv", type=str, default="",
                        help="CSV 输出路径（默认 /tmp/nav_monitor_时间戳.csv）")
    args = parser.parse_args()

    csv_path = args.csv or f"/tmp/nav_monitor_{time.strftime('%Y%m%d_%H%M%S')}.csv"

    rclpy.init()
    node = NavMonitor(args.hz, csv_path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        print(f"\nCSV 已保存: {csv_path}")


if __name__ == "__main__":
    main()
