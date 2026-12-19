"""真实 ROS 接口。只转发当前任务 C++ 控制器的输出，不让模型生成 Twist。"""
import math
import os
import subprocess
import time
import uuid
from pathlib import Path

from ament_index_python.packages import get_package_prefix
from car_vision.msg import Target
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from .checks import front, motion_blocker, observation, valid_twist

BASE = "/car_llm/base_cmd"


class Robot(Node):
    def __init__(self, target, drive):
        super().__init__("car_llm_assistant")
        self.target = target
        self.cache = {}
        self.drive = drive
        self.output = self.create_publisher(Twist, BASE, 1) if drive else None
        self.job = None
        self.child = None
        self.control_sub = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic, kind in [("/vision/target", Target), ("/scan", LaserScan),
                            ("/odom", Odometry), ("/car/velocity", TwistStamped)]:
            self.create_subscription(kind, topic, lambda msg, t=topic: self.record(t, msg), qos)

    def record(self, topic, msg):
        self.cache[topic] = (time.monotonic(), msg)

    def sample(self, topic):
        if topic not in self.cache:
            return None, "no_data"
        received, msg = self.cache[topic]
        if time.monotonic() - received > 0.5:
            return None, "stale"
        if hasattr(msg, "header"):
            stamp = msg.header.stamp
            age = self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec
            if not -100_000_000 <= age <= 500_000_000:
                return None, "stale_stamp"
        return msg, "ok"

    def search_object(self, target):
        # Target.msg 没有类别/时间戳，类别来自检测器启动配置，只能判断接收时间。
        msg, status = self.sample("/vision/target")
        data = observation(msg.found, msg.confidence, msg.depth, msg.offset_x) if msg else {"status": status}
        return dict(data, target=target, scope="current_view")

    def front_clearance(self):
        msg, status = self.sample("/scan")
        if msg is None:
            return {"status": status}
        if msg.header.frame_id != "laser_frame":
            return {"status": "unexpected_frame"}
        return front(msg.angle_min, msg.angle_increment, msg.ranges, msg.range_min, msg.range_max)

    def velocity(self):
        msg, status = self.sample("/car/velocity")
        if msg is None:
            return {"status": status}
        v, w = msg.twist.linear.x, msg.twist.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            return {"status": "invalid_velocity"}
        return {"status": "ok", "vx_m_s": v, "wz_rad_s": w}

    def get_vehicle_state(self):
        data = {"velocity": self.velocity()}
        msg, status = self.sample("/odom")
        data["odom"] = {"status": status}
        if msg:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            if all(map(math.isfinite, (p.x, p.y, yaw))):
                data["odom"].update(frame=msg.header.frame_id, x_m=p.x, y_m=p.y, yaw_rad=yaw)
            else:
                data["odom"]["status"] = "invalid_pose"
        return data

    def preflight(self, goal):
        if not self.drive:
            return "read_only"
        if self.output.get_subscription_count() < 1 or self.count_publishers(self.output.topic_name) != 1:
            return "check_base_cmd_connections"
        for name in ["/vision/target", "/car/velocity", "/scan"]:
            if self.count_publishers(name) != 1:
                return "check_publishers:" + name
        return motion_blocker(self.search_object(self.target), self.front_clearance(),
                              self.velocity(), goal)

    def approach_object(self, target, distance):
        reason = self.preflight(distance)
        if reason:
            return {"status": reason}
        if abs(self.velocity()["vx_m_s"]) > 0.02:
            return {"status": "base_not_stationary"}
        depth = self.search_object(target)["depth_m"]
        if depth <= distance + 0.05:
            return {"status": "already_in_band", "depth_m": depth}
        # 每次独立通道，旧进程或旧消息无法给下一次任务提供速度。
        tag = uuid.uuid4().hex[:12]
        topic = "/car_llm/control_" + tag
        binary = Path(get_package_prefix("car_vision")) / "lib/car_vision/vision_follow_node"
        params = {"target_depth": float(distance), "wheelbase": 0.144, "max_speed": 0.15,
                  "depth_deadband": 0.05, "resume_margin": 0.01, "angular_deadband": 0.08,
                  "target_timeout": 0.5, "max_curvature": 0.8,
                  "camera_hfov_deg": float(os.getenv("CAR_HFOV","60"))}
        cmd = [str(binary), "--ros-args", "-r", "__node:=follow_" + tag,
               "-r", "/cmd_vel:=" + topic, "--log-level", "warn"]
        for key, value in params.items():
            cmd.extend(["-p", f"{key}:={value}"])
        self.control_sub = self.create_subscription(Twist, topic, lambda m: self.record(topic, m), 1)
        self.child = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, start_new_session=True)
        self.job = {"goal": distance, "topic": topic, "start": time.monotonic(),
                    "tick": time.monotonic(), "hold": None, "preflight": 0.0}
        return None  # 异步任务。完成或中止后才把结果回给模型。

    def tick(self):
        job = self.job
        now = time.monotonic()
        goal = job["goal"]
        if now - job["tick"] > 0.25:
            return "control_loop_delayed"
        job["tick"] = now
        if now - job["start"] >= 25:
            return "timeout"
        if self.child.poll() is not None:
            return "controller_exited"
        vision, scan, speed = self.search_object(self.target), self.front_clearance(), self.velocity()
        reason = motion_blocker(vision, scan, speed, goal)
        if now - job["preflight"] >= 0.25:
            reason = reason or self.preflight(goal)
            job["preflight"] = now
        if reason:
            return reason
        if vision["depth_m"] <= goal + 0.05:
            self.output.publish(Twist())
            if abs(speed["vx_m_s"]) > 0.02 or abs(speed["wz_rad_s"]) > .05:
                job["hold"] = None
            elif job["hold"] is None:
                job["hold"] = now
            elif now - job["hold"] >= 0.5:
                return "in_band_stationary"
            return None
        job["hold"] = None
        if job["topic"] not in self.cache:
            return "no_controller_output" if now - job["start"] > 4 else None
        stamp, cmd = self.cache[job["topic"]]
        if self.count_publishers(job["topic"]) != 1:
            return "unexpected_controller_source"
        if now - stamp > 0.18 or not valid_twist(cmd.linear.x, cmd.angular.z):
            return "invalid_or_stale_control"
        safe = Twist()
        safe.linear.x, safe.angular.z = cmd.linear.x, cmd.angular.z
        self.output.publish(safe)
        return None

    def stop_robot(self):
        if self.output is not None and self.context.ok():
            self.output.publish(Twist())
        if self.job:
            self.cache.pop(self.job["topic"], None)
        self.job = None
        if self.control_sub is not None:
            self.destroy_subscription(self.control_sub)
            self.control_sub = None
        if self.child is not None:
            self.child.terminate()
            try:
                self.child.wait(timeout=0.6)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
            self.child = None
        return {"status": "local_task_cancelled" if self.drive else "read_only"}
