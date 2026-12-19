"""在单独 ROS 域中模拟 Nav2、TF、雷达、相机与底盘，运行真实 Mission 与 C++ 控制器。
只使用测试速度输出；不启动底盘、相机、串口、真实 Nav2 或模型。
"""
import json
import math
import os
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionServer
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from car_vision.msg import Target
from tf2_ros import TransformBroadcaster

from car_llm.node import Mission
from car_llm import robot


def run(directory):
    if os.environ.get("ROS_DOMAIN_ID") != "84" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("使用 ./car ros-test 启动")
    rclpy.init()
    sim = Node("controller_server")
    sim_ns = "/test_" + uuid.uuid4().hex
    robot.BASE = sim_ns + "/output"
    test_args = SimpleNamespace(drive=True,target="bottle",data=directory,map=sys.argv[1],
                                rules=True,mapping=False,distance=.8,enable=5,model="offline")
    node = Mission(test_args)
    assert node.output.topic_name == robot.BASE
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    executor.add_node(node)
    pub = {name:sim.create_publisher(cls,name,1) for name,cls in
           [("/scan",LaserScan),("/car/velocity",TwistStamped),("/odom",Odometry),("/vision/target",Target),
            ("/car_llm/nav_cmd",Twist)]}
    map_pub = sim.create_publisher(OccupancyGrid,"/map",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.origin.orientation.w = 1.
    grid.info.origin.position.x = grid.info.origin.position.y = -2.
    grid.info.width = grid.info.height = 100
    grid.info.resolution = .05
    grid.data = [0]*10000
    tf = TransformBroadcaster(sim)
    scan = LaserScan()
    scan.header.frame_id = "laser_frame"
    scan.angle_min,scan.angle_increment = -math.pi,math.pi/180
    scan.range_min,scan.range_max = .05,8.
    scan.ranges = [2.]*360
    x = 0.
    trace = []
    output = []
    sim.create_subscription(Twist,robot.BASE,lambda m:output.append((node.state,m.linear.x)),1)

    def execute(handle):
        nonlocal x
        x = handle.request.pose.pose.position.x
        trace.append(x)
        handle.succeed()
        return NavigateToPose.Result()

    action = ActionServer(sim,NavigateToPose,"/car_llm/navigate_to_pose",execute)
    node.locations.mark("door",(.5,0.,0.))
    node.locations.mark("window",(1.,0.,0.))
    at = None

    def tick():
        t = sim.get_clock().now().to_msg()
        od,vel = Odometry(),TwistStamped()
        od.header.stamp = vel.header.stamp = scan.header.stamp = t
        od.pose.pose.orientation.w = 1.
        od.pose.pose.position.x = x
        tr = TransformStamped()
        tr.header.frame_id,tr.child_frame_id,tr.header.stamp = "map","base_link",t
        tr.transform.rotation.w = 1.
        tr.transform.translation.x = x
        tf.sendTransform(tr)
        obj = Target()
        obj.found = x == at
        obj.depth = .81 if any(v>0 for _,v in output) else 1.3
        obj.confidence = .9
        for topic,m in (("/odom",od),("/car/velocity",vel),("/vision/target",obj),("/scan",scan)):
            pub[topic].publish(m)

    sim.create_timer(.05,tick)
    def until(predicate,seconds):
        deadline=time.monotonic()+seconds
        while not predicate():
            if time.monotonic()>deadline:
                raise TimeoutError("ROS 测试超时 "+node.state)
            executor.spin_once(timeout_sec=.02)

    try:
        until(lambda:map_pub.get_subscription_count()>0 and node.ac.server_is_ready() and
              node.output.get_subscription_count()==1 and node.sample("/vision/target")[1]=="ok" and
              node.tf.can_transform("map","base_link",rclpy.time.Time()),8.)
        map_pub.publish(grid)
        until(lambda:node.grid is not None and node.sample("/scan")[1]=="ok",3.)
        for at,expected in [(None,[.5,1.,0.]),(.5,[.5]),(1.,[.5,1.])]:
            trace.clear()
            output.clear()
            node.command(time.monotonic(),"/demo")
            assert node.state=="confirm"
            node.command(time.monotonic(),"/go")
            until(lambda:node.state=="idle",17.)
            result = json.loads(node.logfile.read_text().splitlines()[-1])
            assert trace == expected,(trace,result)
            assert result["event"]==("已返航" if at is None else "in_band_stationary"), result
            assert all(0<=s<=.15001 and (s==0 or state=="follow") for state,s in output)
            assert any(v>0 for _,v in output)==(at is not None)
            print("ROS 合成闭环通过",trace,result["event"])
    finally:
        node.abort("测试关闭")
        action.destroy()
        executor.shutdown()
        node.destroy_node()
        sim.destroy_node()
        rclpy.shutdown()


if __name__=="__main__":
    with tempfile.TemporaryDirectory() as d:
        run(d)
