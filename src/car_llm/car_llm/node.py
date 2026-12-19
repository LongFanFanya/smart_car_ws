"""整车任务管理。ROS 单线程独占运动状态，HTTP、键盘只投递事件。"""
import argparse
import json
import math
import os
from pathlib import Path
from queue import Empty, SimpleQueue
import sys
from threading import Thread
import time
from urllib.request import urlopen

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Joy
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from . import config
from .checks import front
from .coverage import Layout, Sweep, angle
from .locations import Locations, free, map_id, save
from .plan import (CHALLENGE, LABELS, PLACES, STOP, Evidence, Route, bound,
                   check_pose, parse, propose, stationary)
from .robot import Robot

clock = time.monotonic
NAV, MANUAL = "/car_llm/nav_cmd", "/car_llm/manual_cmd"
ACTIVE = {"accept", "nav", "brake", "observe", "follow", "manual", "cancel_view", "halt_view", "verify_view"}


def keyboard(events):
    for line in sys.stdin:
        if line.strip():
            events.put(("user", clock(), line.strip()))
    events.put(("user", clock(), "exit"))


def pose_of(p, q):
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return check_pose([p.x, p.y, yaw])


class Mission(Robot):
    sweep = None
    planning = None

    def __init__(self, args):
        super().__init__(args.target, args.drive)
        self.args = args
        self.locations = Locations(args.data, "mapping" if args.mapping else map_id(args.map))
        self.logfile = self.locations.folder / "events.jsonl"
        self.grid = self.marker = self.route = None
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.ac = ActionClient(self, NavigateToPose, "/car_llm/navigate_to_pose")
        self.nav_handle = self.pending = self.result = None
        self.events = SimpleQueue()
        self.epoch = 0
        self.cancelled_at = 0.
        self.quit = self.locked = self.enable = self.estop = False
        self.last_joy = self.last_check = self.last_ping = self.heartbeat = 0.
        self.use_model = False
        self.state = "idle"
        self.last_tick = clock()
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseStamped, "/goal_pose", self.on_marker, 1)
        self.create_subscription(Joy, "/joy", self.on_joy, qos_profile_sensor_data)
        for source in (NAV, MANUAL):
            self.create_subscription(Twist, source, lambda msg, t=source:self.record(t, msg), 1)
        self.create_service(Trigger, "/car_llm/stop", self.on_stop)
        self.create_timer(.025, self.update)
        self.log("启动", drive=self.drive, target=self.target, points=self.locations.points)
        print("输入中文，/sweep 全图搜索，/demo 固定点挑战，/go 确认，/stop 停车，/status 状态，/help 帮助，exit 退出", flush=True)

    def log(self, event, **data):
        row = dict(time=time.strftime("%Y-%m-%d %H:%M:%S"), state=self.state, event=event, **data)
        line = json.dumps(row, ensure_ascii=False, allow_nan=False)
        print(line, flush=True)
        try:
            with self.logfile.open("a") as file:
                file.write(line+"\n")
        except OSError as exc:
            print("日志写入失败", exc, flush=True)

    def on_map(self, msg):
        if not self.args.mapping and self.grid is not None and self.state in ACTIVE | {"planning","confirm"}:
            self.abort("地图重载")
        self.grid = msg

    def on_marker(self, msg):
        if msg.header.frame_id == "map" and self.state == "idle":
            self.marker = (clock(), pose_of(msg.pose.position, msg.pose.orientation))
            self.log("已接收标点，输入 /save door 或 /save window 保存，不会导航", pose=self.marker[1])

    def current(self):
        tf = self.tf.lookup_transform("map", "base_link", Time())
        age = (self.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)/1e9
        if not -1.2 <= age <= .5:
            raise ValueError("定位 TF 过期")
        return pose_of(tf.transform.translation, tf.transform.rotation)

    def zero(self):
        if self.output is not None and self.context.ok():
            self.output.publish(Twist())

    def abort(self, reason):
        self.epoch += 1
        self.cancelled_at = clock()
        self.zero()
        self.state = "idle"
        self.use_model = False
        if self.nav_handle is not None:
            try:
                self.nav_handle.cancel_goal_async()
            except Exception as exc:
                self.locked = True
                print("无法确认导航取消", exc)
        self.stop_robot()
        if self.sweep is not None:
            self.log("全图任务统计（静态视场估算）", **self.sweep.report())
            self.sweep = None
        self.log(reason, visited=self.route.visited if self.route else [],
                 checked=self.route.checked if self.route else [])
        self.route = None

    def on_stop(self, request, response):
        self.estop = True
        self.abort("服务停车，输入 /reset 解除")
        response.success, response.message = True, "Stop requested; check measured velocity"
        return response

    def on_joy(self, joy):
        if not self.drive:
            return
        self.last_joy = clock()
        if len(joy.buttons) <= max(1, self.args.enable) or joy.buttons[1]:
            if not self.estop:
                self.estop = True
                self.abort("手柄停车锁定，松键后 /reset")
            self.enable = True
            return
        pressed = bool(joy.buttons[self.args.enable])
        if pressed and not self.enable and not self.estop:
            self.abort("手柄接管，旧任务取消")
            self.state, self.started = "manual", clock()
            self.last_check = 0.
            self.cache.pop(MANUAL, None)
            self.manual_ready = False
        elif not pressed and self.state == "manual":
            self.abort("手柄松开")
        self.enable = pressed

    def check_graph(self):
        if not self.drive or self.estop or self.locked:
            raise ValueError("未使能、急停或导航状态未知")
        if self.output.get_subscription_count() != 1 or self.count_publishers(self.output.topic_name) != 1:
            raise ValueError("底盘专用通道连接异常")
        for t in ("/scan", "/odom", "/car/velocity"):
            if self.count_publishers(t) != 1:
                raise ValueError("发布者异常 "+t)
        if self.route and self.route.plan.camera and self.count_publishers("/vision/target") != 1:
            raise ValueError("检测器异常")
        if self.state in ("accept", "nav"):
            publishers = self.get_publishers_info_by_topic(NAV)
            if not publishers or any(p.node_name not in ("controller_server","behavior_server") for p in publishers):
                raise ValueError("导航速度源异常")
        if self.state == "manual" and self.count_publishers(MANUAL) != 1:
            raise ValueError("手柄速度源异常")
        if self.route and self.route.plan.mapped:
            self.current()
            if self.count_publishers("/map") != 1:
                raise ValueError("地图源异常")
        self.last_check = clock()

    def live_inputs(self):
        msg, status = self.sample("/scan")
        if msg is None or msg.header.frame_id != "laser_frame":
            raise ValueError("雷达缺失、过期或坐标系错误 "+status)
        if self.velocity()["status"] != "ok" or self.sample("/odom")[1] != "ok":
            raise ValueError("底盘反馈异常")
        return msg

    def forward(self, channel):
        item = self.cache.get(channel)
        if not item or clock()-item[0] > .18 or item[0] < self.started:
            self.zero()
            if self.moving_source:
                raise ValueError("速度源中断")
            return
        v, w = bound(item[1].linear.x, item[1].angular.z)
        if v:
            scan = self.live_inputs()
            field = front(scan.angle_min - (math.pi if v < 0 else 0.), scan.angle_increment,
                          scan.ranges, scan.range_min, scan.range_max)
            if field["status"] != "ok" or field["nearest_m"] <= .40:
                raise ValueError("行进方向雷达覆盖不足或障碍物过近")
        self.moving_source = bool(v)
        command = Twist()
        command.linear.x, command.angular.z = v, w
        self.output.publish(command)

    def start_sweep(self):
        if self.grid is None:
            raise ValueError("请等待 /map 和定位")
        if self.planning is not None and self.planning.is_alive():
            raise ValueError("上次地图计算尚未退出")
        home = self.current()
        settings = Layout(hfov=float(os.getenv("CAR_HFOV","60")),
                          near=float(os.getenv("CAR_NEAR","0.45")),
                          far=float(os.getenv("CAR_RANGE","2")),
                          limit=int(os.getenv("CAR_MAX_VIEWS","48")))
        self.state,self.asked = "planning",clock()
        self.epoch += 1

        def worker(epoch,grid):
            try:
                result = Sweep(grid,home,settings)
            except Exception as exc:
                result = str(exc)
            self.events.put(("sweep",epoch,result))

        self.log("按当前定位计算观察点",home=home,settings=vars(settings))
        self.planning = Thread(target=worker,args=(self.epoch,self.grid),daemon=True)
        self.planning.start()

    def accept_sweep(self, result):
        if isinstance(result,str):
            raise ValueError(result)
        self.sweep = result
        record = dict(home=result.home,points=result.points,settings=vars(result.area.settings),
                      stats=result.report())
        save(self.locations.folder/"sweep.json",record)
        self.log("全图预览",**record)
        print("planned 为规划视场内样本数，free_samples 包含隔墙及不可达区域。",flush=True)
        if not self.drive:
            self.state,self.sweep = "idle",None
            return
        self.state,self.asked = "confirm",clock()
        print("核对地图、定位与搜索范围，20 秒内 /go 执行，/stop 取消",flush=True)

    def preview(self, plan, use_model):
        if plan.target not in ("none", self.target):
            raise ValueError("当前相机类别为 "+self.target+"，请切换启动配置")
        self.plan, self.use_model = plan, use_model
        self.distance = plan.distance or self.args.distance
        missing = [LABELS[k] for k in plan.places if k not in self.locations.points]
        self.log("预览", task=plan.describe(self.distance), missing=missing, model=use_model)
        if plan.kind == "sweep":
            self.start_sweep()
        elif not plan.places and not plan.approach:
            self.log("当前视野，未移动", observation=self.search_object(self.target))
            self.state = "idle"
        elif not self.drive or missing:
            self.state = "idle"
            print("仅预览。检查实车开关和地点登记。", flush=True)
        else:
            self.state, self.asked = "confirm", clock()
            print("核对定位、目标、转向与现场，20 秒内 /go 执行整项任务", flush=True)

    def begin(self):
        if self.pending is not None or self.nav_handle is not None or self.enable or self.result is not None:
            raise ValueError("上一导航未结束或正在接管")
        self.route = Route(self.plan,self.sweep.points if self.sweep else ())
        self.check_graph()
        self.live_inputs()
        if not stationary(self.velocity()):
            raise ValueError("车辆未停稳")
        if self.plan.camera and self.sample("/vision/target")[1] != "ok":
            raise ValueError("相机没有新数据")
        self.points = (self.sweep.points if self.sweep else self.locations.points).copy()
        if self.plan.mapped:
            self.points["home"] = self.current()
            if self.sweep:
                x,y,yaw = self.points["home"]
                px,py,pyaw = self.sweep.home
                if math.hypot(x-px,y-py) > .12 or abs(angle(yaw-pyaw)) > .25:
                    raise ValueError("预览后起点已变化，请重新规划")
                self.sweep_deadline = clock()+1800
            for key in (tuple(self.sweep.points) if self.sweep else self.plan.places) + (("home",) if self.plan.back else ()):
                if self.grid is None or not free(self.grid, self.points[key]):
                    raise ValueError("目标不在地图自由区 "+key)
        self.log("开始", plan=self.plan.wire(), home=self.points.get("home"))
        self.heartbeat, self.last_ping = clock(), 0.
        self.advance()

    def advance(self):
        self.zero()
        self.started = clock()
        r = self.route
        self.log("阶段切换", phase=r.phase, place=LABELS.get(r.place,r.place))
        if r.phase == "nav":
            if not self.ac.server_is_ready():
                raise ValueError("Nav2 未就绪")
            x, y, yaw = self.points[r.place]
            g = NavigateToPose.Goal()
            g.pose.header.frame_id = "map"
            g.pose.header.stamp = self.get_clock().now().to_msg()
            pose = g.pose.pose
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            self.state, self.moving_source = "accept", False
            self.last_feedback = 0.
            self.transit = Evidence()
            self.check_graph()
            self.pending = self.ac.send_goal_async(g, feedback_callback=self.feedback)
        elif r.phase == "observe":
            self.state, self.evidence = "observe", Evidence()
        elif r.phase == "follow":
            self.state = "follow"
            outcome = self.approach_object(self.target, self.distance)
            if outcome:
                self.abort(outcome["status"])
        elif self.sweep and r.phase == "returned" and self.sweep.skipped:
            self.abort("已返航，部分观察点未能检查")
        else:
            self.abort({"not_found":"已检查全部观察点，未发现", "returned":"已返航",
                        "found":"已发现，未靠近", "arrived":"已到达"}[r.phase])

    def feedback(self, message):
        if self.state == "nav" and clock()-self.last_feedback >= 3:
            self.last_feedback = clock()
            remaining = message.feedback.distance_remaining
            if math.isfinite(remaining):
                self.log("导航反馈", remaining_m=round(remaining,2))

    def poll_action(self):
        # 即使输入了急停，也要处理迟到的接受通知并撤销该目标。
        if self.pending is not None and self.pending.done():
            future, self.pending = self.pending, None
            self.nav_handle = future.result()
            if not self.nav_handle.accepted:
                self.nav_handle = None
                if self.state == "accept":
                    raise ValueError("导航拒绝目标")
                return
            self.result = self.nav_handle.get_result_async()
            if self.state != "accept":
                self.nav_handle.cancel_goal_async()
            else:
                self.cache.pop(NAV, None)
                self.state, self.started = "nav", clock()
        if self.result is not None and self.result.done():
            future, self.result, self.nav_handle = self.result, None, None
            status = future.result().status
            if self.state == "cancel_view":
                self.zero()
                if status not in (GoalStatus.STATUS_CANCELED,GoalStatus.STATUS_SUCCEEDED):
                    raise ValueError("导航未确认取消，拒绝视觉接管")
                self.hold_view("verify")
            elif self.state == "nav":
                self.zero()
                if (self.sweep and self.route.place != "home" and
                        status == GoalStatus.STATUS_ABORTED):
                    self.hold_view("skip")
                    return
                if status != GoalStatus.STATUS_SUCCEEDED:
                    raise ValueError("导航未成功，当前点未检查，状态 "+str(status))
                self.state, self.started, self.still = "brake", clock(), None

    def hold_view(self, purpose):
        self.zero()
        self.state,self.started,self.still = "halt_view",clock(),None
        self.after_stop = purpose

    def track_view(self, now):
        """Use each received frame once. A stopped recheck must start with fresh frames."""
        item = self.cache.get("/vision/target")
        obs = self.search_object(self.target)
        if not item or now-item[0] > .5 or obs["status"] in ("no_data","stale","stale_stamp"):
            raise ValueError("视觉断流，禁止自动续搜")
        if item[0] > self.started:
            self.transit.feed(item[0],obs)
        return self.transit.verdict(now),obs

    def skip_view(self,reason):
        r = self.route
        self.sweep.skipped.append(r.place)
        self.log("未检查该点",place=r.place,reason=reason)
        if len(self.sweep.skipped) >= 3:
            self.log("未检查点达到上限，提前返航",remaining=list(r.todo))
            r.todo.clear()
        r.next_place()
        self.advance()

    def switch_view(self,now,dt):
        self.zero()
        if self.state == "cancel_view":
            if dt > 4:
                raise ValueError("等待 Nav2 取消超时，禁止接管")
            return
        if self.state == "halt_view":
            if dt > 4:
                raise ValueError("接管前未确认停稳")
            if not stationary(self.velocity()):
                self.still = None
            elif self.still is None:
                self.still = now
            elif now-self.still >= .4:
                if self.after_stop == "skip":
                    self.skip_view("Nav2 中止了该目标")
                else:
                    self.state,self.started,self.transit = "verify_view",now,Evidence()
            return
        if dt > 7 or not stationary(self.velocity()):
            raise ValueError("复核证据不足或车辆未停稳")
        found,obs = self.track_view(now)
        if found is None:
            return
        if found:
            record = dict(place="transit",pose=self.current(),target=self.target,
                          observation=obs,time=time.time())
            save(self.locations.last,record)
            self.log("停车后重新确认目标",record=record)
            self.route.phase = "follow" if self.plan.approach else "found"
        else:
            self.log("已确认目标消失，恢复当前未完成观察点",place=self.route.place)
            self.route.phase = "nav"
        self.advance()

    def motion(self, now):
        if now-self.last_check > .2:
            self.check_graph()
        self.live_inputs()
        if self.use_model:
            if now-self.heartbeat > 4:
                raise ValueError("模型服务心跳丢失")
            if now-self.last_ping > 1.2:
                self.last_ping = now
                Thread(target=self.ping, args=(self.epoch,), daemon=True).start()
        dt = now-self.started
        if self.sweep and now > self.sweep_deadline:
            raise ValueError("全图任务总超时，停车")
        if self.state in ("cancel_view","halt_view","verify_view"):
            self.switch_view(now,dt)
        elif self.state == "manual":
            if now-self.last_joy > .25:
                raise ValueError("手柄掉线")
            if not self.manual_ready:
                self.zero()
                self.manual_ready = dt > .25 and stationary(self.velocity())
                self.moving_source = False
                self.cache.pop(MANUAL, None)
                if dt > 3:
                    raise ValueError("接管停车超时")
            else:
                self.forward(MANUAL)
        elif self.state == "accept":
            self.zero()
            if dt > 5:
                raise ValueError("导航接受超时")
        elif self.state == "nav":
            if dt > 100:
                raise ValueError("单段导航超时")
            if self.sweep and self.plan.camera and self.route.place != "home":
                found,_ = self.track_view(now)
                if found:
                    self.zero()
                    self.sweep.intercepts += 1
                    if self.sweep.intercepts > 8:
                        raise ValueError("途中重复触发次数过多")
                    self.state,self.started = "cancel_view",now
                    self.nav_handle.cancel_goal_async()
                    self.log("途中发现候选目标，停止转发并等待导航终态",pending=self.route.place)
                    return
            self.forward(NAV)
        elif self.state == "brake":
            self.zero()
            if dt > 4:
                raise ValueError("停车确认超时")
            if not stationary(self.velocity()):
                self.still = None
            elif self.still is None:
                self.still = now
            elif now-self.still >= .4:
                x,y,yaw = self.current()
                gx,gy,gyaw = self.points[self.route.place]
                if self.sweep and self.route.place != "home":
                    if math.hypot(x-gx,y-gy) > .35 or abs(angle(yaw-gyaw)) > .45:
                        self.skip_view("实际位姿偏差过大")
                        return
                    if not self.plan.camera:
                        self.sweep.seen |= self.sweep.area.view((x,y,yaw))
                if math.hypot(x-gx,y-gy) > .35:
                    raise ValueError("实际定位与目标偏差过大")
                if (self.plan.kind == "search" and self.route.place != "home" and
                        abs(math.remainder(yaw-gyaw,2*math.pi)) > .45):
                    raise ValueError("观察朝向偏差过大，未检查")
                self.route.arrived()
                self.advance()
        elif self.state == "observe":
            self.zero()
            if not stationary(self.velocity()) or dt > 7:
                raise ValueError("未停稳或视觉证据不足，未判为未发现")
            item = self.cache.get("/vision/target")
            obs = self.search_object(self.target)
            if item and item[0] > self.started:
                self.evidence.feed(item[0], obs)
            found = self.evidence.verdict(now)
            if found is not None:
                record = dict(place=self.route.place, target=self.target, observation=obs, time=time.time())
                if self.sweep:
                    record["pose"] = self.current()
                    self.sweep.seen |= self.sweep.area.view(record["pose"])
                    self.log("观察进度",**self.sweep.report())
                if found:
                    save(self.locations.last, record)
                self.log("观察结果", record=record)
                self.route.observed(found)
                self.advance()
        elif self.state == "follow":
            obs = self.search_object(self.target)
            if self.sweep and obs["status"] == "not_detected":
                self.zero()
                self.stop_robot()
                self.sweep.losses += 1
                if self.sweep.losses > 3:
                    raise ValueError("跟随丢失超过上限")
                self.log("跟随丢失，已停用控制器，等待静止复核")
                self.hold_view("verify")
                return
            if obs.get("confidence",0) < .45 or obs["status"] != "visible":
                raise ValueError("目标丢失或不可靠")
            status = self.tick()
            if status:
                self.abort(status)

    def ping(self, epoch):
        try:
            with urlopen(config.URL.rsplit("/",1)[0]+"/tags",timeout=1.) as response:
                models = json.load(response)["models"]
            if any(m["name"] == self.args.model for m in models):
                self.events.put(("ping", epoch, clock()))
        except Exception:
            pass

    def infer(self, epoch, sentence):
        try:
            result = propose(sentence, self.args.model)
        except Exception as exc:
            result = str(exc)
        self.events.put(("plan",epoch,result))

    def command(self, written, line):
        if line.lower() in ("exit","quit"):
            self.quit = True
            self.abort("退出")
        elif line == "/status":
            try:
                pose = self.current()
            except Exception:
                pose = None
            self.log("状态", pose=pose, speed=self.velocity(), laser=self.front_clearance(),
                     vision=self.search_object(self.target), points=self.locations.points,
                     nav=self.ac.server_is_ready(), estop=self.estop, drive=self.drive)
        elif line == "/help":
            print("/sweep 全图找物并靠近 | /survey 仅遍历 | /demo 挑战 | /mark door 当前位置 | /save window RViz标点 | /last 上次发现 | /rule 指令 | /stop | /reset")
        elif line == "/last" or "刚才在哪" in line or "上次在哪" in line:
            print("历史观测，非当前视野", self.locations.last.read_text() if self.locations.last.exists() else "暂无")
        elif line == "/go" and self.state == "confirm" and written >= self.asked and clock()-self.asked < 20:
            self.begin()
        elif "急停" in line:
            self.estop = True
            self.abort("急停锁定，输入 /reset 解除")
        elif line == "/stop" or line.lower() == "stop" or line in ("停","停下","停车","停止","取消","别动","急停") or (
                self.state != "idle" and STOP.search(line)):
            self.abort("人工中止")
        elif self.state != "idle":
            print("当前任务进行中。用 /stop 取消")
        elif line == "/reset" and not self.enable and stationary(self.velocity()):
            self.estop = False
            self.log("已解除停车锁，未恢复任务")
        elif self.args.mapping:
            print("建图期间仅允许手柄操作")
        elif line.startswith(("/mark ","/save ")):
            op, name = line.split()
            if op == "/mark":
                if not stationary(self.velocity()):
                    raise ValueError("需要静止时标定")
                pose = self.current()
            else:
                if not self.marker or clock()-self.marker[0] > 45:
                    raise ValueError("请在 RViz 用 2D Goal Pose 新标一点")
                pose = self.marker[1]
            if not self.grid or not free(self.grid, pose):
                raise ValueError("标点未知、越界或净空不足")
            self.locations.mark(PLACES.get(name,name),pose)
            self.marker = None
            self.log("保存观察点", points=self.locations.points)
        elif line in ("/sweep","/survey"):
            target = "椅子" if self.target=="chair" else "瓶子"
            self.preview(parse("全图搜索"+target+"找到后靠近" if line=="/sweep" else "遍历地图"), False)
        elif line == "再去那里看看":
            prev = json.loads(self.locations.last.read_text())
            if prev["target"] != self.target or prev["place"] not in self.locations.points:
                raise ValueError("无可复查的历史地点")
            self.preview(parse("去"+LABELS[prev["place"]]+"找"+("瓶子" if self.target=="bottle" else "椅子")), False)
        elif line == "/demo" or line.startswith("/rule ") or (self.args.rules and not line.startswith("/")):
            self.preview(parse(CHALLENGE if line == "/demo" else line.removeprefix("/rule ")), False)
        elif line.startswith("/"):
            print("无效命令或未等待确认")
        else:
            parse(line)
            self.state, self.asked = "model", clock()
            self.epoch += 1
            Thread(target=self.infer,args=(self.epoch,line),daemon=True).start()

    def update(self):
        now = clock()
        try:
            delayed = now-self.last_tick > .25
            self.last_tick = now
            if delayed and self.state in ACTIVE:
                raise ValueError("控制循环延迟")
            for _ in range(12):
                try:
                    kind,key,data = self.events.get_nowait()
                except Empty:
                    break
                if kind == "user":
                    if key >= self.cancelled_at or data.lower() in ("exit","quit"):
                        self.command(key,data)
                    if self.quit:
                        return
                elif key == self.epoch and kind=="sweep" and self.state=="planning" and now-self.asked <= 45:
                    self.accept_sweep(data)
                elif key == self.epoch and kind == "ping":
                    self.heartbeat = data
                elif key == self.epoch and self.state == "model" and now-self.asked <= 48:
                    if isinstance(data,str):
                        raise ValueError(data)
                    self.log("模型解析", seconds=round(data[1],2))
                    self.preview(data[0],True)
            if self.state in ("confirm","model","planning") and now-self.asked > {"confirm":20,"model":48,"planning":45}[self.state]:
                self.abort("确认或模型超时")
            try:
                self.poll_action()
            except Exception as exc:
                if not isinstance(exc, ValueError):
                    self.locked = True
                raise
            if self.state in ACTIVE:
                self.motion(clock())
            else:
                self.zero()
        except Exception as exc:
            self.abort("中止 "+str(exc))


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--map",required=True)
    parser.add_argument("--data",default=str(Path.home()/".smart_car"))
    parser.add_argument("--model",default=config.MODEL)
    parser.add_argument("--rules",action="store_true")
    parser.add_argument("--mapping",action="store_true")
    parser.add_argument("--drive",action="store_true")
    parser.add_argument("--target",choices=["bottle","chair"],default="bottle")
    parser.add_argument("--distance",type=float,default=.8)
    parser.add_argument("--enable",type=int,default=5)
    args = parser.parse_args(remove_ros_args(sys.argv if argv is None else argv)[1:])
    if not .5 <= args.distance <= 3 or args.enable < 0 or args.enable == 1:
        parser.error("距离或手柄按键无效")
    rclpy.init()
    node = Mission(args)
    Thread(target=keyboard,args=(node.events,),daemon=True).start()
    try:
        while not node.quit and rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.abort("关闭")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
