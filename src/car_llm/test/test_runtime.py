"""在没有 ROS 的 Mac 上给实际任务方法注入可控时钟、消息和 Action future。"""
from concurrent.futures import Future
from contextlib import redirect_stdout
import io
import importlib
import math
from queue import SimpleQueue
import sys
from types import ModuleType, SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch

from car_llm.plan import CHALLENGE, Route, parse


class Twist:
    def __init__(self, v=0., w=0.):
        self.linear = Obj(x=v)
        self.angular = Obj(z=w)


def load_mission():
    modules = {}
    def mock(name,**members):
        m=ModuleType(name)
        vars(m).update(members)
        modules[name]=m
        if "." in name:
            prefix,attr=name.rsplit(".",1)
            if prefix not in modules:
                mock(prefix)
            setattr(modules[prefix],attr,m)
    mock("rclpy.node",Node=object)
    mock("rclpy.action",ActionClient=object)
    mock("rclpy.time",Time=object)
    mock("rclpy.utilities",remove_ros_args=object)
    mock("rclpy.qos",QoSProfile=object,ReliabilityPolicy=object,DurabilityPolicy=object,qos_profile_sensor_data=None)
    mock("tf2_ros",Buffer=object,TransformListener=object)
    mock("ament_index_python.packages",get_package_prefix=object)
    mock("action_msgs.msg",GoalStatus=Obj(STATUS_SUCCEEDED=4,STATUS_CANCELED=5,STATUS_ABORTED=6))
    mock("geometry_msgs.msg",Twist=Twist,PoseStamped=object,TwistStamped=object)
    mock("sensor_msgs.msg",LaserScan=object,Joy=object)
    mock("nav_msgs.msg",OccupancyGrid=object,Odometry=object)
    mock("std_srvs.srv",Trigger=object)
    mock("nav2_msgs.action",NavigateToPose=object)
    mock("car_vision.msg",Target=object)
    with patch.dict(sys.modules,modules):
        return importlib.import_module("car_llm.node")


runtime=load_mission()


class Runtime(unittest.TestCase):
    def setUp(self):
        n=self.n=object.__new__(runtime.Mission)
        n.drive=True
        n.state="idle"
        n.estop=n.enable=n.locked=n.quit=n.use_model=False
        n.pending=n.result=n.nav_handle=n.job=n.control_sub=n.child=n.route=None
        n.output=Mock()
        n.context=Mock()
        n.cache={}
        n.events=SimpleQueue()
        n.epoch=n.cancelled_at=0
        n.log=Mock()
        n.args=Obj(enable=5,distance=.8,rules=True,mapping=False)
        n.target="bottle"
        n.plan=parse(CHALLENGE)
        n.route=Route(n.plan)
        n.started=n.last_tick=n.last_check=100.
        n.live_inputs=Mock(return_value=Obj(angle_min=-math.pi,angle_increment=math.pi/180,
                                          ranges=[1.]*360,range_min=.05,range_max=8.))
        n.velocity=Mock(return_value=dict(status="ok",vx_m_s=0.,wz_rad_s=0.))
        n.moving_source=False
        clock=patch.object(runtime,"clock",return_value=100.1)
        self.now=clock.start()
        self.addCleanup(clock.stop)

    def speed(self):
        return self.n.output.publish.call_args.args[0].linear.x

    def test_late_accept(self):
        n=self.n
        n.state="accept"
        n.pending=Future()
        n.abort("stop")
        h=Mock(accepted=True)
        h.get_result_async.return_value=Future()
        n.pending.set_result(h)
        n.poll_action()
        h.cancel_goal_async.assert_called_once()
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_nav_fail(self):
        n=self.n
        n.state="nav"
        n.result=Future()
        n.result.set_result(Obj(status=6))
        n.update()
        self.assertEqual(self.speed(),0.)
        self.assertEqual(n.state,"idle")
        self.assertEqual(n.log.call_args.kwargs["checked"],[])

    def test_wait_for_stop(self):
        n=self.n
        n.state="nav"
        n.result=Future()
        n.result.set_result(Obj(status=4))
        n.update()
        self.assertEqual(n.state,"brake")
        n.velocity.return_value["vx_m_s"]=.05
        n.motion(100.15)
        self.assertIsNone(n.still)
        self.assertFalse(n.route.visited)
        n.velocity.return_value["vx_m_s"]=0.
        n.points={"door":(0.,0.,0.)}
        n.last_check=100.15
        n.current=lambda:(0.,0.,0.)
        n.motion(100.2)
        self.now.return_value=100.7
        n.last_check=100.7
        n.motion(100.7)
        self.assertEqual(n.state,"observe")
        self.assertFalse(n.route.checked)

    def test_stop_during_model(self):
        n=self.n
        n.state="model"
        n.asked=100.
        n.events.put(("user",100.05,"/stop"))
        n.events.put(("plan",n.epoch,(n.plan,.1)))
        n.update()
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_joy(self):
        n=self.n
        n.state="nav"
        h=n.nav_handle=Mock()
        n.on_joy(Obj(buttons=[0]*5+[1]))
        self.assertEqual(n.state,"manual")
        h.cancel_goal_async.assert_called_once()
        self.assertEqual(self.speed(),0.)
        n.on_joy(Obj(buttons=[0,1,0,0,0,1]))
        self.assertTrue(n.estop)
        n.on_joy(Obj(buttons=[0]*5+[1]))
        self.assertEqual(n.state,"idle")

    def test_watchdog_and_reverse(self):
        n=self.n
        n.state="nav"
        n.cache[runtime.NAV]=(100.05,Twist(-.2,.1))
        n.update()
        self.assertEqual(self.speed(),-.12)
        self.now.return_value=100.24
        n.check_graph=Mock()
        n.update()
        self.assertEqual(self.speed(),0.)
        self.assertEqual(n.state,"idle")

    def test_front_and_rear(self):
        for i,v in ((180,.1),(0,-.1)):
            n=self.n
            n.state="nav"
            n.live_inputs.return_value.ranges[i]=.18
            n.cache[runtime.NAV]=(100.05,Twist(v,0.))
            n.update()
            self.assertEqual(n.state,"idle")
            self.assertEqual(self.speed(),0.)

    def test_stale_scan(self):
        n=self.n
        n.state="nav"
        n.live_inputs.side_effect=ValueError("stale")
        n.update()
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_lost_target(self):
        n=self.n
        n.state="follow"
        n.search_object=Mock(return_value={"status":"not_detected"})
        n.update()
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_no_permission(self):
        n=self.n
        n.drive=False
        n.locations=Obj(points={"door":(0,0,0),"window":(1,1,1)})
        with redirect_stdout(io.StringIO()):
            n.command(100.,"/demo")
            n.command(100.1,"/go")
        self.assertEqual(n.state,"idle")
        n.output.publish.assert_not_called()

    @patch.object(runtime,"NavigateToPose")
    def test_full_dispatch(self, action):
        """真实 command/update/poll_action 路径；只替换设备、时钟与 ROS 消息。"""
        from tempfile import TemporaryDirectory
        from pathlib import Path
        n=self.n
        n.route=None
        n.locations=Obj(points={"door":(.5,0.,0.),"window":(1.,0.,0.)})
        n.check_graph=Mock()
        n.current=Mock(return_value=(0.,0.,0.))
        n.grid=True
        n.ac=Mock()
        n.get_clock=Mock()
        n.sample=Mock(return_value=(object(),"ok"))
        n.ac.send_goal_async.side_effect=lambda *a,**k:Future()
        n.search_object=Mock(return_value={"status":"not_detected"})
        n.approach_object=Mock(return_value=None)
        n.tick=Mock(return_value="in_band_stationary")
        t=100.1
        def step(delta=.1):
            nonlocal t
            t+=delta
            self.now.return_value=t
            n.update()
        with TemporaryDirectory() as d,patch.object(runtime,"free",return_value=True),redirect_stdout(io.StringIO()):
            n.locations.last=Path(d)/"last.json"
            for at,final,visited in (("door","in_band_stationary",["door"]),
                                     ("window","in_band_stationary",["door","window"]),
                                     (None,"已返航",["door","window","home"])):
                n.current.return_value=(0.,0.,0.)
                n.approach_object.reset_mock()
                n.command(t,"/demo")
                self.assertEqual(n.state,"confirm")
                n.command(t+.001,"/go")
                for _ in range(180):
                    if n.state=="idle":
                        break
                    if n.state=="accept":
                        h=Mock(accepted=True)
                        h.get_result_async.return_value=Future()
                        n.pending.set_result(h)
                    elif n.state=="nav":
                        n.current.return_value=n.points[n.route.place]
                        n.result.set_result(Obj(status=4))
                    elif n.state=="observe":
                        n.cache["/vision/target"]=(t+.04,object())
                        n.search_object.return_value=(dict(status="visible",confidence=.92,offset_x=0.,depth_m=1.4)
                            if n.route.place==at else dict(status="not_detected"))
                    step()
                self.assertEqual(n.state,"idle")
                self.assertEqual(n.log.call_args.args[0],final)
                self.assertEqual(n.log.call_args.kwargs["visited"],visited)
                self.assertEqual(n.approach_object.call_count,int(at is not None))
                self.assertEqual(self.speed(),0.)

    def prepare_sweep(self, pure=False, full=False):
        from pathlib import Path
        from tempfile import TemporaryDirectory
        from car_llm.plan import SWEEP
        from car_llm.coverage import Sweep, Layout
        from test_coverage import grid
        folder=TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        n=self.n
        n.locations=Obj(points={},folder=Path(folder.name),last=Path(folder.name)/"last.json")
        n.plan=parse("遍历地图" if pure else SWEEP)
        n.route=None
        n.grid=grid()
        n.current=Mock(return_value=(.05,.05,0.))
        n.get_clock=Mock()
        n.ac=Mock()
        n.ac.send_goal_async.side_effect=lambda *a,**k:Future()
        n.sample=Mock(return_value=(object(),"ok"))
        n.check_graph=Mock()
        n.distance=.8
        n.approach_object=Mock(return_value=None)
        n.search_object=Mock(return_value={"status":"not_detected"})
        n.tick=Mock(return_value=None)
        goal=patch.object(runtime,'NavigateToPose')
        goal.start()
        self.addCleanup(goal.stop)
        with redirect_stdout(io.StringIO()):
            if full:
                from test_coverage import load, DEFAULT
                n.grid=load(DEFAULT)
                n.current.return_value=(0.,0.,0.)
                with patch.dict(runtime.os.environ, CAR_HFOV="60", CAR_NEAR=".45",
                                CAR_RANGE="2", CAR_MAX_VIEWS="48"):
                    n.command(100.1, "/sweep")
                    self.assertEqual(n.state, "planning")
                    n.planning.join(30)
                    n.update()
                self.assertTrue((n.locations.folder/"sweep.json").is_file())
                n.ac.send_goal_async.assert_not_called()
            else:
                n.accept_sweep(Sweep(n.grid,n.current(),Layout(limit=2)))
        self.assertEqual(n.state,"confirm")
        n.command(100.1,"/go")
        self.assertEqual(n.state,"accept")
        self.t=100.1
        self.handle=Mock(accepted=True)
        self.handle.get_result_async.return_value=Future()
        n.pending.set_result(self.handle)
        self.step_sweep()
        self.assertEqual(n.state,"nav")
        return n

    def step_sweep(self,frames=1,visible=False,stale=False):
        n=self.n
        for _ in range(frames):
            self.t+=.1
            self.now.return_value=self.t
            if not stale:
                n.cache["/vision/target"]=(self.t-.01,object())
            n.search_object.return_value=(dict(status="visible",confidence=.90,depth_m=1.4,offset_x=.05)
                                           if visible else dict(status="not_detected"))
            n.update()

    def interrupt_view(self):
        n=self.prepare_sweep()
        self.step_sweep(2,True)
        self.assertEqual(n.state,"nav")
        self.step_sweep(1,True)
        self.assertEqual(n.state,"cancel_view")
        self.assertEqual(self.speed(),0.)
        self.handle.cancel_goal_async.assert_called_once()
        n.cache[runtime.NAV]=(self.t,Twist(.1,0.))
        self.step_sweep(2,True)
        self.assertEqual(self.speed(),0.)
        n.approach_object.assert_not_called()
        return n

    def settle_view(self):
        n=self.interrupt_view()
        n.velocity.return_value["vx_m_s"]=.06
        n.result.set_result(Obj(status=5))
        self.step_sweep(6,True)
        self.assertEqual(n.state,"halt_view")
        n.velocity.return_value["vx_m_s"]=0.
        self.step_sweep(7)
        self.assertEqual(n.state,"verify_view")
        n.approach_object.assert_not_called()
        return n

    def test_sweep_capture_loss_resume(self):
        n=self.settle_view()
        original=n.route.place
        self.step_sweep(3,True)
        self.assertEqual(n.state,"follow")
        n.approach_object.assert_called_once_with("bottle",.8)
        self.step_sweep()
        self.assertEqual(self.speed(),0.)
        self.assertEqual(n.state,"halt_view")
        self.step_sweep(29)
        self.assertEqual(n.state,"accept")
        self.assertEqual(n.route.place,original)
        self.assertEqual(n.sweep.seen,0)
        self.assertFalse(n.route.checked)
        self.assertEqual(n.ac.send_goal_async.call_count,2)

    def test_sweep_false_positive(self):
        n=self.settle_view()
        self.step_sweep(23)
        self.assertEqual(n.state,"accept")
        n.approach_object.assert_not_called()
        self.assertEqual(n.route.place,"view_01")

    def test_sweep_reacquire(self):
        n=self.settle_view()
        self.step_sweep(3,True)
        self.step_sweep(8,False)
        self.step_sweep(3,True)
        self.assertEqual(n.state,"follow")
        self.assertEqual(n.approach_object.call_count,2)
        self.assertEqual(n.ac.send_goal_async.call_count,1)
        n.tick.return_value="in_band_stationary"
        self.step_sweep(1,True)
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_sweep_cancel_timeout(self):
        n=self.interrupt_view()
        self.step_sweep(43,True)
        self.assertEqual(n.state,"idle")
        n.approach_object.assert_not_called()
        self.assertEqual(self.speed(),0.)

    def test_sweep_user_abort_during_cancel(self):
        n=self.interrupt_view()
        n.command(self.t,"/stop")
        n.result.set_result(Obj(status=5))
        self.step_sweep(35,True)
        self.assertEqual(n.state,"idle")
        n.approach_object.assert_not_called()
        self.assertEqual(n.ac.send_goal_async.call_count,1)

    def test_sweep_camera_timeout(self):
        n=self.prepare_sweep()
        self.step_sweep(7,stale=True)
        self.assertEqual(n.state,"idle")
        self.assertEqual(self.speed(),0.)

    def test_sweep_failed_goal_not_checked(self):
        n=self.prepare_sweep()
        n.result.set_result(Obj(status=6))
        self.step_sweep(7)
        self.assertEqual(n.state,"accept")
        self.assertEqual(n.sweep.skipped,["view_01"])
        self.assertEqual(n.route.checked,[])
        self.assertEqual(n.route.place,"view_02")

    def test_survey_return(self):
        self.check_sweep_return(True)

    def test_sweep_return(self):
        self.check_sweep_return(False)

    def test_map_search_to_home(self):
        self.check_sweep_return(False, full=True)

    def check_sweep_return(self, pure, full=False):
        n=self.prepare_sweep(pure,full)
        sweep=n.sweep
        keys=[*sweep.points, "home"]
        self.assertEqual(len(keys),35 if full else 3)
        for key in keys:
            if n.state=="accept":
                h=Mock(accepted=True)
                h.get_result_async.return_value=Future()
                n.pending.set_result(h)
                self.step_sweep()
            self.assertEqual(n.route.place,key)
            n.current.return_value=n.points[key]
            n.result.set_result(Obj(status=4))
            for _ in range(36):
                self.step_sweep()
                if n.state in ("accept","idle"):
                    break
        self.assertEqual(n.state,"idle")
        self.assertEqual(n.log.call_args.args[0],"已返航")
        self.assertEqual(n.log.call_args.kwargs["visited"],keys)
        self.assertEqual(sweep.seen,sweep.expected)
        self.assertEqual(n.ac.send_goal_async.call_count,len(keys))
        self.assertEqual(len(n.log.call_args.kwargs["checked"]),0 if pure else len(keys)-1)
        self.assertEqual(self.speed(),0.)
