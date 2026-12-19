import json
import math
from pathlib import Path
from types import SimpleNamespace as Obj
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from car_llm.demo import run
from car_llm.plan import CHALLENGE, Evidence, parse, propose, bound, check_pose, stationary, Plan, Route
from car_llm.checks import front, motion_blocker, observation, valid_twist
from car_llm.locations import free, Locations
from car_llm.parser import parse_task

CASES = []
for alias, place in zip(["门口","窗边","充电桩","工位A","门边"],["door","window","dock","desk","door"]):
    for prefix in ("去","请前往","导航到","帮我去"):
        CASES.append((prefix+alias,Plan("visit",(place,))))
for start,end,a,b in [("门口","窗边","door","window"),("窗边","工位A","window","desk"),
                      ("工位A","门口","desk","door"),("门口","工位A","door","desk")]:
    CASES += [
        ("先去"+start+"再去"+end,Plan("visit",(a,b))),
        ("先去"+start+"再去"+end+"最后回来",Plan("visit",(a,b),False,True)),
        ("依次去"+start+"和"+end+"找瓶子",Plan("search",(a,b),False,False,"bottle")),
        ("去"+start+"找瓶子，没看到就去"+end+"，找到就靠近",Plan("search",(a,b),True,False,"bottle")),
        ("先去"+start+"找找瓶子。没看到就去"+end+"，找到了就靠近停下。两处都没看到就回来。",Plan("search",(a,b),True,True,"bottle"))]
CASES.extend((s,None) for s in ("去那里","去厨房","找手机","别去门口","去门口或窗边","去门口再去厨房",
                                 "靠近椅子","去门口前1米停下","找瓶子和椅子","帮我拿水"))


class Regression(unittest.TestCase):
    def test_cases(self):
        self.assertEqual(len(CASES),50)
        for text,expected in CASES:
            with self.subTest(text=text):
                if expected:
                    self.assertEqual(parse(text),expected)
                else:
                    self.assertRaises(ValueError,parse,text)

    def test_units(self):
        self.assertEqual(parse("找到瓶子，停在离它80厘米的位置。").distance,.8)
        self.assertEqual(parse("靠近椅子，保持1.5米。").target,"chair")
        for s in ("靠近瓶子到0.1米","靠近瓶子到6米","去门口去门口","不要靠近瓶子到1米",
                  "去门口找瓶子，没找到就靠近","去门口找瓶子，没看到就靠近","去门口然后去那里"):
            self.assertRaises(ValueError,parse,s)

    def test_three_routes(self):
        for at,visits,phase in (("door",["door"],"follow"),("window",["door","window"],"follow"),
                                (None,["door","window","home"],"returned")):
            r,_ = run(at)
            self.assertEqual((r.visited,r.phase),(visits,phase))

    def test_visit(self):
        r = Route(parse("去门口再去工位A然后回来"))
        for place in ("door","desk","home"):
            self.assertEqual(r.place,place)
            r.arrived()
        self.assertEqual(r.phase,"returned")
        self.assertFalse(r.checked)

    def test_observation_only(self):
        r = Route(parse("找瓶子"))
        self.assertEqual(r.phase,"observe")
        r.observed(True)
        self.assertEqual(r.phase,"found")

    def test_evidence(self):
        obs=observation(True,.8,1.,.1)
        e=Evidence()
        for t in (0.,0.,0.,0.,.1):
            e.feed(t,obs)
        self.assertIsNone(e.verdict(.1))
        e.feed(.2,obs)
        self.assertIs(e.verdict(.22),True)
        self.assertIsNone(e.verdict(.8))
        for i in range(30):
            e.feed(1+i*.1,observation(True,.8,math.nan,0.))
        self.assertIsNone(e.verdict(4.))
        e.feed(4.1,obs)
        e.feed(4.2,obs)
        e.feed(4.3,observation(True,.8,2.,.1))
        self.assertIsNone(e.verdict(4.3))

    def test_scan(self):
        good = [1.]*360
        good[0]=.24
        scan=lambda angle,values:front(angle,math.pi/180,values,.05,8.)
        self.assertEqual(scan(-math.pi,good)["nearest_m"],1.)
        self.assertEqual(scan(-2*math.pi,good)["nearest_m"],.24)
        good[170:200]=[math.inf]*30
        self.assertEqual(scan(-math.pi,good)["status"],"incomplete_scan")
        self.assertEqual(scan(math.nan,good)["status"],"bad_scan")

    def test_guard(self):
        obs=observation(True,.8,1.,.1)
        blocked=dict(status="ok",nearest_m=.4)
        ok=dict(status="ok",nearest_m=1.)
        self.assertEqual(motion_blocker(obs,blocked,ok,.8),"front_blocked")
        self.assertIsNone(motion_blocker(obs,ok,ok,.8))
        self.assertEqual(motion_blocker(obs,ok,ok,2.),"too_close_no_reverse")
        self.assertTrue(motion_blocker({"status":"stale"},ok,ok,.8))
        self.assertFalse(valid_twist(-.01,0.))
        self.assertFalse(valid_twist(.1,.2))
        self.assertFalse(stationary(dict(status="ok",vx_m_s=0.,wz_rad_s=.2)))
        self.assertRaises(ValueError,bound,float("nan"),.1)
        self.assertEqual(bound(0.,.7),(0.,0.))
        self.assertEqual(bound(-.2,.8),(-.12,.12*1.9))
        self.assertEqual(bound(.25,.25),(.15,.15))

    @patch("car_llm.plan.ask")
    def test_model(self,ask):
        plan = parse(CHALLENGE)
        for raw in [dict(plan.wire(),places=["window","door"]),dict(plan.wire(),distance=True),
                    dict(plan.wire(),back=1),dict(plan.wire(),x=1),dict(plan.wire(),approach=False)]:
            ask.return_value=({"done":True,"message":{"content":json.dumps(raw)}},.2)
            self.assertRaises(ValueError,propose,CHALLENGE,"mock")
        ask.return_value=({"done":True,"message":{"content":json.dumps(plan.wire())}},.2)
        self.assertEqual(propose(CHALLENGE,"mock"),(plan,.2))
        ask.return_value=({"done":True,"done_reason":"length","message":{"content":"{}"}},.2)
        self.assertRaises(ValueError,propose,CHALLENGE,"mock")
        ask.side_effect=TimeoutError()
        self.assertRaises(TimeoutError,propose,CHALLENGE,"mock")

    def test_legacy_parser(self):
        for text in ('{"action":"stop","action":"navigate"}',
                     '{"action":"approach","place":"none","target":"chair","distance":true}'):
            self.assertRaises(ValueError,parse_task,{"done":True,"message":{"content":text}})

    def test_points(self):
        with TemporaryDirectory() as d:
            a=Locations(d,"map1")
            a.mark("door",[0.,1.,2.])
            self.assertIn("door",Locations(d,"map1").points)
            self.assertFalse(Locations(d,"map2").points)
            self.assertRaises(ValueError,a.mark,"home",[0,0,0])
            self.assertRaises(ValueError,check_pose,[1.,2.,math.inf])
        origin=Obj(position=Obj(x=-1.,y=-1.),orientation=Obj(w=1.,x=0.,y=0.,z=0.))
        m=Obj(info=Obj(resolution=.05,origin=origin,width=40,height=40),
              header=Obj(frame_id="map"),data=[0]*1600)
        self.assertTrue(free(m,(0.,0.,0.)))
        self.assertFalse(free(m,(-1.,0.,0.)))
        m.data[820]=-1
        self.assertFalse(free(m,(0.,0.,0.)))
