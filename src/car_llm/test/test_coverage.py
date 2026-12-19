import math
from pathlib import Path
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import patch
import json
import sys

from car_llm.coverage import Area, Layout, Sweep, count, ray
from car_llm.locations import free
from car_llm.plan import SWEEP, Route, parse, propose
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/"tools"))
from preview_sweep import DEFAULT,load


def grid(w=46,h=34,yaw=0.):
    origin = Obj(position=Obj(x=-1.,y=-1.),
                 orientation=Obj(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))
    return Obj(header=Obj(frame_id="map"),data=[0]*(w*h),
               info=Obj(width=w,height=h,resolution=.1,origin=origin))


class MapTests(unittest.TestCase):
    def test_parse(self):
        p=parse(SWEEP)
        self.assertEqual(p.kind,"sweep")
        self.assertTrue(p.back and p.approach and p.mapped)
        self.assertAlmostEqual(p.distance,.8)
        self.assertEqual(p.target,"bottle")
        self.assertFalse(parse("全图找瓶子").approach)
        self.assertFalse(parse("遍历地图").camera)
        self.assertEqual(parse("全图搜索椅子，找到后靠近到0.8米").target,"chair")
        for bad in ("不要全图找瓶子","全图找手机","全图找瓶子和椅子","全图找瓶子靠近到0.1米",
                    "整个实验室找瓶子没找到就靠近","全图找瓶子不要回来"):
            self.assertRaises(ValueError,parse,bad)
        with patch("car_llm.plan.ask") as ask:
            ask.return_value=({"done":True,"message":{"content":json.dumps(p.wire())}},.1)
            self.assertEqual(propose(SWEEP,"mock")[0],p)
            ask.return_value=({"done":True,"message":{"content":json.dumps(dict(p.wire(),back=False))}},.1)
            self.assertRaises(ValueError,propose,SWEEP,"mock")

    def test_no_shortcut(self):
        for obstruction in (100,-1):
            g=grid()
            for j in range(34):
                g.data[j*46+18]=obstruction
            s=Sweep(g,(.05,.05,0.))
            self.assertTrue(all(p[0]<.8 for p in s.points.values()))
            self.assertTrue(all(cell%46<18 for i,cell in enumerate(s.area.samples)
                                if s.possible & (1<<i)))
            self.assertLess(count(s.possible),len(s.area.samples))
        self.assertEqual(set(ray(1,1,46)),{1,46,47})

    def test_narrow_door(self):
        g=grid()
        for j in range(34):
            if j not in (10,11,12):
                g.data[46*j+18]=100
        s=Sweep(g,(.05,.05,0.))
        self.assertTrue(all(k%46<18 for k in s.area.reachable))
        self.assertTrue(all(free(g,p) for p in s.points.values()))

    def test_rotated_origin(self):
        g=grid(yaw=math.pi/2)
        a=Area(g,(-2.05,.05,math.pi/2),Layout())
        self.assertEqual(a.start,470)
        for k in [470,282,300]:
            self.assertEqual(a.cell(a.pose(k,1.)),k)
        x,y,yaw=a.pose(470,0.)
        self.assertAlmostEqual(yaw,math.pi/2)
        self.assertAlmostEqual(x,-2.05)
        self.assertAlmostEqual(y,.05)

    def test_bad_start(self):
        g=grid()
        self.assertRaises(ValueError,Sweep,g,(-1.,0.,0.))
        self.assertRaises(ValueError,Sweep,g,(100.,0.,0.))
        g.data[470]=-1
        self.assertRaises(ValueError,Sweep,g,(.05,.05,0.))
        self.assertRaises(ValueError,Layout,hfov=0.)
        self.assertRaises(ValueError,Layout,far=float("nan"))

    def test_limits_and_view_angle(self):
        s=Sweep(grid(),(.05,.05,0.),Layout(limit=2))
        self.assertEqual(len(s.points),2)
        self.assertLess(count(s.expected),count(s.possible))
        a=s.area
        self.assertFalse(a.view((.05,.05,0.)) & a.view((.05,.05,math.pi)))
        self.assertFalse(a.view((.05,.05,0.)) & (1<<a.samples.index(a.start)))

    def test_repo_map(self):
        g=load(DEFAULT)
        s=Sweep(g,(0.,0.,0.))
        self.assertTrue(0<len(s.points)<=48)
        self.assertLessEqual(s.cost,s.initial_cost)
        self.assertEqual(len({p[:2] for p in s.points.values()}),len(s.points))
        r=Route(parse(SWEEP),s.points)
        for name,p in s.points.items():
            self.assertTrue(free(g,p))
            self.assertIn(s.area.cell(p),s.area.reachable)
            self.assertEqual(r.place,name)
            r.arrived()
            self.assertEqual(r.phase,"observe")
            s.seen |= s.area.view(p)
            r.observed(False)
        self.assertEqual(s.seen,s.expected)
        self.assertEqual(s.seen & ~s.possible,0)
        self.assertEqual(r.place,"home")
        r.arrived()
        self.assertEqual(r.phase,"returned")
