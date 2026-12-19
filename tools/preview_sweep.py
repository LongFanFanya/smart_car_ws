"""Offline reader for the project's 8-bit greyscale PNG map. Runtime uses ROS OccupancyGrid."""
from pathlib import Path
import argparse
import json
import math
import struct
import time
from types import SimpleNamespace as Obj
import zlib

from car_llm.coverage import Sweep, Layout, count

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = ROOT/"src/car_slam/map/map_1796660080.yaml"


def pixels(path):
    data = path.read_bytes()
    if data[:8] != b"\x89PNG\r\n\x1a\n":
        raise ValueError("离线预览只读 8 位灰度 PNG")
    pos, buf = 8, bytearray()
    while pos < len(data):
        size, tag = struct.unpack_from(">I4s",data,pos)
        chunk = data[pos+8:pos+8+size]
        if tag == b'IHDR':
            w,h = struct.unpack_from(">II",chunk)
            if chunk[8:] != bytes([8,0,0,0,0]) or w*h > 1000000:
                raise ValueError("仅支持非交错 8 位灰度图")
        elif tag == b'IDAT':
            buf.extend(chunk)
        pos += 12+size
    raw = zlib.decompressobj().decompress(buf,(w+1)*h+1)
    if len(raw) != (w+1)*h:
        raise ValueError("PNG 数据长度错误")
    rows = []
    for j in range(h):
        start = j*(w+1)
        row, mode = [], raw[start]
        for i,b in enumerate(raw[start+1:start+w+1]):
            left = row[-1] if i else 0
            above = rows[-1][i] if j else 0
            corner = rows[-1][i-1] if i and j else 0
            p = left+above-corner
            paeth = min((left,above,corner),key=lambda x:abs(x-p))
            row.append((b+(0,left,above,(left+above)//2,paeth)[mode])%256)
        rows.append(row)
    return w,h,rows


def load(path):
    spec = {}
    for line in path.read_text().splitlines():
        if ":" in line:
            k,v = line.split(":",1)
            spec[k.strip()] = v.split("#")[0].strip().strip("'\"")
    if spec["mode"] != "trinary" or spec["negate"] != "0":
        raise ValueError("离线模式只读 trinary / negate=0")
    w,h,rows = pixels(path.parent/spec["image"])
    ox,oy,yaw = json.loads(spec["origin"])
    low,high = float(spec["free_thresh"]),float(spec["occupied_thresh"])
    cells = [0 if v<low else 100 if v>high else -1
             for row in reversed(rows) for b in row for v in [1-b/255]]
    origin = Obj(position=Obj(x=ox,y=oy),orientation=Obj(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2)))
    return Obj(header=Obj(frame_id="map"),data=cells,
               info=Obj(resolution=float(spec["resolution"]),width=w,height=h,origin=origin))


def export(sweep, output):
    a = sweep.area
    def position(p):
        k = a.cell(p)
        return [k%a.w,k//a.w,p[2]-a.yaw]
    views = []
    total = 0
    for name,pose in sweep.points.items():
        mask = a.view(pose)
        total |= mask
        views.append(dict(name=name,pose=pose,p=position(pose),
                          cells=[k for i,k in enumerate(a.samples) if mask & (1<<i)]))
    obj = dict(w=a.w,h=a.h,grid=a.grid.data,samples=a.samples,home=position(sweep.home),
               start=sweep.home,views=views,res=a.r,stats=sweep.report(),union=count(total),
               config=vars(a.settings),potential=[k for i,k in enumerate(a.samples) if sweep.possible & (1<<i)])
    if total != sweep.expected:
        raise ValueError("可见性重算不一致")
    output.parent.mkdir(exist_ok=True,parents=True)
    template = (Path(__file__).parent/"sweep.html.in").read_text()
    output.write_text(template.replace("DATA_JSON",json.dumps(obj,separators=(",",":"))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--map",type=Path,default=DEFAULT)
    parser.add_argument("--start",type=float,nargs=3,default=[0.,0.,0.])
    parser.add_argument("--hfov",type=float,default=60.)
    parser.add_argument("--range",type=float,default=2.)
    parser.add_argument("--out",type=Path,default=ROOT/"log/sweep.html")
    args = parser.parse_args()
    start = time.monotonic()
    sweep = Sweep(load(args.map),args.start,Layout(hfov=args.hfov,far=args.range))
    print("地图",args.map.name,"模拟起点",args.start,"规划耗时 %.2f s"%(time.monotonic()-start))
    print("理论视场覆盖，不是实车搜索结果",sweep.report())
    export(sweep,args.out)
    print("观察点预览",args.out)


if __name__=="__main__":
    main()
