"""每张地图独立登记观察位置。JSON 写入先落临时文件，再原子替换。"""
from pathlib import Path
import hashlib
import json
import math
import os

from .plan import LABELS, check_pose


def map_id(filename):
    import yaml
    path = Path(filename).resolve()
    spec = yaml.safe_load(path.read_text())
    image = path.parent / spec["image"]
    return hashlib.sha256(path.read_bytes() + b"\0" + image.read_bytes()).hexdigest()


def save(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    os.replace(tmp, path)


class Locations:
    def __init__(self, root, key):
        self.folder = Path(root) / key
        self.folder.mkdir(parents=True, exist_ok=True)
        self.path = self.folder / "locations.json"
        self.last = self.folder / "last.json"
        self.points = {}
        if self.path.exists():
            for name, pose in json.loads(self.path.read_text()).items():
                if name not in LABELS or name in ("home", "here"):
                    raise ValueError("地点不在白名单内")
                self.points[name] = check_pose(pose)

    def mark(self, name, pose):
        if name not in LABELS or name in ("home", "here"):
            raise ValueError("只接受 door / window / desk / dock")
        points = dict(self.points, **{name:check_pose(pose)})
        save(self.path, points)
        self.points = points


def free(grid, pose, margin=.20):
    """map → 栅格。拒绝边界、未知、占用及周边净空不足。"""
    x, y, _ = check_pose(pose)
    info = grid.info
    p, q = info.origin.position, info.origin.orientation
    angle = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
    c, s = math.cos(angle), math.sin(angle)
    r = info.resolution
    if grid.header.frame_id != "map" or not .005 <= r <= .25:
        return False
    u, v = (c*(x-p.x)+s*(y-p.y))/r, (-s*(x-p.x)+c*(y-p.y))/r
    for a in range(math.floor(u-margin/r),math.floor(u+margin/r)+1):
        for b in range(math.floor(v-margin/r),math.floor(v+margin/r)+1):
            if not (0 <= a < info.width and 0 <= b < info.height):
                return False
            if not 0 <= grid.data[b*info.width+a] < 25:
                return False
    return True
