"""Known-map inspection. No ROS imports. Coverage measures sampled static sight lines, not detections."""
from collections import deque
from dataclasses import dataclass
from functools import lru_cache
import math

from .locations import free
from .plan import check_pose

TAU = math.tau
TURN_RADIUS = .53
DIRECTIONS = 16


@dataclass(frozen=True)
class Layout:
    hfov: float = 60.
    near: float = .45
    far: float = 2.
    spacing: float = .35
    limit: int = 48

    def __post_init__(self):
        if not (25 <= self.hfov <= 150 and .1 <= self.near < self.far <= 5 and
                .2 <= self.spacing <= 1.5 and 1 <= self.limit <= 96):
            raise ValueError("检查相机水平视场角、距离、采样间隔与点数上限")


def angle(x):
    return math.remainder(x, TAU)


def count(mask):
    return mask.bit_count() if hasattr(int, "bit_count") else bin(mask).count("1")


@lru_cache(maxsize=16384)
def ray(dx, dy, width):
    """Cells crossed between cell centres, including both neighbours at an exact corner."""
    nx, ny = abs(dx), abs(dy)
    sx, sy = (1 if dx > 0 else -1), (width if dy > 0 else -width)
    i = j = offset = 0
    offsets = []
    while i < nx or j < ny:
        step = (1+2*i)*ny - (1+2*j)*nx
        if step == 0:
            offsets.extend((offset+sx, offset+sy))
        if step <= 0:
            i += 1
            offset += sx
        if step >= 0:
            j += 1
            offset += sy
        offsets.append(offset)
    return tuple(offsets)


class Area:
    def __init__(self, grid, home, settings):
        self.grid, self.settings = grid, settings
        info = grid.info
        w, h, r = info.width, info.height, info.resolution
        if (grid.header.frame_id != "map" or not 0 < w*h <= 1000000 or
                not .02 <= r <= .20 or len(grid.data) != w*h):
            raise ValueError("仅支持 map 坐标系、2–20 cm 分辨率及百万格以内的地图")
        self.w, self.h, self.r = w, h, r
        p, q = info.origin.position, info.origin.orientation
        self.ox, self.oy = p.x, p.y
        self.yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.c, self.s = math.cos(self.yaw), math.sin(self.yaw)
        self.clear = bytearray(0 <= v < 25 for v in grid.data)
        self.start = self.cell(home)
        if self.start is None or not free(grid, home):
            raise ValueError("起点未知或净空不足，请核对地图、定位和车身周围空间")
        # Integral image for a square footprint with 20 cm half-width.
        pad = math.floor(.20/r + .5 + 1e-6)
        stride = w+1
        integral = [0]*((h+1)*stride)
        safe = bytearray(w*h)
        for y in range(h):
            total = 0
            for x in range(w):
                total += self.clear[y*w+x]
                index = (y+1)*stride+x+1
                integral[index] = integral[index-stride]+total
        size = 2*pad+1
        for y in range(pad,h-pad):
            for x in range(pad,w-pad):
                a = (y-pad)*stride+x-pad
                b = a+size*stride
                safe[y*w+x] = (integral[b+size]-integral[b]-integral[a+size]+integral[a] == size*size)
        if not safe[self.start]:
            raise ValueError("起点栅格离障碍过近，拒绝规划")
        self.safe = safe
        self.reachable = self.distances(self.start)
        # Sample all known free floor, including isolated rooms, to expose blind spots.
        step = max(1, round(.10/r))
        self.samples = [y*w+x for y in range(0,h,step) for x in range(0,w,step)
                        if self.clear[y*w+x]]
        if not 0 < len(self.samples) <= 30000:
            raise ValueError("可见性样本为空或地图过大，请按区域分图")
        self.half = math.radians(settings.hfov)/2

    def cell(self, pose):
        x, y, _ = check_pose(pose)
        dx, dy = x-self.ox, y-self.oy
        u = math.floor((self.c*dx+self.s*dy)/self.r)
        v = math.floor((-self.s*dx+self.c*dy)/self.r)
        if 0 <= u < self.w and 0 <= v < self.h:
            return v*self.w+u
        return None

    def pose(self, cell, heading):
        u = (cell%self.w+.5)*self.r
        v = (cell//self.w+.5)*self.r
        return self.ox+self.c*u-self.s*v, self.oy+self.s*u+self.c*v, angle(heading+self.yaw)

    def distances(self, start):
        # Inflated cells exclude every boundary. Four-neighbour connectivity forbids diagonal squeezing.
        queue = deque([start])
        cost = {start:0}
        while queue:
            pos = queue.popleft()
            for k in (pos-1,pos+1,pos-self.w,pos+self.w):
                if self.safe[k] and k not in cost:
                    cost[k] = cost[pos]+1
                    queue.append(k)
        return cost

    def visible(self, cell):
        x, y = cell%self.w, cell//self.w
        low, high = (self.settings.near/self.r)**2,(self.settings.far/self.r)**2
        for idx, k in enumerate(self.samples):
            dx, dy = k%self.w-x, k//self.w-y
            if not low <= dx*dx+dy*dy <= high:
                continue
            if all(self.clear[cell+off] for off in ray(dx,dy,self.w)):
                yield math.atan2(dy,dx), 1 << idx

    def view(self, pose):
        """Recompute the footprint at the actual stopped pose, quantised to its map cell."""
        k = self.cell(pose)
        if k is None or not self.clear[k]:
            return 0
        heading = pose[2]-self.yaw
        return sum(bit for theta,bit in self.visible(k) if abs(angle(theta-heading)) <= self.half+1e-10)

    def corridor(self, k, heading):
        # Need room to approach the pose either in forward gear or in reverse.
        for sign in (-1,1):
            length = sign*.30/self.r
            dx = round(length*math.cos(heading))
            dy = round(length*math.sin(heading))
            x,y = k%self.w+dx,k//self.w+dy
            if (0 <= x < self.w and 0 <= y < self.h and
                    all(self.safe[k+off] for off in ray(dx,dy,self.w))):
                return True
        return False

    def candidates(self):
        step = max(1,round(self.settings.spacing/self.r))
        bins = {}
        for k in self.reachable:
            x,y = k%self.w,k//self.w
            key = (x//step,y//step)
            bias = (x%step-(step-1)/2)**2+(y%step-(step-1)/2)**2
            bins[key] = min(bins.get(key,(math.inf,0)),(bias,k))
        if len(bins)*len(self.samples) > 16000000:
            raise ValueError("候选点过多，请增大采样间隔或分区")
        unit = TAU/DIRECTIONS
        for _, k in bins.values():
            masks = [0]*DIRECTIONS
            for theta,bit in self.visible(k):
                for j in range(math.ceil((theta-self.half-1e-10)/unit), math.floor((theta+self.half+1e-10)/unit)+1):
                    masks[j % DIRECTIONS] |= bit
            for j,mask in enumerate(masks):
                if mask and self.corridor(k,j*unit):
                    yield k, self.pose(k,j*unit), mask


def transition(start, end, road):
    """Heuristic for ordering only. Hybrid A* checks actual Reeds–Shepp paths."""
    dx,dy = end[0]-start[0],end[1]-start[1]
    bearing = math.atan2(dy,dx)
    change = abs(angle(end[2]-start[2]))
    steering = min(abs(angle(bearing+flip-start[2]))+abs(angle(end[2]-bearing-flip))+penalty
                   for flip,penalty in ((0.,0.),(math.pi,.45)))
    tight = max(0., 2*TURN_RADIUS*math.sin(change/2)-math.hypot(dx,dy))
    return max(road,TURN_RADIUS*change)+TURN_RADIUS*steering+3*tight


class Sweep:
    def __init__(self, grid, home, settings=Layout()):
        self.home = check_pose(home)
        self.area = a = Area(grid, home, settings)
        pool = list(a.candidates())
        union = 0
        for _,_,m in pool:
            union |= m
        self.possible = union
        chosen = []
        self.expected = self.seen = 0
        self.skipped = []
        # Greedy set cover. Never request two different headings at the same cell.
        while pool and len(chosen) < settings.limit:
            todo = union & ~self.expected
            if count(todo) <= .02*count(union):
                break
            best = max(pool,key=lambda x:count(x[2]&todo))
            if not best[2]&todo:
                break
            chosen.append(best)
            self.expected |= best[2]
            pool = [x for x in pool if x[0] != best[0] and x[2]&~self.expected]
        if not chosen:
            raise ValueError("当前连通区没有有效观察位姿")
        self.points = {}
        # Optimise a round trip including the return leg. Costs are directional.
        poses = [(a.start, home, 0)] + chosen
        costs = []
        for cell,pose,_ in poses:
            road = a.distances(cell)
            costs.append([transition(pose,other,road[k]*a.r) for k,other,_ in poses])
        remaining = set(range(1,len(poses)))
        order = [0]
        while remaining:
            nxt = min(remaining, key=lambda j:(costs[order[-1]][j],j))
            remaining.remove(nxt)
            order.append(nxt)
        order.append(0)

        def score(path):
            return sum(costs[u][v] for u,v in zip(path,path[1:]))

        self.initial_cost = score(order)
        self.cost = self.initial_cost
        for _ in range(6):
            old = self.cost
            for i in range(1,len(order)-2):
                for j in range(i+1,len(order)-1):
                    candidate = order[:i]+order[i:j+1][::-1]+order[j+1:]
                    value = score(candidate)
                    if value+1e-8 < self.cost:
                        self.cost,order = value,candidate
            if self.cost == old:
                break
        for i,j in enumerate(order[1:-1],1):
            self.points[f"view_{i:02d}"] = poses[j][1]
        self.losses = self.intercepts = 0

    def report(self):
        return dict(waypoints=len(self.points), free_samples=len(self.area.samples),
                    possible=count(self.possible), planned=count(self.expected),
                    observed=count(self.seen), skipped=list(self.skipped),
                    interceptions=self.intercepts, losses=self.losses)
