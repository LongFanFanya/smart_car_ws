"""任务语义、反馈分支和运动保护，纯 Python，可在没有 ROS 的机器上回放。"""
from dataclasses import dataclass, asdict
import math
import re

import json
from .ollama_client import ask, answer_text
from .parser import _unique_keys

LABELS = {"door": "门口", "window": "窗边", "desk": "工位A", "dock": "充电桩", "home": "起点", "here": "当前视野"}
PLACES = {"门口": "door", "门边": "door", "门旁": "door", "大门": "door",
          "窗边": "window", "窗户旁": "window", "窗前": "window", "窗户边": "window",
          "工位A": "desk", "工位": "desk", "充电桩": "dock", "桌边": "desk", "办公桌": "desk", "桌旁": "desk"}
CHALLENGE = "先去门口找找瓶子。没看到就去窗边，找到了就靠近停下。两处都没看到就回来。"
SWEEP = "帮我在整个实验室找一个矿泉水瓶，找到后停在它前面80厘米。"
SCOPE = r"(?:全图|全地图|整个地图|整个实验室|整个房间|遍历地图|遍历全图|遍历整个地图|遍历整个实验室|遍历整个房间)"
STOP = re.compile("急停|停车|停止|停下|别动|取消|不要动|中止|停住|^停$|^/?stop$", re.I)


@dataclass(frozen=True)
class Plan:
    kind: str
    places: tuple = ()
    approach: bool = False
    back: bool = False
    target: str = "none"
    distance: float = 0.0

    @property
    def camera(self):
        return self.target != "none"

    @property
    def mapped(self):
        return bool(self.places) or self.kind == "sweep"

    def wire(self):
        return dict(asdict(self), places=list(self.places))

    def describe(self, distance):
        route = " → ".join(LABELS[p] for p in self.places) or "当前视野"
        if self.kind == "sweep":
            if not self.camera:
                return "自动遍历观察点，结束后返回起点"
            end = f"靠近到 {distance:.2f} m" if self.approach else "停车报告"
            return f"全图搜索 {self.target}，确认后{end}，未发现则返回起点"
        if self.kind == "visit":
            return "依次导航到 " + route + ("，最后返回起点" if self.back else "")
        end = f"靠近至相机估计 {distance:.2f} m" if self.approach else "原地报告"
        return f"按顺序找{self.target} {route}，发现后{end}，全部未发现则" + ("返航" if self.back else "停车")


def parse_sweep(sentence):
    text = re.sub(r"[\s，。！？、,!?；：]", "", sentence).rstrip(".")
    text = re.sub(r"^(?:请)?(?:帮我)?(?:在)?", "", text)
    text = re.sub(r"(?:如果)?(?:没找到|未找到|没发现|未发现)(?:就)?(?:回来|返航|返回起点)$", "", text)
    if re.fullmatch(r"遍历(?:全图|全地图|地图|整个地图|整个实验室|整个房间)(?:并返航|后返航)?",text):
        return Plan("sweep",back=True)
    m = re.fullmatch(SCOPE+r"(?:里|内)?(?:找找|找一下|找|寻找|搜索|搜寻)(?:一个|一把)?"
        r"(矿泉水瓶|水瓶|瓶子|椅子)(?:(?:找到|发现)(?:后|了)?(?:就)?)?"
        r"(停下|停车|靠近它?|接近它?|停在|保持)?(?:到|离|距离|它|前面|前方|在)*"
        r"(?:(\d+(?:[.]\d+)?)(厘米|米|cm|m)(?:处|停下|停车)?)?", text)
    if not m:
        raise ValueError("请明确指定全图搜索目标和动作，例如 "+SWEEP)
    name,verb,num,unit = m.groups()
    approach = verb is not None and verb not in ("停车","停下")
    if num and not approach or not num and verb in ("停在","保持"):
        raise ValueError("请明确靠近动作与间距")
    d = float(num)/(100 if unit in ("厘米","cm") else 1) if num else 0.
    if num and not .5 <= d <= 3.:
        raise ValueError("靠近距离仅支持 0.5 至 3 米")
    return Plan("sweep",(),approach,True,"chair" if name=="椅子" else "bottle",d)


def parse(sentence):
    """保守词表。含未知地点、否定、条件不明确或自行指定速度距离时不放行。"""
    s = re.sub(r"[\s，。！？、,.!?；：]", "", sentence)
    if not s or len(s) > 120 or re.search(r"不要|别|不能|不许|禁止|不去|不靠|不用|如果看到|还是|或者|能否|能不能|吗|哪里|在哪|取消|急停", s):
        raise ValueError("请给出明确的肯定指令")
    if re.search(SCOPE,s):
        return parse_sweep(sentence)
    places = tuple(PLACES[m] for m in re.findall("|".join(PLACES), s))
    if len(set(places)) != len(places):
        raise ValueError("地点重复")
    back = bool(re.search("回来|回去|返回起点|回到起点|返航|回起点", s))
    approach = bool(re.search("靠近|接近", s))
    chair, bottle = "椅子" in s, bool(re.search("瓶子|水瓶|矿泉水瓶", s))
    if chair and bottle:
        raise ValueError("一次只启用一个类别")
    search = chair or bottle
    distance = 0.
    match = re.search(r"(\d+(?:[.]\d+)?)\s*(厘米|米|cm|m)", sentence)
    if match:
        distance = float(match[1]) / (100 if match[2] in ("厘米","cm") else 1)
        if not search or not .5 <= distance <= 3. or not re.search("靠近|接近|停在|保持", sentence):
            raise ValueError("仅支持视觉接近距离 0.5 至 3 米，导航偏移暂不支持")
        approach = True
        s = s.replace(re.sub(r"[.\s]", "", match[0]), "", 1)
    elif approach and not places:
        raise ValueError("请指定停靠距离，例如靠近瓶子到80厘米")
    if not places and not (search and re.search("找|看看|搜索|靠近|接近|检测", s)):
        raise ValueError("缺少登记过的地点或搜索目标")
    if places and not re.search("去|到|前往|导航|驶向|找|搜索|巡视", s):
        raise ValueError("请说明要执行的动作")
    if (approach or "没" in s or "找" in s or "搜索" in s) and not search:
        raise ValueError("请指明瓶子")
    if search and back and not re.search("没|未|找不到", s):
        raise ValueError("请明确是否未找到才返航")
    if back and not places:
        raise ValueError("当前视野查询没有返航点")
    if not search and "未" in s:
        raise ValueError("无法解释条件")
    # 只允许明确的动作词；不得丢弃未知名词后执行剩余部分。
    tokens = list(PLACES) + ["请", "帮我", "麻烦", "小车", "先", "然后", "依次", "再", "最后", "接着",
        "前往", "导航", "到", "去", "驶向", "巡视", "和", "与", "一趟", "那里", "一下", "一圈",
        "看看", "看一看", "看", "找", "搜索", "检测", "矿泉水瓶", "水瓶", "瓶子", "了", "就", "的",
        "如果", "要是", "没", "都", "两处", "三处", "全部", "有", "发现", "未", "看到", "找到", "找不到",
        "靠近", "接近", "它", "并", "停下", "停车", "停住", "回来", "回去", "返航", "回到起点",
        "返回起点", "回起点", "椅子", "停在", "离", "位置", "保持", "处", "当前", "这里", "前面", "在", "时", "那边", "一个", "目标"]
    unknown = re.sub("|".join(sorted(tokens, key=len, reverse=True)), "", s)
    if unknown or "那里" in s or "那边" in s:
        raise ValueError("不支持或含糊的内容 " + unknown)
    if re.search(r"(没|未|找不到)(有)?(看到|发现|找到|瓶子)?(就|则)?(靠近|接近)", s):
        raise ValueError("目标未确认，拒绝靠近")
    if search and len(places) > 1 and not re.search("没|未|依次|找不到", s):
        raise ValueError("请指定按顺序搜索")
    return Plan("search" if search else "visit", places, approach, back, "chair" if chair else "bottle" if bottle else "none", distance)


def propose(sentence, model):
    expected = parse(sentence)
    fields = {"kind": {"type": "string", "enum": ["visit", "search","sweep"]},
              "places": {"type": "array", "items": {"type": "string", "enum": ["door","window","desk","dock"]}},
              "approach": {"type": "boolean"}, "back": {"type": "boolean"},
              "target": {"type": "string", "enum": ["bottle", "chair", "none"]},
              "distance": {"type": "number"}}
    schema = dict(type="object", properties=fields, required=list(fields), additionalProperties=False)
    system = ("只输出任务 JSON。门口 door，窗边 window，工位A desk，充电桩 dock。places 按顺序，当前视野用 []。"
              "纯导航 kind=visit，target=none；寻找或接近物品 kind=search，目标瓶子 bottle 或椅子 chair。"
              "要求靠近或保持间距才设 approach=true，指令含返航或没看到就回来设 back=true。"
              "全图搜索或遍历整个实验室时 kind=sweep，places=[]，默认 back=true。找到后停在指定距离也表示 approach=true。"
              "distance 单位米，厘米除以100，没指定填0。")
    result, elapsed = ask(sentence, system, schema=schema, model=model)
    if result.get("done") is not True or result.get("error") or result.get("done_reason") not in (None,"stop"):
        raise ValueError("模型异常或输出截断")
    args = json.loads(answer_text(result), object_pairs_hook=_unique_keys)
    if (args != expected.wire() or type(args["distance"]) not in (int, float) or
            any(type(args[k]) is not bool for k in ("approach", "back"))):
        raise ValueError("模型与本地校验不一致，已拒绝。可用 /rule 加原句预览本地解析")
    return expected, elapsed


class Route:
    def __init__(self, plan, generated=()):
        self.plan = plan
        self.todo = list(generated if plan.kind=="sweep" else plan.places)
        if plan.kind=="sweep" and not self.todo:
            raise ValueError("请先生成有效观察点")
        self.visited = []
        self.checked = []
        self.place = "here"
        self.next_place()

    def next_place(self):
        if self.todo:
            self.place = self.todo.pop(0)
            self.phase = "nav"
        elif not self.plan.mapped and not self.checked:
            self.phase = "observe"
        elif self.plan.back:
            self.place, self.phase = "home", "nav"
        else:
            self.phase = "not_found" if self.plan.kind == "search" else "arrived"

    def arrived(self):
        assert self.phase == "nav"
        self.visited.append(self.place)
        if self.place == "home":
            self.phase = "returned"
        elif self.plan.camera:
            self.phase = "observe"
        else:
            self.next_place()

    def observed(self, found):
        assert self.phase == "observe" and type(found) is bool
        self.checked.append((self.place, found))
        if found:
            self.phase = "follow" if self.plan.approach else "found"
        else:
            self.next_place()


class Evidence:
    """只接收到站停车之后的新帧。不能用计时器反复计算同一帧。"""
    def __init__(self):
        self.good = self.misses = 0
        self.last = self.first_miss = None
        self.previous = None

    def feed(self, timestamp, obs):
        if self.last is not None and timestamp <= self.last:
            return
        if self.last is not None and timestamp - self.last > 0.5:
            self.good = self.misses = 0
        self.last = timestamp
        if obs["status"] == "visible" and obs["confidence"] >= .45:
            if self.good and (abs(self.previous["offset_x"] - obs["offset_x"]) > .25 or
                              abs(self.previous["depth_m"] - obs["depth_m"]) > .4):
                self.good = 0
            self.good += 1
            self.misses = 0
            self.previous = obs
        elif obs["status"] == "not_detected":
            if not self.misses:
                self.first_miss = timestamp
            self.misses += 1
            self.good = 0
        else:
            self.good = self.misses = 0

    def verdict(self, now):
        if self.last is None or not 0 <= now - self.last <= .5:
            return None
        if self.good >= 3:
            return True
        if self.misses >= 6 and self.last - self.first_miss >= 2.0:
            return False
        return None


def bound(v, w):
    if not (math.isfinite(v) and math.isfinite(w)) or abs(v) > .40 or abs(w) > 1.5:
        raise ValueError("速度异常")
    if abs(v) < 1e-4:
        return 0., 0.
    k = max(-1.90, min(1.90, w / v))
    v = max(-.12, min(.15, v))
    return v, v * k


def stationary(speed):
    return (speed["status"] == "ok" and abs(speed["vx_m_s"]) <= .02 and
            abs(speed["wz_rad_s"]) <= .05)


def check_pose(pose):
    if not isinstance(pose, (tuple, list)) or len(pose) != 3 or any(
            type(x) not in (int, float) or not math.isfinite(x) for x in pose):
        raise ValueError("位姿必须为 x、y、yaw 三个有限数")
    if abs(pose[2]) > math.pi:
        raise ValueError("航向以弧度表示，范围 ±π")
    return tuple(map(float, pose))
