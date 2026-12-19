"""car_llm 配置与常量：服务地址、模型、动作/目标/地点枚举、JSON Schema、系统提示词。

区分两类「去处」：
- target：相机可识别的物体，用 YOLO 类别名（必须英文，匹配检测脚本 --target）。
- place：SLAM 地图上的已知航点，用你能脱口而出的中文叫法，方便语音/文本指令。
两者走完全不同的下游（视觉跟随 vs Nav2 导航），别混。

改 PLACE_NAMES / PLACE_POSES 时，下方 SYSTEM 里的 navigate 示例会自动同步（用前两个地点名），
其余示例与地点无关，无需改。
"""
import json

URL = "http://127.0.0.1:11434/api/chat"
MODEL = "qwen3:4b"          # 改成 ollama list 里实际存在、且已拉取的模型

# ---- 枚举 ----
ACTIONS = ["navigate", "approach", "find", "stop", "clarify", "unsupported"]
TARGETS = ["bottle", "chair", "none"]   # 物体：YOLO 类别名，英文

# 地点：改成你地图上真实存在的航点叫法（不含 "none"）。
PLACE_NAMES = ["门口", "充电桩", "工位A"]
PLACES = PLACE_NAMES + ["none"]

# 地点名 -> 地图位姿 (x, y, yaw)，单位米/弧度。坐标必须来自你 SLAM 地图实测。
# navigate 执行时用这里查表，把地名换成 Nav2 目标 pose。
PLACE_POSES = {
    "门口": (0.00, 0.00, 0.0),
    "充电桩": (3.00, -1.00, 3.1416),
    "工位A": (1.50, 2.00, 0.0),
}

# ---- JSON Schema（模型结构化输出的约束）----
SCHEMA = {
    "type": "object",
    "properties": {
        "action": {"type": "string", "enum": ACTIONS},
        "place": {"type": "string", "enum": PLACES},
        "target": {"type": "string", "enum": TARGETS},
        "distance": {"anyOf": [{"type": "number"}, {"type": "null"}]},
    },
    "required": ["action", "place", "target", "distance"],
    "additionalProperties": False,
}


def _task(action, place="none", target="none", distance=None):
    return {"action": action, "place": place, "target": target, "distance": distance}


# 示例：文本 -> 期望 JSON。前两条 navigate 用前两个地点名自动生成，随 PLACE_NAMES 变化。
p0, p1 = PLACE_NAMES[0], PLACE_NAMES[1]
_EXAMPLES = [
    (f"去{p0}", _task("navigate", place=p0)),
    (f"到{p1}前1米停下", _task("navigate", place=p1, distance=1.0)),
    ("帮我找一下矿泉水瓶", _task("find", target="bottle")),
    ("找到瓶子，停在离它80厘米处", _task("approach", target="bottle", distance=0.8)),
    ("靠近椅子，保持1.5米", _task("approach", target="chair", distance=1.5)),
    ("别找了，原地停下", _task("stop")),
    ("靠近那把椅子", _task("clarify")),
    ("停在离它一米的位置", _task("clarify")),
    ("帮我找一下手机", _task("unsupported")),
]

PLACE_LIST = "、".join(PLACE_NAMES)
_example_block = "\n".join(
    f"{t} -> {json.dumps(d, ensure_ascii=False, separators=(',', ':'))}"
    for t, d in _EXAMPLES
)

SYSTEM = f"""你是小车指令解析器。把用户当前这句话解析成一个 JSON 对象，只输出 JSON，不要解释。
action 从下面 6 个值中选：
- navigate：导航到地图上的某个已知地点。
- approach：识别并靠近目标物体，停在用户明确说出的停靠距离处。
- find：只识别/寻找目标物体，不靠近。
- stop：立即停止或取消当前任务。
- clarify：信息不足或要求自相矛盾，需要追问。
- unsupported：目标或任务超出能力范围，或是与找物/导航无关的闲聊。

place 只能是这些已知地点之一：{PLACE_LIST}；不涉及地点时填 "none"。
target 只能是 "bottle"（瓶子、矿泉水瓶）、"chair"（椅子）、"none"。
distance 是数字或 null，单位米，厘米要除以 100：
- navigate 时：用户若说了到点前停多远，填正数；否则填 null。
- approach 时：必须是用户明确说出的停靠距离（正数），不能猜测编造。
- 其他 action 一律填 null。

字段组合规则（必须严格遵守）：
- navigate：place 必须是已知地点，target 为 "none"。
- approach：target 必须是 bottle 或 chair，place 为 "none"，distance 为正数；用户若只说要靠近但没给出停靠距离（或没给出目标），action 用 clarify，不能输出 approach。
- find：target 必须是 bottle 或 chair，place 为 "none"，distance 为 null。
- stop：place 为 "none"，target 为 "none"，distance 为 null。
- clarify、unsupported：place 为 "none"，target 为 "none"，distance 为 null。
- 只有 navigate 和 approach 能带非空 distance；只有 approach 和 find 能带非 "none" 的 target；只有 navigate 能带非 "none" 的 place。
- 句中只有“它”等代词、没有明确物品或地点时，视为信息不足，用 clarify。

示例：
{_example_block}

输出必须恰好包含 action、place、target、distance 四个字段，并符合以下 JSON Schema：
{json.dumps(SCHEMA, ensure_ascii=False, separators=(",", ":"))}
"""
