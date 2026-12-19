"""工具描述随第一次请求发送。第二次请求带真实工具结果，不允许再请求执行动作。"""
import json
import time
from urllib.error import HTTPError
from urllib.request import Request, urlopen

URL = "http://127.0.0.1:11434/api/chat"
SYSTEM = """你是阿克曼小车的中文助手。每次至多请求一个工具。
查询、寻找或询问距离用 search_object。找瓶子并停在距它指定距离处用 approach_object。
distance 是最终相机深度，单位米，厘米除以100。没有给间距先追问。不得猜测目标或距离。
不支持的目标、否定靠近、闲聊不要发起运动。停止用 stop_robot。工具未返回前不要宣称执行。
收到工具结果后只用一句话总结本次结果，保留单位及失败原因，不得将不可用说成未检测到。"""


def tool(name, description, fields):
    return {"type": "function", "function": {
        "name": name, "description": description,
        "parameters": {"type": "object", "properties": fields,
                       "required": list(fields), "additionalProperties": False}}}


def tools_for(target):
    obj = {"type": "string", "enum": [target]}
    return [
        tool("search_object", "仅查询当前相机视野中的目标、深度和偏移，不移动。", {"target": obj}),
        tool("approach_object", "根据指定间距申请一次视觉靠近，须用户本地确认。",
             {"target": obj, "distance": {"type": "number", "description": "期望相机深度，米"}}),
        tool("get_vehicle_state", "查询底盘实测速度、里程计坐标和航向。", {}),
        tool("front_clearance", "查询激光雷达前方扇区最近有效距离。", {}),
        tool("stop_robot", "停止本助手的靠近任务。", {}),
    ]


def dialog(text, target):
    label = {"bottle": "瓶子", "chair": "椅子"}[target]
    return [{"role": "system", "content": SYSTEM + f"当前检测器仅识别{label} ({target})。"},
            {"role": "user", "content": text}]


def chat(model, messages, tools):
    payload = {"model": model, "messages": messages, "stream": False, "think": False,
               "options": {"temperature": 0, "num_ctx": 2048, "num_predict": 160}}
    if tools:
        payload["tools"] = tools
    req = Request(URL, data=json.dumps(payload, ensure_ascii=False).encode(),
                  headers={"Content-Type": "application/json"}, method="POST")
    start = time.monotonic()
    try:
        with urlopen(req, timeout=45) as response:
            result = json.load(response)
    except HTTPError as exc:
        raise ValueError(f"HTTP {exc.code} {exc.read(400).decode(errors='replace')}") from exc
    if (result.get("done") is not True or result.get("error")
            or result.get("done_reason") not in (None, "stop")):
        raise ValueError(result.get("error") or "模型输出截断或异常")
    msg = result["message"]
    if msg.get("role") != "assistant":
        raise ValueError("响应缺少 assistant")
    return msg, time.monotonic() - start


def parse_call(message, target):
    calls = message.get("tool_calls", [])
    if not calls:
        return None
    if not isinstance(calls, list) or len(calls) != 1:
        raise ValueError("一次只处理一个工具请求")
    fn = calls[0]["function"]
    name, args = fn["name"], fn["arguments"]
    allowed = {t["function"]["name"]: t["function"]["parameters"] for t in tools_for(target)}
    if name not in allowed or not isinstance(args, dict) or set(args) != set(allowed[name]["required"]):
        raise ValueError("未知函数或参数不符合接口")
    if "target" in args and args["target"] != target:
        raise ValueError("目标与当前检测器不一致")
    if "distance" in args:
        d = args["distance"]
        if type(d) not in (float, int) or not 0.5 <= d <= 3.0:
            raise ValueError("仅接受 0.5 至 3.0 米的数值")
    return name, args
