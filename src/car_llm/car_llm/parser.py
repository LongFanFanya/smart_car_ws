"""校验模型结构化输出，产出可信的 task 字典。

模型输出是不可信输入：即便用了 format=SCHEMA，也可能截断、字段错、组合错。
只有通过这里所有检查的 task 才允许交给 dispatcher 执行。
"""
import json
import math

from . import config


def _unique_keys(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError("字段重复：" + key)
        obj[key] = value
    return obj


def _is_positive_number(x):
    # type() 精确判断，排除 bool（bool 是 int 的子类但 type(True) is bool）。
    return type(x) in (int, float) and math.isfinite(x) and x > 0


def parse_task(result):
    if not isinstance(result, dict):
        raise ValueError("API 响应必须是对象")
    if result.get("error"):
        raise ValueError(str(result["error"]))
    if result.get("done") is not True or result.get("done_reason") not in (None, "stop"):
        raise ValueError("回答未正常结束，可能已截断")

    content = (result.get("message") or {}).get("content", "")
    task = json.loads(content, object_pairs_hook=_unique_keys)
    if not isinstance(task, dict) or set(task) != set(config.SCHEMA["required"]):
        raise ValueError("应当恰好包含 action、place、target、distance 四个字段")

    action = task["action"]
    place = task["place"]
    target = task["target"]
    distance = task["distance"]

    if action not in config.ACTIONS:
        raise ValueError("动作不在允许列表内")
    if target not in config.TARGETS:
        raise ValueError("目标不在允许列表内")
    if place not in config.PLACES:
        raise ValueError("地点不在允许列表内")
    if distance is not None and not (type(distance) in (int, float) and math.isfinite(distance)):
        raise ValueError("distance 必须是有限数字或 null")

    if action == "navigate":
        if place == "none":
            raise ValueError("navigate 需要明确地点")
        if target != "none":
            raise ValueError("navigate 不应携带目标物体")
        if distance is not None and distance <= 0:
            raise ValueError("navigate 的停靠偏移必须为正数")
    elif action == "approach":
        if target == "none":
            raise ValueError("approach 需要明确目标")
        if place != "none":
            raise ValueError("approach 不应携带地点")
        if not _is_positive_number(distance):
            raise ValueError("approach 需要正的有限停靠距离（米）")
    elif action == "find":
        if target == "none":
            raise ValueError("find 需要明确目标")
        if place != "none":
            raise ValueError("find 不应携带地点")
        if distance is not None:
            raise ValueError("find 不应携带距离")
    else:  # stop / clarify / unsupported
        if place != "none" or target != "none" or distance is not None:
            raise ValueError(f"{action} 不应携带地点/目标/距离")

    return task
