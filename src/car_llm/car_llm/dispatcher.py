"""把校验通过的 task 显式绑定到执行器并调用。"""


def dispatch(task, executor):
    """按 action 逐个取出参数传给对应执行器方法，不用 **task 或动态名称。"""
    action = task["action"]
    if action == "navigate":
        return executor.navigate(task["place"], task["distance"])
    if action == "approach":
        return executor.approach(task["target"], task["distance"])
    if action == "find":
        return executor.find(task["target"])
    if action == "stop":
        return executor.stop()
    if action == "clarify":
        return executor.clarify()
    if action == "unsupported":
        return executor.unsupported()
    # parser 已限制 action 取值，这里只是防御性兜底。
    raise ValueError("未知动作：" + str(action))
