"""动作执行器：解析器只产出参数，这里决定每个动作做什么。

Actions 定义接口；PrintActions 是打印桩（供 llm_parse 和单测）；
整车由 car_llm.node.Mission 单独管理任务与执行状态。
"""


class Actions:
    def navigate(self, place, distance=None):
        raise NotImplementedError

    def approach(self, target, distance):
        raise NotImplementedError

    def find(self, target):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError

    def clarify(self):
        raise NotImplementedError

    def unsupported(self):
        raise NotImplementedError


class PrintActions(Actions):
    """打印桩：把每个动作要做什么打到终端，不碰 ROS。"""

    def navigate(self, place, distance=None):
        offset = f"（到点前停 {distance} m）" if distance else ""
        print(f"  [执行] navigate：导航到 {place}{offset}")

    def approach(self, target, distance):
        print(f"  [执行] approach：靠近 {target}，停靠距离 {distance} m")

    def find(self, target):
        print(f"  [执行] find：只识别 {target}，不靠近")

    def stop(self):
        print("  [执行] stop：取消导航目标并停止")

    def clarify(self):
        print("  [回复] clarify：请补充地点/目标或停靠距离")

    def unsupported(self):
        print("  [回复] unsupported：暂不支持该任务")
