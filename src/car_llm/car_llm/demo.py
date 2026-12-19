"""不导入 ROS，不访问相机、网络或串口。"""
from .plan import CHALLENGE, LABELS, Route, parse, Evidence


def run(at):
    route = Route(parse(CHALLENGE))
    history = []
    for _ in range(12):
        name = LABELS[route.place]
        if route.phase == "nav":
            history.append("导航到"+name+"并停稳")
            route.arrived()
        elif route.phase == "observe":
            samples = Evidence()
            for i in range(25):
                sample = {"status":"not_detected"}
                if at == route.place and i >= 2:
                    sample = dict(status="visible",confidence=.91,offset_x=.06,depth_m=1.45)
                samples.feed(i*.1,sample)
                verdict = samples.verdict(i*.1)
                if verdict is not None:
                    break
            if verdict is None:
                raise RuntimeError("证据不足")
            history.append(name+("发现瓶子" if verdict else "未发现"))
            route.observed(verdict)
        elif route.phase == "follow":
            history.append("交给视觉控制器，目标间距 0.80 m")
            break
        elif route.phase == "returned":
            history.append("两处均未发现，返回起点后结束")
            break
        else:
            raise RuntimeError(route.phase)
    return route, history


def main():
    print("离线回放 | 使用模拟的导航结果和合成相机观测，不连接底盘")
    print(CHALLENGE)
    for at, label in [("door","瓶子在门口"),("window","瓶子在窗边"),(None,"两处都没有")]:
        _, history = run(at)
        print("\n"+label)
        print(" → ".join(history))


if __name__ == "__main__":
    main()
