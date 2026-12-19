"""同一个终端运行 launch 和交互程序。任一退出，另一方也退出。"""
import os
import signal
import subprocess as sp
import sys
import time

log, map_file, model, target, enable = sys.argv[1:6]
split = sys.argv.index("--launch")
opts = sys.argv[6:split]
if any(a not in ("--drive","--rules","--mapping") for a in opts):
    sys.exit("使用 ./car inspect 或 ./car drive，可附加 --rules")
processes = []


def shutdown(sig, frame):
    raise KeyboardInterrupt


def stop(child):
    if child.poll() is not None:
        return
    for sig, limit in ((signal.SIGINT,6),(signal.SIGTERM,3),(signal.SIGKILL,2)):
        try:
            os.killpg(child.pid, sig)
            child.wait(limit)
            return
        except ProcessLookupError:
            return
        except sp.TimeoutExpired:
            continue


signal.signal(signal.SIGTERM,shutdown)
signal.signal(signal.SIGHUP,shutdown)
try:
    with open(log, "w") as f:
        stack = sp.Popen(["ros2","launch","car_llm","mission.launch.py",*sys.argv[split+1:]],
                         stdin=sp.DEVNULL, stdout=f, stderr=sp.STDOUT, start_new_session=True)
        processes.append(stack)
        cli = sp.Popen([sys.executable,"-u","-m","car_llm.node","--map",map_file,
                        "--model",model,"--target",target,"--enable",enable,*opts],
                       start_new_session=True)
        processes.append(cli)
        while stack.poll() is None and cli.poll() is None:
            time.sleep(.1)
        if stack.poll() is not None:
            print("ROS 启动组退出，日志末尾")
            print("".join(open(log,errors="replace").readlines()[-18:]))
            sys.exit(1)
        sys.exit(cli.returncode)
except KeyboardInterrupt:
    pass
finally:
    for child in reversed(processes):
        stop(child)
