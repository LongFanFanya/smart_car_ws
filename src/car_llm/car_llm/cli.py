"""命令行入口：解析单条中文指令并分发（打印桩执行器，不接 ROS）。"""
import argparse
import json
from urllib.error import HTTPError, URLError

from . import config, dispatcher, ollama_client
from . import parser as task_parser
from .actions import PrintActions

# 人工标注的预期，仅用于评分，不会作为用户问题的答案发给模型。
# 每项：(输入文本, (action, place, target, distance))
CASES = [
    ("去门口。", ("navigate", "门口", "none", None)),
    ("到充电桩前1米停下。", ("navigate", "充电桩", "none", 1.0)),
    ("帮我找一下矿泉水瓶。", ("find", "none", "bottle", None)),
    ("找到瓶子，停在离它80厘米的位置。", ("approach", "none", "bottle", 0.8)),
    ("靠近椅子，保持1.5米。", ("approach", "none", "chair", 1.5)),
    ("别找了，原地停下。", ("stop", "none", "none", None)),
    ("靠近那把椅子。", ("clarify", "none", "none", None)),
    ("停在离它一米的位置。", ("clarify", "none", "none", None)),
    ("帮我找一下手机。", ("unsupported", "none", "none", None)),
]


def run_case(text, raw, expected=None):
    result, elapsed = ollama_client.ask(text)
    print(f"  [{elapsed:.3f}s]")
    if raw:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    try:
        task = task_parser.parse_task(result)
    except (ValueError, TypeError, KeyError, OverflowError) as exc:
        print("  未通过校验：", exc)
        if not raw:
            print("  模型原文", repr(ollama_client.answer_text(result)))
        return 0, 0
    print("  解析结果", json.dumps(task, ensure_ascii=False))
    dispatcher.dispatch(task, PrintActions())
    actual = (task["action"], task["place"], task["target"], task["distance"])
    if expected is not None:
        print("  与预期一致" if actual == expected else f"  语义不符，预期 {expected}")
    return 1, int(actual == expected)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", help="运行内置用例并评分")
    parser.add_argument("--raw", action="store_true", help="显示完整 Ollama 响应")
    args = parser.parse_args(argv)

    print(f"本机模型 {config.MODEL}｜结构化解析（navigate/approach/find/stop/clarify/unsupported）")
    try:
        if args.demo:
            valid = matched = 0
            for text, expected in CASES:
                print("\n指令", text, flush=True)
                v, m = run_case(text, args.raw, expected)
                valid += v
                matched += m
            print(f"\n字段组合通过 {valid}/{len(CASES)}｜语义匹配 {matched}/{len(CASES)}")
        else:
            while True:
                try:
                    text = input("\n指令（exit 退出）> ").strip()
                except (EOFError, KeyboardInterrupt):
                    print("\n已退出。")
                    break
                if text.lower() in ("exit", "quit"):
                    break
                if text:
                    run_case(text, args.raw)
    except HTTPError as exc:
        print(f"HTTP {exc.code}", exc.read().decode("utf-8", errors="replace")[:500])
        if exc.code == 404:
            print("请用 ollama list 核对模型名。")
        return 1
    except (URLError, OSError) as exc:
        print("无法连接 Ollama，请检查服务与端口。", exc)
        return 1
    return 0
