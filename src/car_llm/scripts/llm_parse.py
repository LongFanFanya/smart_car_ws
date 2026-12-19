#!/usr/bin/env python3
"""llm_parse 启动脚本：把 src/car_llm 加入路径后调用 car_llm.cli:main。

可直接运行，也可在 colcon build 后 source install/setup.bash 运行 `llm_parse`。
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from car_llm.cli import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
