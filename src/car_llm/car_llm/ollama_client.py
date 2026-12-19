"""与本地 Ollama 对话：构建请求 -> 发送 -> 接收 -> 提取，附带耗时统计。"""
import json
import time
from dataclasses import dataclass
from urllib.request import Request, urlopen

from . import config


def ask(text, system=None, use_format=True, *, schema=None, model=None, timeout=45, **options):
    """发送一次 chat 请求，返回 (完整响应 dict, 客户端耗时秒)。

    use_format=True 时用 config.SCHEMA 做 JSON Schema 约束输出；
    options 透传给 Ollama 的 options（如 temperature、num_predict）。
    """
    if system is None:
        system = config.SYSTEM
    merged = {"temperature": 0, "num_ctx": 2048, "num_predict": 128}
    merged.update(options)

    payload = {
        "model": model or config.MODEL,
        "messages": [
            {"role": "system", "content": system},
            {"role": "user", "content": text},
        ],
        "stream": False,
        "think": False,
        "options": merged,
    }
    if use_format:
        payload["format"] = schema or config.SCHEMA

    request = Request(
        config.URL,
        data=json.dumps(payload, ensure_ascii=False).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    start = time.perf_counter()
    with urlopen(request, timeout=timeout) as response:
        result = json.load(response)
    return result, time.perf_counter() - start


def answer_text(result):
    """提取模型回答文本。"""
    return (result.get("message") or {}).get("content", "")


@dataclass
class Metrics:
    """Ollama 响应中的耗时与 token 统计（服务端原始单位为纳秒）。"""

    model: str
    eval_count: int
    eval_duration_s: float
    prompt_eval_count: int
    prompt_eval_duration_s: float
    load_duration_s: float
    total_duration_s: float

    @classmethod
    def from_response(cls, r):
        def s(key):
            return (r.get(key) or 0) / 1e9

        return cls(
            model=r.get("model", ""),
            eval_count=r.get("eval_count") or 0,
            eval_duration_s=s("eval_duration"),
            prompt_eval_count=r.get("prompt_eval_count") or 0,
            prompt_eval_duration_s=s("prompt_eval_duration"),
            load_duration_s=s("load_duration"),
            total_duration_s=s("total_duration"),
        )

    @property
    def tokens_per_second(self):
        return self.eval_count / self.eval_duration_s if self.eval_duration_s > 0 else 0.0

    def format(self):
        return (
            f"模型 {self.model}｜输出 {self.eval_count} tokens｜"
            f"生成 {self.eval_duration_s:.3f}s（{self.tokens_per_second:.2f} tokens/s）｜"
            f"总耗时 {self.total_duration_s:.3f}s"
        )
