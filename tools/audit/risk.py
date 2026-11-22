#!/usr/bin/env python3
"""对抗式审查触发判据：判断本轮改动是否必须跑 L0/L1。

必须跑（风险三簇）：
  protocol  接口契约 / 帧格式 / 单位 / 长度 / 字节序
  safety    安全状态机 / 急停 / 看门狗 / 会话与 token
  geometry  坐标换算 / 外参 / 轮径刻度 / 运动学

跳过：纯文档、纯图片、纯机械模型。跳过的只是 L0/L1 的自动层，
L2（子代理隔离审查）仍可人工触发。

用法：
  python3 tools/audit/risk.py --base origin/main --head HEAD
  python3 tools/audit/risk.py --files 407/Core/wire.c docs/工作流.md
输出：
  must_run=true|false，并说明命中的文件与所属风险簇。
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

RISK_PATTERNS = {
    "protocol": [
        "407/Core/wire.",
        "407/Core/pd42",
        "pi4/Path Planning/include/vision/protocol.h",
        "pi4/Path Planning/include/vision/messages.h",
        "pi4/Path Planning/src/protocol.cpp",
        "pi4/Path Planning/include/vision/serial_node",
        "pi4/Path Planning/src/serial_node",
        "pi4/Path Planning/include/vision/evlog.h",
        "pi4/Path Planning/src/evlog.cpp",
    ],
    "safety": [
        "407/Core/safety.",
    ],
    "geometry": [
        "407/Core/encoder.",
        "pi4/Path Planning/include/vision/kinematics.h",
        "pi4/Path Planning/src/kinematics.cpp",
        "pi4/Path Planning/include/vision/config.h",
        "pi4/Path Planning/include/vision/fusion_node.h",
        "pi4/Path Planning/src/fusion_node.cpp",
    ],
}

# 契约类文档虽然也是 .md，但改它等于改判据，必须触发，不能被 DOC_SUFFIXES 跳过。
RISK_DOCS = {
    "docs/接口契约.md": "protocol",
    "docs/关键事件日志格式.md": "protocol",
    "docs/当前技术基线.md": "protocol",
    "docs/F407安全与台架联调.md": "safety",
}

DOC_SUFFIXES = (".md", ".png", ".jpg", ".jpeg", ".svg", ".pdf", ".docx", ".sldprt", ".sldasm", ".step")


def changed_files(base: str, head: str) -> list[str]:
    # 用 -z 取 NUL 分隔的原始路径：git 默认 core.quotepath=true 会把非 ASCII 路径
    # 输出成 "docs/\346\216\245..."，与 RISK_DOCS 的精确匹配必然失败。
    p = subprocess.run(["git", "diff", "--name-only", "-z", f"{base}...{head}"],
                       cwd=str(ROOT),
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode != 0:
        sys.stderr.write(p.stderr.decode("utf-8", "replace"))
        sys.exit(2)
    return [x.decode("utf-8", "replace") for x in p.stdout.split(b"\0") if x]


def classify(files: list[str]) -> dict[str, list[str]]:
    hits: dict[str, list[str]] = {k: [] for k in RISK_PATTERNS}
    for f in files:
        # 契约类文档优先判定，不能被扩展名过滤掉
        if f in RISK_DOCS:
            hits[RISK_DOCS[f]].append(f)
            continue
        if f.lower().endswith(DOC_SUFFIXES):
            continue
        for cat, patterns in RISK_PATTERNS.items():
            if any(f.startswith(p) or p in f for p in patterns):
                hits[cat].append(f)
    return {k: v for k, v in hits.items() if v}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--base")
    ap.add_argument("--head", default="HEAD")
    ap.add_argument("--files", nargs="*")
    args = ap.parse_args()

    files = args.files if args.files is not None else changed_files(args.base or "origin/main", args.head)
    hits = classify(files)

    if not files:
        print("must_run=false")
        print("原因：没有改动文件")
        return 0
    if not hits:
        print("must_run=false")
        print(f"原因：{len(files)} 个改动文件均不属于 protocol/safety/geometry 风险簇")
        return 0

    print("must_run=true")
    for cat, fs in hits.items():
        print(f"[{cat}]")
        for f in fs:
            print(f"  - {f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
