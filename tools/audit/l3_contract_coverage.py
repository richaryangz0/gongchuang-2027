#!/usr/bin/env python3
"""L3 契约条款 → 测试 覆盖率审计（里程碑级，不进每次 CI）。

问题：接口契约写了几十条，哪些条款**没有任何判据**？
方法可重复：条款清单在本文件 INVENTORY 中显式登记，每条给出"判据锚点"，
即测试源码里必须出现、且能证明该条款被断言过的符号。锚点缺失即列入无判据清单。

为什么不用启发式猜：自动从中文标题抽词匹配，命中率高但会把"注释里提过"误判成
"测过"。宁可人工登记锚点，也不要制造第二层假绿。

用法：
  python3 tools/audit/l3_contract_coverage.py            # 输出 Markdown 清单
  python3 tools/audit/l3_contract_coverage.py --strict   # 有缺口时 exit 1
  python3 tools/audit/l3_contract_coverage.py --json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

# 条款 → 判据锚点。锚点必须是"被断言过的符号"，不是文件名词。
INVENTORY = [
    {
        "id": "C-01",
        "clause": "帧结构：magic 0xAA55 + type + len + seq + payload + CRC16",
        "anchors": ["0xaa", "wire_crc"],
    },
    {
        "id": "C-02",
        "clause": "v1 CMD 载荷 16B，长度不得静默改变",
        "anchors": ["CMD_PAYLOAD_LEN"],
    },
    {
        "id": "C-03",
        "clause": "v1 SENSOR 载荷 32B",
        "anchors": ["SENSOR"],
    },
    {
        "id": "C-04",
        "clause": "v2 STATUS 载荷 40B，含 token/faults/wheel[]",
        "anchors": ["STATUS_PAYLOAD_LEN"],
    },
    {
        "id": "C-05",
        "clause": "会话：HELLO 发 token，未握手不得 ARM；错误 token 必须拒绝",
        "anchors": ["CONTROL_HELLO", "CONTROL_ARM"],
    },
    {
        "id": "C-06",
        "clause": "指令失联 200ms 必须进入保护（CMD_TIMEOUT_US）",
        "anchors": ["FAULT_TIMEOUT"],
    },
    {
        "id": "C-07",
        "clause": "轮速契约：输出 rad/s，轮序 FL/FR/RL/RR",
        "anchors": ["FL", "wheelToSteps"],
    },
    {
        "id": "C-08",
        "clause": "编码器 1024 线 A/B 四倍频（非脉冲+方向）",
        "anchors": ["encoder"],
    },
    {
        "id": "C-09",
        "clause": "舵机 PWM = 角度/180*1000 + 250，0 表示脱力",
        "anchors": ["servo_pwm_from_angle"],
    },
    {
        "id": "C-10",
        "clause": "日志格式：逗号分隔、带 t_us 与来源",
        "anchors": ["evlogParseLine"],
    },
    {
        "id": "C-11",
        "clause": "外参必须含旋转+平移（pB = R(φ)pG + t）",
        "anchors": ["extrinsic", "外参"],
    },
    {
        "id": "C-12",
        "clause": "底盘速度参考车中心，激光点参考 L（0.14m 前向偏置）",
        "anchors": ["0.14"],
    },
    {
        "id": "C-13",
        "clause": "V2 grasp 观测行：8 字段，相机系 mm，du/dv 像素，conf 0..1",
        "anchors": ["parseGraspLine", "formatGraspLine"],
    },
    {
        "id": "C-14",
        "clause": "v2 ENCODER 0x14 载荷 24B，双路有符号累计计数，reserved 必须为零",
        "anchors": ["ENCODER_PAYLOAD_LEN == 24", "m.tot[0] == INT32_MIN", "!motion::unpackEncoder"],
    },
]

TEST_GLOBS = ["407/tests/*", "pi4/tests/*", "pi4/motion/tests/*"]


def test_sources() -> list[Path]:
    out: list[Path] = []
    for g in TEST_GLOBS:
        out.extend(sorted(ROOT.glob(g)))
    return [p for p in out if p.is_file() and p.suffix in {".c", ".cpp", ".py", ".h", ".hpp"}]


def audit() -> list[dict]:
    files = test_sources()
    corpus = {p: p.read_text(encoding="utf-8", errors="replace") for p in files}
    rows = []
    for item in INVENTORY:
        hits = []
        missing = []
        for anchor in item["anchors"]:
            where = [str(p.relative_to(ROOT)) for p, text in corpus.items() if anchor in text]
            (hits if where else missing).append({"anchor": anchor, "files": where})
        rows.append({
            "id": item["id"],
            "clause": item["clause"],
            "status": "有判据" if not missing else "无判据",
            "hits": hits,
            "missing": [m["anchor"] for m in missing],
        })
    return rows


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--strict", action="store_true")
    ap.add_argument("--json", action="store_true")
    args = ap.parse_args()

    rows = audit()
    gaps = [r for r in rows if r["status"] == "无判据"]

    if args.json:
        print(json.dumps(rows, ensure_ascii=False, indent=2))
    else:
        print("# L3 契约条款 → 测试 覆盖审计\n")
        print(f"扫描测试文件 {len(test_sources())} 个，条款 {len(rows)} 条，无判据 {len(gaps)} 条。\n")
        print("| 条款 | 内容 | 判据锚点 | 状态 |")
        print("|---|---|---|---|")
        for r in rows:
            anchors = ", ".join(h["anchor"] for h in r["hits"]) or "—"
            if r["missing"]:
                anchors += f"（缺 {', '.join(r['missing'])}）"
            print(f"| {r['id']} | {r['clause']} | {anchors} | {r['status']} |")
        if gaps:
            print("\n## 无判据清单\n")
            for r in gaps:
                print(f"- {r['id']} {r['clause']} —— 缺锚点：{', '.join(r['missing'])}")

    return 1 if (args.strict and gaps) else 0


if __name__ == "__main__":
    sys.exit(main())
