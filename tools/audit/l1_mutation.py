#!/usr/bin/env python3
"""L1 判据有效性：抽样变异测试 + 手算金标准对拍。

回答的问题是：现有测试**能不能变红**。不能变红的测试不构成证据。

  G  金标准对拍：用资料公式独立手算期望值，与被测实现输出逐项比对
  M  抽样变异：把关键前提改错一处，覆盖该行为的测试必须失败
  C  对照：不改任何东西，同一套构建与运行必须为绿（证明红灯不是环境造成的）

自检要求：变异替换必须恰好命中 1 处；命中 0 处说明变异体已失效，直接判红。

用法：
  python3 tools/audit/l1_mutation.py            # 全部（含 3 个变异体）
  python3 tools/audit/l1_mutation.py --golden   # 只跑金标准对拍
  python3 tools/audit/l1_mutation.py --list     # 列出变异体
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FIXTURES = ROOT / "tools" / "audit" / "fixtures"
GAPS_FILE = ROOT / "tools" / "audit" / "known_gaps.json"
FAILED: list[str] = []


def _load_gaps() -> dict:
    data = json.loads(GAPS_FILE.read_text(encoding="utf-8"))
    return {g["mutant"]: g for g in data.get("gaps", [])}


KNOWN_GAPS = _load_gaps()


def say(msg: str) -> None:
    print(msg, flush=True)


def record(ok: bool, check: str, detail: str) -> bool:
    say(f"[{'PASS' if ok else 'FAIL'}] {check}: {detail}")
    if not ok:
        FAILED.append(f"{check}: {detail}")
    return ok


def run(cmd, cwd=None, timeout=900):
    p = subprocess.run(cmd, cwd=str(cwd or ROOT), text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       timeout=timeout)
    return p.returncode, p.stdout


# ---------------------------------------------------------------- G 金标准

def golden_wire() -> bool:
    """资料独立手算：CRC-16/CCITT-FALSE（poly=0x1021、init=0xFFFF、不反射、xorout=0），
    帧 = AA 55 TYPE LEN SEQ(小端) PAYLOAD CRC(小端)，总长 = LEN + 8。"""
    core = ROOT / "407" / "Core"
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        exe = td / "golden_wire"
        code, out = run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O1",
                         str(FIXTURES / "golden_wire.c"), str(core / "wire.c"),
                         "-I", str(core), "-o", str(exe)])
        if code != 0:
            say(out)
            return record(False, "G-wire-build", "金标准靶编译失败")
        code, out = run([str(exe)])
        if code != 0:
            return record(False, "G-wire-run", f"exit={code}")

    # 独立手算：只依据契约里的多项式与帧布局，不看实现
    payload = bytes([0x01, 0x00, 0xFF])
    seq = 0x1234
    body = bytes([0x01, len(payload), seq & 0xFF, seq >> 8]) + payload
    crc = 0xFFFF
    for byte in body:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    frame = bytes([0xAA, 0x55]) + body + bytes([crc & 0xFF, crc >> 8])

    got_crc = got_len = None
    got_frame = ""
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] == "crc":
            got_crc = int(parts[1], 16)
        elif len(parts) == 2 and parts[0] == "len":
            got_len = int(parts[1])
        elif len(parts) == 2 and parts[0] == "frame":
            got_frame = parts[1].upper()

    got_crc_text = f"0x{got_crc:04X}" if got_crc is not None else "missing"
    ok = record(got_crc == 0x29B1, "G-wire-crc-check", f"实测={got_crc_text} 手算=0x29B1")
    ok &= record(got_len == len(frame), "G-wire-frame-len", f"实测={got_len} 手算={len(frame)}")
    ok &= record(got_frame == frame.hex().upper(), "G-wire-frame-bytes",
                 f"实测={got_frame or 'missing'} 手算={frame.hex().upper()}")
    return ok


# ---------------------------------------------------------------- M 变异

MUTANTS = [
    {
        "name": "M1-wire-len-bound",
        "file": "407/Core/wire.c",
        "old": "if (p->bytes[3] > 64u) {",
        "new": "if (p->bytes[3] > 65u) {",
        "project": "407",
        "test": "core_tests",
    },
    {
        "name": "M2-safety-cmd-timeout",
        "file": "407/Core/safety.h",
        "old": "#define CMD_TIMEOUT_US 200000u",
        "new": "#define CMD_TIMEOUT_US 2000000u",
        "project": "407",
        "test": "core_tests",
    },
    {
        "name": "M3-wheel-radius",
        "file": "pi4/motion/include/motion/config.h",
        "old": "constexpr double WHEEL_RADIUS_M    = 0.04;",
        "new": "constexpr double WHEEL_RADIUS_M    = 0.03;",
        "project": "pi4",
        "test": "motion_test",
    },
]


def _stage(project: str, dst: Path) -> None:
    """只复制构建所需的最小树，保留相对布局。"""
    if project == "407":
        # match_peripherals_tests 编译 User 实现并使用 Board 头文件。
        for folder in ("Core", "tests", "User", "Board"):
            shutil.copytree(ROOT / "407" / folder, dst / "407" / folder)
        (dst / "tools").mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / "tools" / "f407_link.py", dst / "tools" / "f407_link.py")
    else:
        src = ROOT / "pi4" / "motion"
        shutil.copytree(src, dst / "pi4" / "motion",
                        ignore=shutil.ignore_patterns("build", "__pycache__"))


def _build_and_test(project: str, tree: Path, test: str) -> tuple[int, str, str]:
    """返回 (exit, 输出, 阶段)。阶段区分 configure / build / test：
    只有 test 阶段失败才算"测试捕获了变异体"；编译失败不能冒充判据有效。"""
    if project == "407":
        b = tree / "b407"
        cfg = ["cmake", "-S", str(tree / "407" / "tests"), "-B", str(b),
               "-DCMAKE_BUILD_TYPE=Debug"]
    else:
        b = tree / "bpi"
        cfg = ["cmake", "-S", str(tree / "pi4" / "motion"), "-B", str(b),
               "-DCMAKE_BUILD_TYPE=Release"]
    code, out = run(cfg)
    if code != 0:
        return code, out, "configure"
    code, out = run(["cmake", "--build", str(b), "--target", test, "--parallel", "2"])
    if code != 0:
        return code, out, "build"
    code, out = run([str(b / test)], cwd=tree / "pi4" / "motion" if project == "pi4" else tree)
    return code, out, "test"


def _mutant(mut: dict, control: bool = False) -> bool:
    with tempfile.TemporaryDirectory() as td:
        tree = Path(td)
        _stage(mut["project"], tree)
        target = tree / mut["file"]
        if not target.exists():
            return record(False, f"{mut['name']}-stage", f"目标文件缺失 {mut['file']}")

        if not control:
            text = target.read_text(encoding="utf-8")
            hits = text.count(mut["old"])
            # 变异体自检：替换点必须唯一存在，否则"变红"可能是别的原因
            if hits != 1:
                return record(False, f"{mut['name']}-apply",
                              f"替换点命中 {hits} 处，应为 1（变异体已失效）")
            target.write_text(text.replace(mut["old"], mut["new"], 1), encoding="utf-8")

        code, out, stage = _build_and_test(mut["project"], tree, mut["test"])

    if control:
        return record(code == 0 and stage == "test", f"{mut['name']}-control",
                      f"未改代码 {stage} exit={code}（必须跑到 test 且为 0，否则红灯来自环境）")

    if code != 0 and stage != "test":
        # 编译失败也会让 exit 非 0；不能记成"被测试捕获"，否则判据有效性是假的。
        say(out)
        return record(False, f"{mut['name']}-build",
                      f"变异体在 {stage} 阶段失败 exit={code}，需修改变异体本身")

    killed = code != 0
    gap = KNOWN_GAPS.get(mut["name"])
    if killed and gap:
        return record(False, f"{mut['name']}-stale-gap",
                      "该缺口已被测试捕获，请从 known_gaps.json 删除此条，否则缺口被永久豁免")
    if killed:
        return record(True, f"{mut['name']}-killed", f"改错前提后 exit={code}")
    if gap:
        say(f"[WARN] {mut['name']}-known-gap: 改错前提后 exit={code}，测试未覆盖该行为")
        say(f"       原因：{gap['reason']}")
        if gap.get("covered_elsewhere"):
            say(f"       别处覆盖：{gap['covered_elsewhere']}")
        return True
    return record(False, f"{mut['name']}-killed",
                  f"改错前提后 exit={code}（必须非 0；为 0 表示测试没覆盖该行为，"
                  f"若为已知缺口须登记到 tools/audit/known_gaps.json）")


# ---------------------------------------------------------------- main

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--golden", action="store_true")
    ap.add_argument("--list", action="store_true")
    args = ap.parse_args()

    if args.list:
        for m in MUTANTS:
            say(f"{m['name']}: {m['file']} :: {m['old']} -> {m['new']}")
        return 0

    say("=== L1 判据有效性 ===")
    ok = golden_wire()
    if not args.golden:
        first = MUTANTS[0]
        ok &= _mutant(first, control=True)
        for m in MUTANTS:
            ok &= _mutant(m)

    if FAILED:
        say("\n=== 判据无效项 ===")
        for f in FAILED:
            say(f"- {f}")
        return 1
    if KNOWN_GAPS:
        say(f"\n结论：L1 绿。已登记 {len(KNOWN_GAPS)} 个已知缺口（{GAPS_FILE.name}），"
            f"不是本次新回归，但缺口仍在。")
    else:
        say("\n结论：L1 绿。抽样变异均被现有测试捕获。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
