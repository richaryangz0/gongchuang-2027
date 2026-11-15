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

def golden_servo() -> bool:
    """资料公式：PWM = (角度/180)*1000 + 250，输入按 [0,180] 截断，0 表示脱力。"""
    core = ROOT / "407" / "Core"
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        exe = td / "golden_servo"
        code, out = run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O1",
                         str(FIXTURES / "golden_servo.c"), str(core / "servo.c"),
                         "-I", str(core), "-o", str(exe)])
        if code != 0:
            say(out)
            return record(False, "G-servo-build", "金标准靶编译失败")
        code, out = run([str(exe)])
        if code != 0:
            return record(False, "G-servo-run", f"exit={code}")

    # 独立手算：只依据资料公式，不看实现
    expected = {}
    for a in (0, 1, 45, 90, 180):
        v = 250 + (a * 1000) // 180
        expected[a] = min(max(v, 250), 1250)
    expected_off = 0  # 资料：比较值 0 = 持续低电平 = 脱力

    got = {}
    off = None
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] == "off":
            off = int(parts[1])
        elif len(parts) == 2:
            got[int(parts[0])] = int(parts[1])

    ok = True
    for a, want in expected.items():
        have = got.get(a)
        ok &= record(have == want, f"G-servo-{a}deg", f"实测={have} 手算={want}")
    ok &= record(off == expected_off, "G-servo-off", f"实测={off} 手算={expected_off}")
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
        "file": "pi4/Path Planning/include/vision/config.h",
        "old": "constexpr double WHEEL_RADIUS_M    = 0.03;",
        "new": "constexpr double WHEEL_RADIUS_M    = 0.04;",
        "project": "pi4",
        "test": "vision_test",
    },
]


def _stage(project: str, dst: Path) -> None:
    """只复制构建所需的最小树，保留相对布局。"""
    if project == "407":
        shutil.copytree(ROOT / "407" / "Core", dst / "407" / "Core")
        shutil.copytree(ROOT / "407" / "tests", dst / "407" / "tests")
        (dst / "tools").mkdir(parents=True, exist_ok=True)
        shutil.copy2(ROOT / "tools" / "f407_link.py", dst / "tools" / "f407_link.py")
    else:
        src = ROOT / "pi4" / "Path Planning"
        shutil.copytree(src, dst / "pi4" / "Path Planning",
                        ignore=shutil.ignore_patterns("build", "__pycache__"))


def _build_and_test(project: str, tree: Path, test: str) -> tuple[int, str]:
    if project == "407":
        b = tree / "b407"
        cfg = ["cmake", "-S", str(tree / "407" / "tests"), "-B", str(b),
               "-DCMAKE_BUILD_TYPE=Debug"]
    else:
        b = tree / "bpi"
        cfg = ["cmake", "-S", str(tree / "pi4" / "Path Planning"), "-B", str(b),
               "-DCMAKE_BUILD_TYPE=Release"]
    code, out = run(cfg)
    if code != 0:
        return code, out
    code, out = run(["cmake", "--build", str(b), "--target", test, "--parallel", "2"])
    if code != 0:
        return code, out
    return run([str(b / test)], cwd=tree / "pi4" / "Path Planning" if project == "pi4" else tree)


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

        code, out = _build_and_test(mut["project"], tree, mut["test"])

    if control:
        return record(code == 0, f"{mut['name']}-control",
                      f"未改代码 exit={code}（必须为 0，否则红灯来自环境）")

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
    ok = golden_servo()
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
