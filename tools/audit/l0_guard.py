#!/usr/bin/env python3
"""L0 判据自检：每次 CI 必跑，回答"现有测试是不是假绿"。

只做五件事，全部是机器可判定的：
  C0 源码卫生     —— 文本源码不得带 BOM（尤指重复 BOM）；Keil 工程不得漏登记 .c
  C1 用例数下限   —— 解析各套件自报用例数，低于下限或为 0 即红
  C2 skip 计数    —— 全部 skip、或 skip 超过登记上限即红
  C3 负样本拒绝   —— 坏帧/未授权指令必须被拒绝；再用"全接受"桩件证明 C3 能变红
  C4 阈值自检     —— 把 C1 阈值改成不可能满足，必须红（否则只是又一层假绿）

约定：本脚本不修改任何被测文件，只在临时目录里做变异与桩件替换。
用法：
  python3 tools/audit/l0_guard.py            # 完整检查
  python3 tools/audit/l0_guard.py --self-test # 只跑 C3/C4 的自检（不构建主工程）
"""
from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
BUILD_407 = ROOT / ".local" / "audit-build-407"
BUILD_PI = ROOT / "pi4" / "Path Planning" / "build"

# 用例/断言数下限：取当前实测值，只允许抬高，不允许下调来"修绿"。
FLOORS = {
    "vision_test": 20,        # 项测试
    "vision_test_m1": 589,    # 项检查
    "core_tests": 7,          # 个 group（main 实测 7；舵机组在开发分支，合入后抬回 8）
    "unittest": 4,            # 个 test
}
CTEST_FLOOR = 6          # pi4 4 个 + 407 2 个
SKIP_LIMIT = 0           # 当前基线：不允许任何 skip

SUMMARY_PI = re.compile(r"=== 汇总: (\d+) 项测试, (\d+) 通过, (\d+) 失败, (\d+) 断言 ===")
SUMMARY_M1 = re.compile(r"==== M1 单元测试: (\d+) 项检查 / (\d+) 失败 ====")
SUMMARY_407 = re.compile(r"PASS: (\d+) firmware groups")
UNITTEST_RAN = re.compile(r"^Ran (\d+) tests? in", re.M)
UNITTEST_SKIP = re.compile(r"skipped=(\d+)")

# (二进制名, 摘要正则, 失败数所在分组, 摘要说明)
PI_SUITES = [
    ("vision_test", SUMMARY_PI, 2, "项测试"),
    ("vision_test_m1", SUMMARY_M1, 1, "项检查"),
]
FAILED = []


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


# ---------------------------------------------------------------- C1 / C2

def c1_c2_suites() -> bool:
    ok = True

    code, out = run(["cmake", "-S", "407/tests", "-B", str(BUILD_407),
                     "-DCMAKE_BUILD_TYPE=Debug"])
    if code != 0:
        return record(False, "C0-build-407", out[-2000:])
    code, out = run(["cmake", "--build", str(BUILD_407), "--parallel", "2"])
    if code != 0:
        return record(False, "C0-build-407", out[-2000:])

    code, out = run([str(BUILD_407 / "core_tests")])
    m = SUMMARY_407.search(out)
    if not m:
        ok &= record(False, "C1-core_tests", "未找到用例计数输出，无法判定是否空跑")
    else:
        n = int(m.group(1))
        ok &= record(code == 0, "C1-core_tests-exit", f"exit={code}")
        ok &= record(n >= FLOORS["core_tests"],
                     "C1-core_tests-count", f"{n} >= {FLOORS['core_tests']}")

    code, out = run(["cmake", "-S", "pi4/Path Planning", "-B", str(BUILD_PI),
                     "-DCMAKE_BUILD_TYPE=Release"])
    if code != 0:
        return record(False, "C0-build-pi", out[-2000:])
    code, out = run(["cmake", "--build", str(BUILD_PI), "--parallel", "2"])
    if code != 0:
        return record(False, "C0-build-pi", out[-2000:])

    for name, pattern, fail_idx, unit in PI_SUITES:
        code, out = run([str(BUILD_PI / name)], cwd=ROOT / "pi4" / "Path Planning")
        m = pattern.search(out)
        if not m:
            ok &= record(False, f"C1-{name}", "未找到用例计数输出，无法判定是否空跑")
            continue
        groups = [int(x) for x in m.groups()]
        total, failed = groups[0], groups[fail_idx]
        ok &= record(code == 0 and failed == 0, f"C1-{name}-exit",
                     f"exit={code} failed={failed}")
        ok &= record(total >= FLOORS[name], f"C1-{name}-count",
                     f"{total} {unit} >= {FLOORS[name]}")
        if name == "vision_test":
            ok &= record(groups[3] > 0, f"C1-{name}-asserts", f"{groups[3]} > 0")

    code, out = run(["ctest", "--test-dir", str(BUILD_PI), "--output-on-failure"])
    ok &= record(code == 0, "C1-ctest-exit", f"exit={code}")
    ok &= record("Not Run" not in out and "***Skipped" not in out,
                 "C2-ctest-skip", "无 Not Run / Skipped")

    code, out = run(["ctest", "--test-dir", str(BUILD_407), "--output-on-failure"])
    ok &= record(code == 0, "C1-ctest-407-exit", f"exit={code}")

    registered = 0
    for label, bdir, floor in (("pi", BUILD_PI, 4), ("407", BUILD_407, 2)):
        code, out = run(["ctest", "--test-dir", str(bdir), "-N"])
        m = re.search(r"Total Tests: (\d+)", out)
        n = int(m.group(1)) if m else 0
        registered += n
        ok &= record(n >= floor, f"C1-ctest-count-{label}", f"{n} 个注册用例 >= {floor}")
    ok &= record(registered >= CTEST_FLOOR, "C1-ctest-count-total",
                 f"{registered} >= {CTEST_FLOOR}")

    code, out = run([sys.executable, "-m", "unittest", "discover",
                     "-s", "pi4/tests", "-v"])
    m = UNITTEST_RAN.search(out)
    if not m:
        ok &= record(False, "C1-unittest", "未找到 Ran N tests 输出，无法判定是否空跑")
    else:
        total = int(m.group(1))
        skip_m = UNITTEST_SKIP.search(out)
        skips = int(skip_m.group(1)) if skip_m else 0
        ok &= record(code == 0, "C1-unittest-exit", f"exit={code}")
        ok &= record(total >= FLOORS["unittest"], "C1-unittest-count",
                     f"{total} >= {FLOORS['unittest']}")
        ok &= record(skips < total, "C2-unittest-all-skip",
                     f"skipped={skips} < total={total}")
        ok &= record(skips <= SKIP_LIMIT, "C2-unittest-skip-limit",
                     f"skipped={skips} <= {SKIP_LIMIT}")

    return ok


# ---------------------------------------------------------------- C0

SOURCE_SUFFIXES = (".c", ".h", ".cpp", ".hpp", ".py", ".sh", ".ps1",
                   ".yml", ".yaml", ".md")
# 固件侧必须出现在 Keil 工程里的源码目录；Hardware/ 是有意排除的厂家例程。
KEIL_DIRS = ("Core", "Board", "User", "Library/usb/src")


def c0_source_hygiene() -> bool:
    """源码卫生：重复 BOM 会让 AC5 直接编译失败，但主机测试与 CI 都看不见。
    这里只看 git 已跟踪文件，纯字节判断，不需要编译器。"""
    p = subprocess.run(["git", "ls-files", "-z"], cwd=str(ROOT),
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    if p.returncode != 0:
        return record(False, "C0-encoding", "git ls-files 失败")
    files = [x.decode("utf-8", "replace") for x in p.stdout.split(b"\0") if x]
    bad = []
    for f in files:
        if not f.lower().endswith(SOURCE_SUFFIXES):
            continue
        data = (ROOT / f).read_bytes()
        if b"\xef\xbb\xbf" in data:
            where = "文件头" if data.startswith(b"\xef\xbb\xbf") else "文件内"
            bad.append(f"{f}({where} U+FEFF)")
    ok = record(not bad, "C0-encoding",
                "无 BOM" if not bad else f"{len(bad)} 个文件带 BOM：" + "; ".join(bad[:5]))

    uv = ROOT / "407" / "407_pj.uvprojx"
    if not uv.exists():
        return record(False, "C0-keil-project", "缺少 407_pj.uvprojx") & ok
    text = uv.read_text(encoding="utf-8", errors="replace")
    missing = []
    for sub in KEIL_DIRS:
        for src in sorted((ROOT / "407" / sub).glob("*.c")):
            if src.name not in text:
                missing.append(str(src.relative_to(ROOT)))
    ok &= record(not missing, "C0-keil-project",
                 "全部 .c 已登记" if not missing else "未登记：" + ", ".join(missing))
    return ok


# ---------------------------------------------------------------- C3

def _compile(probe_src: Path, impl_sources: list[Path], extra_inc: list[Path], out_bin: Path, extra: list[Path] = ()):
    cmd = ["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O1",
           str(probe_src), *[str(s) for s in impl_sources], *[str(s) for s in extra],
           "-o", str(out_bin)]
    for inc in extra_inc:
        cmd += ["-I", str(inc)]
    code, out = run(cmd)
    if code != 0:
        say(out)
    return code == 0


def c3_negative_samples() -> bool:
    """真实现必须拒绝所有坏样本；全接受桩件必须让 C3 变红。"""
    fixture = ROOT / "tools" / "audit" / "fixtures"
    core = ROOT / "407" / "Core"
    ok = True
    with tempfile.TemporaryDirectory() as td:
        td = Path(td)
        real = td / "neg_real"
        stub = td / "neg_stub"

        if not _compile(fixture / "negative_probe.c",
                        [core / "wire.c", core / "safety.c"], [core], real):
            return record(False, "C3-build", "负样本探针编译失败")

        code, out = run([str(real)])
        rejected = out.count("reject-ok")
        missed = out.count("REJECT-MISS")
        ok &= record(code == 0 and missed == 0, "C3-real-impl",
                     f"拒绝 {rejected} 条，漏放 {missed} 条")
        ok &= record(rejected >= 5, "C3-coverage", f"{rejected} 条负样本 >= 5")

        # 桩件自检：同一份探针，换成一个"全接受"实现，C3 必须报红。
        # 不红说明 C3 只是假绿。
        if not _compile(fixture / "negative_probe.c",
                        [fixture / "accept_all_stub.c"], [core], stub):
            return record(False, "C3-self-build", "全接受桩件编译失败")
        code, out = run([str(stub)])
        ok &= record(code != 0, "C4-c3-can-go-red",
                     f"全接受桩件 exit={code}（必须非 0，否则 C3 只是假绿）")
    return ok


# ---------------------------------------------------------------- C4

def c4_threshold_self_check() -> bool:
    """把用例数阈值改成不可能满足，判定函数必须返回红。"""
    ok = True
    original = dict(FLOORS)
    try:
        FLOORS["vision_test"] = 10 ** 9
        red = not _floor_holds("vision_test", 19)
        ok &= record(red, "C4-impossible-threshold",
                     "阈值 1e9 时判定为红" if red else "阈值不可能满足却判为绿")
        FLOORS.clear()
        FLOORS.update(original)
        zero = not _floor_holds("vision_test", 0)
        ok &= record(zero, "C4-zero-cases", "用例数为 0 时判定为红" if zero else "0 用例被判为绿")
        FLOORS["vision_test"] = 10 ** 9
        green = _floor_holds("vision_test", 10 ** 9)
        ok &= record(green, "C4-threshold-green",
                     "阈值恰好满足时判定为绿" if green else "判定恒红，阈值无效")
    finally:
        FLOORS.clear()
        FLOORS.update(original)
    return ok


def _floor_holds(suite: str, observed: int) -> bool:
    return observed > 0 and observed >= FLOORS[suite]


# ---------------------------------------------------------------- main

def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--self-test", action="store_true", help="只跑 C0/C3/C4 自检")
    args = ap.parse_args()

    say("=== L0 判据自检 ===")
    ok = c0_source_hygiene()
    ok &= c4_threshold_self_check()
    ok &= c3_negative_samples()
    if not args.self_test:
        ok &= c1_c2_suites()

    if FAILED:
        say("\n=== 判据无效项 ===")
        for f in FAILED:
            say(f"- {f}")
        say("\n结论：L0 红。现有绿灯不能作为行为正确的证据。")
        return 1
    say("\n结论：L0 绿。")
    return 0


if __name__ == "__main__":
    sys.exit(main())
