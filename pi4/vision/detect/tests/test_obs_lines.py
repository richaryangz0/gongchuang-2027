#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_obs_lines.py -- 观测行格式的跨语言锁定（Python 侧）

读 tests/fixtures/obs_lines.txt（C++ 侧 test_obs_fixture.cpp 读同一份）：
    * 每条 VALID 必须能被 obs_client 的 fmt_* 逐字节重现 -> 格式化不许漂
    * 每条 BAD 都不该被 fmt_* 重现 -> 坏行清单和格式化器的输入域一致
    * fixture 里必须存在 ring idx=6（2026-11-05 把 idx 放宽到 1..6 的证据）

用法: python3 tests/test_obs_lines.py
输出 PASS/FAIL，全过返回 0。
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import obs_client  # noqa: E402


def _find_fixture():
    """找 obs_lines.txt。搬到 pi4（vision_py/）后，向量在 <repo>/tests/fixtures/，
    这里多给几个候选路径，搬仓库不用改测试。"""
    cands = [
        os.path.join(HERE, "fixtures", "obs_lines.txt"),          # vision/tests/fixtures
        os.path.join(ROOT, "tests", "fixtures", "obs_lines.txt"),  # <repo>/tests/fixtures
        os.path.join(os.path.dirname(ROOT), "tests", "fixtures", "obs_lines.txt"),
    ]
    for p in cands:
        if os.path.exists(p):
            return p
    raise SystemExit("找不到 obs_lines.txt，找过: %s" % cands)


FIXTURE = _find_fixture()


def load_fixture(path=FIXTURE):
    """返回 (valid_lines, bad_lines)，去掉注释与空行。"""
    valid, bad = [], []
    with open(path, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.rstrip("\n")
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            if line.startswith("VALID|"):
                valid.append(line[len("VALID|"):])
            elif line.startswith("BAD|"):
                bad.append(line[len("BAD|"):])
            else:
                raise SystemExit("fixture 行格式不对（必须以 VALID| / BAD| 开头）: %r" % line)
    return valid, bad


def reformat(line):
    """用 obs_client.fmt_* 重新格式化；字段不够/kind 未知返回 None。"""
    tok = line.split()
    if not tok:
        return None
    kind, r = tok[0], tok[1:]
    try:
        if kind == "disk" and len(r) == 4:
            return obs_client.fmt_disk(float(r[0]), float(r[1]), float(r[2]), float(r[3]))
        if kind == "block" and len(r) == 5:
            return obs_client.fmt_block(float(r[0]), int(r[1]), float(r[2]),
                                        float(r[3]), float(r[4]))
        if kind == "ring" and len(r) == 6:
            return obs_client.fmt_ring(float(r[0]), r[1], int(r[2]), float(r[3]),
                                       float(r[4]), float(r[5]))
        if kind == "landmark" and len(r) == 5:
            return obs_client.fmt_landmark(float(r[0]), int(r[1]), float(r[2]),
                                           float(r[3]), float(r[4]))
        if kind == "qr" and len(r) >= 2:
            return obs_client.fmt_qr(float(r[0]), " ".join(r[1:]))
        if kind == "lost" and len(r) == 2:
            return obs_client.fmt_lost(float(r[0]), r[1])
        if kind == "grasp" and len(r) == 7:
            return obs_client.fmt_grasp(float(r[0]), float(r[1]), float(r[2]),
                                        float(r[3]), float(r[4]), float(r[5]),
                                        float(r[6]))
        if kind == "turntable" and len(r) == 4:
            return obs_client.fmt_turntable(float(r[0]), int(r[1]), r[2], float(r[3]))
    except (TypeError, ValueError):
        return None
    return None


def check(name, cond, detail=""):
    print("[%s] %-26s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def main():
    valid, bad = load_fixture()
    ok = True

    ok &= check("fixture_nonempty", len(valid) >= 8 and len(bad) >= 10,
                "valid=%d bad=%d" % (len(valid), len(bad)))

    # 1) 每条 VALID 必须逐字节重现
    drift = []
    for v in valid:
        got = reformat(v)
        if got != v:
            drift.append((v, got))
    ok &= check("valid_roundtrip", not drift,
                "%d 条一致" % len(valid) if not drift else "漂了: %r" % (drift[:3],))

    # 2) BAD 行不该被当成合法行重现（要么 None，要么与原文不同）
    leaked = [b for b in bad if reformat(b) == b]
    ok &= check("bad_not_reproduced", not leaked, "泄漏: %r" % (leaked[:3],) if leaked else "")

    # 3) 八类都要有样例行
    kinds = {v.split()[0] for v in valid if v.split()}
    want = {"disk", "block", "ring", "landmark", "qr", "lost", "grasp", "turntable"}
    ok &= check("all_kinds_covered", want <= kinds,
                "缺: %s" % sorted(want - kinds) if not want <= kinds else "8/8")

    # 3b) turntable 的三个方向枚举都要有行（cw/ccw/na 各一条，格式才不会退化成二元）
    turns = {v.split()[3] for v in valid if v.startswith("turntable ") and len(v.split()) == 5}
    ok &= check("turntable_dirs_covered", {"cw", "ccw", "na"} <= turns,
                "缺: %s" % sorted({"cw", "ccw", "na"} - turns))

    # 4) ring idx=6 必须在（协议放宽的证据；若回退到 1..3，这条和 obs.h 一起改）
    ring6 = [v for v in valid if v.startswith("ring ") and v.split()[3] == "6"]
    ok &= check("ring_idx6_present", bool(ring6), ring6[0] if ring6 else "缺 ring ... 6")

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
