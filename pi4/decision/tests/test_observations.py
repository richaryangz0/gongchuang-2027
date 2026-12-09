#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_observations.py -- 视觉观测行解析单测（纯逻辑）

跑法: python3 tests/test_observations.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import observations as obs

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def test_parse_each_kind():
    k, t, f = obs.parse_obs_line("block 1.234 4 210.0 -15.5 0.88")
    check("block 解析", k == "block" and t == 1.234
          and f == {"color": 4, "dx": 210.0, "dy": -15.5, "conf": 0.88}, f)

    k, t, f = obs.parse_obs_line("qr 2.0 452+321+254+312")
    check("qr 解析", k == "qr" and f == {"text": "452+321+254+312"})

    k, t, f = obs.parse_obs_line("ring 3.0 c 2 100.0 20.0 0.80")
    check("ring 解析", k == "ring" and f["station"] == "c" and f["idx"] == 2)

    k, t, f = obs.parse_obs_line("grasp 4.0 1.0 2.0 3.0 4.0 5.0 0.9")
    check("grasp 解析", k == "grasp" and f["z_mm"] == 3.0 and f["du_px"] == 4.0)

    k, t, f = obs.parse_obs_line("lost 5.0 ring")
    check("lost 解析", k == "lost" and f == {"what": "ring"})

    k, t, f = obs.parse_obs_line("turntable 6.0 1 cw 0.9")
    check("turntable 解析（PR#38 格式）", k == "turntable" and t == 6.0
          and f == {"rot": 1, "dir": "cw", "conf": 0.9}, f)

    check("rot=1+dir=na 拒收", obs.parse_obs_line("turntable 6.0 1 na 0.9")
          == (None, None, None))
    check("rot=2 拒收", obs.parse_obs_line("turntable 6.0 2 cw 0.9")
          == (None, None, None))


def test_bad_lines():
    check("空行", obs.parse_obs_line("") == (None, None, None))
    check("未知类型", obs.parse_obs_line("foo 1.0 2.0") == (None, None, None))
    check("字段数不足", obs.parse_obs_line("block 1.0 4 210.0") == (None, None, None))
    check("字段数过多", obs.parse_obs_line("block 1.0 4 210.0 1.0 0.5 9.9")
          == (None, None, None))
    check("非数字", obs.parse_obs_line("block 1.0 x 210.0 1.0 0.5")
          == (None, None, None))
    check("conf 越界", obs.parse_obs_line("block 1.0 4 210.0 1.0 1.5")
          == (None, None, None))
    check("t 为负", obs.parse_obs_line("block -1.0 4 210.0 1.0 0.5")
          == (None, None, None))


def test_multi_line():
    text = "block 1.0 4 1.0 1.0 0.5\nbad line\nqr 2.0 abc\n"
    rows = obs.parse_obs_lines(text)
    check("跳过坏行", len(rows) == 2 and rows[0][0] == "block" and rows[1][0] == "qr")


def main():
    test_parse_each_kind()
    test_bad_lines()
    test_multi_line()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
