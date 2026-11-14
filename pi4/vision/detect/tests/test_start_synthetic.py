#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_start_synthetic.py -- 黄白起点地标的合成测试（不需要相机）

合成图直接在 HSV 里画，再转 BGR，避免来回转换丢精度：
    灰底 (0,0,128)           —— 低饱和但不够亮，不算白
    黄条 (28,200,200)
    白条 (0,30,230)          —— 低饱和 + 高亮
判据：
    * 黄白相邻成对 -> 得到 zone/side，zone 由 split_ratio 与 zone_left/right 映射
    * 只有白 / 只有黄 / 两者隔很远 / 面积太小 -> 必须返回 None
    * ZoneVoter：n/k 投票能锁存，且换区需要重新攒够票

用法: python3 tests/test_start_synthetic.py
输出 PASS/FAIL，全过返回 0。
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_start  # noqa: E402

FAILS = []
GRAY = (0, 0, 128)
YELLOW = (28, 200, 200)
WHITE = (0, 30, 230)


def check(name, cond, detail=""):
    print("[%s] %-30s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)
    return cond


def blank(w=640, h=480):
    hsv = np.zeros((h, w, 3), np.uint8)
    hsv[:, :] = GRAY
    return hsv


def paint(hsv, x0, y0, x1, y1, color):
    hsv[y0:y1, x0:x1] = color


def to_bgr(hsv):
    return cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)


def pair(side="left", gap=2):
    """左/右各画一对相邻的黄+白条；返回 BGR 图。"""
    hsv = blank()
    if side == "left":
        yx0, yx1 = 40, 120
        wx0, wx1 = yx1 + gap, 200
    else:
        wx0, wx1 = 440, 520
        yx0, yx1 = wx1 + gap, 600
    paint(hsv, yx0, 200, yx1, 260, YELLOW)
    paint(hsv, wx0, 200, wx1, 260, WHITE)
    return to_bgr(hsv)


def main():
    cfg = detect_start.load_cfg()      # 用仓库里的 config/start_zone.yaml

    left = detect_start.detect_start(pair("left"), cfg)
    check("left_pair_found", left is not None)
    if left:
        check("left_pair_zone", left.zone == cfg["zone_left"], "zone=%d" % left.zone)
        check("left_pair_side", left.side == "left", left.side)
        check("left_pair_conf", 0.0 < left.conf <= 1.0, "%.2f" % left.conf)

    right = detect_start.detect_start(pair("right"), cfg)
    check("right_pair_found", right is not None)
    if right:
        check("right_pair_zone", right.zone == cfg["zone_right"], "zone=%d" % right.zone)
        check("right_pair_side", right.side == "right", right.side)

    # 只有白：不能当地标
    hsv = blank()
    paint(hsv, 40, 200, 200, 260, WHITE)
    check("white_only_rejected", detect_start.detect_start(to_bgr(hsv), cfg) is None)

    # 只有黄：不能当地标
    hsv = blank()
    paint(hsv, 40, 200, 200, 260, YELLOW)
    check("yellow_only_rejected", detect_start.detect_start(to_bgr(hsv), cfg) is None)

    # 黄白隔太远（不相邻）：不能拼成一个地标
    hsv = blank()
    paint(hsv, 40, 200, 120, 260, YELLOW)
    paint(hsv, 480, 200, 560, 260, WHITE)
    check("far_apart_rejected", detect_start.detect_start(to_bgr(hsv), cfg) is None)

    # 面积太小
    hsv = blank()
    paint(hsv, 40, 200, 52, 212, YELLOW)
    paint(hsv, 52, 200, 64, 212, WHITE)
    check("too_small_rejected", detect_start.detect_start(to_bgr(hsv), cfg) is None)

    # 阈值可改：把黄的范围挪走后原来的黄条不再命中
    cfg2 = detect_start.load_cfg()
    cfg2["yellow"]["h0"], cfg2["yellow"]["h1"] = 90, 110      # 只认蓝紫
    check("cfg_threshold_respected", detect_start.detect_start(pair("left"), cfg2) is None)

    # zone 映射可配
    cfg3 = detect_start.load_cfg()
    cfg3["zone_left"], cfg3["zone_right"] = 2, 1
    m3 = detect_start.detect_start(pair("left"), cfg3)
    check("zone_mapping_configurable", m3 is not None and m3.zone == 2,
          "zone=%r" % (m3.zone if m3 else None))

    # 投票锁存
    voter = detect_start.ZoneVoter(cfg["vote_n"], cfg["vote_k"])
    for _ in range(cfg["vote_k"]):
        got = voter.push("left")
    check("voter_latches_left", got == "left", repr(got))
    got = voter.push("right")
    check("voter_keeps_previous", got == "left", repr(got))
    for _ in range(cfg["vote_k"]):
        got = voter.push("right")
    check("voter_switches_when_consistent", got == "right", repr(got))
    voter.reset()
    voter.push("left")
    check("voter_needs_k", voter.push(None) is None, "单帧不该锁存")

    print("\n=== %s ===" % ("全部通过" if not FAILS else "有失败项: %s" % FAILS))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
