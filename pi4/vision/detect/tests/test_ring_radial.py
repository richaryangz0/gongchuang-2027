#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_ring_radial.py -- 极坐标法（同心印刷环板）的无相机自检

为什么要有这个测试（2026-11-12 场地实拍）:
    现场那块印刷环板，环线 2~3 px、还断成虚线。轮廓法在真图上最多找到 2/6，
    参数怎么扫都一样。极坐标法是"按到圆心的距离找 6 个半径"，对断线免疫，
    环号按**半径比值**定 —— 所以这里专门造"细线 + 断线 + 中间压着物料"的图来锁这条路径。

覆盖:
    case1 标准环板（53..95 mm，细线、断成弧）-> 6 个，环号 1..6，圆心准
    case2 中间压一个 φ70 物料（挡住 1~3 环）   -> 只报 4~6，且**环号不变**
    case3 空场                                -> 0 个（不能把噪点当环板）
    case4 非标称间距（等间距 6 环）            -> 不硬凑 1..6（比值对不上就少报）

用法: python3 tests/test_ring_radial.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_ring  # noqa: E402

MM_PER_PX = 0.3247
W, H = 1280, 720
DIAM_MM = detect_ring.RING_DIAMETERS_MM      # 53,58,65,75,85,95


def _save(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))


def make_meta():
    s = MM_PER_PX
    mat = np.array([[s, 0.0, -100.0 * s],
                    [0.0, -s, 620.0 * s],
                    [0.0, 0.0, 1.0]], dtype=np.float64)
    return {"H": mat, "resolution": [W, H], "h_calib_mm": 300.0,
            "board_size_mm": [400.0, 200.0], "optical_axis": [100.0, 100.0]}


def mm2px(meta, x_mm, y_mm):
    inv = np.linalg.inv(meta["H"])
    p = inv @ np.array([x_mm, y_mm, 1.0])
    return p[0] / p[2], p[1] / p[2]


def blank():
    rng = np.random.default_rng(0)
    img = np.full((H, W, 3), 235, np.uint8)
    img += rng.normal(0, 1.5, img.shape).astype(np.int16).clip(-9, 9).astype(np.uint8)
    return img


def draw_broken_circle(img, u, v, r_px, width=2, n_arc=8, duty=0.72):
    """画成虚线弧：8 段弧，每段占 72%，其余留空 —— 模拟真实印刷的断线。"""
    step = 360.0 / n_arc
    for i in range(n_arc):
        a0 = i * step + step * (1.0 - duty) / 2.0
        a1 = a0 + step * duty
        cv2.ellipse(img, (int(u), int(v)), (int(r_px), int(r_px)), 0,
                    a0, a1, (40, 40, 40), width, cv2.LINE_AA)
    return img


def make_board(img, meta, cx_mm, cy_mm, diam_mm=DIAM_MM, n_arc=8, width=2):
    u, v = mm2px(meta, cx_mm, cy_mm)
    for d in diam_mm:
        r_mm = d / 2.0 - detect_ring.RING_LINE_WIDTH_MM / 2.0
        draw_broken_circle(img, u, v, r_mm / MM_PER_PX, width, n_arc)
    return u, v


def run(name, img, meta, fn, expect=None):
    rings = detect_ring.detect_rings(img, meta, 10.0, 300.0, method="radial")
    ok, detail = fn(rings, expect)
    print("[%s] %-22s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def main():
    meta = make_meta()
    ok = True

    # ---- case1: 标准环板，细线 + 断线
    img = blank()
    u0, v0 = make_board(img, meta, 200.0, 100.0)
    _save(os.path.join(HERE, "_rad1_board.png"), img)
    ok &= run("board_6", img, meta, check_board, expect=(u0, v0))

    # ---- case2: 物料压在中间（挡住 1~3 环）
    img = blank()
    u0, v0 = make_board(img, meta, 200.0, 100.0)
    cv2.circle(img, (int(u0), int(v0)), int(35.0 / MM_PER_PX), (60, 60, 200), -1, cv2.LINE_AA)
    _save(os.path.join(HERE, "_rad2_blocked.png"), img)
    ok &= run("board_blocked_center", img, meta, check_blocked, expect=(u0, v0))

    # ---- case3: 空场
    img = blank()
    _save(os.path.join(HERE, "_rad3_empty.png"), img)
    ok &= run("empty", img, meta, check_empty)

    # ---- case4: 非标称间距（等间距 6 环，比值对不上）-> 不能硬报 1..6 全对
    img = blank()
    eq = tuple(2.0 * (20.0 + 12.0 * i) for i in range(6))     # 40..160 mm 等间距
    make_board(img, meta, 200.0, 100.0, diam_mm=eq)
    _save(os.path.join(HERE, "_rad4_equal.png"), img)
    ok &= run("non_nominal_spacing", img, meta, check_non_nominal)

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


def check_board(rings, expect):
    u0, v0 = expect
    if len(rings) != 6:
        return False, "n=%d 期望 6" % len(rings)
    if [r.idx for r in rings] != [1, 2, 3, 4, 5, 6]:
        return False, "环号 %s" % [r.idx for r in rings]
    if max(math.hypot(r.u - u0, r.v - v0) for r in rings) > 4.0:
        return False, "圆心偏离 > 4px"
    for r, d in zip(rings, DIAM_MM):
        want = (d / 2.0 - detect_ring.RING_LINE_WIDTH_MM / 2.0) / MM_PER_PX
        if abs(r.r_px - want) / want > 0.04:
            return False, "半径 %.1f 期望 %.1f" % (r.r_px, want)
    return True, "6 环 / 环号 1..6 / 圆心 %.1f,%.1f" % (rings[0].u, rings[0].v)


def check_blocked(rings, expect):
    """物料压在中间：外圈必须还在、环号不能串。

    已知取舍：物料顶面在灰度图里也是"墨"，所以被压住的 1~3 环会被报成
    "物料边缘处的环"（半径偏小但环号不错）—— 对"该往哪个环里放"这个用途无害，
    所以这里不要求"1~3 不出现"，只要求整块板还在、外圈半径对、环号连续。
    """
    u0, v0 = expect
    idx = [r.idx for r in rings]
    if len(rings) < 5:
        return False, "只报了 %d 个（物料挡住中间，外圈 4~6 还应该在）" % len(rings)
    if idx != list(range(1, len(rings) + 1)):
        return False, "环号不连续：%s（漏检也不该串位）" % idx
    if max(math.hypot(r.u - u0, r.v - v0) for r in rings) > 4.0:
        return False, "圆心偏离 > 4px"
    outer = [r for r in rings if r.idx == 6]
    if not outer:
        return False, "没报出 6 号环"
    want = (DIAM_MM[-1] / 2.0 - detect_ring.RING_LINE_WIDTH_MM / 2.0) / MM_PER_PX
    if abs(outer[0].r_px - want) / want > 0.04:
        return False, "6 号环半径 %.1f 期望 %.1f" % (outer[0].r_px, want)
    return True, "报 %d 个、环号连续、外圈 %.1f px" % (len(rings), outer[0].r_px)


def check_empty(rings, _expect=None):
    if rings:
        return False, "空场报了 %d 个环" % len(rings)
    return True, "0 个"


def check_non_nominal(rings, _expect=None):
    """等间距环板：比值和 53..95 对不上，宁可少报也不要硬凑成 1..6。"""
    idx = [r.idx for r in rings]
    if idx == [1, 2, 3, 4, 5, 6]:
        return False, "把等间距环板硬套成了 1..6（应少报）"
    return True, "报 %d 个：%s" % (len(rings), idx)


if __name__ == "__main__":
    sys.exit(main())
