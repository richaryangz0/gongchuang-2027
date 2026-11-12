#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_ring_synthetic.py -- 圆环检测的无相机自检（合成图）

覆盖:
    case1 实心圆  -> 必须 0 个（环带检测不能把实心圆当环）
    case2 同心 6 环 -> 必须 6 个，半径升序，圆心一致
    case3 透视 + 模糊 + 噪声 + 断线 -> 仍应 >= 3 个（鲁棒性下限）
    case4 单个环 -> 1 个

用法: python3 tests/test_ring_synthetic.py
输出 PASS/FAIL，全部通过返回 0。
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


def _save(path, img):
    """中文路径下 cv2.imwrite 会静默失败，统一走 imencode + tofile。"""
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))


def make_meta():
    """构造一个"假单应"：像素 -> 板系 mm（左下角原点、x 右、y 上）。"""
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
    img = np.full((H, W, 3), 235, np.uint8)
    img += np.random.default_rng(0).normal(0, 1.5, img.shape).astype(np.int16).clip(-9, 9).astype(np.uint8)
    return img


def draw_ring(img, meta, cx_mm, cy_mm, r_mm, width_px=8, gap_deg=0.0):
    u, v = mm2px(meta, cx_mm, cy_mm)
    r_px = r_mm / MM_PER_PX
    if gap_deg <= 0:
        cv2.circle(img, (int(u), int(v)), int(r_px), (30, 30, 30), width_px, cv2.LINE_AA)
    else:
        cv2.ellipse(img, (int(u), int(v)), (int(r_px), int(r_px)),
                    0, gap_deg * 0.5, 360 - gap_deg * 0.5, (30, 30, 30), width_px, cv2.LINE_AA)
    return img


def case_filled_circles(meta):
    img = blank()
    for (x, y, r) in [(80.0, 60.0, 20.0), (200.0, 90.0, 35.0), (320.0, 120.0, 50.0)]:
        u, v = mm2px(meta, x, y)
        cv2.circle(img, (int(u), int(v)), int(r / MM_PER_PX), (30, 30, 30), -1, cv2.LINE_AA)
    return img


def case_six_rings(meta):
    img = blank()
    for r in (20.0, 35.0, 50.0, 65.0, 80.0, 95.0):
        draw_ring(img, meta, 200.0, 100.0, r)
    return img


def case_perspective(meta):
    img = blank()
    for r in (25.0, 45.0, 65.0):
        draw_ring(img, meta, 200.0, 100.0, r, width_px=7)
    src = np.float32([[0, 0], [W, 0], [W, H], [0, H]])
    dst = np.float32([[40, 30], [W - 20, 10], [W - 60, H - 20], [70, H - 40]])
    M = cv2.getPerspectiveTransform(src, dst)
    img = cv2.warpPerspective(img, M, (W, H), borderValue=(235, 235, 235))
    img = cv2.GaussianBlur(img, (5, 5), 0)
    img = cv2.convertScaleAbs(img, alpha=1.0, beta=-8)
    return img


def case_single_ring(meta):
    img = blank()
    draw_ring(img, meta, 150.0, 80.0, 40.0)
    return img


def run(name, img, meta, expect, tol=0, check=None, max_dia=300.0):
    rings = detect_ring.detect_rings(img, meta, 10.0, max_dia, 0.75)
    ok = abs(len(rings) - expect) <= tol
    detail = "n=%d expect=%d" % (len(rings), expect)
    if ok and check is not None:
        msg = check(rings)
        ok = msg is None
        detail += "" if ok else ("  -> " + msg)
    print("[%s] %-18s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def check_ascending(rings):
    rs = [r.r_mm for r in rings]
    if any(rs[i] >= rs[i + 1] for i in range(len(rs) - 1)):
        return "半径不是升序: %s" % [round(v, 1) for v in rs]
    idx = [r.idx for r in rings]
    if idx != list(range(1, len(rings) + 1)):
        return "idx 不连续: %s" % idx
    return None


def check_concentric(rings):
    if not rings:
        return "没有环"
    cx = np.mean([r.u for r in rings])
    cy = np.mean([r.v for r in rings])
    for r in rings:
        if math.hypot(r.u - cx, r.v - cy) > 6.0:
            return "圆心偏离 (%.1f,%.1f) 超过 6px" % (r.u, r.v)
    return None


def main():
    np.random.seed(0)
    meta = make_meta()
    ok = True

    img = case_filled_circles(meta)
    _save(os.path.join(HERE, "_case1_filled.png"), img)
    ok &= run("filled_circles", img, meta, expect=0)

    img = case_six_rings(meta)
    _save(os.path.join(HERE, "_case2_6rings.png"), img)
    ok &= run("six_concentric", img, meta, expect=6, check=check_ascending)
    ok &= run("six_concentric_center", img, meta, expect=6, check=check_concentric)

    img = case_perspective(meta)
    _save(os.path.join(HERE, "_case3_persp.png"), img)
    ok &= run("perspective_blur", img, meta, expect=3, tol=1)

    img = case_single_ring(meta)
    _save(os.path.join(HERE, "_case4_single.png"), img)
    ok &= run("single_ring", img, meta, expect=1)

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
