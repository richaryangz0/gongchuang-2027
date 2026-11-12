#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_block_synthetic.py -- 六色物块检测的无相机自检（合成图）

事实（2026-11-01 按原始文档纠正）:
    比赛物块是**圆柱形木块，俯视是圆**（technical-route:15 "圆形木块"、
    :66 "圆度 4πA/P²>0.85（俯视圆柱=圆）"、important-notes:11 "俯视圆柱旋转对称"）。
    "倒三角 ▽" 指的是**三块在转盘上的摆位**（important-notes:32、competition-map:41），
    不是物块形状。所以默认 shape="round"，另留 triangle 模式给三角物料。

覆盖:
    case1 六色圆块      -> 6 个，颜色 1..6 各一次，圆心误差 < 3 mm
    case2 三角          -> round 模式下 0 个（形状闸门拦住）
    case3 空板          -> 0 个
    case4 蓝 + 浅蓝相邻  -> 2 个，编号 3 与 6
    case5 方形按键      -> 0 个（键盘误检回归）
    case6 三角模式       -> 3 个（shape="triangle" 时才收三角）

用法: python3 tests/test_block_synthetic.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_block  # noqa: E402

MM_PER_PX = 0.3247
W, H = 1280, 720
BGR = {1: (40, 40, 220), 2: (40, 220, 230), 3: (220, 60, 40),
       4: (50, 180, 60), 5: (25, 25, 25), 6: (235, 215, 170)}

CIRC = 0.85
TRI = 0.72


def make_meta():
    s = MM_PER_PX
    return {"H": np.array([[s, 0.0, -100.0 * s],
                           [0.0, -s, 620.0 * s],
                           [0.0, 0.0, 1.0]], np.float64),
            "resolution": [W, H], "h_calib_mm": 300.0,
            "board_size_mm": [400.0, 200.0], "optical_axis": [100.0, 100.0]}


def mm2px(meta, x_mm, y_mm):
    inv = np.linalg.inv(meta["H"])
    p = inv @ np.array([x_mm, y_mm, 1.0])
    return p[0] / p[2], p[1] / p[2]


def blank(seed=0):
    img = np.full((H, W, 3), 235, np.uint8)
    rng = np.random.default_rng(seed)
    return np.clip(img.astype(np.int16) + rng.normal(0, 1.5, img.shape), 0, 255).astype(np.uint8)


def draw_disk(img, meta, cx_mm, cy_mm, r_mm, color):
    """圆柱物块的俯视形状：实心圆。"""
    u, v = mm2px(meta, cx_mm, cy_mm)
    cv2.circle(img, (int(round(u)), int(round(v))), int(round(r_mm / MM_PER_PX)),
               color, -1, cv2.LINE_AA)
    return img


def draw_triangle(img, meta, cx_mm, cy_mm, side_mm, color):
    """倒三角 ▽：板系 y 向上，尖角在下方。"""
    h_mm = side_mm * math.sqrt(3.0) / 2.0
    pts_mm = [(cx_mm - side_mm / 2.0, cy_mm + h_mm / 3.0),
              (cx_mm + side_mm / 2.0, cy_mm + h_mm / 3.0),
              (cx_mm, cy_mm - 2.0 * h_mm / 3.0)]
    pts = np.array([mm2px(meta, x, y) for x, y in pts_mm], np.int32)
    cv2.fillPoly(img, [pts], color, cv2.LINE_AA)
    return img


def save(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))


def run(name, img, meta, expect_n, expect_ids=None, gt=None, tol_mm=3.0, shape="round"):
    blocks = detect_block.detect_blocks(img, meta, min_circ=CIRC,
                                        min_tri_ratio=TRI, shape=shape)
    ok = len(blocks) == expect_n
    detail = "n=%d expect=%d" % (len(blocks), expect_n)

    if ok and expect_ids is not None:
        ids = sorted(b.cid for b in blocks)
        ok = ids == sorted(expect_ids)
        if not ok:
            detail += "  ids=%s expect=%s" % (ids, sorted(expect_ids))

    if ok and gt is not None:
        for (cid, gx, gy) in gt:
            hit = [b for b in blocks if b.cid == cid]
            if not hit:
                ok, detail = False, "缺少颜色 %d" % cid
                break
            b = hit[0]
            d = math.hypot(b.cx_mm - gx, b.cy_mm - gy)
            if d > tol_mm:
                ok, detail = False, "颜色 %d 圆心偏 %.1f mm" % (cid, d)
                break
        else:
            detail += "  圆心误差 < %.0f mm" % tol_mm

    print("[%s] %-16s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def main():
    meta = make_meta()
    ok = True

    # case1：六色圆柱（俯视圆），半径 15 mm
    img = blank(1)
    gt, pos = [], [(60, 120), (120, 120), (180, 120), (240, 120), (60, 60), (120, 60)]
    for cid, (x, y) in zip(range(1, 7), pos):
        draw_disk(img, meta, x, y, 15.0, BGR[cid])
        gt.append((cid, float(x), float(y)))
    save(os.path.join(HERE, "_blk1_six.png"), img)
    ok &= run("six_colors_round", img, meta, 6, [1, 2, 3, 4, 5, 6], gt)

    # case2：三角形在 round 模式下必须被拒
    img = blank(2)
    draw_triangle(img, meta, 200.0, 100.0, 30.0, BGR[1])
    save(os.path.join(HERE, "_blk2_triangle.png"), img)
    ok &= run("reject_triangle", img, meta, 0, [], shape="round")

    # case3：空板
    img = blank(3)
    save(os.path.join(HERE, "_blk3_empty.png"), img)
    ok &= run("empty_board", img, meta, 0, [])

    # case4：蓝 + 浅蓝相邻
    img = blank(4)
    draw_disk(img, meta, 120.0, 100.0, 15.0, BGR[3])
    draw_disk(img, meta, 170.0, 100.0, 15.0, BGR[6])
    save(os.path.join(HERE, "_blk4_lblue.png"), img)
    ok &= run("blue_vs_lblue", img, meta, 2, [3, 6], [(3, 120.0, 100.0), (6, 170.0, 100.0)])

    # case5：方形按键（键盘误检回归）
    img = blank(5)
    for (x, y) in [(80, 130), (150, 130), (220, 130), (290, 130)]:
        u, v = mm2px(meta, x, y)
        cv2.rectangle(img, (int(u) - 26, int(v) - 26), (int(u) + 26, int(v) + 26), (20, 20, 20), -1)
    u, v = mm2px(meta, 200.0, 60.0)
    cv2.rectangle(img, (int(u) - 26, int(v) - 26), (int(u) + 26, int(v) + 26), (200, 80, 40), -1)
    save(os.path.join(HERE, "_blk5_squares.png"), img)
    ok &= run("square_buttons", img, meta, 0, [])

    # case6：三角物料专用模式
    img = blank(6)
    gt = []
    for cid, (x, y) in zip(range(1, 4), [(80, 110), (150, 110), (220, 110)]):
        draw_triangle(img, meta, x, y, 30.0, BGR[cid])
        gt.append((cid, float(x), float(y)))
    save(os.path.join(HERE, "_blk6_tri_mode.png"), img)
    ok &= run("triangle_mode", img, meta, 3, [1, 2, 3], gt, shape="triangle")

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
