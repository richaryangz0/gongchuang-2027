#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_disk_synthetic.py -- 圆盘检测的无相机自检

覆盖:
    case1 单个圆盘          -> 1 个，盘心误差 < 2 mm，半径误差 < 3 %
    case2 圆盘 + 6 环板干扰  -> 仍只认圆盘（取最大的圆）
    case3 空板              -> None（无假阳性）
    case4 盘贴边但完整       -> 认，clipped=False
    case5 盘被边缘截断       -> 认，clipped=True 且 conf 明显更低

用法: python3 tests/test_disk_synthetic.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_disk  # noqa: E402

MM_PER_PX = 0.3247
W, H = 1280, 720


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
    img = np.clip(img.astype(np.int16) + rng.normal(0, 1.2, img.shape), 0, 255).astype(np.uint8)
    return img


def draw_disk(img, meta, cx_mm, cy_mm, r_mm, color=(60, 60, 60)):
    u, v = mm2px(meta, cx_mm, cy_mm)
    cv2.circle(img, (int(u), int(v)), int(r_mm / MM_PER_PX), color, -1, cv2.LINE_AA)
    return img


def draw_rings(img, meta, cx_mm, cy_mm, radii, width=6):
    u, v = mm2px(meta, cx_mm, cy_mm)
    for r in radii:
        cv2.circle(img, (int(u), int(v)), int(r / MM_PER_PX), (30, 30, 30), width, cv2.LINE_AA)
    return img


def save(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))


def run(name, img, meta, want, gt=None, tol_mm=2.0, want_clipped=None):
    d = detect_disk.detect_disk(img, meta)
    ok, detail = True, ""
    if want is False:
        ok = d is None
        detail = "none" if d is None else "误检 (%.0f,%.0f)" % (d.cx_mm, d.cy_mm)
    else:
        if d is None:
            ok, detail = False, "没找到盘"
        else:
            detail = "board=(%.1f,%.1f) r=%.1f clipped=%s conf=%.2f" % (
                d.cx_mm, d.cy_mm, d.r_mm, d.clipped, d.conf)
            if gt is not None:
                gx, gy, gr = gt
                err = math.hypot(d.cx_mm - gx, d.cy_mm - gy)
                rerr = abs(d.r_mm - gr) / gr
                ok = err <= tol_mm and rerr <= 0.03
                detail += "  误差 %.1fmm / 半径 %.1f%%" % (err, rerr * 100)
            if ok and want_clipped is not None and d.clipped != want_clipped:
                ok = False
                detail += "  clipped 应为 %s" % want_clipped
    print("[%s] %-18s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok, d


def main():
    meta = make_meta()
    ok = True

    img = draw_disk(blank(1), meta, 200.0, 100.0, 60.0)
    save(os.path.join(HERE, "_disk1_single.png"), img)
    r, d1 = run("single_disk", img, meta, True, (200.0, 100.0, 60.0), want_clipped=False)
    ok &= r

    img = draw_rings(draw_disk(blank(2), meta, 320.0, 110.0, 55.0),
                     meta, 90.0, 90.0, (20.0, 35.0, 50.0, 65.0))
    save(os.path.join(HERE, "_disk2_with_rings.png"), img)
    r, _ = run("disk_vs_rings", img, meta, True, (320.0, 110.0, 55.0))
    ok &= r

    img = blank(3)
    save(os.path.join(HERE, "_disk3_empty.png"), img)
    r, _ = run("empty_board", img, meta, False)
    ok &= r

    # 贴边但完整：画面右边界约 x=383mm，中心 330 + r40 = 370 < 383
    img = draw_disk(blank(4), meta, 330.0, 100.0, 40.0)
    save(os.path.join(HERE, "_disk4_edge.png"), img)
    r, _ = run("near_edge_full", img, meta, True, (330.0, 100.0, 40.0), want_clipped=False)
    ok &= r

    # 部分被截断但盘心仍在画面内：370 + 60 = 430 > 383
    img = draw_disk(blank(5), meta, 370.0, 100.0, 60.0)
    save(os.path.join(HERE, "_disk5_clipped.png"), img)
    r, dc = run("clipped_center_inside", img, meta, True, None, want_clipped=True)
    ok &= r

    # 盘心整个在画面外：交不出可信盘心 -> 必须返回 None（车先动一步再看）
    img = draw_disk(blank(8), meta, 470.0, 100.0, 60.0)
    save(os.path.join(HERE, "_disk6_outside.png"), img)
    r, _ = run("center_outside_fov", img, meta, False)
    ok &= r
    if dc is not None:
        r2, dfull = run("clipped_conf_drop", draw_disk(blank(1), meta, 200.0, 100.0, 60.0),
                        meta, True)
        ok &= r2 and (dc.conf < dfull.conf)

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
