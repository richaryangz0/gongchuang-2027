#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_ring_ladder.py -- 环号"绝对外径查表"的回归（合成图，不需要相机）

要保住的两个性质（2026-11-05 改编号策略的原因）:
    1. 6 个都在 -> 环号 1..6；**H 整体尺度差 10% 也要照样 1..6**（比例不变）
    2. 中间漏一个 -> 其余环号**不整体前移**（这是旧的"按排名编号"最大的坑）
    3. 标称表完全对不上（比如高度错得离谱）-> idx=0，宁可丢也不乱编号

用法: python3 tests/test_ring_ladder.py
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_ring  # noqa: E402

MM_PER_PX = 0.15          # 故意比真机（0.3247）细：让环 1/2 的 2.5mm 间距有 17px，
                          # 这个测试验的是"编号逻辑"，不是分割极限（分割见 §6 备注）
W, H = 1280, 720
CX_MM, CY_MM = 200.0, 100.0


def make_meta():
    """把板面中心 (200,100)mm 锚到图像中心，像素 <-> mm 只用缩放 + 平移。

    H 的方向是 **像素 -> mm**：x = s*u + (CX - s*W/2)，y = -s*v + (CY + s*H/2)。
    """
    s = MM_PER_PX
    mat = np.array([[s, 0.0, CX_MM - s * W / 2.0],
                    [0.0, -s, CY_MM + s * H / 2.0],
                    [0.0, 0.0, 1.0]], dtype=np.float64)
    return {"H": mat, "resolution": [W, H], "h_calib_mm": 300.0,
            "board_size_mm": [400.0, 200.0], "optical_axis": [100.0, 100.0]}


def mm2px(meta, x_mm, y_mm):
    inv = np.linalg.inv(meta["H"])
    p = inv @ np.array([x_mm, y_mm, 1.0])
    return p[0] / p[2], p[1] / p[2]


def blank():
    img = np.full((H, W, 3), 235, np.uint8)
    rng = np.random.default_rng(0)
    img = np.clip(img.astype(np.int16) + rng.normal(0, 1.5, img.shape).astype(np.int16),
                  0, 255).astype(np.uint8)
    return img


def draw_ring(img, meta, r_center_mm, width_px=5):
    u, v = mm2px(meta, CX_MM, CY_MM)
    r_px = r_center_mm / MM_PER_PX
    cv2.circle(img, (int(round(u)), int(round(v))), int(round(r_px)),
               (30, 30, 30), width_px, cv2.LINE_AA)
    return img


def center_radius(od_mm):
    return od_mm / 2.0 - detect_ring.RING_LINE_WIDTH_MM / 2.0


def make_board(meta, skip=None):
    img = blank()
    for i, od in enumerate(detect_ring.RING_DIAMETERS_MM):
        if skip is not None and (i + 1) == skip:
            continue
        draw_ring(img, meta, center_radius(od))
    return img


def rings_of(img, meta, diameters=None, tol=2.5):
    return detect_ring.detect_rings(img, meta, 10.0, 300.0, 0.75,
                                    diameters_mm=diameters, diameter_tol_mm=tol)


def check(name, cond, detail=""):
    print("[%s] %-30s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def main():
    meta = make_meta()
    ladder = detect_ring.RING_DIAMETERS_MM
    ok = True

    # ---- 1. 6 环全在 -> 1..6 ----
    img = make_board(meta)
    rs = rings_of(img, meta, ladder)
    idx = [r.idx for r in rs]
    ok &= check("six_all_numbered", idx == [1, 2, 3, 4, 5, 6],
                "idx=%s n=%d" % (idx, len(rs)))

    # ---- 2. H 整体尺度差 10%：比例不变，仍应 1..6 ----
    rs2 = rings_of(img, meta, tuple(d * 1.10 for d in ladder))
    idx2 = [r.idx for r in rs2]
    ok &= check("scale_10pct_still_1_to_6", idx2 == [1, 2, 3, 4, 5, 6], "idx=%s" % (idx2,))

    # ---- 3. 漏第 3 环（OD 65）-> 其余不串号 ----
    img_miss = make_board(meta, skip=3)
    rs3 = rings_of(img_miss, meta, ladder)
    idx3 = sorted(r.idx for r in rs3)
    ok &= check("miss_ring3_no_shift", idx3 == [1, 2, 4, 5, 6],
                "idx=%s n=%d" % (idx3, len(rs3)))

    # ---- 4. 只画出第 1、3 环 -> 绝对查表给出 [1, 3]，不能挤成 [1, 2] ----
    img13 = blank()
    for od in (ladder[0], ladder[2]):
        draw_ring(img13, meta, center_radius(od))
    rs4 = rings_of(img13, meta, ladder)
    ok &= check("two_rings_keep_abs_numbers", sorted(r.idx for r in rs4) == [1, 3],
                "idx=%s" % (sorted(r.idx for r in rs4),))

    # ---- 5. 标称表给短了（3 项）-> 对不上的环标 0，不许瞎编号 ----
    rs5 = rings_of(img, meta, ladder[:3])
    idx5 = sorted(r.idx for r in rs5)
    ok &= check("short_ladder_leaves_unknown", 0 in idx5 and max(idx5) <= 3,
                "idx=%s" % (idx5,))

    # ---- 6. 不给表 -> 退回按排名（老行为，合成测试用） ----
    rs6 = rings_of(img, meta, None)
    idx6 = [r.idx for r in rs6]
    ok &= check("no_ladder_falls_back_to_rank", idx6 == [1, 2, 3, 4, 5, 6], "idx=%s" % (idx6,))

    for name, im in (("six", img), ("miss3", img_miss)):
        ok_png, buf = cv2.imencode(".png", im)
        if ok_png:
            buf.tofile(os.path.join(HERE, "_ladder_%s.png" % name))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
