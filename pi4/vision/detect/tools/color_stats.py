#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""color_stats.py -- 从真实照片统计 HSV，并可导出 colors.json 供 detect_block 使用

用法:
    python3 tools/color_stats.py --dir data/real/colors            # 只看统计
    python3 tools/color_stats.py --dir data/real/colors --emit config/colors.json

做法:
    1) 先在整幅图里找"物体"：按饱和度（默认 S>60）或很暗（V<70）取最大连通域
    2) 把该区域填实、腐蚀 3px 去掉边缘过渡带
    3) 统计区域内 H/S/V 的 5/50/95 分位
    4) 文件名（去扩展名）当作颜色标签：red.png -> "red"

注意:
    * H 是 OpenCV 的 0~179
    * 红色跨 0 边界：会同时给 [h_lo..10] 与 [160..h_hi] 两段
    * 聊天截图有压缩色偏，**最终请用相机原图重新 emit 一次**
"""
import argparse
import json
import os
import sys

import cv2
import numpy as np

NAMES = ("red", "yellow", "blue", "green", "black", "lblue")


def find_object(img, mode="sat", thr=60):
    """返回物体区域的二值 mask（最大连通域填实后腐蚀）。"""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    if mode == "sat":
        m = (hsv[:, :, 1] > thr).astype(np.uint8) * 255
    else:                                   # dark：黑色物体
        m = (hsv[:, :, 2] < thr).astype(np.uint8) * 255
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE,
                         cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    c = max(cnts, key=cv2.contourArea)
    if cv2.contourArea(c) < 500:
        return None
    filled = np.zeros_like(m)
    cv2.drawContours(filled, [c], -1, 255, -1)
    filled = cv2.erode(filled, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    return filled


def stats(img, mask):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    px = hsv[mask > 0]
    if len(px) < 50:
        return None
    return {k: (float(np.percentile(px[:, i], 5)),
                float(np.percentile(px[:, i], 50)),
                float(np.percentile(px[:, i], 95)))
            for i, k in enumerate(("H", "S", "V"))}, len(px)


def suggest(st, pad_h=6, pad_s=20, pad_v=20):
    """把 5~95 分位扩一点，转成 inRange 的两组上下限。"""
    h5, h50, h95 = st["H"]
    s5, s50, s95 = st["S"]
    v5, v50, v95 = st["V"]
    h_lo = max(0, int(h5 - pad_h))
    h_hi = min(179, int(h95 + pad_h))
    s_lo = max(20, int(s5 - pad_s))
    v_lo = max(20, int(v5 - pad_v))
    if h50 > 150 or h95 > 170:               # 红跨 0：给两段
        return dict(h0=0, h1=min(12, h_hi), h0b=165, h1b=179,
                    s0=s_lo, s1=255, v0=v_lo, v1=255)
    if h50 < 12:                             # 红的另一侧
        return dict(h0=h_lo, h1=min(15, h_hi), h0b=170, h1b=179,
                    s0=s_lo, s1=255, v0=v_lo, v1=255)
    return dict(h0=h_lo, h1=h_hi, s0=s_lo, s1=255, v0=v_lo, v1=255)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", default=None)
    ap.add_argument("--image", action="append", default=[])
    ap.add_argument("--mode", choices=["sat", "dark"], default="sat")
    ap.add_argument("--thr", type=float, default=60)
    ap.add_argument("--emit", default=None, help="导出 colors.json 的路径")
    args = ap.parse_args()

    files = list(args.image)
    if args.dir:
        for dp, _, fns in os.walk(args.dir):
            for fn in sorted(fns):
                if fn.lower().endswith((".png", ".jpg", ".jpeg", ".bmp")):
                    files.append(os.path.join(dp, fn))
    if not files:
        print("没有输入：给 --dir 或 --image")
        return 1

    print("%-14s %8s %16s %16s %16s" % ("image", "px", "H 5/50/95", "S 5/50/95", "V 5/50/95"))
    print("-" * 78)
    out = {}
    for f in files:
        img = cv2.imdecode(np.fromfile(f, dtype=np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            print("%-14s 读不到" % os.path.basename(f))
            continue
        label = os.path.splitext(os.path.basename(f))[0].lower()
        mode = "dark" if label.startswith("black") else args.mode
        m = find_object(img, mode, args.thr)
        if m is None:
            print("%-14s 找不到物体（试 --mode dark 或调 --thr）" % label)
            continue
        r = stats(img, m)
        if r is None:
            print("%-14s 像素太少" % label)
            continue
        st, n = r
        print("%-14s %8d  %3.0f %3.0f %3.0f    %3.0f %3.0f %3.0f    %3.0f %3.0f %3.0f"
              % (label, n, *st["H"], *st["S"], *st["V"]))
        out[label] = dict(stats=dict(H=st["H"], S=st["S"], V=st["V"]), mask_px=n,
                          suggest=suggest(st))

    if not out:
        return 1

    print("\n建议阈值（可直接给 detect_block 用）:")
    for k, v in out.items():
        s = v["suggest"]
        print("  %-7s H %3d-%-3d %s S %3d-255 V %3d-255"
              % (k, s["h0"], s["h1"],
                 ("+ %d-%d" % (s["h0b"], s["h1b"])) if "h0b" in s else "        ",
                 s["s0"], s["v0"]))

    if args.emit:
        os.makedirs(os.path.dirname(os.path.abspath(args.emit)), exist_ok=True)
        with open(args.emit, "w", encoding="utf-8") as f:
            json.dump({"source": "color_stats", "colors": out}, f, ensure_ascii=False, indent=2)
        print("\n已写出 %s（%d 种颜色）" % (args.emit, len(out)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
