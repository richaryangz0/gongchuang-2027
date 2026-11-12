#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_disk.py -- 圆盘检测（T1 圆盘对心）：盘心 + 外径 + 置信度

用法:
    python3 detect_disk.py --image out/disk.png --h config/homography.yaml
    python3 detect_disk.py --index 1 --live

T1 的口径（视觉要点 V6）:
    盘心 x 在场地 1.1~1.3 m 之间 ±10 cm 浮动 → 视觉只报「盘心 + 置信度」，
    世界坐标换算与位置环都在 C++ 侧。对心只要求 ±10 cm，这里的目标是 σ ≤ 2 mm，
    留足余量。

和 detect_ring 的区别:
    * 只要**一个**最大的圆（盘），不做层级配对
    * 盘面可能有纹理/反光：先闭运算填洞，再取外轮廓
    * 盘被画面边缘截断时（clipped）盘心会偏 —— 仍然报，但 conf 打 6 折，
      让 C++ 侧能按"不可信"处理（对心阶段本来就允许移车再看一眼）

输出坐标是**标定板系 mm**；板系 -> 车系由调用方做。
"""
import argparse
import math
import os
from collections import namedtuple

import cv2
import numpy as np

import capture
import geo

Disk = namedtuple("Disk", "cx_mm cy_mm r_mm u v r_px circ solidity clipped conf")

HERE = os.path.dirname(os.path.abspath(__file__))


def _binarize(gray, polarity, thr, closed):
    if thr is None:
        mode = cv2.THRESH_BINARY_INV if polarity == "dark" else cv2.THRESH_BINARY
        _, bw = cv2.threshold(gray, 0, 255, mode + cv2.THRESH_OTSU)
    else:
        mode = cv2.THRESH_BINARY_INV if polarity == "dark" else cv2.THRESH_BINARY
        _, bw = cv2.threshold(gray, int(thr), 255, mode)
    if closed >= 3:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (closed, closed))
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k)
        bw = cv2.morphologyEx(bw, cv2.MORPH_OPEN, k)
    return bw


def _touches_border(cnt, shape, pad=2):
    x, y, w, h = cv2.boundingRect(cnt)
    return x <= pad or y <= pad or (x + w) >= shape[1] - pad or (y + h) >= shape[0] - pad


def detect_disk(frame_bgr, meta, min_dia_mm=40.0, max_dia_mm=800.0,
                min_circ=0.80, min_solidity=0.90, polarity="dark",
                thr=None, closed=7):
    """返回最大的合格圆盘 Disk，或 None。"""
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (5, 5), 0)
    bw = _binarize(gray, polarity, thr, closed)

    cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None:
        return None
    hier = hier[0]
    best = None
    for i, cnt in enumerate(cnts):
        if hier[i][3] != -1:          # 只看外轮廓
            continue
        area = cv2.contourArea(cnt)
        if area < 50:
            continue
        # 环（中间是背景）不是盘：内孔面积占比大就跳过。实心盘上的小纹理洞 <20% 仍算盘。
        hole = 0.0
        c = hier[i][2]
        while c != -1:
            hole += cv2.contourArea(cnts[c])
            c = hier[c][0]
        if hole / max(area, 1e-9) > 0.20:
            continue
        peri = cv2.arcLength(cnt, True)
        if peri <= 0:
            continue
        circ = 4.0 * math.pi * area / (peri * peri)
        hull_a = max(cv2.contourArea(cv2.convexHull(cnt)), 1e-9)
        solidity = area / hull_a
        clipped0 = _touches_border(cnt, gray.shape)
        # 被画面截断的盘，圆度会掉到 ~0.77（半圆 ~0.75），放宽 20% 仍然要求"像圆"；
        # 未截断的仍按原阈值，避免放进来一堆不规则团块。
        if circ < (min_circ * 0.8 if clipped0 else min_circ) or solidity < min_solidity:
            continue

        m = cv2.moments(cnt)
        if m["m00"] > 1e-9:
            u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
        else:
            (u, v), _ = cv2.minEnclosingCircle(cnt)

        (_, _), r_enc = cv2.minEnclosingCircle(cnt)
        r_px = r_enc

        mmp = geo.local_mm_per_px(meta, u, v)
        r_mm = r_px * mmp
        if not (min_dia_mm / 2.0 <= r_mm <= max_dia_mm / 2.0):
            continue

        clipped = _touches_border(cnt, gray.shape)
        # 面积越大越像"那个盘"；被截断的轻微降权，避免用一片花边抢走盘
        score = area * (0.7 if clipped else 1.0)
        if best is None or score > best[0]:
            bx, by = geo.px_to_board(meta["H"], u, v)
            best = (score, dict(u=u, v=v, r_px=r_px, circ=circ, solidity=solidity,
                                cx_mm=bx, cy_mm=by, r_mm=r_mm, clipped=clipped))

    if best is None:
        return None

    d = best[1]
    c_circ = float(np.clip((d["circ"] - 0.75) / 0.20, 0.0, 1.0))
    c_sol = float(np.clip((d["solidity"] - 0.85) / 0.15, 0.0, 1.0))
    conf = 0.6 * c_circ + 0.4 * c_sol
    if d["clipped"]:
        conf *= 0.6            # 盘心可能偏：告诉下游"别太信"
    return Disk(cx_mm=d["cx_mm"], cy_mm=d["cy_mm"], r_mm=d["r_mm"], u=d["u"], v=d["v"],
                r_px=d["r_px"], circ=d["circ"], solidity=d["solidity"],
                clipped=d["clipped"], conf=conf)


def annotate(img, disk):
    vis = img.copy()
    if disk is None:
        return vis
    c = (int(round(disk.u)), int(round(disk.v)))
    cv2.circle(vis, c, int(round(disk.r_px)), (0, 200, 0), 2)
    cv2.drawMarker(vis, c, (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
    cv2.putText(vis, "disk %.1f,%.1f r=%.1fmm" % (disk.cx_mm, disk.cy_mm, disk.r_mm),
                (c[0] - 90, c[1] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2, cv2.LINE_AA)
    cv2.putText(vis, "conf=%.2f%s" % (disk.conf, " CLIPPED" if disk.clipped else ""),
                (c[0] - 60, c[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 120, 255), 1, cv2.LINE_AA)
    return vis


def save_png(path, img):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def open_cam(index):
    be = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2
    params = [cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
              cv2.CAP_PROP_FRAME_WIDTH, 1280, cv2.CAP_PROP_FRAME_HEIGHT, 720,
              cv2.CAP_PROP_FPS, 30]
    try:
        cap = cv2.VideoCapture(index, be, params)
    except TypeError:
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None)
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--h", default=os.path.join(HERE, "config", "homography.yaml"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--min-dia-mm", type=float, default=40.0)
    ap.add_argument("--max-dia-mm", type=float, default=800.0)
    ap.add_argument("--circ", type=float, default=0.80)
    ap.add_argument("--solidity", type=float, default=0.90)
    ap.add_argument("--polarity", choices=["dark", "bright"], default="dark")
    ap.add_argument("--thr", type=float, default=None)
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--burst", type=int, default=10,
                    help="live 模式按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    args = ap.parse_args()

    if not os.path.exists(args.h):
        raise SystemExit("找不到标定文件: %s" % args.h)
    meta = geo.load_homography(args.h)
    print("homography: %s" % args.h)
    print("  " + geo.describe(meta))

    intr = geo.load_intrinsics()
    print("  " + geo.check_intrinsics(meta, intr)[1])

    def und(im):
        """H 若在去畸变图上标的，运行时必须先做同样的去畸变（否则 mm 整体偏且不报错）"""
        return im if im is None else geo.maybe_undistort(im, meta, intr)[0]

    def run(img, tag="img"):
        img = und(img)
        d = detect_disk(img, meta, args.min_dia_mm, args.max_dia_mm, args.circ,
                        args.solidity, args.polarity, args.thr)
        print("")
        if d is None:
            print("no disk found. 试试：--polarity bright / --circ 0.7 / --thr <灰度>")
        else:
            print("disk: board=(%.2f,%.2f)mm  r=%.2fmm  px=(%.1f,%.1f)  r_px=%.1f  "
                  "circ=%.3f solidity=%.3f clipped=%s conf=%.2f"
                  % (d.cx_mm, d.cy_mm, d.r_mm, d.u, d.v, d.r_px, d.circ, d.solidity,
                     d.clipped, d.conf))
        out = args.out or os.path.join(HERE, "out", "disk_%s.png" % tag)
        if save_png(out, annotate(img, d)):
            print("saved %s" % out)
        return d

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
        run(img)
        return

    cap = open_cam(args.index)
    if not cap.isOpened():
        raise SystemExit("camera not opened；换个 --index 试试")
    if args.live:
        print("live: q 退出 | s 存一张(标注) | b 连拍 %d 张(原图) | 目录 out/captures/"
              % args.burst)
        import time
        shots = capture.Capturer("disk", burst=args.burst)
        last = 0.0
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            frame = und(frame)
            d = detect_disk(frame, meta, args.min_dia_mm, args.max_dia_mm, args.circ,
                            args.solidity, args.polarity, args.thr)
            vis = annotate(frame, d)
            now = time.time()
            if now - last > 0.5:
                last = now
                print("disk=%s" % ("none" if d is None else
                                   "(%.0f,%.0f)mm r=%.0f conf=%.2f" % (d.cx_mm, d.cy_mm, d.r_mm, d.conf)))
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k in (ord("s"), ord("S")):
                shots.snap(vis)
            elif k in (ord("b"), ord("B")):
                shots.burst(cap, args.burst)
            cv2.imshow("disk", shots.overlay(vis))
        cap.release()
        cv2.destroyAllWindows()
        return

    ok, img = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("read frame failed")
    run(img, tag="cam")


if __name__ == "__main__":
    main()
