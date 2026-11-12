#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_circle.py -- 检测圆形目标，并直接输出"板系毫米坐标"

这是第一次把"看到"和"毫米"连起来的工具：
    图像 -> 灰度/Otsu -> 轮廓 -> 圆度过滤 -> 圆心/半径(像素) -> H -> 毫米

用法：
    python detect_circle.py --image D:\\VISION\\out\\frame_1280x720.png --h config/homography.yaml
    python detect_circle.py --index 1 --h config/homography.yaml
    # 验证：把物体摆在纸上已知坐标 (60,40)，看程序报的 mm 差多少
    python detect_circle.py --index 1 --expect 60,40

调参（现场用滑条太麻烦，先用命令行）：
    --min-dia-mm 5  --max-dia-mm 120  --circ 0.80  --polarity dark|bright

输出：
    每个目标一行:  circle  board=(x,y)mm  r=..mm  px=(u,v)  r_px=..  circ=0.93
    有 --expect 时额外打印误差一行（<5mm 判 PASS）
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import capture  # noqa: E402
import geo  # noqa: E402

WANT_W, WANT_H = 1280, 720


def open_cam(index, w=WANT_W, h=WANT_H, fps=30):
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    for i in [index] + [k for k in range(4) if k != index]:
        for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
            try:
                cap = cv2.VideoCapture(i, backend,
                                       [cv2.CAP_PROP_FOURCC, fourcc,
                                        cv2.CAP_PROP_FRAME_WIDTH, w,
                                        cv2.CAP_PROP_FRAME_HEIGHT, h,
                                        cv2.CAP_PROP_FPS, fps])
            except TypeError:
                cap = cv2.VideoCapture(i, backend)
                cap.set(cv2.CAP_PROP_FOURCC, fourcc)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            if not cap.isOpened():
                cap.release()
                continue
            for _ in range(15):
                cap.read()
            ok, frame = cap.read()
            if ok and frame is not None:
                print("camera opened: index=%d %dx%d"
                      % (i, int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                         int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))))
                return cap, frame
            cap.release()
    return None, None


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def detect(gray, meta, min_dia_mm, max_dia_mm, circ_min, polarity="dark", blur=5,
           retr="external"):
    """返回 [(u, v, r_px, circularity, area_px)]，按半径从大到小。

    retr="external" 只取最外层（普通物体）；retr="list" 保留内部轮廓
    （同心圆环必须用它，否则外环会把内环吃掉——见技术路线 7.1）。
    """
    if blur and blur % 2 == 1:
        g = cv2.medianBlur(gray, blur)
    else:
        g = gray
    _, th = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    if polarity == "dark":
        th = cv2.bitwise_not(th)
    th = cv2.morphologyEx(th, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    mode = cv2.RETR_LIST if retr == "list" else cv2.RETR_EXTERNAL
    cnts, _ = cv2.findContours(th, mode, cv2.CHAIN_APPROX_SIMPLE)

    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < 20:
            continue
        p = cv2.arcLength(c, True)
        if p <= 0:
            continue
        circ = 4.0 * math.pi * a / (p * p)
        if circ < circ_min:
            continue
        (x, y), r = cv2.minEnclosingCircle(c)
        mmp = geo.local_mm_per_px(meta, x, y)
        r_mm = r * mmp
        if not (min_dia_mm / 2.0 <= r_mm <= max_dia_mm / 2.0):
            continue
        out.append((x, y, r, circ, a))
    out.sort(key=lambda t: -t[2])
    return out


def annotate(img, hits, meta, expect=None):
    vis = img.copy()
    for k, (u, v, r, circ, a) in enumerate(hits):
        bx, by = geo.px_to_board(meta["H"], u, v)
        mmp = geo.local_mm_per_px(meta, u, v)
        r_mm = r * mmp
        cv2.circle(vis, (int(u), int(v)), int(r), (0, 255, 0), 2)
        cv2.drawMarker(vis, (int(u), int(v)), (0, 0, 255),
                       cv2.MARKER_CROSS, 14, 2)
        cv2.putText(vis, "#%d (%.0f,%.0f)mm r=%.0fmm"
                    % (k + 1, bx, by, r_mm), (int(u) + 8, int(v) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 2)
        if expect is not None:
            d = math.hypot(bx - expect[0], by - expect[1])
            cv2.putText(vis, "err %.1fmm" % d, (int(u) + 8, int(v) + 18),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (0, 255, 0) if d < 5 else (0, 140, 255), 2)
    cv2.putText(vis, "hits=%d" % len(hits), (12, 30),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return vis


def run_live(cap, still, meta, args, expect, intr=None):
    """连续检测预览：实时画圈 + 毫米坐标 + FPS。q/ESC 退出。"""
    import time
    t_prev = time.perf_counter()
    fps = 0.0
    t_print = 0.0
    print("")
    print("[live] q/ESC 退出 | s 存一张 | b 连拍 %d 张 -> out/captures/" % args.burst)
    print("       注意：输出是板系参考值，未装车、无外参，不等于车体系")
    shots = capture.Capturer("circle", burst=args.burst, pos=(12, 96))
    while True:
        if cap is None:
            frame = still.copy()
            time.sleep(1.0 / 30.0)
        else:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
        now = time.perf_counter()
        dt = now - t_prev
        t_prev = now
        frame, _ = geo.maybe_undistort(frame, meta, intr)
        if dt > 1e-6:
            fps = 0.9 * fps + 0.1 * (1.0 / dt)

        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        hits = detect(gray, meta, args.min_dia_mm, args.max_dia_mm,
                      args.circ, args.polarity, retr=args.retr)
        vis = annotate(frame, hits, meta, expect)
        cv2.putText(vis, "%.1f fps  board frame (not car frame)" % fps, (12, 62),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow("detect_circle live  q=quit  s=save  b=burst",
                   shots.overlay(vis))

        if now - t_print > 0.5:
            t_print = now
            for k, (u, v, r, circ, a) in enumerate(hits[:3]):
                bx, by = geo.px_to_board(meta["H"], u, v)
                print("  circle #%d board=(%.1f,%.1f)mm r=%.1fmm px=(%d,%d) circ=%.2f"
                      % (k + 1, bx, by, r * geo.local_mm_per_px(meta, u, v),
                         u, v, circ))

        key = cv2.waitKey(1) & 0xFF
        if key in (27, ord("q")):
            break
        if key in (ord("s"), ord("S")):
            shots.snap(vis)
        elif key in (ord("b"), ord("B")):
            shots.burst(cap, args.burst)
    cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--image", default=None)
    ap.add_argument("--h", default="config/homography.yaml")
    ap.add_argument("--out", default=None, help="保存标注图（默认 vision/out/detect_circle.png）")
    ap.add_argument("--min-dia-mm", type=float, default=5.0)
    ap.add_argument("--max-dia-mm", type=float, default=120.0)
    ap.add_argument("--circ", type=float, default=0.80)
    ap.add_argument("--polarity", choices=["dark", "bright"], default="dark",
                    help="dark=物体比背景暗（白纸上的硬币/黑物块）")
    ap.add_argument("--retr", choices=["external", "list"], default="external",
                    help="list=保留内部轮廓（同心圆环板用）")
    ap.add_argument("--expect", default=None, help="期望板系坐标 'x,y'，用于算误差")
    ap.add_argument("--live", action="store_true",
                    help="连续预览模式（相机实时 / 或把 --image 当视频反复跑）")
    ap.add_argument("--burst", type=int, default=10,
                    help="live 模式按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    args = ap.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    hpath = args.h if os.path.isabs(args.h) else os.path.join(here, args.h)
    if not os.path.exists(hpath):
        raise SystemExit("找不到标定文件: %s（先跑 calib_h.py）" % hpath)
    meta = geo.load_homography(hpath)
    print("homography: %s" % hpath)
    print("  " + geo.describe(meta))

    intr = geo.load_intrinsics()
    print("  " + geo.check_intrinsics(meta, intr)[1])

    def und(im):
        """H 若在去畸变图上标的，运行时必须先做同样的去畸变（否则 mm 整体偏且不报错）"""
        return im if im is None else geo.maybe_undistort(im, meta, intr)[0]

    expect = None
    if args.expect:
        expect = tuple(float(t) for t in args.expect.replace(",", " ").split()[:2])

    if args.live:
        if args.image:
            still = imread_any(args.image)
            if still is None:
                raise SystemExit("cannot read image: %s" % args.image)
            cap = None
        else:
            cap, still = open_cam(args.index)
            if cap is None:
                raise SystemExit("camera not opened; close other camera apps")
        run_live(cap, still, meta, args, expect, intr)
        if cap is not None:
            cap.release()
        return

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
    else:
        cap, img = open_cam(args.index)
        if cap is None:
            raise SystemExit("camera not opened; close other camera apps")
        cap.release()

    gray = cv2.cvtColor(und(img), cv2.COLOR_BGR2GRAY)
    hits = detect(gray, meta, args.min_dia_mm, args.max_dia_mm, args.circ, args.polarity, retr=args.retr)
    print("")
    if not hits:
        print("no circle found. 试试：--polarity bright / --circ 0.7 / --max-dia-mm 200")
    for k, (u, v, r, circ, a) in enumerate(hits):
        bx, by = geo.px_to_board(meta["H"], u, v)
        mmp = geo.local_mm_per_px(meta, u, v)
        print("circle #%d  board=(%7.2f,%7.2f)mm  r=%5.1fmm  px=(%4d,%4d)  r_px=%6.1f"
              "  circ=%.2f  area=%d"
              % (k + 1, bx, by, r * mmp, u, v, r, circ, int(a)))
    if expect is not None and hits:
        u, v, r, circ, a = hits[0]
        bx, by = geo.px_to_board(meta["H"], u, v)
        d = math.hypot(bx - expect[0], by - expect[1])
        print("")
        print("expect (%.1f, %.1f)mm  got (%.1f, %.1f)mm  err %.2f mm  %s"
              % (expect[0], expect[1], bx, by, d, "PASS(<5mm)" if d < 5 else "FAIL"))

    out = args.out or os.path.join(here, "out", "detect_circle.png")
    d = os.path.dirname(out)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", annotate(img, hits, meta, expect))
    if ok:
        buf.tofile(out)
        print("saved: %s" % out)


if __name__ == "__main__":
    main()
