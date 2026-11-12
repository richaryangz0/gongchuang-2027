#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""measure_fov.py -- mm per pixel by clicking 2 points on a ruler (opencv only)

v3 changes vs v2:
  * forces 1280x720 MJPG before reading (v2 got 640x480 by accident)
  * asks camera height too, because mm/px changes with height
  * prints a height scaling table (FOV grows linearly with height)

Usage:
    python measure_fov.py --index 1
    python measure_fov.py --image D:\\VISION\\out\\frame_1280x720.png

Flow:
    1) console asks: real mm between the 2 marks (default 100), camera height (default 300)
    2) live 1280x720 preview -> SPACE to freeze
    3) left click 2 points on the ruler -> result shows immediately
    4) any key to close

Keys: SPACE=freeze  ESC=quit   after freeze: click=point  u=undo  ESC=quit
"""
import argparse
import math
import os

import cv2
import numpy as np

clicks = []
WANT_W, WANT_H = 1280, 720


def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN and len(clicks) < 2:
        clicks.append((x, y))


def open_cam(index, w=WANT_W, h=WANT_H, fps=30):
    """open with MJPG + 1280x720 requested at open time (Windows/DSHOW needs this)."""
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    order = [index] + [i for i in range(4) if i != index]
    for i in order:
        for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
            cap = None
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
                cap.set(cv2.CAP_PROP_FPS, fps)
            if not cap.isOpened():
                cap.release()
                continue
            for _ in range(15):          # warm up, UVC first frames are junk
                cap.read()
            ok, frame = cap.read()
            if ok and frame is not None:
                aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                fc = int(cap.get(cv2.CAP_PROP_FOURCC))
                code = "".join(chr((fc >> (8 * k)) & 0xFF) for k in range(4))
                print("camera opened: index=%d  %dx%d  fourcc=%s" % (i, aw, ah, code))
                if (aw, ah) != (w, h):
                    print("[!] camera did NOT accept %dx%d (got %dx%d)."
                          " Other programs may still hold the camera." % (w, h, aw, ah))
                return cap, frame
            cap.release()
    return None, None


def imread_any(path):
    data = np.fromfile(path, dtype=np.uint8)
    return cv2.imdecode(data, cv2.IMREAD_COLOR)


def compute(p1, p2, real_mm, shape):
    dist_px = math.hypot(p2[0] - p1[0], p2[1] - p1[1])
    if dist_px < 1.0:
        return None
    mm_per_px = float(real_mm) / dist_px
    h, w = shape[:2]
    return dist_px, mm_per_px, w * mm_per_px, h * mm_per_px


def print_report(p1, p2, real_mm, shape, height_mm):
    r = compute(p1, p2, real_mm, shape)
    if r is None:
        print("ERROR: the two points are too close, run again")
        return
    dist_px, mm_per_px, w_mm, h_mm = r
    h, w = shape[:2]
    print("")
    print("points      : %s -> %s" % (p1, p2))
    print("pixel dist  : %.1f px" % dist_px)
    print("real dist   : %.1f mm" % float(real_mm))
    print("image size  : %dx%d" % (w, h))
    print("=> mm per px: %.4f" % mm_per_px)
    print("=> FOV       : %.1f mm x %.1f mm  (at height %.0f mm)" % (w_mm, h_mm, height_mm))
    if height_mm and height_mm > 1:
        print("")
        print("FOV scales with height (linear estimate, same lens):")
        for hh in (200, 250, 300, 350, 400):
            k = float(hh) / height_mm
            print("   height %3d mm -> FOV %.0f x %.0f mm, %.4f mm/px"
                  % (hh, w_mm * k, h_mm * k, mm_per_px * k))
    print("")
    print("WRITE THIS DOWN: resolution, height, mm/px, FOV")


def draw_result(img, p1, p2, real_mm, height_mm):
    r = compute(p1, p2, real_mm, img.shape)
    vis = img.copy()
    cv2.line(vis, p1, p2, (0, 0, 255), 3)
    for p in (p1, p2):
        cv2.circle(vis, p, 6, (0, 255, 0), -1)
    if r is None:
        return vis
    _, mm_per_px, w_mm, h_mm = r
    cv2.putText(vis, "%.4f mm/px  FOV %.0fx%.0f mm  h=%.0f mm"
                % (mm_per_px, w_mm, h_mm, height_mm),
                (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    cv2.putText(vis, "any key to close", (12, 66),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
    return vis


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--image", default=None)
    ap.add_argument("--out", default=None)
    ap.add_argument("--real-mm", type=float, default=None)
    ap.add_argument("--height-mm", type=float, default=None)
    ap.add_argument("--p1", default=None)
    ap.add_argument("--p2", default=None)
    args = ap.parse_args()

    # ---------- scripted mode (no GUI) ----------
    if args.p1 and args.p2 and args.real_mm:
        p1 = tuple(int(t) for t in args.p1.replace(",", " ").split())
        p2 = tuple(int(t) for t in args.p2.replace(",", " ").split())
        img = imread_any(args.image) if args.image else None
        shape = img.shape if img is not None else (WANT_H, WANT_W, 3)
        print_report(p1, p2, args.real_mm, shape, args.height_mm or 300.0)
        if img is not None and args.out:
            out = draw_result(img, p1, p2, args.real_mm, args.height_mm or 300.0)
            d = os.path.dirname(args.out)
            if d:
                os.makedirs(d, exist_ok=True)
            ok, buf = cv2.imencode(".png", out)
            if ok:
                buf.tofile(args.out)
                print("saved       : %s" % args.out)
        return

    # ---------- ask numbers BEFORE any window opens ----------
    real_mm = args.real_mm
    if real_mm is None:
        print("你将要在尺子上点两个刻度。它们之间实际是多少毫米？")
        print("（建议点相距远的两点：0 和 100 两个刻度 -> 输入 100）")
        txt = input("毫米 [回车=100] : ").strip()
        real_mm = float(txt) if txt else 100.0
    height_mm = args.height_mm
    if height_mm is None:
        print("")
        print("相机镜头到尺面大约多少毫米？（拿尺子量一下，大概是几本书的高度）")
        txt = input("高度毫米 [回车=300] : ").strip()
        height_mm = float(txt) if txt else 300.0
    print("好：两点 %.1f mm，高度 %.0f mm。接下来按空格冻结，然后点这两个刻度。"
          % (real_mm, height_mm))

    # ---------- get frame ----------
    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
        snap = img
    else:
        cap, frame = open_cam(args.index)
        if cap is None:
            raise SystemExit("no camera opened. close WeChat/QQ/browser camera, "
                             "or try another --index")
        print("live: aim at the ruler, SPACE=freeze  ESC=quit")
        snap = None
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            h, w = frame.shape[:2]
            disp = frame.copy()
            cv2.drawMarker(disp, (w // 2, h // 2), (0, 255, 0), cv2.MARKER_CROSS, 40, 2)
            cv2.putText(disp, "%dx%d  SPACE=freeze  ESC=quit" % (w, h), (12, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow("measure fov - live", disp)
            key = cv2.waitKey(1) & 0xFF
            if key == 32:
                snap = frame.copy()
                break
            if key == 27:
                cap.release()
                cv2.destroyAllWindows()
                return
        cap.release()
        cv2.destroyWindow("measure fov - live")

    # ---------- click 2 points ----------
    clicks.clear()
    win = "click 2 points on the ruler"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)
    while True:
        disp = snap.copy()
        for i, p in enumerate(clicks):
            cv2.circle(disp, p, 6, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (p[0] + 10, p[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        if len(clicks) == 2:
            cv2.line(disp, clicks[0], clicks[1], (0, 0, 255), 3)
        cv2.putText(disp, "clicked %d/2   u=undo  ESC=quit" % len(clicks), (12, 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        cv2.imshow(win, disp)
        key = cv2.waitKey(20) & 0xFF
        if key == 27:
            cv2.destroyAllWindows()
            return
        if key == ord("u") and clicks:
            clicks.pop()
        if len(clicks) == 2:
            break

    # ---------- result, no console input so the window stays alive ----------
    print_report(clicks[0], clicks[1], real_mm, snap.shape, height_mm)
    vis = draw_result(snap, clicks[0], clicks[1], real_mm, height_mm)
    out = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "out", "fov_measured.png")
    d = os.path.dirname(out)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", vis)
    if ok:
        buf.tofile(out)
        print("saved       : %s" % out)
    cv2.imshow(win, vis)
    cv2.waitKey(0)
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
