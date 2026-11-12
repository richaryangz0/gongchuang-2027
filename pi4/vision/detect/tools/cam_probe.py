#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cam_probe.py -- 相机体检：连续读帧，打印亮度随时间的变化，并存首/中/末三帧

用法:
    python3 tools/cam_probe.py --index 0 --seconds 5
    python3 tools/cam_probe.py --index 0 --width 1280 --height 720 --snapdir out

判读:
    * 亮度从 0 一路上升 -> 只是自动曝光在爬，等 1~2 s 再取图即可
    * 亮度一直 ~0    -> 镜头盖/隐私开关/没光，或相机没真正出流
    * fps 明显低于请求值 -> 低光下曝光时间变长（正常现象，但也说明场景太暗）
"""
import argparse
import os
import platform
import sys
import time

import cv2
import numpy as np


def open_cam(index, w, h):
    be = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_V4L2
    params = [cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
              cv2.CAP_PROP_FRAME_WIDTH, w,
              cv2.CAP_PROP_FRAME_HEIGHT, h,
              cv2.CAP_PROP_FPS, 30]
    try:
        cap = cv2.VideoCapture(index, be, params)
    except TypeError:
        cap = cv2.VideoCapture(index, be)
    if not cap.isOpened():                 # 和 camera.py 一致：参数打开失败就退回默认打开
        cap.release()
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def save_png(path, img):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return bool(ok)


def scan_indices(max_index=4, backends=("MSMF", "DSHOW", "ANY")):
    """枚举 index x backend，打印能开的组合（--scan 用）。

    为什么需要：Windows 上相机编号会随插拔顺序变，`--index 1` 只是历史习惯；
    更常见的是"设备根本没连上"，这时 OpenCV 的报错是
    'backend is generally available but can't be used to capture by index'。
    """
    table = []
    for i in range(max_index + 1):
        row = {}
        for name in backends:
            be = getattr(cv2, "CAP_" + name, cv2.CAP_ANY)
            cap = cv2.VideoCapture(i, be)
            ok = cap.isOpened()
            res = ""
            if ok:
                ok2, f = cap.read()
                if ok2 and f is not None:
                    res = "%dx%d" % (f.shape[1], f.shape[0])
                else:
                    res = "no frame"
            cap.release()
            row[name] = (ok, res)
        table.append((i, row))
        line = "index %d : " % i + "  ".join(
            "%s=%s%s" % (n, "OK" if row[n][0] else "-", ("(%s)" % row[n][1]) if row[n][1] else "")
            for n in backends)
        print(line)
    good = [(i, n) for i, row in table for n in backends if row[n][0]]
    print("")
    if good:
        print("可用的 index/backend: " + ", ".join("%d/%s" % g for g in dict.fromkeys(good)))
        return 0
    print("一个都打不开：先查设备管理器里有没有相机（不是 OpenCV 的问题）")
    return 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--snapdir", default="out")
    ap.add_argument("--scan", action="store_true",
                    help="只枚举 index 0~3 x MSMF/DSHOW/ANY，看相机到底在哪个编号")
    args = ap.parse_args()

    if args.scan:
        return scan_indices()

    cap = open_cam(args.index, args.width, args.height)
    if not cap.isOpened():
        print("camera not opened: index %d" % args.index)
        return 1

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    code = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))
    print("actual: %dx%d  fourcc=%s  (requested %dx%d @30)" % (w, h, code, args.width, args.height))

    frames = []
    t0 = time.perf_counter()
    n = 0
    while time.perf_counter() - t0 < args.seconds:
        ok, f = cap.read()
        if not ok:
            continue
        n += 1
        frames.append((n, round((time.perf_counter() - t0) * 1000), f))
        if n % 5 == 0:
            gray = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
            sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
            print("  frame %4d  t=%5d ms  mean=%6.2f  std=%6.2f  sharp=%8.1f"
                  % (n, (time.perf_counter() - t0) * 1000, float(gray.mean()),
                     float(gray.std()), sharp))
    dt = time.perf_counter() - t0
    cap.release()

    print("frames=%d  measured=%.1f fps" % (n, n / dt))
    if not frames:
        print("没读到任何帧")
        return 2

    first = frames[0][2]
    mid = frames[len(frames) // 2][2]
    last = frames[-1][2]
    os.makedirs(args.snapdir, exist_ok=True)
    for tag, img in (("first", first), ("mid", mid), ("last", last)):
        p = os.path.join(args.snapdir, "probe_%s.png" % tag)
        save_png(p, img)
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        print("saved %-28s mean=%6.2f" % (p, float(g.mean())))

    g_last = cv2.cvtColor(last, cv2.COLOR_BGR2GRAY)
    sharp_last = cv2.Laplacian(g_last, cv2.CV_64F).var()
    print("sharpness 末帧 = %.1f  (>100 清晰 / 30~100 偏软 / <30 太糊)" % sharp_last)
    print("")
    if g_last.mean() < 3:
        print("判定: 末帧仍接近全黑 -> 镜头盖/隐私开关/无光，或相机没真正出流")
        return 3
    print("判定: 有画面（末帧 mean=%.1f）-> 首帧黑只是曝光没爬上来，取图前先读 15 帧预热" %
          float(g_last.mean()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
