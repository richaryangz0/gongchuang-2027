#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""cam_view.py -- 相机实时预览（只看画面，不做检测）

用法:
    python3 tools/cam_view.py --index 0
    python3 tools/cam_view.py --index 1 --width 1280 --height 720

按键:
    q  退出        s  存一张（唯一文件名，不覆盖）      b  连拍 N 张原图
    文件都在 --snapdir（默认 out/captures/）下，保存时终端打印路径、画面浮字确认。

窗口左上角会显示: 分辨率 / 实测 fps / 亮度 mean / 清晰度 sharp
    sharp > 100 清晰   30~100 偏软   < 30 太糊（没对焦或离太近）

WSL 里运行时窗口会通过 WSLg 弹到 Windows 桌面；如果弹不出来见 README 的排错。
"""
import argparse
import os
import platform
import sys
import time

import cv2

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from capture import Capturer  # noqa: E402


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
    if not cap.isOpened():                 # 和 camera.py 一致：参数打开失败退回默认
        cap.release()
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--snapdir", default=None)
    ap.add_argument("--burst", type=int, default=10,
                    help="按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    args = ap.parse_args()

    cap = open_cam(args.index, args.width, args.height)
    if not cap.isOpened():
        print("camera not opened: index %d" % args.index)
        print("WSL 里试：lsusb | grep -i 0c45 ; ls -l /dev/video*")
        return 1

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    code = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))
    print("actual: %dx%d fourcc=%s   按键: q 退出 / s 存图 / b 连拍" % (w, h, code))

    n, t0 = 0, time.perf_counter()
    fps, mean, sharp = 0.0, 0.0, 0.0
    last_stat = 0.0
    shots = Capturer("view", outdir=args.snapdir, burst=args.burst, pos=(10, 96))

    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        n += 1
        now = time.perf_counter()
        if now - last_stat > 0.5:
            last_stat = now
            fps = n / max(now - t0, 1e-9)
            g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            mean = float(g.mean())
            sharp = float(cv2.Laplacian(g, cv2.CV_64F).var())

        vis = frame.copy()
        txt = "%dx%d  %.1f fps  mean=%.0f  sharp=%.0f" % (w, h, fps, mean, sharp)
        cv2.putText(vis, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(vis, txt, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2, cv2.LINE_AA)
        if sharp < 30:
            cv2.putText(vis, "BLURRY", (10, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.imshow("camera", shots.overlay(vis))

        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k in (ord("s"), ord("S")):
            shots.snap(vis)
        elif k in (ord("b"), ord("B")):
            shots.burst(cap, args.burst)

    cap.release()
    cv2.destroyAllWindows()
    print("frames=%d  avg=%.1f fps" % (n, n / max(time.perf_counter() - t0, 1e-9)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
