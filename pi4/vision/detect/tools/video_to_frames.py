#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""video_to_frames.py -- 从录像按间隔抽帧成 PNG（做真图评测集/回放用）

用法:
    python3 tools/video_to_frames.py --video E:/camdata/test01.avi --every 15
    python3 tools/video_to_frames.py --video x.avi --every 10 --max 20 --out data/frames

输出:
    <out>/<视频名>_<帧号>.png     例: data/frames/test01_0000.png
    每个文件打一行 mean/sharp —— 方便挑"清晰、不暗"的帧进评测集

为什么要抽帧而不是直接评测视频:
    评测的每一帧都需要独立真值（目标在哪），而录像里没有标注；
    先把帧抽出来、人工确认/量一次，才能进 cases.json 算误差。
"""
import argparse
import os
import sys

import cv2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--video", required=True, help="输入录像（avi/mp4）")
    ap.add_argument("--every", type=int, default=15, help="每 N 帧取一帧")
    ap.add_argument("--max", type=int, default=0, help="最多取多少张（0=不限）")
    ap.add_argument("--out", default=os.path.join("data", "frames"))
    ap.add_argument("--prefix", default=None, help="文件名前缀（默认用视频名）")
    ap.add_argument("--min-sharp", type=float, default=0.0,
                    help="sharp 低于该值的帧不保存（0=全存）。40 大致能滤掉糊帧")
    args = ap.parse_args()

    if not os.path.exists(args.video):
        print("找不到录像: %s" % args.video)
        return 1

    cap = cv2.VideoCapture(args.video)
    if not cap.isOpened():
        print("打不开录像: %s" % args.video)
        return 1

    fps = cap.get(cv2.CAP_PROP_FPS) or 0.0
    total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    prefix = args.prefix or os.path.splitext(os.path.basename(args.video))[0]
    os.makedirs(args.out, exist_ok=True)

    saved, i = 0, 0
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                break
            if i % max(args.every, 1) == 0:
                g = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                sharp = cv2.Laplacian(g, cv2.CV_64F).var()
                name = "%s_%04d.png" % (prefix, i)
                p = os.path.join(args.out, name)
                keep = sharp >= args.min_sharp
                if keep:
                    ok2, buf = cv2.imencode(".png", frame)
                    if ok2:
                        buf.tofile(p)      # 中文路径安全
                    saved += 1
                print("%-28s frame=%5d  mean=%6.1f  sharp=%7.1f  %s" % (
                    name, i, float(g.mean()), sharp,
                    "saved" if keep else "skip (低于 --min-sharp)"))
                if args.max and saved >= args.max:
                    break
            i += 1
    finally:
        cap.release()

    print("\n共读出 %d 帧（视频 fps=%.1f，总帧数=%d），抽出 %d 张 -> %s"
          % (i, fps, total, saved, args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
