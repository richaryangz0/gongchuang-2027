#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_golden.py -- 生成黄金图（跨 OpenCV 版本的一致性回归基准）

用法:
    python3 tests/make_golden.py                 # 默认写到 vision/out/golden_1280x720.png
    python3 tests/make_golden.py --out /tmp/g.png

图是确定性生成的（无随机数）: 1280x720、背景 235、3 个深色(35)实心圆
    (200,200) r=40    (640,360) r=60    (1000,500) r=80

用途: 在 cv2 4.5.4(WSL/Pi) 与 5.0.0(开发机) 上跑同一份 detect_circle.py，
      逐字段比对 px / board(mm) / r_px / circ / area。
      基准值见 records/golden-2026-11-01.md。

注意: 用 imencode + tofile 写盘 —— cv2.imwrite 在中文路径下会静默失败。
"""
import argparse
from pathlib import Path

import cv2
import numpy as np

CIRCLES = [(200, 200, 40), (640, 360, 60), (1000, 500, 80)]


def main():
    here = Path(__file__).resolve().parent
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(here.parent / "out" / "golden_1280x720.png"))
    args = ap.parse_args()

    img = np.full((720, 1280, 3), 235, np.uint8)
    for x, y, r in CIRCLES:
        cv2.circle(img, (x, y), r, (35, 35, 35), -1, lineType=cv2.LINE_AA)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if not ok:
        raise SystemExit("imencode failed")
    buf.tofile(str(out))
    print("saved %s (%d bytes)" % (out, buf.size))


if __name__ == "__main__":
    main()
