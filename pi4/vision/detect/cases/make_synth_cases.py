#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_synth_cases.py -- 生成离线评测用的合成用例（图片 + cases.json）

用法:
    python3 cases/make_synth_cases.py            # 写到 cases/synth/
    python3 eval_offline.py --cases cases/synth/cases.json
"""
import json
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

MM_PER_PX = 0.3247
W, H = 1280, 720
OUT = os.path.join(HERE, "synth")

BGR = {1: (40, 40, 220), 2: (40, 220, 230), 3: (220, 60, 40),
       4: (50, 180, 60), 5: (25, 25, 25), 6: (235, 215, 170)}


def make_meta():
    s = MM_PER_PX
    mat = np.array([[s, 0.0, -100.0 * s],
                    [0.0, -s, 620.0 * s],
                    [0.0, 0.0, 1.0]], np.float64)
    return {"H": mat, "resolution": [W, H], "h_calib_mm": 300.0}


def mm2px(meta, x, y):
    inv = np.linalg.inv(meta["H"])
    p = inv @ np.array([x, y, 1.0])
    return p[0] / p[2], p[1] / p[2]


def blank(seed):
    rng = np.random.default_rng(seed)
    img = np.full((H, W, 3), 235, np.uint8).astype(np.int16)
    img = np.clip(img + rng.normal(0, 1.2, img.shape), 0, 255).astype(np.uint8)
    return img


def save(name, img):
    p = os.path.join(OUT, name)
    ok, buf = cv2.imencode(".png", img)
    buf.tofile(p)
    return p


def ring(img, meta, cx, cy, r_mm, width=6):
    u, v = mm2px(meta, cx, cy)
    cv2.circle(img, (int(u), int(v)), int(r_mm / MM_PER_PX), (30, 30, 30), width, cv2.LINE_AA)
    return img


def disk(img, meta, cx, cy, r_mm):
    u, v = mm2px(meta, cx, cy)
    cv2.circle(img, (int(u), int(v)), int(r_mm / MM_PER_PX), (60, 60, 60), -1, cv2.LINE_AA)
    return img


def tri(img, meta, cx, cy, side_mm, color):
    h = side_mm * math.sqrt(3.0) / 2.0
    pts = [(cx - side_mm / 2, cy + h / 3), (cx + side_mm / 2, cy + h / 3), (cx, cy - 2 * h / 3)]
    p = np.array([mm2px(meta, x, y) for x, y in pts], np.int32)
    cv2.fillPoly(img, [p], color, cv2.LINE_AA)
    return img


def main():
    os.makedirs(OUT, exist_ok=True)
    meta = make_meta()
    cases = []

    # ---- ring ----
    img = ring(blank(1), meta, 200.0, 100.0, 40.0)
    cases.append(dict(name="ring_single", kind="ring", image=save("ring_single.png", img),
                      expect=[dict(idx=1, x=200.0, y=100.0, r=40.0)]))

    img = blank(2)
    exp = []
    for i, r in enumerate((20.0, 35.0, 50.0, 65.0, 80.0, 95.0), start=1):
        ring(img, meta, 200.0, 100.0, r)
        exp.append(dict(idx=i, x=200.0, y=100.0, r=r))
    cases.append(dict(name="ring_six", kind="ring", image=save("ring_six.png", img), expect=exp))

    cases.append(dict(name="ring_empty", kind="ring", image=save("ring_empty.png", blank(3)), expect=[]))

    # ---- block ----
    img = blank(4)
    exp = []
    pos = [(60, 120), (120, 120), (180, 120), (240, 120), (60, 60), (120, 60)]
    for cid, (x, y) in zip(range(1, 7), pos):
        # 物块 = 圆柱，俯视是圆（见 technical-route:15/:66）
        u, v = mm2px(meta, x, y)
        cv2.circle(img, (int(round(u)), int(round(v))), int(round(15.0 / MM_PER_PX)),
                   BGR[cid], -1, cv2.LINE_AA)
        exp.append(dict(cid=cid, x=float(x), y=float(y)))
    cases.append(dict(name="block_six", kind="block", image=save("block_six.png", img), expect=exp))

    cases.append(dict(name="block_empty", kind="block", image=save("block_empty.png", blank(5)), expect=[]))

    # ---- disk ----
    img = disk(blank(6), meta, 200.0, 100.0, 60.0)
    cases.append(dict(name="disk_single", kind="disk", image=save("disk_single.png", img),
                      expect=[dict(x=200.0, y=100.0, r=60.0)]))

    cases.append(dict(name="disk_empty", kind="disk", image=save("disk_empty.png", blank(7)), expect=[]))

    # ---- qr ----
    qr_path = os.path.join(ROOT, "tests", "fixtures", "qr_452.png")
    qr = cv2.imdecode(np.fromfile(qr_path, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    side = 240
    q = cv2.resize(qr, (side, side), interpolation=cv2.INTER_NEAREST)
    img = blank(8)
    u, v = mm2px(meta, 200.0, 100.0)
    x0, y0 = int(u - side / 2), int(v - side / 2)
    img[y0:y0 + side, x0:x0 + side] = cv2.cvtColor(q, cv2.COLOR_GRAY2BGR)
    cases.append(dict(name="qr_clean", kind="qr", image=save("qr_clean.png", img),
                      expect_text="452+321+254+312"))

    cases.append(dict(name="qr_empty", kind="qr", image=save("qr_empty.png", blank(9)), expect_text=None))

    spec = dict(H=meta["H"].tolist(), resolution=[W, H], cases=cases)
    p = os.path.join(OUT, "cases.json")
    with open(p, "w", encoding="utf-8") as f:
        json.dump(spec, f, ensure_ascii=False, indent=2)
    print("已生成 %d 个用例 -> %s" % (len(cases), p))
    return 0


if __name__ == "__main__":
    sys.exit(main())
