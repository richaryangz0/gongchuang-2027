#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_qr_synthetic.py -- 二维码检测的无相机自检

覆盖:
    case1 清晰码（居中）      -> 解出正确文本，中心误差 < 5 mm，retry=0
    case2 旋转+模糊+噪声      -> 仍能解出（走升级路径）
    case3 缩小到 ~120px       -> 走"裁切放大"路径仍能解出
    case4 空图               -> 不解出（无假阳性）
    case5 投票逻辑            -> 5 帧 3 一致才认；单帧噪声不认

说明: 码图来自 tests/fixtures/qr_452.png（由 cv2.QRCodeEncoder 生成，带静区），
      所以不依赖 OpenCV 是否带 QRCodeEncoder。

用法: python3 tests/test_qr_synthetic.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_qr  # noqa: E402

MM_PER_PX = 0.3247
W, H = 1280, 720
TEXT = "452+321+254+312"


def make_meta():
    s = MM_PER_PX
    return {"H": np.array([[s, 0.0, -100.0 * s],
                           [0.0, -s, 620.0 * s],
                           [0.0, 0.0, 1.0]], np.float64),
            "resolution": [W, H], "h_calib_mm": 300.0,
            "board_size_mm": [400.0, 200.0], "optical_axis": [100.0, 100.0]}


def mm2px(meta, x_mm, y_mm):
    inv = np.linalg.inv(meta["H"])
    p = inv @ np.array([x_mm, y_mm, 1.0])
    return p[0] / p[2], p[1] / p[2]


def load_fixture():
    p = os.path.join(HERE, "fixtures", "qr_452.png")
    img = cv2.imdecode(np.fromfile(p, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
    if img is None:
        raise SystemExit("缺少 fixture: %s" % p)
    return img


def qr_backend_available():
    """这个 OpenCV 有没有二维码解码后端。

    Ubuntu 22.04 的 python3-opencv 没链 QUIRC：detectAndDecode 永远返回空串，
    控制台打 "Library QUIRC is not linked. No decoding is performed."。
    目标基线是 24.04（有后端），22.04 属过渡环境。

    注意：这里用"fixture 能否解出 TEXT"当探针——**fixture 本身损坏**也会返回 False，
    所以 SKIP 文案里同时列出两种可能，并要求 24.04/CI 出现即排查（那里不该跳过）。
    """
    try:
        img = load_fixture()
    except SystemExit:
        return False
    txt, _, _ = cv2.QRCodeDetector().detectAndDecode(img)
    return TEXT in (txt or "")


def blank(seed=0):
    img = np.full((H, W, 3), 235, np.uint8)
    rng = np.random.default_rng(seed)
    img = np.clip(img.astype(np.int16) + rng.normal(0, 1.2, img.shape), 0, 255).astype(np.uint8)
    return img


def paste(img, qr, cx_mm, cy_mm, meta, side_px):
    q = cv2.resize(qr, (side_px, side_px), interpolation=cv2.INTER_NEAREST)
    q3 = cv2.cvtColor(q, cv2.COLOR_GRAY2BGR)
    u, v = mm2px(meta, cx_mm, cy_mm)
    x0, y0 = int(u - side_px / 2), int(v - side_px / 2)
    x1, y1 = x0 + side_px, y0 + side_px
    if x0 < 0 or y0 < 0 or x1 > W or y1 > H:
        raise SystemExit("二维码超出画面")
    img[y0:y1, x0:x1] = q3
    return img, (u, v)


def save(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))


def run_case(name, img, meta, expect_text, expect_uv=None, tol_mm=5.0, expect_max_retry=2, expect_min_retry=0):
    qr = detect_qr.detect_qr(img, meta)
    ok = True
    detail = ""
    if expect_text is None:
        ok = qr is None
        detail = "none" if qr is None else "误检 %r" % qr.text
    else:
        if qr is None:
            ok, detail = False, "没解出"
        else:
            ok = (qr.text == expect_text)
            detail = "text=%r retry=%d %.0fms" % (qr.text, qr.retry, qr.ms)
            if ok and expect_uv is not None:
                d = math.hypot(qr.cx_mm - expect_uv[0], qr.cy_mm - expect_uv[1])
                ok = d <= tol_mm
                detail += " 中心偏 %.1fmm" % d
            if ok and qr.retry > expect_max_retry:
                ok = False
                detail += " (retry 超预期)"
            if ok and qr.retry < expect_min_retry:
                ok = False
                detail += " (没走到升级路径)"
    print("[%s] %-16s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def case_voting():
    v = detect_qr.QrVoter(n=5, k=3)
    seq = ["A", "", "A", "B", "A"]      # 第5帧时 A=3 -> 认 A
    out = [v.push(s) for s in seq]
    ok1 = out[:4] == [None, None, None, None] and out[4] == "A"

    v2 = detect_qr.QrVoter(n=5, k=3)
    seq2 = ["", "A", "", "A", ""]       # A 只有 2 次 -> 不认
    out2 = [v2.push(s) for s in seq2]
    ok2 = all(x is None for x in out2)

    v3 = detect_qr.QrVoter(n=5, k=3)
    seq3 = ["B", "B", "B", "", ""]
    out3 = [v3.push(s) for s in seq3]
    ok3 = out3[2] == "B"

    ok = ok1 and ok2 and ok3
    print("[%s] %-16s %s" % ("PASS" if ok else "FAIL", "voting",
                             "5帧3一致才认 / 2次不认 / 连续3次立即认" if ok else
                             "out=%s out2=%s out3=%s" % (out, out2, out3)))
    return ok


def main():
    if not qr_backend_available():
        print("[SKIP] qr_backend  OpenCV %s 无二维码解码后端（QUIRC 未链接）或 fixture 不可解；"
              "22.04 属已知情况，24.04/CI 出现此行 = 环境异常，必须排查；跳过不算通过"
              % cv2.__version__)
        return 0
    meta = make_meta()
    qr = load_fixture()
    ok = True

    img, uv = paste(blank(1), qr, 200.0, 100.0, meta, side_px=240)
    save(os.path.join(HERE, "_qr1_clean.png"), img)
    ok &= run_case("clean_center", img, meta, TEXT, (200.0, 100.0), expect_max_retry=0)

    big = paste(blank(2), qr, 200.0, 100.0, meta, side_px=260)[0]
    M = cv2.getRotationMatrix2D((640, 360), 17.0, 1.0)
    rot = cv2.warpAffine(big, M, (W, H), borderValue=(235, 235, 235))
    rot = cv2.GaussianBlur(rot, (5, 5), 0)
    rot = cv2.convertScaleAbs(rot, alpha=1.0, beta=-10)
    save(os.path.join(HERE, "_qr2_rot.png"), rot)
    ok &= run_case("rotated_blur", rot, meta, TEXT)

    small, uv2 = paste(blank(3), qr, 200.0, 100.0, meta, side_px=120)
    save(os.path.join(HERE, "_qr3_small.png"), small)
    ok &= run_case("small_crop_zoom", small, meta, TEXT, (200.0, 100.0), tol_mm=8.0)

    save(os.path.join(HERE, "_qr4_blank.png"), blank(4))
    ok &= run_case("blank", blank(4), meta, None)

    tiny = paste(blank(5), qr, 200.0, 100.0, meta, side_px=60)[0]
    save(os.path.join(HERE, "_qr5_tiny.png"), tiny)
    ok &= run_case("tiny_60px", tiny, meta, TEXT, tol_mm=10.0, expect_min_retry=1)

    # 低对比度：直接解失败 -> Otsu（lvl=1）或裁切放大（lvl=2）
    lc = paste(blank(6), qr, 200.0, 100.0, meta, side_px=60)[0]
    lc = np.clip(lc.astype(np.float32) * 0.55 + 70, 0, 255).astype(np.uint8)
    save(os.path.join(HERE, "_qr6_lowcontrast.png"), lc)
    ok &= run_case("low_contrast_60px", lc, meta, TEXT, tol_mm=10.0, expect_min_retry=1)

    too = paste(blank(7), qr, 200.0, 100.0, meta, side_px=45)[0]
    save(os.path.join(HERE, "_qr7_toosmall.png"), too)
    ok &= run_case("too_small_45px", too, meta, None)

    ok &= case_voting()

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
