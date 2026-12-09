#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_calib_intr.py -- 内参标定的合成自检（不需要相机、不需要打印）

为什么能测：
    标定 = "已知 3D 物点 + 2D 像点 -> 解 K/D"。合成时 K 是我们自己选的，把板子按
    小孔模型投到图上，再走 calib_intr 的检出 + 标定，解回来的 K 必须等于真值。
    这样相机不在手边也能证明代码是对的。

覆盖：
    * chessboard 端到端（渲染 20 个位姿 -> 检出 -> 标定 -> fx/fy 误差 < 1%）
    * circles 非对称圆点端到端（验证 findCirclesGrid 的排序和物点一一对应）
    * charuco 检出（用板子自己生成的图，验证 4.x/5.x 两套 API 的走法）
    * 带畸变的数值测试（projectPoints 生成带 D 的像点 -> calibrateCamera 解回 K）

用法: python tests/test_calib_intr.py
"""
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import calib_intr as ci  # noqa: E402

SHAPE = (720, 1280)
K_TRUE = np.array([[900.0, 0.0, 640.0],
                   [0.0, 930.0, 360.0],
                   [0.0, 0.0, 1.0]])
PPM = 5.0          # 纹理像素/毫米
D0 = np.zeros(5)


def check(name, cond, detail=""):
    print("[%s] %-30s %s" % ("PASS" if cond else "FAIL", name, detail))
    return bool(cond)


# ---------------------------------------------------------------- 合成渲染

def render(tex, ppm, R, t, off_mm):
    """把平面纹理按 pinhole 相机投到图上（D=0，逆映射逐像素采样）。

    off_mm：纹理四周留白（毫米）。物点 (0,0) 在纹理里不是第 0 行/列，必须带上这个偏移，
    否则整块板会平移半个格——棋盘格看不出来（一格 = 25mm 平移后图案不变），圆点会直接错位。
    """
    h, w = SHAPE
    u, v = np.meshgrid(np.arange(w, dtype=np.float64), np.arange(h, dtype=np.float64))
    d = np.stack([(u - K_TRUE[0, 2]) / K_TRUE[0, 0],
                  (v - K_TRUE[1, 2]) / K_TRUE[1, 1],
                  np.ones_like(u)], axis=-1)
    n = R[:, 2]
    denom = d @ n
    s = (n @ t) / np.where(np.abs(denom) < 1e-9, 1e-9, denom)
    Xb = (s[..., None] * d - t) @ R
    th = tex.shape[0]
    mx = ((off_mm + Xb[..., 0]) * ppm).astype(np.float32)
    my = (th - (off_mm + Xb[..., 1]) * ppm).astype(np.float32)
    img = cv2.remap(tex, mx, my, cv2.INTER_LINEAR,
                    borderMode=cv2.BORDER_CONSTANT, borderValue=255)
    img[(s <= 0) | (denom <= 0)] = 255
    return img


def chess_tex(cols, rows, sq, margin_mm=25.0):
    bw, bh = (cols + 1) * sq, (rows + 1) * sq
    tw, th = int((bw + 2 * margin_mm) * PPM), int((bh + 2 * margin_mm) * PPM)
    tex = np.full((th, tw), 255, np.uint8)
    ox, oy = margin_mm * PPM, margin_mm * PPM
    for i in range(rows + 1):
        for j in range(cols + 1):
            if (i + j) % 2 == 0:
                x0 = int(ox + j * sq * PPM)
                x1 = int(ox + (j + 1) * sq * PPM)
                y0 = int(oy + (rows - i) * sq * PPM)
                y1 = int(oy + (rows - i + 1) * sq * PPM)
                tex[y0:y1, x0:x1] = 0
    return tex, bw, bh, (bw / 2, bh / 2)


def circles_tex(cols, rows, pitch, row_pitch, dot=0.4, margin_mm=10.0):
    bw = pitch * (cols - 1) + pitch / 2.0
    bh = row_pitch * (rows - 1)
    tw, th = int((bw + 2 * margin_mm) * PPM), int((bh + 2 * margin_mm) * PPM)
    tex = np.full((th, tw), 255, np.uint8)
    r = max(2, int(pitch * dot / 2.0 * PPM))
    for i in range(rows):
        for j in range(cols):
            x = margin_mm * PPM + (j * pitch + (i % 2) * pitch / 2.0) * PPM
            y = margin_mm * PPM + (bh - i * row_pitch) * PPM
            cv2.circle(tex, (int(x), int(y)), r, 0, -1, cv2.LINE_AA)
    return tex, bw, bh, (bw / 2, bh / 2)


def pose_row(deg, z, dx, dy, center):
    R, _ = cv2.Rodrigues(np.radians(np.asarray(deg, np.float64)))
    t = np.array([dx, dy, z], np.float64) - R @ np.array([center[0], center[1], 0.0])
    return R, t


def visible(R, t, bw, bh, margin=20.0):
    """板子四角（含边）是否都在画面内、且在相机前方。"""
    pts = np.array([[0, 0, 0], [bw, 0, 0], [bw, bh, 0], [0, bh, 0]], np.float64)
    proj, _ = cv2.projectPoints(pts, cv2.Rodrigues(R)[0], t, K_TRUE, D0)
    proj = proj.reshape(-1, 2)
    if np.any(proj[:, 0] < margin) or np.any(proj[:, 0] > SHAPE[1] - margin):
        return False
    if np.any(proj[:, 1] < margin) or np.any(proj[:, 1] > SHAPE[0] - margin):
        return False
    cam = (R @ pts.T).T + t
    return bool(np.all(cam[:, 2] > 50))


def collect(n, tex, bw, bh, center, rng, cfg, square, row_pitch=None,
            zrange=(380.0, 460.0), off_mm=25.0, tilt=25.0):
    objpoints, imgpoints = [], []
    tries = 0
    while len(objpoints) < n and tries < n * 40:
        tries += 1
        deg = [rng.uniform(-tilt, tilt), rng.uniform(-tilt, tilt), rng.uniform(-20, 20)]
        R, t = pose_row(deg, rng.uniform(*zrange), rng.uniform(-25, 25),
                        rng.uniform(-25, 25), center)
        if not visible(R, t, bw, bh):
            continue
        img = render(tex, PPM, R, t, off_mm)
        res = ci.detect(img, cfg, square, None, row_pitch)
        if res is None:
            continue
        objpoints.append(res[0])
        imgpoints.append(res[1])
    return objpoints, imgpoints


# ---------------------------------------------------------------- 测试项

def test_chessboard():
    print("\n-- chessboard 9x6 --")
    cfg = ci.parse_board("chessboard:9x6")
    tex, bw, bh, center = chess_tex(cfg["cols"], cfg["rows"], 25.0)
    rng = np.random.default_rng(7)
    # off_mm = 留白 + 一格：物点 (0,0) 是第一个内角点，不是板边。
    # 姿态要够散（倾斜 ±40°、深度 300~600 mm），否则主点 cx/cy 是弱约束，
    # 会解到偏十几像素的局部解（2026-12-09 实测：窄范围 cx=620.86）。
    objp, imgp = collect(20, tex, bw, bh, center, rng, cfg, 25.0,
                         zrange=(300.0, 600.0), off_mm=50.0, tilt=40.0)
    ok = check("detected_views", len(objp) == 20, "%d/20" % len(objp))
    if not ok:
        return False
    res = ci.calibrate(objp, imgp, SHAPE)
    K = res["K"]
    ok &= check("rms_px", res["rms"] < 0.5, "%.4f" % res["rms"])
    ok &= check("fx_err", abs(K[0, 0] - 900.0) / 900.0 < 0.01,
                "fx=%.2f (true 900)" % K[0, 0])
    ok &= check("fy_err", abs(K[1, 1] - 930.0) / 930.0 < 0.01,
                "fy=%.2f (true 930)" % K[1, 1])
    ok &= check("cx_err_px", abs(K[0, 2] - 640.0) < 6.0, "cx=%.2f" % K[0, 2])
    ok &= check("cy_err_px", abs(K[1, 2] - 360.0) < 6.0, "cy=%.2f" % K[1, 2])
    return ok


def test_circles():
    print("\n-- circles 11x4 (asymmetric) --")
    cfg = ci.parse_board("circles:11x4")
    pitch = 20.0
    tex, bw, bh, center = circles_tex(cfg["cols"], cfg["rows"], pitch, pitch / 2.0)
    rng = np.random.default_rng(11)
    objp, imgp = collect(16, tex, bw, bh, center, rng, cfg, pitch, row_pitch=pitch / 2.0,
                         zrange=(300.0, 380.0), off_mm=10.0)
    ok = check("detected_views", len(objp) == 16, "%d/16" % len(objp))
    if not ok:
        return False
    res = ci.calibrate(objp, imgp, SHAPE)
    K = res["K"]
    ok &= check("rms_px", res["rms"] < 0.5, "%.4f" % res["rms"])
    ok &= check("fx_err", abs(K[0, 0] - 900.0) / 900.0 < 0.015,
                "fx=%.2f" % K[0, 0])
    return ok


def _charuco_image(board, aruco, out_size, margin):
    """生成 charuco 板图；当前 OpenCV 画不了就返回 None（由调用方 skip）。

    - 4.7+ ：board.generateImage(...)
    - 4.5/4.6：没有 generateImage；drawPlanarBoard / board.draw 在 CharucoBoard 上
      会段错误（OpenCV 自身问题，实测 rc=139），不能拿来造图。
    """
    if hasattr(board, "generateImage"):
        return board.generateImage(out_size, marginSize=margin)
    return None


def test_charuco():
    print("\n-- charuco 5x7 (detection only) --")
    cfg = ci.parse_board("charuco:5x7")
    cfg["dict"] = "DICT_4X4_50"
    aruco, d, board = ci.build_charuco(cfg, 40.0, 20.0)
    out_size = (int(5 * 40 * PPM), int(7 * 40 * PPM))
    img = _charuco_image(board, aruco, out_size, 40)
    if img is None:
        print("[SKIP] charuco_board_image  OpenCV %s 没有可用的造图 API"
              "（generateImage 是 4.7+；4.6 的 draw 会崩），本条跳过不算通过"
              % cv2.__version__)
        return None
    res = ci.detect(img, cfg, 40.0, 20.0)
    ok = check("charuco_detected", res is not None)
    if res is None:
        return False
    n_corners = res[1].shape[0]
    total = (cfg["cols"] - 1) * (cfg["rows"] - 1)   # 内角点数；4.5/4.6 没有 getChessboardCorners()
    ok &= check("corner_count", 6 <= n_corners <= total, "%d/%d" % (n_corners, total))
    ok &= check("obj_mm_units", float(res[0][:, :2].max()) > 50.0,
                "max=%.1f mm" % float(res[0][:, :2].max()))
    return ok


def test_chessboard_shading():
    """光照不均匀时必须靠 ADAPTIVE_THRESH|NORMALIZE_IMAGE 才检得到。

    这条专门锁一个回归：findChessboardCorners 的 flags 若按位置参数传给第三个形参
    （corners），标志会被忽略——干净合成图照样过，现场一有阴影就全 MISS。
    """
    print("\n-- chessboard shading (flags) --")
    cfg = ci.parse_board("chessboard:9x6")
    tex, bw, bh, center = chess_tex(cfg["cols"], cfg["rows"], 25.0)
    R, t = pose_row([10, -14, 5], 420.0, 10.0, 5.0, center)
    img = render(tex, PPM, R, t, 25.0)
    h, w = img.shape
    gx = np.linspace(0.35, 1.0, w, dtype=np.float32)[None, :]
    gy = np.linspace(0.55, 1.0, h, dtype=np.float32)[:, None]
    shaded = np.clip(img.astype(np.float32) * (gx * gy), 0, 255).astype(np.uint8)
    ok = check("detect_under_shading", ci.detect(shaded, cfg, 25.0) is not None)
    return ok


def test_distortion_numeric():
    print("\n-- distortion recovery (numeric) --")
    cols, rows, sq = 9, 6, 25.0
    obj = ci.object_points(ci.parse_board("chessboard:9x6"), sq)
    K = K_TRUE.copy()
    D = np.array([-0.12, 0.06, 0.0008, -0.0005, 0.0])
    rng = np.random.default_rng(3)
    objpoints, imgpoints = [], []
    for _ in range(25):
        deg = [rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(-30, 30)]
        R, _ = cv2.Rodrigues(np.radians(np.asarray(deg, np.float64)))
        t = np.array([rng.uniform(-30, 30), rng.uniform(-30, 30), rng.uniform(350, 500)])
        proj, _ = cv2.projectPoints(obj, cv2.Rodrigues(R)[0], t, K, D)
        proj = proj.reshape(-1, 2).astype(np.float32)
        if np.any(proj < 5) or np.any(proj[:, 0] > SHAPE[1] - 5) or np.any(proj[:, 1] > SHAPE[0] - 5):
            continue
        objpoints.append(obj.copy())
        imgpoints.append(proj.reshape(-1, 1, 2))
    ok = check("views", len(objpoints) >= 15, "%d" % len(objpoints))
    if not ok:
        return False
    res = ci.calibrate(objpoints, imgpoints, SHAPE)
    K2 = res["K"]
    ok &= check("rms_px", res["rms"] < 0.2, "%.4f" % res["rms"])
    ok &= check("fx_err", abs(K2[0, 0] - 900.0) / 900.0 < 0.02, "fx=%.2f" % K2[0, 0])
    ok &= check("k1_sign", abs(res["D"].flatten()[0] - D[0]) < 0.05,
                "k1=%.4f (true %.4f)" % (res["D"].flatten()[0], D[0]))
    return ok


def test_units():
    print("\n-- units --")
    cfg = ci.parse_board("circles:11x4")
    op = ci.object_points(cfg, 20.0, row_pitch=10.0)
    ok = check("circles_shape", op.shape == (44, 3), str(op.shape))
    ok &= check("circles_x", abs(op[0, 0]) < 1e-9 and abs(op[1, 0] - 20.0) < 1e-9,
                "x0=%.1f x1=%.1f" % (op[0, 0], op[1, 0]))
    ok &= check("circles_y_row2", abs(op[11, 1] - 10.0) < 1e-9, "y=%.1f" % op[11, 1])
    return ok


def main():
    print("K_TRUE fx=%.1f fy=%.1f cx=%.1f cy=%.1f" % (900.0, 930.0, 640.0, 360.0))
    ok = True
    ok &= test_units()
    ok &= test_chessboard()
    ok &= test_chessboard_shading()
    ok &= test_circles()
    skipped = 0
    r = test_charuco()
    if r is None:            # 当前 OpenCV 画不了 charuco 板图 -> 显式跳过，不算通过
        skipped += 1
    else:
        ok &= r
    ok &= test_distortion_numeric()
    print("\n%s%s" % ("ALL PASS" if ok else "SOME FAILED",
                      "（跳过 %d 项，见上方 [SKIP]）" % skipped if skipped else ""))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
