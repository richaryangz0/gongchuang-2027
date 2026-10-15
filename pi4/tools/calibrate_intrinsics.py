#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""（可选增强, 决策 #52 默认跳过）棋盘格内参标定
触发条件: 单应 holdout 分区域检查出现"中心 <5mm、边缘 >5mm"畸变特征, 或换更大视场相机
用法: python3 tools/calibrate_intrinsics.py --dir calib_imgs/intr --board 9x6 --square 25 --out config/camera_intrinsics.yaml
采图要求: 20~30 张, 棋盘占画面 1/3~2/3, 覆盖四角与中心, 倾斜 ±30 度, 每张清晰, 棋盘贴硬板
判据: RMS < 1.0 px (< 0.5 优); 自动剔除误差 > 2x 均值的糊张重标一次
[!] 内参标定后必须重做单应标定 (calibrate_homography.py 点选前先 undistort, 传 --intr)
"""
import argparse
import datetime
import glob
import os

import cv2
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True, help='棋盘格采图目录')
    ap.add_argument('--board', default='9x6', help='内角点数 列x行')
    ap.add_argument('--square', type=float, default=25.0, help='方格边长 mm(卡尺实测)')
    ap.add_argument('--out', default='config/camera_intrinsics.yaml')
    args = ap.parse_args()

    bc, br = [int(t) for t in args.board.lower().split('x')]
    pat = (bc, br)
    objp = np.zeros((bc * br, 3), np.float64)
    objp[:, :2] = np.mgrid[0:bc, 0:br].T.reshape(-1, 2) * args.square

    paths = sorted(sum([glob.glob(os.path.join(args.dir, e)) for e in ('*.png', '*.jpg', '*.jpeg')], []))
    if len(paths) < 10:
        print('ERROR: 需要 >= 10 张图, 当前 %d (建议 20~30)' % len(paths))
        return

    objpoints, imgpoints, used = [], [], []
    size = None
    for p in paths:
        img = cv2.imread(p)
        if img is None:
            continue
        size = (img.shape[1], img.shape[0])
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        ok, corners = cv2.findChessboardCorners(gray, pat, None)
        if not ok:
            print('skip (no board):', os.path.basename(p))
            continue
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        objpoints.append(objp)
        imgpoints.append(corners)
        used.append(p)

    if len(objpoints) < 6:
        print('ERROR: 有效图不足 6 张, 检查 --board 参数与采图质量')
        return

    def calib(objp_l, imgp_l):
        rms, K, D, rvecs, tvecs = cv2.calibrateCamera(
            objp_l, imgp_l, size, None, None)
        # 每张图的重投影误差
        errs = []
        for i in range(len(objp_l)):
            proj, _ = cv2.projectPoints(objp_l[i], rvecs[i], tvecs[i], K, D)
            e = cv2.norm(imgp_l[i], proj, cv2.NORM_L2) / len(proj)
            errs.append(e)
        return rms, K, D, errs

    rms, K, D, errs = calib(objpoints, imgpoints)
    print('pass1: n=%d RMS=%.3f px  per-img mean=%.3f max=%.3f'
          % (len(objpoints), rms, float(np.mean(errs)), float(np.max(errs))))

    # 剔除误差 > 2x 均值的糊张重标一次
    thr = 2.0 * float(np.mean(errs))
    keep = [i for i, e in enumerate(errs) if e <= thr]
    if len(keep) < len(errs) and len(keep) >= 6:
        o2 = [objpoints[i] for i in keep]
        i2 = [imgpoints[i] for i in keep]
        rms, K, D, errs = calib(o2, i2)
        print('pass2(剔糊张 %d 张): n=%d RMS=%.3f px'
              % (len(errs) - len(keep), len(o2), rms))

    grade = 'GOOD' if rms < 0.5 else ('OK' if rms < 1.0 else 'FAIL(>1.0, 重采图)')
    print('RMS=%.3f px  [%s]' % (rms, grade))

    os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
    lines = ['# camera intrinsics (棋盘格 %s, 方格 %.1f mm)' % (args.board, args.square),
             '# [!] 分辨率绑定: %dx%d, 改分辨率重标' % size,
             '# [!] 本文件为可选增强(决策 #52); 用它必须重做单应标定',
             'resolution: [%d, %d]' % size,
             'rms_px: %.4f' % rms,
             'n_images: %d' % len(objpoints),
             'date: "%s"' % datetime.date.today().isoformat(),
             'K:']
    for r in K.tolist():
        lines.append('  - [%.10f, %.10f, %.10f]' % tuple(r))
    lines.append('D: [%.10f, %.10f, %.10f, %.10f, %.10f]' % tuple(D.flatten()[:5]))
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('saved -> %s' % args.out)
    print('下一步: 去畸变验证(拍瓷砖缝/门框直线不弯) -> 重做 calibrate_homography.py --intr')


if __name__ == '__main__':
    main()
