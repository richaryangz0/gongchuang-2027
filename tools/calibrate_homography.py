#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单应矩阵标定 —— 方案 B 直接单应（决策 #52，修订 #10）
用法: python3 tools/calibrate_homography.py --camera 0 --out config/homography.yaml [--h-calib 350]
流程: 定格一帧 -> 窗口左键点选圆点十字中心 -> 终端输入该点板系物理坐标 x_mm,y_mm
      点数 >= 6 按 s 求解 -> 自动进入 holdout 模式（另摆非标定点验证, 误差 < 5mm 判据）
板系约定: 左上圆点 = (0,0), x+ 沿板横向, y+ 沿板纵向, 单位 mm（写在板边缘）
产物: config/homography.yaml  (H 3x3 / optical_axis 光轴落地点板系坐标 / h_calib_mm / resolution / date)
键盘: s=求解  u=撤销上个点  q=退出
"""
import argparse
import datetime
import os
import sys

import cv2
import numpy as np

clicks = []  # [(u, v)] 像素点选


def on_mouse(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:
        clicks.append((x, y))


def grab_frame(args):
    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    ok, frame = cap.read()
    if not ok or frame is None:
        print('ERROR: camera read failed')
        sys.exit(1)
    # 定格一帧做标定, 释放相机? 不: 保持打开直到结束, 防止分辨率/曝光被其他进程改写
    h, w = frame.shape[:2]
    print('resolution: %dx%d  [!] 标定分辨率必须 = 比赛分辨率(720P)' % (w, h))
    return cap, frame, (w, h)


def solve(img_pts, ground_pts):
    H, _ = cv2.findHomography(np.array(img_pts, np.float64), np.array(ground_pts, np.float64))
    if H is None:
        print('ERROR: findHomography failed (点分布可能共线)')
        return None
    # 重投影残差: 像素点经 H 投到板系, 与输入物理坐标比较
    P = np.hstack([np.array(img_pts, np.float64), np.ones((len(img_pts), 1))]) @ H.T
    P = P[:, :2] / P[:, 2:3]
    err = np.linalg.norm(P - np.array(ground_pts, np.float64), axis=1)
    return H, err


def main():
    ap = argparse.ArgumentParser(description='方案 B 直接单应标定')
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--out', default='config/homography.yaml')
    ap.add_argument('--h-calib', type=float, default=None, help='相机工作高度 mm, 现场卷尺实测')
    args = ap.parse_args()

    cap, snap, (w, h) = grab_frame(args)
    win = 'homography calib  [click dot]  s=solve u=undo q=quit'
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)

    clicks.clear()
    H = None
    while True:
        disp = snap.copy()
        for i, (u, v) in enumerate(clicks):
            cv2.circle(disp, (u, v), 5, (0, 0, 255), -1)
            cv2.putText(disp, str(i + 1), (u + 8, v - 8),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.putText(disp, 'n=%d (>=6, then press s)  s=solve u=undo q=quit' % len(clicks),
                    (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow(win, disp)
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            print('aborted, nothing saved')
            cap.release()
            cv2.destroyAllWindows()
            return
        if key == ord('u'):
            if clicks:
                clicks.pop()
        if key == ord('s'):
            if len(clicks) < 6:
                print('only %d points, need >= 6 (四角+边中+中心)' % len(clicks))
                continue
            img_pts, ground_pts = [], []
            for i, (u, v) in enumerate(clicks):
                s = input('point %d (u=%d,v=%d) -> 板系物理坐标 x_mm,y_mm: ' % (i + 1, u, v)).strip()
                try:
                    x, y = [float(t) for t in s.replace(',', ' ').split()]
                except ValueError:
                    print('格式错误, 重新标 (q 退出后重来)')
                    ground_pts = None
                    break
                img_pts.append([float(u), float(v)])
                ground_pts.append([x, y])
            if not ground_pts:
                continue
            res = solve(img_pts, ground_pts)
            if res is None:
                continue
            H, err = res
            print('标定点重投影误差 mm: mean=%.2f max=%.2f' % (err.mean(), err.max()))
            # 光轴落地点 = H x 主点(640,360)
            p = H @ np.array([w / 2.0, h / 2.0, 1.0])
            p = p[:2] / p[2]
            print('光轴落地点(板系 mm): (%.1f, %.1f)' % (p[0], p[1]))

            # ---- holdout 验证: 另摆 1~2 个非标定圆点, 误差 < 5mm 判据; 分区域检查(离光轴远近) ----
            print('--- holdout: 另摆非标定点, 点选后输入真实坐标; 直接回车结束 ---')
            while True:
                clicks.clear()
                print('在窗口点选 holdout 点(一次一个), 然后回车继续; 空回车 = 结束验证')
                input()
                if not clicks:
                    break
                u, v = clicks[0]
                s = input('holdout (u=%d,v=%d) -> 真实坐标 x_mm,y_mm: ' % (u, v)).strip()
                if not s:
                    break
                gx, gy = [float(t) for t in s.replace(',', ' ').split()]
                q = H @ np.array([float(u), float(v), 1.0])
                q = q[:2] / q[2]
                e = float(np.hypot(q[0] - gx, q[1] - gy))
                d_axis = float(np.hypot(q[0] - p[0], q[1] - p[1]))
                tag = 'CENTER' if d_axis < 150 else 'EDGE'
                print('holdout 反推=(%.1f,%.1f) 误差=%.2f mm  [离光轴 %.0f mm, %s]  %s'
                      % (q[0], q[1], e, d_axis, tag,
                         'PASS(<5)' if e < 5.0 else 'FAIL(>=5)'))
            save_yaml(H, (w, h), p, args)
            print('saved -> %s' % args.out)
            cap.release()
            cv2.destroyAllWindows()
            return


def save_yaml(H, wh, optical, args):
    os.makedirs(os.path.dirname(args.out) or '.', exist_ok=True)
    lines = []
    lines.append('# homography calibration (方案 B, 决策 #52)')
    lines.append('# 像素(px) -> 板系(mm); 板系: 左上圆点=(0,0), x+横向, y+纵向')
    lines.append('# [!] 分辨率绑定: 改分辨率必须重标')
    lines.append('resolution: [%d, %d]' % wh)
    lines.append('h_calib_mm: %s' % ('%.1f' % args.h_calib if args.h_calib else 'null'))
    lines.append('date: "%s"' % datetime.date.today().isoformat())
    lines.append('optical_axis: [%.2f, %.2f]  # 光轴落地点(板系 mm), 运行时目标坐标减它得相对相机偏移'
                 % (optical[0], optical[1]))
    lines.append('H:')
    for r in H.tolist():
        lines.append('  - [%.10f, %.10f, %.10f]' % tuple(r))
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    main()
