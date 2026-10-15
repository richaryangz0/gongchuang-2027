#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""颜色阈值调参预览（六色 HSV, OpenCV H 0~179）
用法: python3 tools/detect_preview.py --camera 0 [--intr config/camera_intrinsics.yaml] [--colors config/colors.yaml]
键盘: 1~6 切换调参颜色(1红 2黄 3蓝 4绿 5黑 6浅蓝)  w=保存 colors.yaml  q=退出
检测链: HSV inRange -> findContours -> 面积过滤 -> 圆度 4πA/P^2 -> 最小外接圆圆心 -> 标签
验收: 实际工位光照下连续 30 帧稳定(中心抖动 < 3 px, 颜色不跳变); 开顶灯/关灯各验一次
"""
import argparse
import os
import copy

import cv2
import numpy as np

# 六色 HSV 初值表 (h0,h1,s0,s1,v0,v1); 红占 H 环两端, 用 (170,179)+(0,10) 两段
DEFAULT = {
    'red':    [(170, 179), (0, 10), (100, 255), (80, 255)],
    'yellow': [(20, 35), None, (100, 255), (80, 255)],
    'blue':   [(100, 125), None, (100, 255), (60, 255)],
    'green':  [(40, 80), None, (80, 255), (60, 255)],
    'black':  [(0, 179), None, (0, 255), (0, 50)],
    'lblue':  [(90, 105), None, (30, 120), (150, 255)],  # 浅蓝: 高 V 低 S
}
ORDER = ['red', 'yellow', 'blue', 'green', 'black', 'lblue']


def load_colors(path):
    import yaml
    out = {k: [list(part) if part is not None else None for part in v]
           for k, v in copy.deepcopy(DEFAULT).items()}
    if os.path.exists(path):
        with open(path, 'r', encoding='utf-8') as f:
            d = yaml.safe_load(f) or {}
        for k in ORDER:
            if k in d:
                v = d[k]
                second = [v['h0b'], v['h1b']] if 'h0b' in v and 'h1b' in v else out[k][1]
                out[k] = [[v['h0'], v['h1']], second, [v['s0'], v['s1']], [v['v0'], v['v1']]]
    return out


def make_mask(hsv, spec):
    (h0, h1), h2, (s0, s1), (v0, v1) = spec
    if h2 is None:
        return cv2.inRange(hsv, np.array([h0, s0, v0]), np.array([h1, s1, v1]))
    m1 = cv2.inRange(hsv, np.array([h0, s0, v0]), np.array([h1, s1, v1]))
    m2 = cv2.inRange(hsv, np.array([h2[0], s0, v0]), np.array([h2[1], s1, v1]))
    return m1 | m2


def detect(mask, min_area, min_circ):
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < min_area:
            continue
        p = cv2.arcLength(c, True)
        if p <= 0:
            continue
        circ = 4 * np.pi * a / (p * p)          # 圆度 4πA/P^2
        if circ < min_circ:
            continue
        (x, y), r = cv2.minEnclosingCircle(c)
        out.append((int(x), int(y), r, circ))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--camera', type=int, default=0)
    ap.add_argument('--width', type=int, default=1280)
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--intr', default=None, help='做了内参增强时传入, 启用 undistort')
    ap.add_argument('--colors', default='config/colors.yaml')
    args = ap.parse_args()

    K = D = None
    if args.intr:
        import yaml
        with open(args.intr, 'r', encoding='utf-8') as f:
            d = yaml.safe_load(f)
        K = np.array(d['K'], np.float64)
        D = np.array(d['D'], np.float64)
        print('undistort enabled with', args.intr)

    colors = load_colors(args.colors)
    sel = [0]  # 当前调参色 index

    cap = cv2.VideoCapture(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)

    cv2.namedWindow('ctrl')
    def mk(t, lo, hi):
        def f(v):
            colors[ORDER[sel[0]]][t] = v
        cv2.createTrackbar(t, 'ctrl', lo, hi, f)

    # 滑条作用于当前选中色 (h2 双段红只在 YAML 里维护, 预览用第一段+提示)
    updating = [False]
    controls = [('h0', 0, 0, 179), ('h1', 0, 1, 179), ('s0', 2, 0, 255),
                ('s1', 2, 1, 255), ('v0', 3, 0, 255), ('v1', 3, 1, 255)]
    for label, part, index, maximum in controls:
        def update(value, part=part, index=index):
            if not updating[0]:
                colors[ORDER[sel[0]]][part][index] = value
        cv2.createTrackbar(label, 'ctrl', colors['red'][part][index], maximum, update)
    cv2.createTrackbar('min_area', 'ctrl', 80, 2000, lambda v: None)
    cv2.createTrackbar('min_circ', 'ctrl', 85, 100, lambda v: None)

    print('keys: 1~6=选色(红黄蓝绿黑浅蓝) w=保存 q=退出')
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            continue
        if K is not None:
            frame = cv2.undistort(frame, K, D)
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        min_area = cv2.getTrackbarPos('min_area', 'ctrl')
        min_circ = cv2.getTrackbarPos('min_circ', 'ctrl') / 100.0
        name = ORDER[sel[0]]
        mask = make_mask(hsv, colors[name])
        hits = detect(mask, min_area, min_circ)
        vis = frame.copy()
        for (x, y, r, c) in hits:
            cv2.circle(vis, (x, y), int(r), (0, 255, 0), 2)
            cv2.drawMarker(vis, (x, y), (0, 0, 255), cv2.MARKER_CROSS, 12, 2)
            cv2.putText(vis, '%s c=%.2f' % (name, c), (x + 6, y - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
        cv2.putText(vis, 'tuning: %s   hits=%d   keys 1~6/w/q' % (name, len(hits)),
                    (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imshow('preview', vis)
        cv2.imshow('mask', mask)
        key = cv2.waitKey(30) & 0xFF
        if key == ord('q'):
            break
        elif ord('1') <= key <= ord('6'):
            sel[0] = key - ord('1')
            s = colors[ORDER[sel[0]]]
            updating[0] = True
            for label, part, index, _ in controls:
                cv2.setTrackbarPos(label, 'ctrl', s[part][index])
            updating[0] = False
            print('switch -> %s' % ORDER[sel[0]])
        elif key == ord('w'):
            save(colors, args.colors, min_area, min_circ)
    cap.release()
    cv2.destroyAllWindows()


def save(colors, path, min_area, min_circ):
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    lines = ['# colors.yaml 六色 HSV 上下限 (OpenCV H 0~179); 按任务码 1红 2黄 3蓝 4绿 5黑 6浅蓝',
             '# [!] 光照绑定: 按实际工位光照调(开顶灯), 改光照需复验 30 帧稳定判据',
             'min_area: %d' % min_area,
             'min_circularity: %.2f   # 4πA/P^2' % min_circ]
    for k in ORDER:
        (h0, h1), h2, (s0, s1), (v0, v1) = colors[k]
        if h2 is not None:
            lines.append('%s: {h0: %d, h1: %d, h0b: %d, h1b: %d, s0: %d, s1: %d, v0: %d, v1: %d}'
                         % (k, h0, h1, h2[0], h2[1], s0, s1, v0, v1))
        else:
            lines.append('%s: {h0: %d, h1: %d, s0: %d, s1: %d, v0: %d, v1: %d}'
                         % (k, h0, h1, s0, s1, v0, v1))
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    print('saved -> %s' % path)


if __name__ == '__main__':
    main()
