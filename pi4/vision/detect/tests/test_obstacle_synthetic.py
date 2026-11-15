#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_obstacle_synthetic.py -- 黑色障碍柱检测的合成测试（不需要相机）

合成图按"1 px = 2 mm"造，方便直接算几何：
    H: x_mm = 2u, y_mm = 2(720-v)；光轴落点取像素 (640,360) -> 板系 (1280,720)
    柱 50 mm 宽 = 25 px，100 mm 高 = 50 px

判据：
    * 正常柱 -> 检出，锚点在柱底，板系坐标可对账
    * 横接缝（很扁）-> 拒绝
    * 大块阴影（宽度远超 50 mm）-> 拒绝（地面接触约束）
    * 近端**不按距离过滤**（光轴附近可见目标必须保留；2026-11-15 审查修掉的环状空洞）
    * 远端超过 max_range_mm -> 丢弃
    * 贴边 -> 拒绝

用法: python3 tests/test_obstacle_synthetic.py
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import detect_obstacle as D  # noqa: E402

FAILS = []
W, H = 1280, 720
H_MAT = np.array([[2.0, 0.0, 0.0],
                  [0.0, -2.0, 1440.0],
                  [0.0, 0.0, 1.0]], np.float64)
META = {"H": H_MAT, "resolution": [W, H], "optical_axis": [1280.0, 720.0]}


def check(name, cond, detail=""):
    print("[%s] %-32s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)
    return cond


def floor_img():
    img = np.full((H, W, 3), 200, np.uint8)     # 浅色地胶
    return img


def pillar(img, u_c, v_bottom, w_px=25, h_px=50, shade=20):
    cv2.rectangle(img, (u_c - w_px // 2, v_bottom - h_px),
                  (u_c + w_px // 2, v_bottom), (shade, shade, shade), -1)
    return img


def main():
    cfg = D.load_cfg()

    # 1) 正常柱：底部 v=600 -> y=240；中心 u=300 -> x=600
    img = pillar(floor_img(), 300, 600)
    obs = D.detect_obstacles(img, META, cfg)
    check("pillar_found", len(obs) == 1, "n=%d" % len(obs))
    if obs:
        o = obs[0]
        check("anchor_on_bottom", abs(o.v - 600) <= 3, "v=%.1f" % o.v)
        check("board_x", abs(o.cx_mm - 600) <= 6, "x=%.1f" % o.cx_mm)
        check("board_y", abs(o.cy_mm - 240) <= 6, "y=%.1f" % o.cy_mm)
        check("width_near_50mm", abs(o.w_px - 25) <= 4, "w=%.1f" % o.w_px)
        check("conf_positive", o.conf > 0.3, "conf=%.2f" % o.conf)
        check("range_ok", o.range_mm <= cfg["max_range_mm"], "range=%.1f" % o.range_mm)

    # 2) 横接缝：400x6 的暗线 -> 宽高比太大
    img = floor_img()
    cv2.rectangle(img, (200, 500), (600, 506), (30, 30, 30), -1)
    check("seam_rejected", D.detect_obstacles(img, META, cfg) == [])

    # 3) 大块阴影：200x200 -> 底部宽度远超 50 mm
    img = floor_img()
    cv2.rectangle(img, (500, 300), (700, 500), (60, 60, 60), -1)
    check("shadow_rejected", D.detect_obstacles(img, META, cfg) == [])

    # 4) 近端**不过滤**：柱底正好落在光轴落点（像素 640,360 -> 板系 1280,720）。
    #    这是 2026-11-15 审查修掉的那个 bug：以前按"到光轴落点的距离 < 137 mm"丢弃，
    #    会形成一个以光轴为心的环状空洞，把可见的近场目标静默丢掉。
    img = pillar(floor_img(), 640, 360)
    near = D.detect_obstacles(img, META, cfg)
    check("near_axis_kept", len(near) == 1, "n=%d" % len(near))
    if near:
        check("near_axis_range_small", near[0].range_mm < 60, "range=%.1f" % near[0].range_mm)

    # 5) 远端上限仍然生效：板系 (300,240) 距光轴落点 (1280,720) 约 1091 mm > 1050
    img = pillar(floor_img(), 150, 600)
    check("beyond_max_range_dropped", D.detect_obstacles(img, META, cfg) == [])

    # 5) 贴边：柱子在画面左缘
    img = pillar(floor_img(), 12, 600)
    check("border_rejected", D.detect_obstacles(img, META, cfg) == [])

    # 6) 两根柱子应各自检出
    img = pillar(pillar(floor_img(), 300, 600), 900, 620)
    obs = D.detect_obstacles(img, META, cfg)
    check("two_pillars", len(obs) == 2, "n=%d" % len(obs))

    # 7) 阈值可配：把地板压暗到阈值以下，本来该"全暗"没有轮廓可分离
    cfg2 = D.load_cfg()
    cfg2["v_max"] = 5
    cfg2["use_adaptive"] = False
    img = floor_img()
    img[:] = 60                                  # 整幅都暗于 70 -> 不再是"暗柱+亮地"
    check("threshold_configurable",
          D.detect_obstacles(img, META, cfg2) == [])

    print("\n=== %s ===" % ("全部通过" if not FAILS else "有失败项: %s" % FAILS))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
