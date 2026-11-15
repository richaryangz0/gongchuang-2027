#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_scan_geometry.py -- 转盘动态外参与去重的纯几何测试（不需要相机）

口径：docs/接口契约.md「光心与回转中心不共心 -> 动态外参」
    p_t = p_c + b ； p_b = R_z(θ_t + 零位)·p_t + c

判据：
    * 绕点旋转/零位/正方向
    * 已知车系点在某个角度下的板系坐标 -> 反变换回来必须一致（往返）
    * 不确定度：σ_depth 随 d² 增长、σ_lat 随 d 线性增长
    * 角度未知 -> 明确报错，不猜
    * 外参闸门：measured=false 时拒绝，显式允许才放行
    * 同一条柱多个角度 -> 合成一条（n_views 计数），远处另一条保持独立

用法: python3 tests/test_scan_geometry.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import scan_turntable as S  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print("[%s] %-32s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILS.append(name)
    return cond


def close(a, b, tol=1e-6):
    return abs(a - b) <= tol


def main():
    # 1) 绕点旋转
    x, y = S.rotate_about((1.0, 0.0), (0.0, 0.0), math.pi / 2)
    check("rotate_90", close(x, 0.0) and close(y, 1.0), "(%.3f,%.3f)" % (x, y))
    x, y = S.rotate_about((11.0, 10.0), (10.0, 10.0), math.pi / 2)
    check("rotate_about_center", close(x, 10.0) and close(y, 11.0), "(%.3f,%.3f)" % (x, y))
    x, y = S.rotate_about((3.0, 4.0), (0.0, 0.0), 0.0)
    check("rotate_zero", close(x, 3.0) and close(y, 4.0))

    # 2) 往返：车系点 -> 该角度的板系 -> 变换回车系
    extr = {"cam_bx_mm": 10.0, "cam_by_mm": 50.0,
            "axis_x_mm": 0.0, "axis_y_mm": 140.0,
            "zero_offset_deg": 0.0, "sign": 1.0,
            "sigma_lat_mm_at_1m": 15.0, "sigma_lat_mm_per_m": 3.0,
            "sigma_depth_mm_at_1m": 15.0, "measured": False}
    for deg in (0.0, 30.0, 90.0, -45.0):
        th = math.radians(deg)
        car = (600.0, -250.0)
        # 正向：车系 -> 转盘系 -> 板系
        px = car[0] - extr["axis_x_mm"]
        py = car[1] - extr["axis_y_mm"]
        rx, ry = S.rotate_about((px, py), (0.0, 0.0), -th)
        board = (rx - extr["cam_bx_mm"], ry - extr["cam_by_mm"])
        obs = S._Obs(board[0], board[1], range_mm=400.0)
        x, y, az, slat, sdep = S.observation_to_car(obs, th, extr)
        check("roundtrip_%+d_deg" % deg, close(x, car[0], 1e-6) and close(y, car[1], 1e-6),
              "(%.3f,%.3f)" % (x, y))

    # 3) 零位偏置与正方向：θ_car = 零位 + sign·θ_raw（2026-11-15 审查后统一）
    extr2 = dict(extr, zero_offset_deg=10.0, sign=1.0)
    obs = S._Obs(0.0, 0.0, range_mm=100.0)
    x, y, *_ = S.observation_to_car(obs, math.radians(0.0), extr2)
    # b=(10,50) 绕 0 转 10°，再加 c=(0,140)
    want = S.rotate_about((10.0, 50.0), (0.0, 0.0), math.radians(10.0))
    check("zero_offset_applied",
          close(x, want[0]) and close(y, want[1] + 140.0),
          "(%.3f,%.3f)" % (x, y))

    # sign=-1 只翻转编码器方向，**不**连带取反零位：θ = 10° + (-1)·30° = -20°
    extr3 = dict(extr, zero_offset_deg=10.0, sign=-1.0)
    x, y, *_ = S.observation_to_car(obs, math.radians(30.0), extr3)
    want3 = S.rotate_about((10.0, 50.0), (0.0, 0.0), math.radians(-20.0))
    check("sign_flips_raw_only",
          close(x, want3[0]) and close(y, want3[1] + 140.0),
          "(%.3f,%.3f)" % (x, y))

    # 4) 不确定度随距离
    o1 = S._Obs(0.0, 0.0, range_mm=1000.0)
    o2 = S._Obs(0.0, 0.0, range_mm=2000.0)
    _, _, _, l1, d1 = S.observation_to_car(o1, 0.0, extr)
    _, _, _, l2, d2 = S.observation_to_car(o2, 0.0, extr)
    check("sigma_depth_quadratic", close(d2 / max(d1, 1e-9), 4.0, 1e-6),
          "d1=%.1f d2=%.1f" % (d1, d2))
    check("sigma_lat_linear", l2 > l1, "l1=%.1f l2=%.1f" % (l1, l2))

    # 5) 角度未知必须报错
    try:
        S.observation_to_car(o1, None, extr)
        check("unknown_angle_raises", False, "没有抛异常")
    except ValueError:
        check("unknown_angle_raises", True, "ValueError")

    # 6) 外参闸门
    ok, msg = S.require_extrinsics(extr, allow_placeholder=False)
    check("gate_blocks_unmeasured", not ok, msg[:40])
    ok, msg = S.require_extrinsics(extr, allow_placeholder=True)
    check("gate_allows_placeholder", ok)
    ok, _ = S.require_extrinsics(dict(extr, measured=True))
    check("gate_passes_measured", ok)
    ok, _ = S.require_extrinsics(None)
    check("gate_blocks_missing_file", not ok)

    # 7) 聚类
    pts = [(0.0, 0.0), (10.0, 10.0), (200.0, 0.0), (205.0, 5.0)]
    groups = S.cluster(pts, 40.0)
    check("cluster_two_groups", len(groups) == 2, "groups=%d" % len(groups))
    check("cluster_membership", sorted(len(g) for g in groups) == [2, 2])

    # 8) 同一条柱三个角度 -> 一条；另一条独立
    car = (500.0, -300.0)
    obs_list = []
    for deg in (0.0, 20.0, 40.0):
        th = math.radians(deg)
        px, py = car[0] - extr["axis_x_mm"], car[1] - extr["axis_y_mm"]
        rx, ry = S.rotate_about((px, py), (0.0, 0.0), -th)
        obs_list.append((S._Obs(rx - extr["cam_bx_mm"], ry - extr["cam_by_mm"],
                                range_mm=900.0, conf=0.8), th))
    far = (900.0, 400.0)
    px, py = far[0] - extr["axis_x_mm"], far[1] - extr["axis_y_mm"]
    rx, ry = S.rotate_about((px, py), (0.0, 0.0), -math.radians(10.0))
    obs_list.append((S._Obs(rx - extr["cam_bx_mm"], ry - extr["cam_by_mm"],
                            range_mm=1100.0, conf=0.7), math.radians(10.0)))

    merged = S.scan(obs_list, extr)
    check("scan_two_targets", len(merged) == 2, "n=%d" % len(merged))
    near = [o for o in merged if abs(o.x_mm - 500.0) < 60 and abs(o.y_mm + 300.0) < 60]
    check("scan_merges_views", len(near) == 1 and near[0].n_views == 3,
          "n_views=%s" % ([o.n_views for o in merged],))
    if near:
        check("scan_position", abs(near[0].x_mm - 500.0) < 2 and abs(near[0].y_mm + 300.0) < 2,
              "(%.1f,%.1f)" % (near[0].x_mm, near[0].y_mm))
        check("scan_ttl", near[0].ttl_s > 0, "%.2f" % near[0].ttl_s)

    # 9) 角度未知的观测被丢弃（不猜）
    dropped = S.scan([(S._Obs(0.0, 0.0), None)] + obs_list[:1], extr)
    check("scan_drops_unknown_angle", all(o.n_views == 1 for o in dropped) and dropped,
          "n=%d" % len(dropped))

    print("\n=== %s ===" % ("全部通过" if not FAILS else "有失败项: %s" % FAILS))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
