#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""scan_turntable.py -- 转盘扫描的几何：各角度的柱底观测 -> 车体系 + 去重

口径来自 docs/接口契约.md「障碍物观测几何」的"光心与回转中心不共心 -> 动态外参"：
    光心与回转中心有约 50 mm 固定偏心，转盘转动时相机绕回转中心公转，
    所以"相机系 -> 车体系"**随拍摄时的转盘角变化**，必须按当时角度旋转，
    不能当常数平移补偿：

        p_t = p_c + b                     # p_c: 相机地面系 mm（H 的输出，板系）
        p_b = R_z(θ_t + 零位) · p_t + c   # c: 回转轴在车体系的位置

    若跳过 R_z(θ_t)、把 b 当车体系常数：近处目标的**方位角**误差会明显大于远处
    （表现为横向偏移而不是整体平移）。转角未知时该帧不能用于横向定位，
    只可作"有/无障碍"的存在性判断。

误差形状（同接口契约）：
    横向小、视线方向随距离平方增长（z = f·h/v，δz/δv ∝ z²）。这里按
    σ_depth = σ_1m·(d/1000)²、σ_lat = σ_1m + 斜率·d 的占位模型给出，
    全部待实测；缺省的数值只用于给规划留余量，不是置信区间。

用法:
    python3 scan_turntable.py --demo
    python3 scan_turntable.py --json out/scan.json     # 读多角度观测（格式见下）
"""
import argparse
import json
import math
import os
import sys
from collections import namedtuple

import geo

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config", "turntable.yaml")

CarObstacle = namedtuple(
    "CarObstacle", "x_mm y_mm az_rad s_lat_mm s_depth_mm conf n_views ttl_s")

DEFAULT = {
    "measured": False,
    # 光轴落点（H 的原点）在"以回转轴为原点"的转盘坐标系下的固定位置，mm
    "cam_bx_mm": 0.0,
    "cam_by_mm": 50.0,
    # 回转轴在车体系（激光点原点）的位置，mm
    "axis_x_mm": 0.0,
    "axis_y_mm": 140.0,
    "zero_offset_deg": 0.0,
    "sign": 1.0,
    # 不确定度占位（接口契约：@1.8m 横向 15~30 / 视线 30~80）
    "sigma_lat_mm_at_1m": 15.0,
    "sigma_lat_mm_per_m": 3.0,
    "sigma_depth_mm_at_1m": 15.0,
    # 去重
    "cluster_radius_mm": 40.0,
    "ttl_s": 0.5,
}


def load_cfg(path=None):
    path = CONFIG_PATH if path is None else path
    cfg = dict(DEFAULT)
    if path and os.path.exists(path):
        raw = geo.read_config(path)
        for key, val in raw.items():
            if not isinstance(val, dict):
                cfg[key] = val
    return cfg


def load_extrinsics(path=None):
    """读 config/turntable.yaml；文件不存在返回 None（调用方决定是拒跑还是占位）。"""
    path = CONFIG_PATH if path is None else path
    if not path or not os.path.exists(path):
        return None
    cfg = load_cfg(path)
    cfg["path"] = path
    return cfg


def require_extrinsics(extr, allow_placeholder=False):
    """转盘外参闸门。返回 (ok, msg)；ok=False 时调用方必须停。

    和 geo.require_extrinsics 同一逻辑：没实测就发车系坐标，等于把"板系"当"车系"
    顶给下游，而且看不出来。
    """
    if extr is None:
        if allow_placeholder:
            return True, "无转盘外参，按占位 b=(0,50) c=(0,140) 发（只允许调试）"
        return False, ("没有 config/turntable.yaml：转盘外参缺失，"
                       "发出去的是板系不是车系。先写这个文件，"
                       "或加 --allow-placeholder-turntable 只做链路调试。")
    if extr.get("measured"):
        return True, ("转盘外参已实测 b=(%+.1f,%+.1f) c=(%+.1f,%+.1f) "
                      "零位%+.1f° sign=%+.0f"
                      % (extr["cam_bx_mm"], extr["cam_by_mm"],
                         extr["axis_x_mm"], extr["axis_y_mm"],
                         extr["zero_offset_deg"], extr["sign"]))
    if allow_placeholder:
        return True, "转盘外参未实测（measured: false），按占位值发（只允许调试）"
    return False, ("转盘外参未实测（%s 里 measured: false）。实测后改成 true，"
                   "或加 --allow-placeholder-turntable 只做链路调试。" % extr.get("path"))


def rotate_about(pt, center=(0.0, 0.0), theta_rad=0.0):
    """平面内绕 center 转 theta（与用户系正方向一致：θ=0 沿 x+，正角朝 y+）。"""
    c, s = math.cos(theta_rad), math.sin(theta_rad)
    x = pt[0] - center[0]
    y = pt[1] - center[1]
    return (c * x - s * y + center[0], s * x + c * y + center[1])


def observation_to_car(obs, theta_rad, extr):
    """单条板系观测 -> 车体系 (x, y, az, s_lat, s_depth)。

    obs: 有 cx_mm/cy_mm/range_mm/conf 的对象（detect_obstacle.Obstacle）。
    theta_rad: 拍摄时转盘相对零位的角度；**None 表示角度未知** -> 调用方只能当"有/无"。

    角度约定（2026-11-15 审查后统一，便于手工填外参）：
        θ_car = 零位 + sign · θ_raw
      - 零位（zero_offset_deg）按**车体系**约定度量（转盘机械零位对应的车系角）；
      - sign 只翻转编码器方向（+1/-1），不连带作用到零位。
    """
    if theta_rad is None:
        raise ValueError("转盘角度未知：该帧不能用于横向定位（只可判有/无）")
    b = (float(extr["cam_bx_mm"]), float(extr["cam_by_mm"]))
    axis = (float(extr["axis_x_mm"]), float(extr["axis_y_mm"]))
    theta = math.radians(float(extr["zero_offset_deg"])) + float(extr["sign"]) * float(theta_rad)

    # p_t = p_c + b
    pt = (float(obs.cx_mm) + b[0], float(obs.cy_mm) + b[1])
    # p_b = R(θ)·p_t + c
    rx, ry = rotate_about(pt, (0.0, 0.0), theta)
    x, y = rx + axis[0], ry + axis[1]

    d_m = max(float(obs.range_mm), 0.0) / 1000.0
    s_lat = float(extr["sigma_lat_mm_at_1m"]) + float(extr["sigma_lat_mm_per_m"]) * d_m
    s_depth = float(extr["sigma_depth_mm_at_1m"]) * (d_m ** 2)
    az = math.atan2(y, x)
    return x, y, az, s_lat, s_depth


def cluster(points, radius_mm=None):
    """按距离聚类（单链接）：同一条柱子在多个角度被看到，要合成一个。"""
    radius = float(DEFAULT["cluster_radius_mm"] if radius_mm is None else radius_mm)
    n = len(points)
    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            if math.hypot(points[i][0] - points[j][0],
                          points[i][1] - points[j][1]) <= radius:
                parent[find(i)] = find(j)

    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(i)
    return list(groups.values())


def scan(observations, extr, cfg=None):
    """把 [(Obstacle, theta_rad)] 合成车体系障碍列表。

    - 角度未知的帧直接丢（只保留"有/无"由调用方另判，不在这里猜）；
    - 同一目标多角度命中 -> 聚类，取加权中心与最大置信度，记录命中次数；
    - 不确定度取各观测的**最大值**（保守），不做方差合成（未标定，别假装精确）。
    """
    cfg = load_cfg() if cfg is None else cfg
    converted = []
    for obs, theta in observations:
        if theta is None:
            continue
        x, y, az, s_lat, s_depth = observation_to_car(obs, theta, extr)
        converted.append((x, y, az, s_lat, s_depth, float(obs.conf)))

    out = []
    for group in cluster([(c[0], c[1]) for c in converted],
                         cfg.get("cluster_radius_mm")):
        pts = [converted[i] for i in group]
        w = sum(p[5] for p in pts) or 1.0
        x = sum(p[0] * p[5] for p in pts) / w
        y = sum(p[1] * p[5] for p in pts) / w
        out.append(CarObstacle(
            x_mm=x, y_mm=y, az_rad=math.atan2(y, x),
            s_lat_mm=max(p[3] for p in pts),
            s_depth_mm=max(p[4] for p in pts),
            conf=min(1.0, sum(p[5] for p in pts) / len(pts) + 0.05 * (len(pts) - 1)),
            n_views=len(pts),
            ttl_s=float(cfg["ttl_s"]),
        ))
    out.sort(key=lambda o: math.hypot(o.x_mm, o.y_mm))
    return out


class _Obs:
    """测试/离线时用的最小观测体（只需要三个字段）。"""

    def __init__(self, cx_mm, cy_mm, range_mm=None, conf=0.8):
        self.cx_mm, self.cy_mm = float(cx_mm), float(cy_mm)
        self.range_mm = float(range_mm if range_mm is not None
                              else math.hypot(cx_mm, cy_mm))
        self.conf = float(conf)


def _demo():
    """演示：同一条柱子在 0/30/60° 被看到，另一条只在 0° 出现。"""
    ext = dict(DEFAULT, measured=False)
    target_board = (500.0, 200.0)
    obs = []
    for deg in (0.0, 30.0, 60.0):
        th = math.radians(deg)
        # 反推：车系固定点 -> 该角度的板系坐标（用于造数据）
        xb = target_board[0] - ext["axis_x_mm"]
        yb = target_board[1] - ext["axis_y_mm"]
        rx, ry = rotate_about((xb, yb), (0.0, 0.0), -th)
        obs.append((_Obs(rx - ext["cam_bx_mm"], ry - ext["cam_by_mm"]), th))
    obs.append((_Obs(900.0, 0.0), math.radians(10.0)))
    for o in scan(obs, ext):
        print("car=(%7.1f,%7.1f)mm  az=%+6.1f°  σlat=%.0f σdep=%.0f  conf=%.2f  n=%d"
              % (o.x_mm, o.y_mm, math.degrees(o.az_rad), o.s_lat_mm, o.s_depth_mm,
                 o.conf, o.n_views))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--demo", action="store_true", help="跑一段合成演示（不需要相机）")
    ap.add_argument("--json", default=None,
                    help='多角度观测文件：[{"cx_mm":..,"cy_mm":..,"range_mm":..,'
                         '"conf":..,"theta_deg":..}, ...]')
    ap.add_argument("--extrinsics", default=CONFIG_PATH)
    ap.add_argument("--allow-placeholder-turntable", action="store_true")
    args = ap.parse_args()

    if args.demo:
        _demo()
        return 0

    ext = load_extrinsics(args.extrinsics)
    ok, msg = require_extrinsics(ext, allow_placeholder=args.allow_placeholder_turntable)
    print("转盘外参: " + msg, file=sys.stderr)
    if not ok:
        raise SystemExit("[转盘外参闸门] " + msg)

    if not args.json:
        raise SystemExit("要么 --demo，要么 --json <文件>")
    with open(args.json, "r", encoding="utf-8") as f:
        rows = json.load(f)
    obs = [(_Obs(r["cx_mm"], r["cy_mm"], r.get("range_mm"), r.get("conf", 0.8)),
            math.radians(r["theta_deg"])) for r in rows]
    for o in scan(obs, ext):
        print("car=(%.1f,%.1f)mm az=%+.1f° σlat=%.1f σdep=%.1f conf=%.2f n=%d ttl=%.2f"
              % (o.x_mm, o.y_mm, math.degrees(o.az_rad), o.s_lat_mm, o.s_depth_mm,
                 o.conf, o.n_views, o.ttl_s))
    return 0


if __name__ == "__main__":
    sys.exit(main())
