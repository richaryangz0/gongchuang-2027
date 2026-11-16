#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""grasp_geom.py -- V2 抓取/放环的纯几何（相机系，mm / px）

不依赖 OpenCV、不读配置、不碰串口；只做四件事：

    1. top_face_range_mm(f, D, d)          顶面直径 -> 相机到顶面距离 Z
    2. camera_xyz_mm(u, v, f, cx, cy, z)   像素 -> 相机系 XYZ
    3. servo_target_px(f, cx, cy, bx, by, z) 夹爪中心在画面上的目标像素
    4. servo_error_px(u, v, u*, v*)         目标像素 - 当前像素

坐标约定（与 docs/接口契约.md 的相机系一致）：
    x 向右、y 向下、z 沿光轴向前；单位 mm；像素原点左上。
    b=(bx,by) 是夹爪中心相对相机光心的横向偏移（相机系、mm），
    b 的 z 分量不影响像素目标，调用方只传横向两项。

公式：
    Z = f * D / d                      # D=顶面真实直径，d=图像直径(px)
    X = (u-cx) * Z / f
    Y = (v-cy) * Z / f
    u* = cx + f * bx / Z
    v* = cy + f * by / Z

注意：
    * f 用水平焦距（像素）；fx/fy 明显不等时，本模块只做近似，等内参标定后再扩展。
    * servo_error = 目标 - 当前；由外环/机构方向决定怎么用，本模块不写死符号。
    * 这是 V2 的几何层，不改变 H/外参/obs 协议；协议扩展属 P2。
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

DEFAULT_FACE_DIAMETER_MM = 30.0  # 初赛物块顶面 Φ30


def _finite(name, value):
    try:
        v = float(value)
    except (TypeError, ValueError):
        raise ValueError("%s 必须是数字，收到 %r" % (name, value))
    if not math.isfinite(v):
        raise ValueError("%s 必须是有限值，收到 %r" % (name, value))
    return v


def _positive(name, value):
    v = _finite(name, value)
    if v <= 0.0:
        raise ValueError("%s 必须 > 0，收到 %r" % (name, v))
    return v


def top_face_range_mm(f_px, face_diameter_mm, diameter_px):
    """顶面直径反解相机到顶面距离：Z = f * D / d（mm）。"""
    f = _positive("f_px", f_px)
    face = _positive("face_diameter_mm", face_diameter_mm)
    diam = _positive("diameter_px", diameter_px)
    return f * face / diam


def camera_xyz_mm(u, v, f_px, cx, cy, z_mm):
    """像素 + 深度 -> 相机系 (X, Y, Z)，mm。"""
    f = _positive("f_px", f_px)
    z = _positive("z_mm", z_mm)
    u = _finite("u", u)
    v = _finite("v", v)
    cx = _finite("cx", cx)
    cy = _finite("cy", cy)
    return ((u - cx) * z / f, (v - cy) * z / f, z)


def servo_target_px(f_px, cx, cy, bx_mm, by_mm, z_mm):
    """夹爪中心在画面上的目标像素：u* = cx + f*bx/Z，v* = cy + f*by/Z。"""
    f = _positive("f_px", f_px)
    z = _positive("z_mm", z_mm)
    cx = _finite("cx", cx)
    cy = _finite("cy", cy)
    bx = _finite("bx_mm", bx_mm)
    by = _finite("by_mm", by_mm)
    return (cx + f * bx / z, cy + f * by / z)


def servo_error_px(u, v, u_star, v_star):
    """目标像素 - 当前像素，返回 (du, dv)。符号由外环/机构方向决定。"""
    return (_finite("u_star", u_star) - _finite("u", u),
            _finite("v_star", v_star) - _finite("v", v))


@dataclass(frozen=True)
class GraspTarget:
    """一次顶面测量的抓取几何结果（相机系）。"""

    z_mm: float
    x_mm: float
    y_mm: float
    u_star: float
    v_star: float
    du_px: float
    dv_px: float
    diameter_px: float

    def as_dict(self):
        return {
            "z_mm": self.z_mm,
            "x_mm": self.x_mm,
            "y_mm": self.y_mm,
            "u_star": self.u_star,
            "v_star": self.v_star,
            "du_px": self.du_px,
            "dv_px": self.dv_px,
            "diameter_px": self.diameter_px,
        }


def grasp_from_measurement(u, v, diameter_px, f_px, cx, cy,
                           face_diameter_mm=DEFAULT_FACE_DIAMETER_MM,
                           bx_mm=0.0, by_mm=0.0):
    """把一次顶面检测（中心像素 + 像素直径）换成抓取几何。"""
    z = top_face_range_mm(f_px, face_diameter_mm, diameter_px)
    x, y, _ = camera_xyz_mm(u, v, f_px, cx, cy, z)
    u_star, v_star = servo_target_px(f_px, cx, cy, bx_mm, by_mm, z)
    du, dv = servo_error_px(u, v, u_star, v_star)
    return GraspTarget(z_mm=z, x_mm=x, y_mm=y, u_star=u_star, v_star=v_star,
                       du_px=du, dv_px=dv, diameter_px=float(diameter_px))


def grasp_from_block(block, f_px, cx, cy,
                     face_diameter_mm=DEFAULT_FACE_DIAMETER_MM,
                     bx_mm=0.0, by_mm=0.0):
    """detect_block.Block -> GraspTarget：用 block.u/v/r_px，直径 d=2*r_px。"""
    u = _finite("block.u", getattr(block, "u", None))
    v = _finite("block.v", getattr(block, "v", None))
    r_px = _positive("block.r_px", getattr(block, "r_px", None))
    return grasp_from_measurement(u, v, 2.0 * r_px, f_px, cx, cy,
                                  face_diameter_mm=face_diameter_mm,
                                  bx_mm=bx_mm, by_mm=by_mm)


def main(argv=None):
    ap = argparse.ArgumentParser(description="V2 抓取几何：顶面直径 -> 相机 XYZ + 伺服目标")
    ap.add_argument("--f", type=float, required=True, help="水平焦距 px（内参）")
    ap.add_argument("--diameter-px", type=float, required=True, help="顶面像素直径")
    ap.add_argument("--u", type=float, required=True, help="顶面中心 u")
    ap.add_argument("--v", type=float, required=True, help="顶面中心 v")
    ap.add_argument("--cx", type=float, default=640.0, help="主点 cx（默认 640）")
    ap.add_argument("--cy", type=float, default=360.0, help="主点 cy（默认 360）")
    ap.add_argument("--face-mm", type=float, default=DEFAULT_FACE_DIAMETER_MM,
                    help="顶面真实直径 mm（默认 30）")
    ap.add_argument("--bx", type=float, default=0.0, help="夹爪相对相机横向偏移 bx mm")
    ap.add_argument("--by", type=float, default=0.0, help="夹爪相对相机纵向偏移 by mm")
    a = ap.parse_args(argv)

    t = grasp_from_measurement(a.u, a.v, a.diameter_px, a.f, a.cx, a.cy,
                               face_diameter_mm=a.face_mm, bx_mm=a.bx, by_mm=a.by)
    print("Z=%.2f mm  X=%.2f mm  Y=%.2f mm" % (t.z_mm, t.x_mm, t.y_mm))
    print("target=(%.2f, %.2f) px  error=(%+.2f, %+.2f) px" %
          (t.u_star, t.v_star, t.du_px, t.dv_px))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
