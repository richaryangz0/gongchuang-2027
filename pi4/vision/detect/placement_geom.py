#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""placement_geom.py -- V2 放环的纯几何/预算/松爪序列（无硬件）

不检测、不控制、不发串口；只做四件事：

    1. 环单边间隙 = (环外径 - 块底直径) / 2
    2. 块心 -> 环心的像素偏差 + 是否对准
    3. 1..6 环的误差预算（环心/块心/伺服/松爪）
    4. 两段式松爪的抽象步骤与预压量

像素约定：原点左上；`du = ring_u - block_u`，`dv = ring_v - block_v`；
`dist = hypot(du, dv)`。正负号只表示方向，外环/机构怎么用不在本文件。

本文件不做：
    * 不找环、不找块（分别由 detect_ring.py / detect_block.py 负责）；
    * 不发 obs 行、不接执行器；
    * 不判断“松爪后真的放正了”（需要抬升后复查）。
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass
from typing import Optional, Tuple

# 与 detect_ring.RING_DIAMETERS_MM 保持一致（内 -> 外，序号 1..6）
RING_OUTER_MM = (53.0, 58.0, 65.0, 75.0, 85.0, 95.0)
BLOCK_BOTTOM_MM = 50.0
DEFAULT_ALIGN_TOL_PX = 1.0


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


def _non_negative(name, value):
    v = _finite(name, value)
    if v < 0.0:
        raise ValueError("%s 必须 >= 0，收到 %r" % (name, v))
    return v


@dataclass(frozen=True)
class Alignment:
    du_px: float
    dv_px: float
    dist_px: float
    angle_rad: float
    aligned: bool
    dist_mm: Optional[float] = None


@dataclass(frozen=True)
class PlacementBudget:
    ring_outer_mm: float
    clearance_mm: float
    center_err_mm: float
    block_err_mm: float
    servo_err_mm: float
    release_mm: float
    total_err_mm: float
    margin_mm: float
    ok: bool


@dataclass(frozen=True)
class ReleasePlan:
    preload_mm: float
    partial_fraction: float
    settle_ms: int
    steps: Tuple[str, ...]


def ring_clearance_mm(ring_outer_mm, block_bottom_mm=BLOCK_BOTTOM_MM):
    """单边径向间隙；1 环 53mm、块底 50mm -> 1.5mm。"""
    ring = _positive("ring_outer_mm", ring_outer_mm)
    block = _positive("block_bottom_mm", block_bottom_mm)
    if ring <= block:
        raise ValueError("环外径必须大于块底直径，收到 ring=%r block=%r" % (ring, block))
    return (ring - block) / 2.0


def alignment_from_centers(block_u, block_v, ring_u, ring_v,
                           tol_px=DEFAULT_ALIGN_TOL_PX, mm_per_px=None):
    """块心 -> 环心的像素偏差；dist <= tol_px 视为对准。"""
    bu = _finite("block_u", block_u)
    bv = _finite("block_v", block_v)
    ru = _finite("ring_u", ring_u)
    rv = _finite("ring_v", ring_v)
    tol = _positive("tol_px", tol_px)

    du = ru - bu
    dv = rv - bv
    dist = math.hypot(du, dv)
    dist_mm = None
    if mm_per_px is not None:
        mmpp = _positive("mm_per_px", mm_per_px)
        dist_mm = dist * mmpp
    return Alignment(du_px=du, dv_px=dv, dist_px=dist,
                     angle_rad=math.atan2(dv, du),
                     aligned=dist <= tol, dist_mm=dist_mm)


def alignment_from_block_ring(block, ring, tol_px=DEFAULT_ALIGN_TOL_PX,
                              mm_per_px=None):
    """直接吃 detect_block.Block / detect_ring.Ring 的 u/v。"""
    return alignment_from_centers(getattr(block, "u", None),
                                  getattr(block, "v", None),
                                  getattr(ring, "u", None),
                                  getattr(ring, "v", None),
                                  tol_px=tol_px, mm_per_px=mm_per_px)


def placement_budget(ring_outer_mm, servo_px=2.0, mm_per_px=0.216,
                     center_err_mm=0.3, block_err_mm=0.3,
                     release_mm=0.5):
    """按最坏情况线性相加的放环误差预算；margin < 0 表示压线/失败。"""
    ring = _positive("ring_outer_mm", ring_outer_mm)
    servo = _non_negative("servo_px", servo_px)
    mmpp = _positive("mm_per_px", mm_per_px)
    center = _non_negative("center_err_mm", center_err_mm)
    block = _non_negative("block_err_mm", block_err_mm)
    release = _non_negative("release_mm", release_mm)

    clearance = ring_clearance_mm(ring)
    servo_err = servo * mmpp
    total = center + block + servo_err + release
    margin = clearance - total
    return PlacementBudget(ring_outer_mm=ring, clearance_mm=clearance,
                           center_err_mm=center, block_err_mm=block,
                           servo_err_mm=servo_err, release_mm=release,
                           total_err_mm=total, margin_mm=margin,
                           ok=margin >= 0.0)


def release_plan(clearance_mm, preload_mm=None, partial_fraction=0.8,
                 settle_ms=150):
    """两段式松爪的抽象步骤；preload 默认取 min(1.5, clearance-0.5)。"""
    clearance = _positive("clearance_mm", clearance_mm)
    frac = _finite("partial_fraction", partial_fraction)
    if not (0.0 < frac <= 1.0):
        raise ValueError("partial_fraction 必须在 (0,1]，收到 %r" % frac)
    settle = int(_non_negative("settle_ms", settle_ms))

    if preload_mm is None:
        preload = max(0.0, min(1.5, clearance - 0.5))
    else:
        preload = _non_negative("preload_mm", preload_mm)
    if preload > clearance:
        raise ValueError("preload_mm 不能大于单边间隙（%.3f > %.3f）" % (preload, clearance))
    return ReleasePlan(preload_mm=preload, partial_fraction=frac,
                       settle_ms=settle,
                       steps=("PRELOAD_DOWN", "OPEN_PARTIAL", "SETTLE",
                              "OPEN_FULL", "LIFT"))


def release_margin_mm(clearance_mm, shift_mm):
    """松爪瞬间位移后剩余的单边余量；<=0 表示可能压环或露环。"""
    clearance = _positive("clearance_mm", clearance_mm)
    shift = _non_negative("shift_mm", shift_mm)
    return clearance - shift


def main(argv=None):
    ap = argparse.ArgumentParser(description="V2 放环：间隙 / 对准 / 预算 / 松爪步骤")
    ap.add_argument("--ring-outer", type=float, required=True,
                    help="目标环外径 mm（53/58/65/75/85/95）")
    ap.add_argument("--block-u", type=float, default=None)
    ap.add_argument("--block-v", type=float, default=None)
    ap.add_argument("--ring-u", type=float, default=None)
    ap.add_argument("--ring-v", type=float, default=None)
    ap.add_argument("--tol-px", type=float, default=DEFAULT_ALIGN_TOL_PX)
    ap.add_argument("--mm-per-px", type=float, default=None)
    ap.add_argument("--servo-px", type=float, default=2.0)
    ap.add_argument("--release-mm", type=float, default=0.5)
    ap.add_argument("--preload-mm", type=float, default=None)
    a = ap.parse_args(argv)

    clearance = ring_clearance_mm(a.ring_outer)
    print("clearance=%.2f mm (ring %.1f / block %.1f)"
          % (clearance, a.ring_outer, BLOCK_BOTTOM_MM))

    if None not in (a.block_u, a.block_v, a.ring_u, a.ring_v):
        al = alignment_from_centers(a.block_u, a.block_v, a.ring_u, a.ring_v,
                                    tol_px=a.tol_px, mm_per_px=a.mm_per_px)
        extra = "" if al.dist_mm is None else "  dist=%.2f mm" % al.dist_mm
        print("alignment: du=%+.2f dv=%+.2f dist=%.2f px%s -> %s"
              % (al.du_px, al.dv_px, al.dist_px, extra,
                 "ALIGNED" if al.aligned else "NOT_ALIGNED"))

    b = placement_budget(a.ring_outer, servo_px=a.servo_px,
                         mm_per_px=a.mm_per_px or 0.216,
                         release_mm=a.release_mm)
    print("budget: center=%.2f block=%.2f servo=%.2f release=%.2f total=%.2f "
          "margin=%+.2f -> %s"
          % (b.center_err_mm, b.block_err_mm, b.servo_err_mm, b.release_mm,
             b.total_err_mm, b.margin_mm, "OK" if b.ok else "TIGHT/FAIL"))

    rp = release_plan(clearance, preload_mm=a.preload_mm)
    print("release: preload=%.2f mm partial=%.0f%% settle=%dms steps=%s"
          % (rp.preload_mm, rp.partial_fraction * 100, rp.settle_ms,
             " -> ".join(rp.steps)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
