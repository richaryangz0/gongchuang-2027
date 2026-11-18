#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_placement_geom.py -- V2 放环纯几何/预算/松爪序列自检

覆盖:
    * 环单边间隙（1 环 53 -> 1.5mm，2 环 58 -> 4.0mm）
    * 块心 -> 环心像素偏差、距离、角度、对准判定
    * detect_block/detect_ring 的 u/v 桥接
    * 1 环误差预算“刚好压线”、2 环有余量
    * 两段式松爪步骤与预压量
    * 非法输入拒绝

用法: python3 tests/test_placement_geom.py
"""
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import placement_geom  # noqa: E402


def check(name, cond, detail=""):
    print("[%s] %-28s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def close(a, b, tol=1e-6):
    return abs(float(a) - float(b)) <= tol


def expect_value_error(fn):
    try:
        fn()
    except ValueError:
        return True
    return False


def main():
    ok = True

    # ---- 1. 单边间隙 ----
    ok &= check("clearance_ring1", close(placement_geom.ring_clearance_mm(53.0), 1.5),
                "%.3f 期望 1.5" % placement_geom.ring_clearance_mm(53.0))
    ok &= check("clearance_ring2", close(placement_geom.ring_clearance_mm(58.0), 4.0),
                "%.3f 期望 4.0" % placement_geom.ring_clearance_mm(58.0))
    ok &= check("clearance_ring6", close(placement_geom.ring_clearance_mm(95.0), 22.5),
                "%.3f 期望 22.5" % placement_geom.ring_clearance_mm(95.0))

    # ---- 2. 对准 ----
    al = placement_geom.alignment_from_centers(100.0, 200.0, 103.0, 204.0, tol_px=1.0)
    ok &= check("align_du", close(al.du_px, 3.0), "%.3f" % al.du_px)
    ok &= check("align_dv", close(al.dv_px, 4.0), "%.3f" % al.dv_px)
    ok &= check("align_dist", close(al.dist_px, 5.0), "%.3f" % al.dist_px)
    ok &= check("align_angle", close(al.angle_rad, math.atan2(4.0, 3.0), 1e-9),
                "%.6f" % al.angle_rad)
    ok &= check("align_not_aligned", not al.aligned)
    ok &= check("align_aligned_tol6",
                placement_geom.alignment_from_centers(100, 200, 103, 204, tol_px=6.0).aligned)
    al_mm = placement_geom.alignment_from_centers(100, 200, 103, 204, tol_px=1.0,
                                                  mm_per_px=0.2)
    ok &= check("align_dist_mm", close(al_mm.dist_mm, 1.0), "%.3f" % al_mm.dist_mm)

    blk = types.SimpleNamespace(u=100.0, v=200.0)
    ring = types.SimpleNamespace(u=103.0, v=204.0)
    ab = placement_geom.alignment_from_block_ring(blk, ring, tol_px=1.0)
    ok &= check("align_bridge", close(ab.du_px, 3.0) and close(ab.dv_px, 4.0),
                "(%+.2f,%+.2f)" % (ab.du_px, ab.dv_px))

    # ---- 3. 误差预算 ----
    b1 = placement_geom.placement_budget(53.0, servo_px=2.0, mm_per_px=0.216,
                                         release_mm=0.5)
    ok &= check("budget_ring1_clearance", close(b1.clearance_mm, 1.5), "%.3f" % b1.clearance_mm)
    ok &= check("budget_ring1_total", close(b1.total_err_mm, 1.532), "%.4f" % b1.total_err_mm)
    ok &= check("budget_ring1_tight", (not b1.ok) and b1.margin_mm < 0,
                "margin=%+.3f ok=%s" % (b1.margin_mm, b1.ok))
    b2 = placement_geom.placement_budget(58.0, servo_px=2.0, mm_per_px=0.216,
                                         release_mm=0.5)
    ok &= check("budget_ring2_ok", b2.ok and close(b2.margin_mm, 2.468), "margin=%+.3f" % b2.margin_mm)
    b1b = placement_geom.placement_budget(53.0, servo_px=2.0, mm_per_px=0.216,
                                          release_mm=0.4)
    ok &= check("budget_ring1_better_release", b1b.ok and close(b1b.margin_mm, 0.068),
                "margin=%+.3f" % b1b.margin_mm)

    # ---- 4. 松爪 ----
    rp1 = placement_geom.release_plan(1.5)
    ok &= check("release_preload_ring1", close(rp1.preload_mm, 1.0), "%.3f" % rp1.preload_mm)
    ok &= check("release_steps", rp1.steps == ("PRELOAD_DOWN", "OPEN_PARTIAL", "SETTLE",
                                              "OPEN_FULL", "LIFT"), repr(rp1.steps))
    rp2 = placement_geom.release_plan(4.0)
    ok &= check("release_preload_ring2", close(rp2.preload_mm, 1.5), "%.3f" % rp2.preload_mm)
    rp3 = placement_geom.release_plan(1.5, preload_mm=0.8)
    ok &= check("release_preload_override", close(rp3.preload_mm, 0.8), "%.3f" % rp3.preload_mm)
    ok &= check("release_margin", close(placement_geom.release_margin_mm(1.5, 1.0), 0.5),
                "%.3f" % placement_geom.release_margin_mm(1.5, 1.0))

    # ---- 5. 非法输入 ----
    bad = [
        ("ring_equal_block", lambda: placement_geom.ring_clearance_mm(50.0)),
        ("ring_below_block", lambda: placement_geom.ring_clearance_mm(49.0)),
        ("ring_zero", lambda: placement_geom.ring_clearance_mm(0.0)),
        ("ring_nan", lambda: placement_geom.ring_clearance_mm(math.nan)),
        ("tol_zero", lambda: placement_geom.alignment_from_centers(0, 0, 1, 1, tol_px=0.0)),
        ("align_nan", lambda: placement_geom.alignment_from_centers(math.nan, 0, 1, 1)),
        ("mmpp_negative", lambda: placement_geom.alignment_from_centers(0, 0, 1, 1, mm_per_px=-1)),
        ("block_missing_u", lambda: placement_geom.alignment_from_block_ring(
            types.SimpleNamespace(v=0.0), types.SimpleNamespace(u=0.0, v=0.0))),
        ("budget_negative_servo", lambda: placement_geom.placement_budget(53.0, servo_px=-1)),
        ("budget_negative_release", lambda: placement_geom.placement_budget(53.0, release_mm=-1)),
        ("release_clearance_zero", lambda: placement_geom.release_plan(0.0)),
        ("release_preload_too_big", lambda: placement_geom.release_plan(1.5, preload_mm=2.0)),
        ("release_fraction_zero", lambda: placement_geom.release_plan(1.5, partial_fraction=0.0)),
        ("release_margin_negative_shift", lambda: placement_geom.release_margin_mm(1.5, -0.1)),
    ]
    for name, fn in bad:
        ok &= check("reject_" + name, expect_value_error(fn))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
