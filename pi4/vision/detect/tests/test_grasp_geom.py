#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_grasp_geom.py -- V2 抓取纯几何自检（不需要相机/OpenCV）

覆盖:
    * 顶面直径反解距离 Z = f*D/d，及“直径翻倍、距离减半”
    * 像素 -> 相机 XYZ 的符号与比例
    * 夹爪偏移 b 的目标像素；b=0 时目标就是主点
    * 伺服误差 = 目标 - 当前
    * 像素/XYZ 往返一致
    * 非法输入（0、负、NaN、Inf、非数字）必须抛 ValueError

用法: python3 tests/test_grasp_geom.py
"""
import math
import os
import sys
import types

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import grasp_geom  # noqa: E402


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

    # ---- 1. 顶面直径反解 ----
    z = grasp_geom.top_face_range_mm(924.0, 30.0, 122.7)
    ok &= check("range_example", close(z, 225.916870, 1e-5), "%.6f 期望 225.916870" % z)
    z2 = grasp_geom.top_face_range_mm(924.0, 30.0, 245.4)
    ok &= check("range_half_on_double_d", close(z2, z / 2.0, 1e-9),
                "%.6f 期望 %.6f" % (z2, z / 2.0))
    z3 = grasp_geom.top_face_range_mm(924.0, 60.0, 122.7)
    ok &= check("range_double_on_double_D", close(z3, z * 2.0, 1e-9),
                "%.6f 期望 %.6f" % (z3, z * 2.0))

    # ---- 2. 像素 -> 相机 XYZ ----
    x, y, zz = grasp_geom.camera_xyz_mm(650.0, 340.0, 924.0, 640.0, 360.0, z)
    ok &= check("xyz_x", close(x, 2.444988, 1e-5), "%.6f 期望 2.444988" % x)
    ok &= check("xyz_y", close(y, -4.889976, 1e-5), "%.6f 期望 -4.889976" % y)
    ok &= check("xyz_z", close(zz, z, 1e-9), "%.6f 期望 %.6f" % (zz, z))

    # ---- 3. 夹爪目标像素 ----
    us, vs = grasp_geom.servo_target_px(924.0, 640.0, 360.0, 20.0, -10.0, 200.0)
    ok &= check("servo_u", close(us, 732.4, 1e-9), "%.3f 期望 732.4" % us)
    ok &= check("servo_v", close(vs, 313.8, 1e-9), "%.3f 期望 313.8" % vs)
    us0, vs0 = grasp_geom.servo_target_px(924.0, 640.0, 360.0, 0.0, 0.0, 200.0)
    ok &= check("servo_zero_offset", close(us0, 640.0) and close(vs0, 360.0),
                "(%.3f, %.3f) 期望 (640, 360)" % (us0, vs0))

    # ---- 4. 伺服误差 = 目标 - 当前 ----
    du, dv = grasp_geom.servo_error_px(10.0, 20.0, 12.0, 17.0)
    ok &= check("error_sign", close(du, 2.0) and close(dv, -3.0),
                "(%.3f, %.3f) 期望 (2, -3)" % (du, dv))

    # ---- 5. 像素/XYZ 往返 ----
    x0, y0, z0 = 3.0, -4.0, 200.0
    u0 = 640.0 + 924.0 * x0 / z0
    v0 = 360.0 + 924.0 * y0 / z0
    xr, yr, zr = grasp_geom.camera_xyz_mm(u0, v0, 924.0, 640.0, 360.0, z0)
    ok &= check("roundtrip", close(xr, x0) and close(yr, y0) and close(zr, z0),
                "(%.6f, %.6f, %.6f)" % (xr, yr, zr))

    # ---- 6. 一次测量的组合结果 ----
    t = grasp_geom.grasp_from_measurement(
        650.0, 340.0, 122.7, 924.0, 640.0, 360.0, face_diameter_mm=30.0,
        bx_mm=20.0, by_mm=-10.0)
    ok &= check("grasp_z", close(t.z_mm, z, 1e-5), "%.6f" % t.z_mm)
    ok &= check("grasp_xy", close(t.x_mm, x, 1e-5) and close(t.y_mm, y, 1e-5),
                "(%.6f, %.6f)" % (t.x_mm, t.y_mm))
    ok &= check("grasp_target", close(t.u_star, 640.0 + 924.0 * 20.0 / z, 1e-5)
                and close(t.v_star, 360.0 - 924.0 * 10.0 / z, 1e-5),
                "(%.3f, %.3f)" % (t.u_star, t.v_star))
    ok &= check("grasp_error", close(t.du_px, t.u_star - 650.0, 1e-9)
                and close(t.dv_px, t.v_star - 340.0, 1e-9),
                "(%+.3f, %+.3f)" % (t.du_px, t.dv_px))
    ok &= check("grasp_default_face", close(
        grasp_geom.grasp_from_measurement(640.0, 360.0, 100.0, 924.0, 640.0, 360.0).z_mm,
        924.0 * 30.0 / 100.0), "默认 D=30")

    # ---- 6b. 直接吃 detect_block.Block 的 u/v/r_px ----
    blk = types.SimpleNamespace(u=650.0, v=340.0, r_px=61.35)
    tb = grasp_geom.grasp_from_block(blk, 924.0, 640.0, 360.0, bx_mm=20.0, by_mm=-10.0)
    ok &= check("block_bridge", close(tb.z_mm, z, 1e-5)
                and close(tb.du_px, t.du_px, 1e-9) and close(tb.dv_px, t.dv_px, 1e-9),
                "Z=%.6f du=%+.3f dv=%+.3f" % (tb.z_mm, tb.du_px, tb.dv_px))

    # ---- 7. 非法输入 ----
    bad = [
        ("f_zero", lambda: grasp_geom.top_face_range_mm(0.0, 30.0, 100.0)),
        ("D_negative", lambda: grasp_geom.top_face_range_mm(924.0, -30.0, 100.0)),
        ("d_zero", lambda: grasp_geom.top_face_range_mm(924.0, 30.0, 0.0)),
        ("f_nan", lambda: grasp_geom.top_face_range_mm(math.nan, 30.0, 100.0)),
        ("d_inf", lambda: grasp_geom.top_face_range_mm(924.0, 30.0, math.inf)),
        ("f_text", lambda: grasp_geom.top_face_range_mm("abc", 30.0, 100.0)),
        ("z_zero", lambda: grasp_geom.camera_xyz_mm(640.0, 360.0, 924.0, 640.0, 360.0, 0.0)),
        ("servo_z_negative", lambda: grasp_geom.servo_target_px(924.0, 640.0, 360.0, 0.0, 0.0, -1.0)),
        ("error_nan", lambda: grasp_geom.servo_error_px(math.nan, 0.0, 0.0, 0.0)),
        ("block_missing_r", lambda: grasp_geom.grasp_from_block(
            types.SimpleNamespace(u=650.0, v=340.0), 924.0, 640.0, 360.0)),
    ]
    for name, fn in bad:
        ok &= check("reject_" + name, expect_value_error(fn))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
