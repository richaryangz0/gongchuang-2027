#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_geo.py -- 坐标地基模块的自检（不需要相机）

覆盖:
    * load_homography 读真文件：H 3x3 / resolution / h_calib
    * check_resolution：一致放行、不一致拒绝（相机协商错分辨率是最难查的 bug）
    * load_extrinsics + require_extrinsics：measured 闸门（false 必须拦、true 必须放）
    * _parse_scalar：false/true/数字/列表/裸字符串（"false" 不能留成字符串）
    * board_to_car：纯平移 / 90° 旋转的符号

用法: python3 tests/test_geo.py
"""
import math
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import geo  # noqa: E402

H_FILE = os.path.join(ROOT, "config", "homography.yaml")


def check(name, cond, detail=""):
    print("[%s] %-28s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def expect_exit(fn):
    try:
        fn()
    except SystemExit:
        return True
    return False


def main():
    ok = True

    # ---- 1. 读真标定文件 ----
    meta = geo.load_homography(H_FILE)
    ok &= check("homography_H_shape", tuple(meta["H"].shape) == (3, 3),
                str(meta["H"].shape))
    ok &= check("homography_resolution", meta.get("resolution") == [1280, 720],
                str(meta.get("resolution")))
    ok &= check("homography_h_calib", abs(float(meta.get("h_calib_mm")) - 300.0) < 1e-6,
                str(meta.get("h_calib_mm")))

    # ---- 2. 分辨率守卫 ----
    good, msg = geo.check_resolution(meta, (720, 1280, 3))
    bad, msg2 = geo.check_resolution(meta, (480, 640, 3))
    ok &= check("resolution_ok", good, msg)
    ok &= check("resolution_mismatch", not bad, msg2)
    ok &= check("require_resolution_raises",
                expect_exit(lambda: geo.require_resolution(meta, (480, 640, 3))))

    # ---- 3. 外参闸门 ----
    with tempfile.TemporaryDirectory() as d:
        p = os.path.join(d, "extrinsics.yaml")
        with open(p, "w", encoding="utf-8") as f:
            f.write("# test\nmeasured: false\nphi_rad: 0.0\ntx_mm: 0.0\nty_mm: 0.0\n")
        ext = geo.load_extrinsics(p)
        ok &= check("extrinsics_measured_false", ext["measured"] is False, repr(ext["measured"]))
        blocked, _ = geo.require_extrinsics(ext)
        allowed, _ = geo.require_extrinsics(ext, allow_placeholder=True)
        ok &= check("extrinsics_blocks_placeholder", blocked is False)
        ok &= check("extrinsics_allows_debug", allowed is True)

        with open(p, "w", encoding="utf-8") as f:
            f.write("measured: true\nphi_rad: 0.1\ntx_mm: 12.5\nty_mm: -3.0\nh_mm: 320\n")
        ext = geo.load_extrinsics(p)
        passed, msg = geo.require_extrinsics(ext)
        ok &= check("extrinsics_measured_true", passed is True and ext["measured"] is True, msg)
        ok &= check("extrinsics_values", abs(ext["phi_rad"] - 0.1) < 1e-9
                    and abs(ext["tx_mm"] - 12.5) < 1e-9
                    and abs(ext["ty_mm"] + 3.0) < 1e-9
                    and abs(ext["h_mm"] - 320.0) < 1e-9)

    # ---- 4. 标量解析 ----
    cases = [("false", False), ("true", True), ("300.0", 300.0), ("[1, 2]", [1, 2]),
             ("abc", "abc")]
    parsed_ok = all(geo._parse_scalar(k) == v and type(geo._parse_scalar(k)) is type(v)
                    for k, v in cases)
    ok &= check("parse_scalar", parsed_ok,
                " ".join("%r->%r" % (k, geo._parse_scalar(k)) for k, _ in cases))

    # ---- 5. 刚体变换符号 ----
    x, y = geo.board_to_car((1.0, 0.0), math.pi / 2.0, (0.0, 0.0))
    ok &= check("board_to_car_rot90", abs(x) < 1e-9 and abs(y - 1.0) < 1e-9,
                "(%.3f, %.3f) 期望 (0, 1)" % (x, y))
    x, y = geo.board_to_car((1.0, 2.0), 0.0, (10.0, 20.0))
    ok &= check("board_to_car_translate", abs(x - 11.0) < 1e-9 and abs(y - 22.0) < 1e-9,
                "(%.3f, %.3f) 期望 (11, 22)" % (x, y))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
