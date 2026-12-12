#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_viewer.py -- 3D 场景几何冒烟（无窗口，开发机装 open3d 才跑）

跑法: python3 tests/test_viewer.py
WSL/Pi 上没装 open3d 时自动 SKIP（viewer 是开发机可视化，不是 Pi 依赖）。

断言只锁"低层几何不变量"（贴地、行程、原点），摆位的精修靠肉眼核对，
不锁颜色/朝向这类会随核对调整的东西。
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

try:
    import numpy as np
    import open3d as _o3d          # noqa: F401
    HAS_O3D = True
except ImportError:
    HAS_O3D = False

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def run():
    import geometry as G
    import viewer as V

    sc = V.Scene()

    def bbox(d):
        v = np.asarray(d.mesh.vertices)
        return v.min(axis=0), v.max(axis=0)

    # ---- 初始位（demo t=0：全零位）----
    sc.update(V.demo_state(0.0))

    mn, mx = bbox(sc.car_static[0])       # 底盘：装配系原样，不随初始平移动
    check("底盘原位", abs(mn[0] - (-33.8)) < 1.0 and abs(mx[2] - 33.8) < 1.0,
          "x=(%.1f,%.1f)" % (mn[0], mx[0]))

    wmn, wmx = bbox(sc.wheels[0])
    check("麦轮贴地", abs(wmn[1] - G.GROUND_Y) < 1.5,
          "轮底 y=%.1f 地面=%.1f" % (wmn[1], G.GROUND_Y))
    cx, _, cz = G.MECANUM_POSITIONS["fl"]
    check("麦轮摆位", abs((wmn[0] + wmx[0]) / 2 - cx) < 2.0
          and abs((wmn[2] + wmx[2]) / 2 - cz) < 2.0)

    pmn, pmx = bbox(sc.pods[0])
    check("OPS9 贴地", abs(pmn[1] - G.GROUND_Y) < 1.0, "轮底 y=%.1f" % pmn[1])

    gmn, gmx = bbox(sc.gimbal)
    check("云台底贴合顶板", abs(gmn[1] - G.GIMBAL_BOTTOM_Y) < 1.0,
          "底 y=%.1f 期望=%.1f" % (gmn[1], G.GIMBAL_BOTTOM_Y))
    check("云台高度 66", abs((gmx[1] - gmn[1]) - 66.0) < 1.0)

    dmn, dmx = bbox(sc.car_static[1])
    check("托盘面高度", abs(dmx[1] - G.TURNTABLE_TRAY_Y) < 1.0,
          "顶 y=%.1f 期望=%.1f" % (dmx[1], G.TURNTABLE_TRAY_Y))
    for b in sc.blocks[1:]:
        bmn, bmx = bbox(b)
        check("物块坐托盘", abs(bmn[1] - G.TURNTABLE_TRAY_Y) < 1.0,
              "块底 y=%.1f" % bmn[1])

    # ---- 行程终位（demo t=13.5：lift/extend 满行程、云台 90°）----
    sc.update(V.demo_state(13.5))
    lmn, lmx = bbox(sc.lift)
    check("升降满行程", abs(lmn[1] - G.LIFT_TRAVEL[1]) < 1.0,
          "板底 y=%.1f 期望=%.1f" % (lmn[1], G.LIFT_TRAVEL[1]))
    check("升降板厚 4", abs((lmx[1] - lmn[1]) - 4.0) < 0.5)

    # 云台 90° 后伸缩方向沿 -z（车头 +x 转 90°）
    emn, emx = bbox(sc.extend)
    axis_z = G.TURNTABLE_AXIS[1]
    want = axis_z - G.EXTEND_TRAVEL[1] - 12.5
    check("伸缩满行程朝向", abs((emn[2] + emx[2]) / 2 - want) < 3.0,
          "板心 z=%.1f 期望≈%.1f" % ((emn[2] + emx[2]) / 2, want))

    # ---- 每帧顶点更新确实生效（推两帧位置不同）----
    sc.update(V.demo_state(0.0))
    a = np.asarray(sc.lift.mesh.vertices).copy()
    sc.update(V.demo_state(8.5))
    b = np.asarray(sc.lift.mesh.vertices)
    check("动态顶点更新", not np.allclose(a, b))


def main():
    if not HAS_O3D:
        print("SKIP：本机未装 open3d（viewer 为开发机可视化，Pi 侧跳过）")
        return 0
    run()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
