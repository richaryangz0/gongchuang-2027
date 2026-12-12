#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_viewer.py -- 3D 场景几何冒烟（无窗口，开发机装 open3d 才跑）

跑法: python3 tests/test_viewer.py
WSL/Pi 上没装 open3d 时自动 SKIP（viewer 是开发机可视化，不是 Pi 依赖）。

断言锁"SW 装配真值一致性"：
    底盘/麦轮贴地、组件位置与 sw_assembly_world.json 一致、动画轴生效。
摆位精修靠肉眼核对，不锁颜色/朝向这类会随核对调整的东西。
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

    mn, mx = bbox(sc.car_static[0])       # 底盘：根系坐标直渲染
    check("底盘贴地(z底=-82.1)", abs(mn[2] - (-82.1)) < 1.0,
          "z底=%.1f 地面=%.1f" % (mn[2], G.GROUND_Z))
    check("底盘尺寸 287.6×280", abs((mx[0] - mn[0]) - 287.6) < 1.0
          and abs((mx[1] - mn[1]) - 280.0) < 1.0)

    wmn, wmx = bbox(sc.wheels[0])
    check("麦轮贴地(z底=-82)", abs(wmn[2] - G.GROUND_Z) < 1.5,
          "轮底 z=%.1f" % wmn[2])
    for d in sc.wheels:
        mn2, _ = bbox(d)
        check("麦轮四轮同贴地", abs(mn2[2] - G.GROUND_Z) < 1.5,
              "z=%.1f" % mn2[2])

    dmn, dmx = bbox(sc.car_static[1])     # 圆盘：组件 (0,-80,21.5) + STL z[0,24]
    import sw_pose as P
    disc_T = P.get(P.load(G.SW_WORLD_JSON), G.TURNTABLE_COMP)
    cx, cy = disc_T[0, 3], disc_T[1, 3]
    check("圆盘位置 (0,-80)", abs(cx) < 0.5 and abs(cy - (-80.0)) < 0.5,
          "(%.1f, %.1f)" % (cx, cy))
    check("圆盘顶 z=45.5", abs(dmx[2] - 45.5) < 1.0, "顶 z=%.1f" % dmx[2])

    bmn, bmx = bbox(sc.blocks[0])
    # [SW 实况] 物块组件带 90° 旋转，60 维度（含凸台）变竖直——待用户确认是否有意
    check("物块高度 60(SW 姿态)", abs((bmx[2] - bmn[2]) - 60.0) < 1.0,
          "h=%.1f" % (bmx[2] - bmn[2]))

    # ---- 行程终位（demo t=13.5：lift/extend 满行程、云台 90°）----
    sc.update(V.demo_state(13.5))
    lmn, _ = bbox(sc.lift)
    sc.update(V.demo_state(0.0))
    lmn0, _ = bbox(sc.lift)
    dz = lmn[2] - lmn0[2]
    check("升降 Δz=140", abs(dz - (G.LIFT_TRAVEL_MM[1] - G.LIFT_TRAVEL_MM[0]))
          < 1.0, "Δz=%.1f" % dz)

    st_zero = V.SimState()
    st_zero.extend_dd = G.EXTEND_TRAVEL_MM[1]
    sc.update(st_zero)
    emn, emx = bbox(sc.extend)
    import sw_pose as P2
    dvec = np.asarray(sc.extend_dir, float)
    E = sc.extend_T
    raw_center = (sc.extend.base_v.min(axis=0) + sc.extend.base_v.max(axis=0)) / 2
    want_center = E[:3, 3] + dvec * G.EXTEND_TRAVEL_MM[1] + E[:3, :3] @ raw_center
    got_center = (emn + emx) / 2.0
    err = float(np.linalg.norm(got_center - want_center))
    check("伸缩沿立柱 x 平移 200", err < 2.0, "偏差=%.1f" % err)

    gmn0, _ = bbox(sc.gimbal)
    sc.update(V.demo_state(6.5))          # 云台 90°
    gmn1, _ = bbox(sc.gimbal)
    # 云台绕过 (0,85) 的竖直轴转 90°：底面中心应绕轴转动、z 不变
    check("云台旋转 z 不变", abs((gmn1[2] - gmn0[2])) < 1.0)

    # ---- 每帧顶点更新确实生效 ----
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
