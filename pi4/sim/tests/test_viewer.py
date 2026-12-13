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

    mn, mx = bbox(sc.car_static[0])       # 静态车体：根系坐标直渲染
    check("车体含 OPS9 弹簧轮(z底=-87.7)", abs(mn[2] - (-87.7)) < 1.0,
          "z底=%.1f (麦轮地面=%.1f，OPS9 压紧低 5.7)" % (mn[2], G.GROUND_Z))
    check("车体含塔(顶 z>300)", mx[2] > 300.0, "顶 z=%.1f" % mx[2])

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
    sc.update(V.SimState())
    emn0, emx0 = bbox(sc.extend)
    dvec = np.array(G.EXTEND_DIR, float)
    # 伸缩组沿 EXTEND_DIR 平移：bbox 位移向量应 ≈ dir×200
    disp = (emn + emx) / 2.0 - (emn0 + emx0) / 2.0
    want = dvec * G.EXTEND_TRAVEL_MM[1]
    err = float(np.linalg.norm(disp - want))
    check("伸缩沿 %s 平移 200" % (G.EXTEND_DIR,), err < 2.0, "偏差=%.1f" % err)

    # 夹爪开口：两侧沿 GRIP_DIR 反向平移 gap/2（基准 gap=0）
    st0 = V.SimState()
    st0.grip_gap = 0.0
    sc.update(st0)
    cmn0, cmx0 = bbox(sc.claws[0])
    st_g = V.SimState()
    st_g.grip_gap = G.GRIP_GAP_MAX_MM
    sc.update(st_g)
    cmn, cmx = bbox(sc.claws[0])
    gd = np.array(G.GRIP_DIR) * G.GRIP_GAP_MAX_MM / 2.0
    disp = (cmn + cmx) / 2.0 - (cmn0 + cmx0) / 2.0
    err = float(np.linalg.norm(disp - gd))
    check("夹爪沿 %s 开合 ±20" % (G.GRIP_DIR,), err < 1.0, "偏差=%.1f" % err)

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

    live = V.Scene(live=True)
    live.update(V.SimState())
    mn, mx = bbox(live.car_static[0])
    check("车体排除游离件且保留底盘和塔",
          140 < mx[0] < 160 and 140 < mx[1] < 160 and 300 < mx[2] < 310)
    state = V.state_from_snapshot({"pose": [-315, 320, 90],
                                   "wheel_deg": [0]*4, "pod_deg": [0]*2})
    live.update(state)
    mn1, mx1 = bbox(live.car_static[0])
    check("UDP 位姿绕车中心转 90° 后平移，单位 mm",
          np.allclose(mn1, [-315-mx[1], 320+mn[0], mn[2]]) and
          np.allclose(mx1, [-315-mn[1], 320+mx[0], mx[2]]))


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
