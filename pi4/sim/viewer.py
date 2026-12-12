#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""viewer.py -- 比赛仿真器 3D 可视化（Open3D，开发机直接跑）

用法：
    python viewer.py --demo            # 无 TCP：脚本化动作循环，肉眼核对几何
    python viewer.py --demo --speed 2  # demo 动作加速 2 倍
    python viewer.py --tcp             # 联动模式：收 sim_main UDP 状态实时渲染
        （sim_main 侧：python sim_main.py --tcp 9000 --viewer）

分层纪律（用户 2026-12-13 定）：
    电机模型管"轴"（f407sim），传动层管"轴→末端"换算，本文件只管"末端→画面"。
    同步带 = 压板平移（升降/伸缩都是平移自由度），不进电机模型。

坐标系：装配系，x/z 地面、y 向上、mm（geometry.py）。
分体 STL 坐标系实测（包围盒扫描，2026-12-13）：
    总装配 / 麦轮 = 装配系（自带整车位置）；其余 = 零件空间（原点在自身、z 朝上），
    统一经 PART2ASM = Rx(-90°): (x,y,z)->(x,z,-y) 转装配系后摆位。
    云台以下（升降/伸缩/夹爪）随云台旋转：统一挂在 GIMBAL_ROT 之下。

几何参数全部来自 geometry.py 单点，渲染后肉眼核对、偏差改那边。
摆位 Guess（TODO 待肉眼核对后回填 geometry.py / 本文件常量）：
    伸缩压板高度、夹爪挂点与朝向、物块在托盘上的半径分布。
"""
import argparse
import json
import math
import os
import shutil
import socket
import tempfile
import time

import numpy as np
import open3d as o3d

import geometry as G

# ---------------------------------------------------------------- 变换工具

def _mat(R, t=(0.0, 0.0, 0.0)):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def tr(x, y, z):
    return _mat(np.eye(3), (x, y, z))


def _rot(axis, deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    if axis == "x":
        R = np.array([[1, 0, 0], [0, c, -s], [0, s, c]], float)
    elif axis == "y":
        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)
    else:
        R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], float)
    return R


def rx(deg):
    return _mat(_rot("x", deg))


def ry(deg):
    return _mat(_rot("y", deg))


def rz(deg):
    return _mat(_rot("z", deg))


# 零件空间(z 朝上) → 装配系(y 朝上)：(x,y,z) -> (x,z,-y)
PART2ASM = rx(-90.0)


def rot_y_at(deg, ax, az):
    """绕装配系竖直 y 轴、过地面点 (ax, az) 旋转 deg 度。"""
    return _mat(_rot("y", deg), (ax, 0.0, az)) @ tr(-ax, 0.0, -az)


# ---------------------------------------------------------------- STL 加载

def _load_stl(path):
    """读二进制 STL；open3d 对中文路径会炸 UnicodeDecodeError，
    统一拷到临时 ASCII 路径兜底。"""
    mesh = None
    if all(ord(c) < 128 for c in path):
        try:
            mesh = o3d.io.read_triangle_mesh(path)
        except Exception:
            mesh = None
    if mesh is None or len(mesh.vertices) == 0:
        tmp = os.path.join(tempfile.gettempdir(), "sim_stl_ascii")
        os.makedirs(tmp, exist_ok=True)
        dst = os.path.join(tmp, "%d.stl" % abs(hash(path)))
        shutil.copyfile(path, dst)
        mesh = o3d.io.read_triangle_mesh(dst)
    mesh.compute_vertex_normals()
    return mesh


def _center_T(mesh):
    """把网格包围盒中心平移到原点的变换。"""
    v = np.asarray(mesh.vertices)
    c = (v.min(axis=0) + v.max(axis=0)) / 2.0
    return _mat(np.eye(3), (-c[0], -c[1], -c[2]))


class Dyn:
    """动态网格实例：每帧 base 顶点经 T 重算（R 变换 + 平移）。

    base_T 在实例化时一次 baked 进 base 顶点（如零件空间→装配系、居中化）；
    之后每帧 set_T(car @ gim @ place @ spin) 直接叠。
    """

    def __init__(self, mesh, base_T=None, color=(0.6, 0.6, 0.6)):
        v = np.asarray(mesh.vertices)
        n = np.asarray(mesh.vertex_normals)
        if base_T is not None:
            v = v @ base_T[:3, :3].T + base_T[:3, 3]
            n = n @ base_T[:3, :3].T
        self.base_v = v
        self.base_n = n
        self.mesh = o3d.geometry.TriangleMesh(
            o3d.utility.Vector3dVector(v),
            o3d.utility.Vector3iVector(np.asarray(mesh.triangles)))
        self.mesh.paint_uniform_color(color)
        self.mesh.compute_vertex_normals()

    def set_T(self, T):
        R, t = T[:3, :3], T[:3, 3]
        self.mesh.vertices = o3d.utility.Vector3dVector(self.base_v @ R.T + t)
        self.mesh.vertex_normals = o3d.utility.Vector3dVector(self.base_n @ R.T)


# ---------------------------------------------------------------- 状态与 demo 脚本

class SimState:
    """一帧画面所需的全部末端状态（传动层换算后的结果）。

    pose       (x, z, heading_deg) 整车地面位姿（装配系，参考车中心）
    wheel_deg  [4] 麦轮自转角（fl/fr/rl/rr）
    pod_deg    [2] OPS9 从动轮自转角（pod1 沿 x 滚 / pod2 沿 z 滚）
    gimbal_deg   云台转角（0 = 车头方向）
    lift_y       升降压板底部高度（LIFT_TRAVEL 内）
    extend_d     伸缩压板内侧面距云台轴距离（EXTEND_TRAVEL 内）
    grip_gap     夹爪开口（mm，0=闭合）
    """

    def __init__(self):
        self.x, self.z, self.heading = 0.0, 0.0, 0.0
        self.wheel_deg = [0.0, 0.0, 0.0, 0.0]
        self.pod_deg = [0.0, 0.0]
        self.gimbal_deg = 0.0
        self.lift_y = G.LIFT_TRAVEL[0]
        self.extend_d = G.EXTEND_TRAVEL[0]
        self.grip_gap = 40.0


def smooth(a, b, u):
    """smoothstep：u∈0..1 从 a 到 b。"""
    u = min(1.0, max(0.0, u))
    u = u * u * (3 - 2 * u)
    return a + (b - a) * u


def demo_state(t):
    """脚本化动作循环（周期 22s）：前进→云台转→升降→伸缩→夹爪→倒车回位。

    仅用于肉眼核对几何摆位，不代表真实时序（时长参数待实测回填）。
    """
    st = SimState()
    seg = t % 22.0
    v = 60.0                                        # mm/s demo 速度
    r = G.MECANUM_RADIUS
    fwd = math.degrees(0.0)                         # 前进里程对应的轮转角
    if seg < 4.0:                                   # 前进
        d = v * seg
        st.x = d
        fwd = math.degrees(d / r)
    elif seg < 7.0:                                 # 原地云台 0→90
        st.x = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = smooth(0.0, 90.0, (seg - 4.0) / 3.0)
    elif seg < 10.0:                                # 升降 149→289
        st.x = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_y = smooth(G.LIFT_TRAVEL[0], G.LIFT_TRAVEL[1], (seg - 7.0) / 3.0)
    elif seg < 13.0:                                # 伸缩 10→210
        st.x = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_y = G.LIFT_TRAVEL[1]
        st.extend_d = smooth(G.EXTEND_TRAVEL[0], G.EXTEND_TRAVEL[1],
                             (seg - 10.0) / 3.0)
    elif seg < 16.0:                                # 夹爪 闭→保持→开
        st.x = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_y = G.LIFT_TRAVEL[1]
        st.extend_d = G.EXTEND_TRAVEL[1]
        u = seg - 13.0
        st.grip_gap = 0.0 if u < 1.0 else 40.0 * min(1.0, u - 2.0)
    elif seg < 20.0:                                # 倒车回位
        d = v * 4.0 * (1.0 - (seg - 16.0) / 4.0)
        st.x = d
        fwd = math.degrees(d / r)
    # 20..22s：初始位停两拍，循环重启
    st.wheel_deg = [fwd] * 4
    st.pod_deg = [math.degrees(st.x / G.POD_WHEEL_RADIUS), 0.0]
    return st


# ---------------------------------------------------------------- 联动模式

class UdpState:
    """收 sim_main --viewer 的 UDP 状态包（JSON，30Hz），持有最新一帧。

    无连接、非阻塞：包没来就保持上一帧（车静止），断了不崩。
    """

    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)
        self.latest = None

    def poll(self):
        try:
            while True:
                data = self.sock.recv(65536)
                self.latest = json.loads(data.decode("ascii"))
        except BlockingIOError:
            pass
        return self.latest


def state_from_snapshot(snap):
    """f407sim.snapshot() 字典 → SimState（字段一一对应；末端机构随
    v1 CMD 舵机帧解析接入后补，当前保持零位）。"""
    s = SimState()
    s.x, s.z, s.heading = snap["pose"]
    s.wheel_deg = list(snap["wheel_deg"])
    s.pod_deg = list(snap["pod_deg"])
    return s


# ---------------------------------------------------------------- 场景

class Scene:
    """装配系场景：整车件（随 pose 动）+ 机构件（随云台/压板动）。"""

    def __init__(self):
        self.geoms = []          # 依序加入 visualizer
        self.car_static = []     # 随整车位姿（底盘/圆盘/车上物块）
        self.wheels = []
        self.pods = []
        self.gimbal = self.lift = self.extend = None
        self.claws = []
        self._build()

    def _build(self):
        # ---- 地面 + 网格 + 坐标轴（真正的静态）----
        ground = o3d.geometry.TriangleMesh.create_box(600, 2, 600)
        ground.translate((-300, G.GROUND_Y - 2, -300))
        ground.paint_uniform_color((0.55, 0.55, 0.55))
        ground.compute_vertex_normals()
        self.geoms.append(ground)
        pts, lines = [], []
        for i in range(-6, 7):
            pts += [(-300, G.GROUND_Y, i * 50), (300, G.GROUND_Y, i * 50),
                    (i * 50, G.GROUND_Y, -300), (i * 50, G.GROUND_Y, 300)]
            b = len(pts)
            lines += [(b - 4, b - 3), (b - 2, b - 1)]
        grid = o3d.geometry.LineSet(
            o3d.utility.Vector3dVector(pts), o3d.utility.Vector2iVector(lines))
        grid.paint_uniform_color((0.4, 0.4, 0.45))
        self.geoms.append(grid)
        axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=60)
        axis.translate((0, G.GROUND_Y, 0))
        self.geoms.append(axis)

        # ---- 整车件 ----
        chassis = Dyn(_load_stl(G.CHASSIS_STL), color=(0.75, 0.78, 0.82))
        self.car_static.append(chassis)
        ax, az = G.TURNTABLE_AXIS
        disc = Dyn(_load_stl(G.TURNTABLE_STL),
                   base_T=tr(ax, G.TURNTABLE_TRAY_Y - 24.0, az) @ PART2ASM,
                   color=(0.45, 0.5, 0.42))
        self.car_static.append(disc)
        blk = _load_stl(G.BLOCK_STL)
        self.blocks = []
        for k in range(3):
            a = math.radians(k * 120)
            b = Dyn(blk, base_T=tr(ax + 38 * math.cos(a), G.TURNTABLE_TRAY_Y,
                                   az + 38 * math.sin(a)) @ PART2ASM @ tr(0, 0, 25),
                    color=[(0.85, 0.25, 0.25), (0.9, 0.8, 0.2),
                           (0.25, 0.4, 0.85)][k])
            self.blocks.append(b)
            self.car_static.append(b)

        # ---- 麦轮 ×4（装配系网格，居中后绕局部 z 自转，轴转到装配 x）----
        wm = _load_stl(G.MECANUM_WHEEL_STL)
        for name, pos in G.MECANUM_POSITIONS.items():
            d = Dyn(wm, base_T=_center_T(wm), color=(0.2, 0.2, 0.25))
            d.place = tr(*pos) @ ry(90.0)      # 局部轴 z → 装配 x
            self.wheels.append(d)

        # ---- OPS9 从动轮 ×2（零件空间，轴沿零件 y、轴心 y=9.5，先居中轴心）----
        pm = _load_stl(G.OMNI_WHEEL_STL)
        for name, pos in G.POD_POSITIONS.items():
            # pod1 轴沿装配 z（沿 x 滚动）；pod2 加 ry(90) 使轴沿 x（沿 z 滚动）
            orient = ry(90.0) if name == "pod2" else _mat(np.eye(3))
            d = Dyn(pm, base_T=tr(0, -9.5, 0), color=(0.3, 0.3, 0.35))
            d.place = tr(*pos) @ orient @ PART2ASM
            self.pods.append(d)

        # ---- 云台组（全部挂 gimbal 旋转之下）----
        gm = _load_stl(G.GIMBAL_STL)
        # 零件 bbox z=-34..32：底部不在 0，先抬 34 让底面为 0，再转装配系
        self.gimbal = Dyn(gm, base_T=PART2ASM @ tr(0, 0, 34.0),
                          color=(0.5, 0.55, 0.6))
        lm = _load_stl(G.LIFT_PLATE_STL)
        self.lift = Dyn(lm, base_T=PART2ASM @ _center_T(lm),
                        color=(0.85, 0.6, 0.2))
        em = _load_stl(G.EXTEND_PLATE_STL)
        self.extend = Dyn(em, base_T=PART2ASM @ _center_T(em),
                          color=(0.2, 0.75, 0.5))
        grm = _load_stl(G.GRIPPER_STL)
        for side in (1, -1):                    # 双爪镜像（单侧设计两侧等效）
            d = Dyn(grm, base_T=PART2ASM, color=(0.7, 0.3, 0.3))
            d.side = side
            self.claws.append(d)

        # 汇总加入 visualizer 的清单
        for d in (self.car_static + self.wheels + self.pods
                  + [self.gimbal, self.lift, self.extend] + self.claws):
            self.geoms.append(d.mesh)

    # ---- 每帧 ----

    def update(self, st):
        cx, cz = G.CHASSIS_CENTER               # 位姿参考车中心（约定）
        ax, az = G.GIMBAL_AXIS
        car = tr(st.x, 0, st.z) @ rot_y_at(st.heading, cx, cz)
        gim = rot_y_at(st.gimbal_deg, ax, az)
        for d in self.car_static:
            d.set_T(car)
        for d, ang in zip(self.wheels, st.wheel_deg):
            d.set_T(car @ d.place @ rz(ang))
        for d, ang in zip(self.pods, st.pod_deg):
            d.set_T(car @ d.place @ rz(ang))
        self.gimbal.set_T(car @ gim @ tr(ax, G.GIMBAL_BOTTOM_Y, az))
        self.lift.set_T(car @ gim @ tr(ax, st.lift_y + 2.0, az))
        # 伸缩压板：内侧面距云台轴 extend_d（板宽 25 → 中心再 +12.5）
        ey = st.lift_y + 10.0                   # [TODO 待核对] 压板挂高
        self.extend.set_T(car @ gim @ tr(ax + st.extend_d + 12.5, ey, az))
        # 夹爪：挂伸缩压板外端下垂（指尖向下），开口沿装配 z 分左右
        gx = ax + st.extend_d + 25.0 + 5.0      # [TODO 待核对] 挂点
        for d in self.claws:
            zoff = d.side * (6.0 + st.grip_gap / 2.0)
            mirror = _mat(np.diag([1.0, float(d.side), 1.0])) if d.side < 0 \
                else _mat(np.eye(3))
            d.set_T(car @ gim @ tr(gx, ey - 64.0, az + zoff) @ mirror)

    # ---- 运行 ----

    def run(self, state_fn, hz=30.0):
        vis = o3d.visualization.Visualizer()
        vis.create_window("gongchuang 仿真器 3D", 1280, 800)
        for g in self.geoms:
            vis.add_geometry(g)
        ro = vis.get_render_option()
        ro.mesh_show_back_face = True
        t0 = time.monotonic()
        try:
            while True:
                if not vis.poll_events():
                    break
                vis.update_renderer()
                now = time.monotonic()
                self.update(state_fn(now - t0))
                for d in (self.car_static + self.wheels + self.pods
                          + [self.gimbal, self.lift, self.extend]
                          + self.claws):
                    vis.update_geometry(d.mesh)
                time.sleep(max(0.0, 1.0 / hz - (time.monotonic() - now)))
        except KeyboardInterrupt:
            pass
        vis.destroy_window()


def main():
    ap = argparse.ArgumentParser(description="比赛仿真器 3D 可视化")
    ap.add_argument("--demo", action="store_true", help="脚本化动作循环（无 TCP）")
    ap.add_argument("--speed", type=float, default=1.0, help="demo 时间倍速")
    ap.add_argument("--tcp", action="store_true",
                    help="联动模式：监听 sim_main UDP 状态实时渲染")
    ap.add_argument("--state-port", type=int, default=9100,
                    help="UDP 状态监听口（默认 9100，与 sim_main --viewer-port 一致）")
    ap.add_argument("--hz", type=float, default=30.0)
    args = ap.parse_args()

    scene = Scene()
    if args.tcp:
        rx = UdpState(args.state_port)
        last = SimState()

        def state_fn(_t):
            nonlocal last
            snap = rx.poll()
            if snap:
                last = state_from_snapshot(snap)
            return last

        print("[viewer] 联动模式：UDP 127.0.0.1:%d 等待 sim_main --viewer ..."
              % args.state_port)
        scene.run(state_fn, hz=args.hz)
    else:
        scene.run(lambda t: demo_state(t * args.speed), hz=args.hz)


if __name__ == "__main__":
    main()
