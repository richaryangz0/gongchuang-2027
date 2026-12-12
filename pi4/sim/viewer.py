#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""viewer.py -- 比赛仿真器 3D 可视化（Open3D，开发机直接跑）

用法：
    python viewer.py --demo            # 无 TCP：脚本化动作循环，肉眼核对几何
    python viewer.py --tcp             # 联动模式：收 sim_main UDP 状态实时渲染
        （sim_main 侧：python sim_main.py --tcp 9000 --viewer）

分层纪律（用户 2026-12-13 定）：
    电机模型管"轴"（f407sim），传动层管"轴→末端"换算，本文件只管"末端→画面"。

坐标系（2026-12-13 改版）：SW 总装1005 装配系——x/y 地面、z 朝上、mm。
摆位不再手写：全部从 sw_assembly_world.json（SolidWorks COM 导出的组件
根系 4x4，见 sw_dump.py）读取。渲染后肉眼核对，偏差回填 SW/geometry。

动件动画轴（Guess 待核对）：
    云台    绕过组件原点 (0, 85) 的世界竖直轴
    升降    沿世界 z 平移 Δz
    伸缩    沿立柱局部 y 轴（世界方向）平移 Δd
    夹爪    沿零件 y 中线镜像 + 开口平移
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
import sw_pose as P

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


def rz(deg):
    return _mat(_rot("z", deg))


def rot_z_at(deg, ax, ay):
    """绕装配系竖直 z 轴、过地面点 (ax, ay) 旋转 deg 度。"""
    return _mat(_rot("z", deg), (ax, ay, 0.0)) @ tr(-ax, -ay, 0.0)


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

    base_T 在实例化时一次 baked 进 base 顶点；之后每帧 set_T 直接叠。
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

    x, y       整车地面位置（装配系，参考底盘子装配原点=根系原点）
    heading    整车朝向（deg，绕竖直 z；0 = SW 装配朝向）
    wheel_deg  [4] 麦轮自转角（绕各自轮轴）
    pod_deg    [2] OPS9 从动轮自转角
    gimbal_deg   云台转角（0 = SW 装配朝向）
    lift_dz      升降 Δz（LIFT_TRAVEL_MM 内）
    extend_dd    伸缩 Δd（EXTEND_TRAVEL_MM 内）
    grip_gap     夹爪开口（mm，0=闭合）
    """

    def __init__(self):
        self.x, self.y, self.heading = 0.0, 0.0, 0.0
        self.wheel_deg = [0.0, 0.0, 0.0, 0.0]
        self.pod_deg = [0.0, 0.0]
        self.gimbal_deg = 0.0
        self.lift_dz = G.LIFT_TRAVEL_MM[0]
        self.extend_dd = G.EXTEND_TRAVEL_MM[0]
        self.grip_gap = 40.0


def smooth(a, b, u):
    """smoothstep：u∈0..1 从 a 到 b。"""
    u = min(1.0, max(0.0, u))
    u = u * u * (3 - 2 * u)
    return a + (b - a) * u


def demo_state(t):
    """脚本化动作循环（周期 22s）：前进→云台转→升降→伸缩→夹爪→倒车回位。

    仅用于肉眼核对几何，不代表真实时序（时长参数待实测回填）。
    """
    st = SimState()
    seg = t % 22.0
    v = 60.0                                        # mm/s demo 速度
    r = G.MECANUM_RADIUS
    fwd = 0.0
    if seg < 4.0:                                   # 前进（车头 = +y）
        d = v * seg
        st.y = d
        fwd = math.degrees(d / r)
    elif seg < 7.0:                                 # 原地云台 0→90
        st.y = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = smooth(0.0, 90.0, (seg - 4.0) / 3.0)
    elif seg < 10.0:                                # 升降
        st.y = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_dz = smooth(G.LIFT_TRAVEL_MM[0], G.LIFT_TRAVEL_MM[1],
                            (seg - 7.0) / 3.0)
    elif seg < 13.0:                                # 伸缩
        st.y = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_dz = G.LIFT_TRAVEL_MM[1]
        st.extend_dd = smooth(G.EXTEND_TRAVEL_MM[0], G.EXTEND_TRAVEL_MM[1],
                              (seg - 10.0) / 3.0)
    elif seg < 16.0:                                # 夹爪 闭→保持→开
        st.y = v * 4.0
        fwd = math.degrees(v * 4.0 / r)
        st.gimbal_deg = 90.0
        st.lift_dz = G.LIFT_TRAVEL_MM[1]
        st.extend_dd = G.EXTEND_TRAVEL_MM[1]
        u = seg - 13.0
        st.grip_gap = 0.0 if u < 1.0 else G.GRIP_GAP_MAX_MM * min(1.0, u - 2.0)
    elif seg < 20.0:                                # 倒车回位
        d = v * 4.0 * (1.0 - (seg - 16.0) / 4.0)
        st.y = d
        fwd = math.degrees(d / r)
    # 20..22s：初始位停两拍，循环重启
    st.wheel_deg = [fwd] * 4
    st.pod_deg = [math.degrees(st.y / G.POD_WHEEL_RADIUS), 0.0]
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
    """f407sim.snapshot() 字典 → SimState。sim 的平面位姿 (x, y, θ)
    直接映射装配系 x/y/绕z；末端机构随 v1 CMD 舵机帧解析接入后补。"""
    s = SimState()
    s.x, s.y, s.heading = snap["pose"]
    s.wheel_deg = list(snap["wheel_deg"])
    s.pod_deg = list(snap["pod_deg"])
    return s


# ---------------------------------------------------------------- 场景

class Scene:
    """SW 装配系场景：摆位全部来自 sw_assembly_world.json。

    静态件按组件根系变换直渲染；整车运动 = pose 变换叠在所有车件上；
    动件（云台/压板/夹爪）在组件变换上叠动画偏移。
    """

    def __init__(self):
        self.geoms = []
        self.car_static = []     # 随整车位姿
        self.wheels = []
        self.pods = []
        self.gimbal = self.lift = self.extend = None
        self.claws = []
        self.gimbal_axis = (0.0, 85.0)   # [SW] 云台组件根系平移 (x,y)
        self._build()

    def _build(self):
        T = P.load(G.SW_WORLD_JSON)

        # ---- 地面 + 网格 + 坐标轴（真正的静态）----
        gz = G.GROUND_Z
        ground = o3d.geometry.TriangleMesh.create_box(600, 600, 2)
        ground.translate((-300, -300, gz - 2))
        ground.paint_uniform_color((0.55, 0.55, 0.55))
        ground.compute_vertex_normals()
        self.geoms.append(ground)
        pts, lines = [], []
        for i in range(-6, 7):
            pts += [(-300, i * 50, gz), (300, i * 50, gz),
                    (i * 50, -300, gz), (i * 50, 300, gz)]
            b = len(pts)
            lines += [(b - 4, b - 3), (b - 2, b - 1)]
        grid = o3d.geometry.LineSet(
            o3d.utility.Vector3dVector(pts), o3d.utility.Vector2iVector(lines))
        grid.paint_uniform_color((0.4, 0.4, 0.45))
        self.geoms.append(grid)
        axis = o3d.geometry.TriangleMesh.create_coordinate_frame(size=60)
        axis.translate((0, 0, gz))
        self.geoms.append(axis)

        # ---- 静态件（组件根系变换直渲染）----
        chassis = Dyn(_load_stl(G.CHASSIS_STL), color=(0.75, 0.78, 0.82))
        self.car_static.append(chassis)

        disc = Dyn(_load_stl(G.TURNTABLE_STL),
                   base_T=P.get(T, G.TURNTABLE_COMP),
                   color=(0.45, 0.5, 0.42))
        self.car_static.append(disc)

        blk = _load_stl(G.BLOCK_STL)
        self.blocks = []
        for comp in G.BLOCK_COMPS:
            b = Dyn(blk, base_T=P.get(T, comp),
                    color=(0.85, 0.25, 0.25))
            self.blocks.append(b)
            self.car_static.append(b)

        ops9 = Dyn(_load_stl(G.OPS9_STL),
                   base_T=P.get(T, G.OPS9_COMP),
                   color=(0.3, 0.3, 0.35))
        self.car_static.append(ops9)

        sample = Dyn(_load_stl(G.SAMPLE_STL),
                     base_T=P.get(T, G.SAMPLE_COMP),
                     color=(0.6, 0.65, 0.55))
        self.car_static.append(sample)

        # ---- 麦轮 ×4（轮体居中后放联轴器组件变换下，绕轮轴自转）----
        wm = _load_stl(G.MECANUM_WHEEL_STL)
        for comp in G.MECANUM_HUB_COMPS:
            d = Dyn(wm, base_T=_center_T(wm), color=(0.2, 0.2, 0.25))
            d.hub_T = P.get(T, comp)
            self.wheels.append(d)

        # ---- OPS9 从动轮 ×2（组件根系变换；轮心径向=零件原点）----
        pm = _load_stl(G.OMNI_WHEEL_STL)
        for comp in G.OMNI_WHEEL_COMPS:
            d = Dyn(pm, base_T=P.get(T, comp), color=(0.35, 0.35, 0.4))
            self.pods.append(d)

        # ---- 云台组（动件 STL 存原始顶点，每帧 pose @ 动画 @ 组件T 单次变换）----
        self.gimbal_T = P.get(T, G.GIMBAL_COMP)
        self.lift_T = P.get(T, G.LIFT_PLATE_COMP)
        self.extend_T = P.get(T, G.EXTEND_PLATE_COMP)
        self.extend_dir = P.get(T, G.SLIDE_TOWER_COMP)[:3, 0]  # [Guess] 立柱局部 x（滑台方向）
        self.grip_T = P.get(T, G.GRIPPER_COMP)
        self.gimbal = Dyn(_load_stl(G.GIMBAL_STL),
                          color=(0.5, 0.55, 0.6))
        self.lift = Dyn(_load_stl(G.LIFT_PLATE_STL),
                        color=(0.85, 0.6, 0.2))
        self.extend = Dyn(_load_stl(G.EXTEND_PLATE_STL),
                          color=(0.2, 0.75, 0.5))
        gm = _load_stl(G.GRIPPER_STL)
        # 夹爪镜像：沿零件 y 中面翻转（STL y[-46,8] → 中线 y=-19）
        mirror_T = tr(0, 2.0 * -19.0, 0) @ _mat(np.diag([1.0, -1.0, 1.0]))
        for side in (1, -1):
            d = Dyn(gm, color=(0.7, 0.3, 0.3))
            d.side = side
            d.mirror = mirror_T if side < 0 else np.eye(4)
            self.claws.append(d)

        for d in (self.car_static + self.wheels + self.pods
                  + [self.gimbal, self.lift, self.extend] + self.claws):
            self.geoms.append(d.mesh)

    # ---- 每帧 ----

    def update(self, st):
        pose = tr(st.x, st.y, 0.0) @ rot_z_at(st.heading, 0.0, 0.0)
        for d in self.car_static:
            d.set_T(pose)
        for d, ang in zip(self.wheels, st.wheel_deg):
            d.set_T(pose @ d.hub_T @ rz(ang))
        for d, ang in zip(self.pods, st.pod_deg):
            d.set_T(pose)                      # [TODO] 从动轮自转轴待冻结
        gim = rot_z_at(st.gimbal_deg, *self.gimbal_axis)
        self.gimbal.set_T(pose @ gim @ self.gimbal_T)
        self.lift.set_T(pose @ tr(0, 0, st.lift_dz) @ self.lift_T)
        self.extend.set_T(pose @ _mat(np.eye(3),
                                      self.extend_dir * st.extend_dd)
                          @ self.extend_T)
        # 夹爪开口：grip 零件空间沿 y 反向平移（镜像作用在零件空间）
        for d in self.claws:
            d.set_T(pose @ self.grip_T @ tr(0, d.side * st.grip_gap / 2.0, 0.0)
                    @ d.mirror)

    # ---- 运行 ----

    def run(self, state_fn, hz=30.0):
        vis = o3d.visualization.Visualizer()
        vis.create_window("gongchuang 仿真器 3D", 1280, 800)
        for g in self.geoms:
            vis.add_geometry(g)
        ro = vis.get_render_option()
        ro.mesh_show_back_face = True
        # 初始视点：斜俯瞰整车
        vc = vis.get_view_control()
        vc.set_front((0.0, -1.0, 0.6))
        vc.set_up((0, 0, 1))
        vc.set_lookat((0, 0, 0))
        vc.set_zoom(0.55)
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
