#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""viewer.py -- 比赛仿真器 3D 可视化（Open3D，开发机直接跑）

用法：
    python viewer.py --demo            # 无 TCP：脚本化动作循环，肉眼核对几何
    python viewer.py --drive           # 一键构建并启动 WSL 闭环，UDP 状态驱动整车
    python viewer.py --tcp             # 已有 sim_main 时只收 UDP 状态实时渲染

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
from pathlib import Path
import shutil
import socket
import subprocess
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


def _live_body(mesh):
    """总装 1005 中还有场地示例盘和一个游离齿轮，不应随车走。

    只移除与该版导出包围盒和面数均吻合的两组孤立面，避免裁切后续装配。
    """
    v = np.asarray(mesh.vertices)
    tri = np.asarray(mesh.triangles)
    remove = np.zeros(len(tri), dtype=bool)
    for lo, hi, n in G.DETACHED_MESHES:
        inside = ((v >= lo) & (v <= hi)).all(axis=1)
        mask = inside[tri]
        whole = mask.all(axis=1)
        if whole.sum() == n and np.array_equal(whole, mask.any(axis=1)):
            remove |= whole
    if remove.any():
        mesh.remove_triangles_by_mask(remove)
        mesh.remove_unreferenced_vertices()
    # 只对实时显示网格聚类，几何核对模式与原 STL 保持原分辨率。
    body = mesh.simplify_vertex_clustering(voxel_size=1.5)
    body.compute_vertex_normals()
    return body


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
        v = np.asarray(self.mesh.vertices)
        np.matmul(self.base_v, R.T, out=v)
        v += t
        np.matmul(self.base_n, R.T, out=np.asarray(self.mesh.vertex_normals))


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
        st.grip_gap = G.GRIP_GAP_MAX_MM * max(0.0, min(1.0, u - 2.0))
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
    """收 sim_main 的 UDP 状态包（JSON，30Hz），持有最新一帧。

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
    直接映射装配系 x/y/绕z；v2 只驱动底盘，机构保持装配位。"""
    s = SimState()
    s.grip_gap = 0.0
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

    def __init__(self, live=False):
        self.live = live
        self.track = []
        self.trail = None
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

        # ---- 比赛场地（命题 PDF 图1；随机项取中值，待现场校准）----
        self._build_field(gz)

        # ---- 静态车体（差分导出，根系坐标直渲染，含全部机构本体）----
        body = _load_stl(G.CHASSIS_STL)
        if self.live:
            body = _live_body(body)
        chassis = Dyn(body, color=(0.75, 0.78, 0.82))
        self.car_static.append(chassis)

        # ---- 物块 ×4（顶层组件变换可靠，独立渲染）----
        blk = _load_stl(G.BLOCK_STL)
        self.blocks = []
        for comp in G.BLOCK_COMPS:
            b = Dyn(blk, base_T=P.get(T, comp),
                    color=(0.85, 0.25, 0.25))
            self.blocks.append(b)
            self.car_static.append(b)

        # ---- 动件（差分提取，root 坐标 baked；动画在 root 上叠加）----
        self.gimbal = Dyn(_load_stl(G.GIMBAL_STL),
                          color=(0.5, 0.55, 0.6))
        self.lift = Dyn(_load_stl(G.LIFT_STL),
                        color=(0.85, 0.6, 0.2))
        self.extend = Dyn(_load_stl(G.EXTEND_STL),
                          color=(0.2, 0.75, 0.5))
        gm = _load_stl(G.GRIPPER_STL)
        for side in (1, -1):
            d = Dyn(gm, color=(0.7, 0.3, 0.3))
            d.side = side
            self.claws.append(d)

        for d in (self.car_static + self.pods
                  + [self.gimbal, self.lift, self.extend] + self.claws):
            self.geoms.append(d.mesh)

    # ---- 比赛场地 ----

    def _box(self, sx, sy, sz, color, x=0.0, y=0.0, z=0.0):
        m = o3d.geometry.TriangleMesh.create_box(sx, sy, sz)
        m.translate((x - sx / 2, y - sy / 2, z))
        m.paint_uniform_color(color)
        m.compute_vertex_normals()
        return m

    def _cyl(self, r, h, color, x=0.0, y=0.0, z=0.0):
        m = o3d.geometry.TriangleMesh.create_cylinder(radius=r, height=h)
        m.translate((x, y, z + h / 2))
        m.paint_uniform_color(color)
        m.compute_vertex_normals()
        return m

    def _build_field(self, gz):
        G_ = G
        # 底板（白）
        s = G_.FIELD_SIZE
        self.geoms.append(self._box(s, s, 5, (0.92, 0.92, 0.92), 0, 0, gz - 5))
        # 十字灰车道（横竖 400 宽，叠 1mm）
        w = G_.FIELD_LANE_W
        self.geoms.append(self._box(s, w, 1, (0.62, 0.62, 0.62), 0, 0, gz))
        self.geoms.append(self._box(w, s, 1, (0.62, 0.62, 0.62), 0, 0, gz))
        # 四个淡黄区
        c = G_.FIELD_PAD_CENTER
        p = G_.FIELD_PAD_SIZE
        for sx in (-1, 1):
            for sy in (-1, 1):
                self.geoms.append(self._box(p, p, 1, (0.95, 0.93, 0.78),
                                            sx * c, sy * c, gz))
        # 启停区 ×2（蓝）
        for cx, cy in (G_.FIELD_START1_CENTER, G_.FIELD_START2_CENTER):
            self.geoms.append(self._box(G_.FIELD_START_SIZE, G_.FIELD_START_SIZE,
                                        1.5, (0.25, 0.35, 0.85), cx, cy, gz))
        # 暂存区（左侧竖放）+ 3 圆环
        sw, sl = G_.FIELD_STORAGE_SIZE
        scx, scy = G_.FIELD_STORAGE_CENTER
        self.geoms.append(self._box(sw, sl, 1.5, (0.85, 0.88, 0.85), scx, scy, gz))
        for k in (-1, 0, 1):
            self.geoms.append(self._cyl(40.0, 0.5, (0.3, 0.3, 0.3),
                                        scx, scy + k * G_.FIELD_RING_PITCH, gz + 1.5))
        # 粗加工区（底边横放）+ 3 圆环
        rw, rl = G_.FIELD_ROUGH_SIZE
        rcx, rcy = G_.FIELD_ROUGH_CENTER
        self.geoms.append(self._box(rw, rl, 1.5, (0.85, 0.88, 0.85), rcx, rcy, gz))
        for k in (-1, 0, 1):
            self.geoms.append(self._cyl(40.0, 0.5, (0.3, 0.3, 0.3),
                                        rcx + k * G_.FIELD_RING_PITCH, rcy, gz + 1.5))
        # 原料区转盘（φ300 圆柱）
        self.geoms.append(self._cyl(G_.FIELD_TURNOUT_DIA / 2, G_.FIELD_TURNOUT_H,
                                    (0.75, 0.72, 0.65),
                                    *G_.FIELD_TURNOUT_CENTER, gz))
        # 二维码板（右缘中部，A4 竖板朝场内）
        qx, qy = G_.FIELD_QR_POS
        self.geoms.append(self._box(210.0, 5.0, 297.0, (0.9, 0.9, 0.95),
                                    qx, qy, gz))
        # 障碍物 φ50×100
        for ox, oy in G_.FIELD_OBS_SAMPLES:
            self.geoms.append(self._cyl(G_.FIELD_OBS_SIZE[0] / 2,
                                        G_.FIELD_OBS_SIZE[1],
                                        (0.15, 0.15, 0.15), ox, oy, gz))

    # ---- 每帧 ----

    def update(self, st):
        pose = tr(st.x, st.y, 0.0) @ rot_z_at(st.heading, 0.0, 0.0)
        for d in self.car_static:
            d.set_T(pose)
        for d in self.pods:
            d.set_T(pose)
        # 云台：绕 (0,85) 竖直轴（root 坐标已 baked，动画直接绕轴转）
        gim = rot_z_at(st.gimbal_deg, *G.GIMBAL_AXIS)
        self.gimbal.set_T(pose @ gim)
        self.lift.set_T(pose @ _mat(np.eye(3),
                                    np.array(G.LIFT_DIR) * st.lift_dz))
        self.extend.set_T(pose @ _mat(np.eye(3),
                                      np.array(G.EXTEND_DIR) * st.extend_dd))
        # 夹爪开口：沿 GRIP_DIR 反向平移（单侧差分爪，第二爪动画对称）
        gd = np.array(G.GRIP_DIR)
        for d in self.claws:
            off = _mat(np.eye(3), gd * d.side * st.grip_gap / 2.0)
            d.set_T(pose @ off)

    # ---- 运行 ----

    def draw_track(self, vis, st):
        # 车中心真值投影到地面，增量过小不采点。最多保留 1200 段。
        if self.track and math.hypot(st.x-self.track[-1][0], st.y-self.track[-1][1]) < 4:
            return
        self.track.append((st.x, st.y))
        self.track = self.track[-1201:]
        if len(self.track) < 2:
            return
        xy = np.asarray(self.track)
        diff = np.diff(xy, axis=0)
        normal = diff[:, ::-1] * [-1, 1] * (6 / np.linalg.norm(diff, axis=1))[:, None]
        # 每段 12mm 宽，比 OpenGL 线宽在不同显卡上的效果稳定。
        v = np.stack((xy[:-1]+normal, xy[:-1]-normal, xy[1:]+normal, xy[1:]-normal), axis=1)
        v = np.column_stack((v.reshape(-1, 2), np.full(len(diff)*4, G.GROUND_Z+3)))
        f = np.arange(len(diff))[:, None]*4 + [0, 1, 2, 2, 1, 3]
        new = self.trail is None
        if new:
            self.trail = o3d.geometry.TriangleMesh()
        self.trail.vertices = o3d.utility.Vector3dVector(v)
        self.trail.triangles = o3d.utility.Vector3iVector(f.reshape(-1, 3))
        self.trail.paint_uniform_color((0.0, 0.84, 0.76))
        self.trail.compute_vertex_normals()
        if new:
            vis.add_geometry(self.trail, reset_bounding_box=False)
        else:
            vis.update_geometry(self.trail)

    def run(self, state_fn, hz=30.0):
        vis = o3d.visualization.Visualizer()
        if not vis.create_window("gongchuang 仿真器 3D", 1280, 800):
            raise RuntimeError("Open3D 窗口创建失败")
        for g in self.geoms:
            vis.add_geometry(g)
        ro = vis.get_render_option()
        ro.mesh_show_back_face = True
        # 俯视保留车顶和两段闭环轨迹，滚轮可缩放查看场地。
        vc = vis.get_view_control()
        vc.set_front((0.35, -1.0, 1.5))
        vc.set_up((0, 0, 1))
        vc.set_lookat((-110, 140, 60) if self.live else (0, 120, 100))
        vc.set_zoom(0.24 if self.live else 0.21)
        t0 = time.monotonic()
        last = None
        try:
            while True:
                if not vis.poll_events():
                    break
                now = time.monotonic()
                st = state_fn(now - t0)
                key = (st.x, st.y, st.heading)
                if not self.live or key != last:
                    self.update(st)
                    for d in (self.car_static + self.wheels + self.pods
                              + [self.gimbal, self.lift, self.extend]
                              + self.claws):
                        vis.update_geometry(d.mesh)
                    if self.live:
                        self.draw_track(vis, st)
                    last = key
                    vis.update_renderer()
                time.sleep(max(0.0, 1.0 / hz - (time.monotonic() - now)))
        except KeyboardInterrupt:
            pass
        finally:
            vis.destroy_window()


def drive_command(port):
    """Windows 负责 Open3D，构建和运行闭环都在 Ubuntu 中进行。"""
    root = Path(__file__).resolve().parents[2]
    prefix = (["wsl.exe", "-d", "Ubuntu-24.04", "--cd", str(root), "--exec"]
              if os.name == "nt" else [])
    subprocess.run(prefix + ["cmake", "-S", "pi4/motion", "-B", "pi4/motion/build",
                             "-DCMAKE_BUILD_TYPE=Release"], cwd=root, check=True)
    subprocess.run(prefix + ["cmake", "--build", "pi4/motion/build", "--target",
                             "sim_nav_v2", "--parallel", "2"], cwd=root, check=True)
    return prefix + ["python3", "pi4/sim/sim_main.py", "--demo",
                     "--viewer-port", str(port), "--seconds", "60"]


def main():
    ap = argparse.ArgumentParser(description="比赛仿真器 3D 可视化")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--demo", action="store_true", help="脚本化动作循环（无 TCP）")
    mode.add_argument("--drive", action="store_true", help="启动 C++ + 虚拟 407 底盘闭环")
    mode.add_argument("--tcp", action="store_true", help="只监听已有 sim_main 的 UDP 状态")
    ap.add_argument("--speed", type=float, default=1.0, help="demo 时间倍速")
    ap.add_argument("--state-port", type=int, help="UDP 状态口（--tcp 默认 9100，--drive 自动分配）")
    ap.add_argument("--hz", type=float, default=30.0)
    args = ap.parse_args()
    if not math.isfinite(args.hz) or args.hz <= 0:
        ap.error("--hz 必须为正数")
    for path in (G.CHASSIS_STL, G.BLOCK_STL, G.GIMBAL_STL, G.LIFT_STL,
                 G.EXTEND_STL, G.GRIPPER_STL):
        if not os.path.isfile(path):
            ap.error("缺少 %s，请用 SIM_STL_DIR 指定本地模型目录" % path)
    if not (args.tcp or args.drive):
        Scene().run(lambda t: demo_state(t * args.speed), hz=args.hz)
        return

    rx = UdpState(args.state_port if args.state_port is not None else (0 if args.drive else 9100))
    proc = None
    try:
        port = rx.sock.getsockname()[1]
        command = drive_command(port) if args.drive else None
        scene = Scene(live=True)
        last = SimState()
        last.grip_gap = 0.0
        finished = False

        def state_fn(_t):
            nonlocal last, proc, finished
            if command and proc is None:  # 窗口加载后才起跑
                proc = subprocess.Popen(command, cwd=Path(__file__).resolve().parents[2])
            snap = rx.poll()
            if snap:
                last = state_from_snapshot(snap)
            if proc and not finished and proc.poll() is not None:
                finished = True
                if proc.returncode:
                    raise SystemExit(proc.returncode)
                if not snap:
                    raise RuntimeError("没有收到仿真状态，请检查 WSL 与 Windows 的本机 UDP 通路")
                print("[viewer] 闭环结束，保留末帧。按 Esc 关闭。", flush=True)
            return last

        print("[viewer] UDP 127.0.0.1:%d" % port, flush=True)
        scene.run(state_fn, hz=args.hz)
    finally:
        rx.sock.close()
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait()


if __name__ == "__main__":
    main()
