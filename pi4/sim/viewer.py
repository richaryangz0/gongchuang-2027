#!/usr/bin/env python3
"""总装 1005 运动副检查与比赛场景。3D 只消费反馈，闭环不依赖窗口。"""
import argparse
import json
import math
import os
import random
import sys
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
import socket
import subprocess
import time

import numpy as np
import open3d as o3d
from open3d.visualization import gui, rendering

import field
import geometry as G
from mechanism import AXES, JointDemo
from rig import forward
from sim_main import make_sim
from session_log import PairIndex, is_centering
from match_world import World, validate_scene, raw_offset
from match_clock import timer_text, LIMIT_S

ROOT = Path(__file__).resolve().parents[2]
CAMERA_LABEL_PX = 24
# pythonw 从快捷方式启动时，构建和运行 WSL 子进程不另弹控制台。
PROCESS_FLAGS = getattr(subprocess, "CREATE_NO_WINDOW", 0) if sys.stdout is None else 0
NAMES = {"gimbal_deg": "云台", "lift_mm": "升降", "extend_mm": "伸缩",
         "jaw_deg": "夹爪", "tray_deg": "后盘"}
COLORS = {
    "body": (.38, .48, .60), "tower": (.10, .38, .75),
    "lift": (.16, .64, .72), "tool": (.91, .52, .10), "camera": (.08, .11, .18),
    "jaw0": (.94, .21, .10), "jaw1": (.94, .21, .10), "tray": (.39, .30, .69),
    "wheel": (.12, .16, .21), "pod": (.14, .60, .39), "tray_camera": (.15, .16, .26),
}


def load_rig(path):
    meshes = {}
    with np.load(path, allow_pickle=False) as data:
        for name in json.loads(data["members"].item()):
            mesh = o3d.geometry.TriangleMesh(
                o3d.utility.Vector3dVector(data[name+"_v"].astype(float)),
                o3d.utility.Vector3iVector(data[name+"_f"]))
            color = COLORS[name] if name in COLORS else COLORS[name[:-1]]
            mesh.paint_uniform_color(color)
            if name.startswith("pod"):
                # 滚子上做一道目视标记，随网格转动，便于观察慢速自转。
                i = int(name[-1])
                points = np.asarray(mesh.vertices)-G.POD_AXES[i]
                stripe = (points[:, 2] < -16.) & (np.abs(points[:, 1-i]) < 4.)
                np.asarray(mesh.vertex_colors)[stripe] = (1., .76, .14)
            meshes[name] = mesh.compute_vertex_normals()
    return meshes


def transforms(snap):
    positions = {k: v["position"] for k, v in snap["joints"].items()}
    return forward(snap["pose"], snap["wheel_deg"], snap["pod_deg"], positions,
                   snap.get("tray_zero_deg", 0.))


def material(shader):
    m = rendering.MaterialRecord()
    m.shader = shader
    m.base_roughness = .65
    return m


class Scene:
    def __init__(self, window, snap):
        self.widget = gui.SceneWidget()
        self.scene = rendering.Open3DScene(window.renderer)
        self.widget.scene = self.scene
        self.scene.set_background([.055, .075, .105, 1.])
        self.scene.set_lighting(self.scene.NO_SHADOWS, [-.4, .5, -1.])
        flat, lit = material("defaultUnlit"), material("defaultLit")
        self.scene.add_geometry("field", field.surface(), flat)
        self.task = G.TASK
        self.scene.add_geometry("qr", field.board(), flat)
        self.scene.add_geometry("raw", field.raw_station(), lit)
        self.blocks = set()
        self.live_blocks = False
        meshes = load_rig(G.RIG_PATH)
        if meshes.keys() != transforms(snap).keys():
            raise ValueError("模型分组与运动副不符，请重新导出")
        for key, mesh in meshes.items():
            self.scene.add_geometry(key, mesh, lit)
        self.track = []
        self.pod_view = False
        self.update(snap, trace=False)
        self.widget.frame = gui.Rect(0, 0, 960, 900)
        self.widget.setup_camera(50., self.scene.bounding_box, np.zeros(3))
        self.widget.set_on_mouse(self.mouse)
        self.overhead = False
        self.zoom = 1.

    def projection(self):
        rect = self.widget.frame
        aspect = rect.width/rect.height if rect.width and rect.height else 1.
        if self.overhead:
            # 正投影下，启停区边界可与高处横梁直接比较。
            h = max(1420., 1320./aspect) / self.zoom
            self.scene.camera.set_projection(rendering.Camera.Projection.Ortho,
                                             -h*aspect, h*aspect, -h, h, 1., 10000.)
        else:
            self.scene.camera.set_projection(50., aspect, 1., 10000., rendering.Camera.FovType.Vertical)

    def mouse(self, event):
        if self.overhead and event.type == gui.MouseEvent.WHEEL:
            self.zoom = max(.5, min(30., self.zoom*1.12**event.wheel_dy))
            self.projection()
            self.widget.force_redraw()
            return gui.Widget.EventCallbackResult.CONSUMED
        return gui.Widget.EventCallbackResult.IGNORED

    def update(self, snap, trace):
        previous = self.matrices["body"] if self.pod_view else None
        self.matrices = transforms(snap)
        if self.pod_view and not np.array_equal(self.matrices["body"], previous):
            self.follow_pods()
        for name, matrix in self.matrices.items():
            self.scene.set_geometry_transform(name, matrix)
        if snap.get("task_code", self.task) != self.task:
            self.task = snap["task_code"]
            self.scene.remove_geometry("qr")
            self.scene.add_geometry("qr", field.board(self.task), material("defaultUnlit"))
            for name in self.blocks:
                self.scene.remove_geometry(name)
            self.blocks.clear()
        if "blocks" in snap:
            self.update_blocks(snap["blocks"])
            raw_pose = np.eye(4)
            raw_pose[:2, 3] = snap.get("raw_offset_mm", (0., 0.))
            self.scene.set_geometry_transform("raw", raw_pose)
        if trace and not self.pod_view:
            self.draw_track(snap["pose"])
        self.widget.force_redraw()

    def update_blocks(self, blocks):
        lit = material("defaultLit")
        if not self.live_blocks:
            self.scene.remove_geometry("raw")
            self.scene.add_geometry("raw", field.raw_station(include_blocks=False), lit)
            self.live_blocks = True
        visible = set()
        for block in blocks:
            name = "block_" + block["id"]
            visible.add(name)
            if name not in self.blocks:
                self.scene.add_geometry(name, field.block(0., 0., 0., block["rgb"]), lit)
            matrix = np.eye(4)
            matrix[:3, 3] = block["xyz"]
            if "attached" in block:
                matrix = self.matrices[block["attached"]] @ matrix
            self.scene.set_geometry_transform(name, matrix)
        for name in self.blocks - visible:
            self.scene.remove_geometry(name)
        self.blocks = visible

    def follow_pods(self):
        # 只在底部检查模式跟随车身。位置单位 mm，地板暂时隐藏。
        body = self.matrices["body"]
        center = (body @ [-30., 6., -55., 1.])[:3]
        eye = center + body[:3, :3] @ [125., 102., -209.]
        self.widget.look_at(center, eye, body[:3, 1])
        self.widget.center_of_rotation = center

    def view(self, kind):
        # 仅 OPS9 底部检查视角跟车，其余视角刷新时保留用户的鼠标操作。
        # Open3D 的 look_at 使用上一次的透视视场角。正投影没有这个角度。
        if self.overhead:
            self.overhead = False
            self.projection()
        self.pod_view = kind == "pods"
        self.scene.show_geometry("field", not self.pod_view)
        if self.scene.has_geometry("track"):
            self.scene.show_geometry("track", not self.pod_view)
        if self.pod_view:
            self.follow_pods()
            self.projection()
            return
        self.overhead = kind == "field"
        self.zoom = 1.
        if kind == "field":
            center = np.array([0., 100., G.GROUND_Z])
            offset, up = (0., 0., 3100.), (0., 1., 0.)
        elif kind == "tool":
            center = (self.matrices["tool"] @ [*G.TOOL_CENTER, 1])[:3]
            offset = self.matrices["tool"][:3, :3] @ [200., -295., -80.]
            up = (0., 0., 1.)
        else:
            center = (self.matrices["body"] @ [0., 60., 100., 1])[:3]
            offset = self.matrices["body"][:3, :3] @ [970., -195., 450.]
            up = (0., 0., 1.)
        self.widget.look_at(center, center+offset, np.array(up))
        self.widget.center_of_rotation = center
        self.projection()

    def draw_track(self, pose):
        p = [*pose[:2], G.GROUND_Z+2]
        if self.track and math.dist(p, self.track[-1]) < 6:
            return
        self.track.append(p)
        self.track = self.track[-1201:]
        if len(self.track) < 2:
            return
        if self.scene.has_geometry("track"):
            self.scene.remove_geometry("track")
        # 12 mm 宽的地面条带。unlitLine 在部分驱动的正交相机下不可见。
        points = np.asarray(self.track)
        delta = np.diff(points, axis=0)
        normal = np.cross([0, 0, 1], delta)
        normal *= 6 / np.linalg.norm(normal, axis=1, keepdims=True)
        v = np.stack((points[:-1]+normal, points[:-1]-normal,
                      points[1:]+normal, points[1:]-normal), axis=1)
        f = 4*np.arange(len(delta))[:, None]+[0, 1, 2, 2, 1, 3]
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(v.reshape(-1, 3)),
                                         o3d.utility.Vector3iVector(f.reshape(-1, 3)))
        mesh.paint_uniform_color((.01, .52, .36)).compute_vertex_normals()
        self.scene.add_geometry("track", mesh, material("defaultUnlit"))


class UdpState:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.setblocking(False)
        self.latest = None
        self.images = None

    def poll(self):
        try:
            while True:
                data = self.sock.recv(65536)
                if data.startswith(b"V"):
                    self.images = data[1:]
                    continue
                snap = json.loads(data)
                # 兼容仅含底盘的旧版观察包，关节保持 CAD 参考位。
                if "joints" not in snap:
                    snap["joints"] = make_sim(None).mechanism.snapshot()
                self.latest = snap
        except BlockingIOError:
            return self.latest


def layout_colors(task, order):
    validate_scene(task, order)
    return "+".join("".join(batch[int(k)-1] for k in row)
                    for batch, row in zip(task.split("+")[::2], order.split("+")))


def layout_order(task, colors):
    validate_scene(task, "123+123")
    groups = colors.split("+")
    if len(groups) != 2:
        raise ValueError("请填写两批颜色，例如 461+164")
    rows = []
    for batch, row in zip(task.split("+")[::2], groups):
        if sorted(row) != sorted(batch):
            raise ValueError("摆盘必须与各批的三种颜色一致")
        rows.append("".join(str(batch.index(k)+1) for k in row))
    return "+".join(rows)


def random_scene(rng):
    def shuffle(chars):
        return "".join(rng.sample(chars, 3))

    first = shuffle("123456")
    task = "+".join((first, shuffle("123"), shuffle(first), shuffle("123")))
    return task, shuffle(first)+"+"+shuffle(first), rng.randrange(2)


def plate_settings(offset, timing):
    xy = raw_offset(offset)
    try:
        phase, stop = map(float, timing.replace("，", ",").split(","))
    except ValueError as exc:
        raise ValueError("请填写初相秒数,停留秒数") from exc
    if not math.isfinite(stop) or stop <= 0 or not 0 <= phase < 3*stop+8:
        raise ValueError("停留须为正，初相须在一圈内")
    return xy, phase, stop


def start_backend(command, recording=None):
    # pythonw 无控制台。WSL 仍需要有效的 stdout/stderr，否则首次 flush 就会退出。
    # 日志与录制目录同级，目录本身由 Recorder 独占创建。
    if recording:
        recording.parent.mkdir(parents=True, exist_ok=True)
        with recording.with_suffix(".log").open("xb") as log:
            return subprocess.Popen(command, cwd=ROOT, creationflags=PROCESS_FLAGS,
                                    stdin=subprocess.PIPE, stdout=log, stderr=subprocess.STDOUT)
    output = subprocess.DEVNULL if sys.stdout is None else None
    return subprocess.Popen(command, cwd=ROOT, creationflags=PROCESS_FLAGS,
                            stdout=output, stderr=output)


def stop_backend(proc):
    if proc and proc.stdin:
        proc.stdin.close()
        try:
            proc.wait(timeout=6.)
        except subprocess.TimeoutExpired:
            pass
    if proc and proc.poll() is None:
        proc.terminate()
        proc.wait()


def drive_command(port, zone, match=False):
    prefix = (["wsl.exe", "-d", "Ubuntu-24.04", "--cd", str(ROOT), "--exec"]
              if os.name == "nt" else [])
    build = (["cmake", "-S", "pi4/motion", "-B", "pi4/motion/build", "-DCMAKE_BUILD_TYPE=Release"],
             ["cmake", "--build", "pi4/motion/build", "--target", "sim_nav_v2", "--parallel", "2"])
    for step in build:
        subprocess.run(prefix + step, cwd=ROOT, check=True, creationflags=PROCESS_FLAGS,
                       stdout=subprocess.PIPE if sys.stdout is None else None,
                       stderr=subprocess.STDOUT if sys.stdout is None else None)
    if match:
        # 允许校赛联调跑到终场。初赛 180 s 计时与各环节的保护仍独立生效。
        return prefix + ["python3", "pi4/sim/match_main.py", "--viewer-port", str(port),
                         "--watch-viewer", "--seconds", "780"]
    return prefix + ["python3", "pi4/sim/sim_main.py", "--demo", "--zone", str(zone),
                     "--viewer-port", str(port), "--seconds", "60"]


def preview_rgb(jpeg, width, height):
    """UDP 的单帧上下排布保持到最后一次纹理上传，防止两路串图。"""
    import cv2
    frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if frame is None or frame.shape != (468, 416, 3):
        return None
    return camera_rgb(frame, width, height)


def camera_rgb(frame, width, height):
    import cv2
    # 保留每个镜头的全部视野，标识单独占一行。
    stride = height+CAMERA_LABEL_PX
    image = np.empty((stride*2, width, 3), np.uint8)
    for i, name, color in [(0, "01   REAR  /  QR", (209, 205, 59)),
                           (1, "02   GRIPPER  /  DOWN", (71, 181, 253))]:
        y = i*stride
        image[y+CAMERA_LABEL_PX:y+stride] = cv2.resize(
            frame[i*234:(i+1)*234], (width, height), interpolation=cv2.INTER_AREA)
        image[y:y+CAMERA_LABEL_PX] = (34, 27, 21)
        image[y:y+CAMERA_LABEL_PX, :5] = color
        cv2.putText(image, name, (13, y+16), cv2.FONT_HERSHEY_SIMPLEX,
                    .44, color, 1, cv2.LINE_AA)
    return cv2.cvtColor(image, cv2.COLOR_BGR2RGB)


class Inspector:
    def __init__(self, args):
        self.args = args
        self.starts_process = args.drive or args.match
        self.record = PairIndex(args.replay) if args.replay else None
        self.center_origin = None
        self.index, self.elapsed, self.playing = -1, 0., False
        self.zone = args.zone or (1 if self.starts_process else None)
        self.sim = make_sim(self.zone)
        self.plant = self.sim.mechanism
        self.demo = JointDemo(self.plant) if args.demo else None
        self.live = args.tcp or self.starts_process or bool(self.record)
        self.rx = self.command = self.proc = self.error = None
        self.finished = False
        self.recording = self.build = None
        self.snap = self.sim.snapshot()
        title = "Gongchuang 2027  /  1005"
        if self.record:
            title += f"  /  Replay  /  {args.replay.name}"
        if args.match:
            title += "  /  Live match"
        self.window = gui.Application.instance.create_window(title, 1380, 900)
        self.model = Scene(self.window, self.snap)
        self.window.add_child(self.model.widget)
        self.make_panel()
        self.window.add_child(self.panel)
        self.laid_out = False
        self.window.set_on_layout(self.layout)
        self.window.set_on_tick_event(self.tick)
        self.window.set_on_key(self.key)
        # 等 SceneWidget 完成初次视口布局后再切到正投影。
        self.first_view = "field" if self.live else "robot"
        self.model.view("robot")
        self.refresh(self.snap)
        self.last = time.monotonic()
        if self.record:
            self.seek(self.record.at(args.at))
        if args.match:
            self.preview_scene()

    def layout(self, ctx):
        rect = self.window.content_rect
        w = min(int((21 if self.feed is not None else 18)*ctx.theme.font_size), rect.width//2)
        self.model.widget.frame = gui.Rect(rect.x, rect.y, rect.width-w, rect.height)
        self.model.projection()
        self.panel.frame = gui.Rect(rect.get_right()-w, rect.y, w, rect.height)
        self.laid_out = True

    def key(self, event):
        if event.key == gui.KeyName.ESCAPE:
            self.window.close()
            return True
        return False

    def make_panel(self):
        em = self.window.theme.font_size
        self.panel = gui.ScrollableVert(.28*em, gui.Margins(em, em, em, em))

        def buttons(items):
            row = gui.Horiz(.35*em)
            for text, fn in items:
                button = gui.Button(text)
                button.horizontal_padding_em = .5
                button.set_on_clicked(fn)
                row.add_child(button)
            self.panel.add_child(row)

        self.mode = gui.Label("")
        self.mode.text_color = gui.Color(.28, .82, .78)
        self.panel.add_child(self.mode)
        buttons([("全场", lambda: self.model.view("field")),
                 ("整车", lambda: self.model.view("robot")),
                 ("末端", lambda: self.model.view("tool")),
                 ("OPS9", lambda: self.model.view("pods"))])
        if self.record:
            buttons([("播放 / 暂停", self.toggle_play),
                     ("上一帧", lambda: self.seek(self.index-1)),
                     ("下一帧", lambda: self.seek(self.index+1))])
            self.loop = gui.Checkbox("循环播放")
            self.loop.checked = True
            row = gui.Horiz(.35*em)
            row.add_child(self.loop)
            self.rate = gui.Combobox()
            rates = sorted({.25, .5, 1., 1.5, 2., self.args.speed})
            for rate in rates:
                self.rate.add_item(f"回放 {rate:g}x")
            self.rate.selected_index = rates.index(self.args.speed)
            self.rate.set_on_selection_changed(lambda _, i: setattr(self.args, "speed", rates[i]))
            row.add_child(self.rate)
            self.panel.add_child(row)
            jumps = [(label, lambda key=key: self.jump(key))
                     for label, key in (("转向", "原地转向"), ("读码", "远程读码"),
                                        ("首抓", "夹爪闭合"), ("换槽", "后盘换位"))
                     if key in self.record.chapters]
            if jumps:
                buttons(jumps)
            for items in ((("一批对中", "高位对中"), ("二批对中", "二批对中"), ("判空", "抬升判空")),
                          (("验抓", "抬升校验"), ("追盘", "追踪下一位"), ("首次失败", "首次失败"))):
                attempts = [(label, lambda key=key: self.jump(key))
                            for label, key in items if key in self.record.chapters]
                if attempts:
                    buttons(attempts)
            self.timeline = gui.Slider(gui.Slider.INT)
            self.timeline.set_limits(0, max(1, len(self.record.stamps)-1))
            self.timeline.set_on_value_changed(lambda v: self.seek(int(v)))
            self.panel.add_child(self.timeline)
            self.progress = gui.Label("")
            self.panel.add_child(self.progress)
        if self.args.match:
            self.setup_match()
        self.panel.add_child(gui.Label("左键旋转   右键平移   滚轮缩放"))
        self.pose = gui.Label("")
        self.panel.add_child(self.pose)
        if self.live:
            self.timer = gui.Label("")
            self.panel.add_child(self.timer)
            self.match_status = gui.Label("")
            self.match_status.text_color = gui.Color(.94, .68, .29)
            self.panel.add_child(self.match_status)
        self.feed = None
        self.frames = 0
        if self.args.match or self.args.tcp or self.record:
            self.width = int(18*em)
            self.height = self.width*9//16
            self.panel.add_child(gui.Label("上  后盘平视   /   下  夹爪俯视"))
            blank = np.zeros(((self.height+CAMERA_LABEL_PX)*2, self.width, 3), dtype=np.uint8)
            self.feed = gui.ImageWidget(o3d.geometry.Image(blank))
            self.panel.add_child(self.feed)
        self.panel.add_fixed(.4*em)
        self.panel.add_child(gui.Label("运动副      反馈 / 目标      状态"))
        self.sliders, self.readouts = {}, {}
        for name, spec in AXES.items():
            label = gui.Label("")
            slider = gui.Slider(gui.Slider.DOUBLE)
            slider.set_limits(spec.minimum, spec.maximum)
            slider.enabled = not self.live
            slider.set_on_value_changed(lambda v, k=name: self.command_axis(k, v))
            self.panel.add_child(label)
            self.panel.add_child(slider)
            self.sliders[name], self.readouts[name] = slider, label
        if not self.live:
            buttons([("联动演示", self.start_demo), ("保持", self.hold), ("复位", self.reset)])
        self.panel.add_child(gui.Label("角度与速度为仿真假设\n升降 0-145 mm    伸缩 0-190 mm"))
        self.wheels = gui.Label("")
        self.panel.add_child(self.wheels)

    def setup_match(self):
        self.controls = []
        self.setup = gui.Vert(.28*self.window.theme.font_size)
        self.panel.add_child(self.setup)

        def edit(label, value):
            self.setup.add_child(gui.Label(label))
            box = gui.TextEdit()
            box.text_value = value
            self.controls.append(box)
            self.setup.add_child(box)
            return box

        def choice(items, index):
            box = gui.Combobox()
            for item in items:
                box.add_item(item)
            box.selected_index = index
            row.add_child(box)
            self.controls.append(box)
            return box

        self.code_box = edit("二维码任务码", self.args.task_code)
        self.layout_box = edit("原料颜色   近 · 左远 · 右远   两批用 + 分开",
                               layout_colors(self.args.task_code, self.args.raw_order))
        self.offset_box = edit("原料盘偏移   右,前 (mm)", self.args.raw_offset_mm)
        self.timing_box = edit("到站初相,每次停留 (s)", f"{self.args.raw_phase_s:g},{self.args.raw_stop_s:g}")
        row = gui.Horiz(5)
        self.field_box = gui.Checkbox("场地参数")
        self.field_box.checked = self.args.field_1219
        self.estimate_box = gui.Checkbox("舵机估时")
        self.estimate_box.checked = self.args.estimate_servos
        for box in (self.field_box, self.estimate_box):
            row.add_child(box)
            self.controls.append(box)
        self.setup.add_child(row)
        row = gui.Horiz(5)
        self.zone_box = choice(("一区", "二区"), self.zone-1)
        self.turn_box = choice(("逆时针", "顺时针"), int(self.args.clockwise))
        self.speeds = sorted({1., 2., 4., self.args.speed})
        self.speed_box = choice([f"机构 {v:g}x" for v in self.speeds], self.speeds.index(self.args.speed))
        self.setup.add_child(row)
        row = gui.Horiz(4)
        self.fail_box = gui.Checkbox("首抓置空")
        self.fail_box.checked = self.args.fail_first_pick
        self.controls.append(self.fail_box)
        row.add_child(self.fail_box)
        for text, callback in (("随机", self.randomize), ("开始比赛", self.restart),
                               ("回看", self.reopen)):
            btn = gui.Button(text)
            btn.horizontal_padding_em = .32
            btn.set_on_clicked(callback)
            row.add_child(btn)
            if text == "开始比赛":
                self.again = btn
            elif text == "回看":
                self.review_button = btn
                btn.enabled = False
            else:
                self.controls.append(btn)
        self.setup.add_child(row)
        self.hint = gui.Label("开赛后自动录制双摄、位姿和决策")
        self.hint.text_color = gui.Color(.94, .73, .34)
        self.panel.add_child(self.hint)
        self.history = gui.Combobox()
        self.restore = gui.Button("复用设置")
        self.restore.horizontal_padding_em = .3
        self.restore.set_on_clicked(self.restore_settings)
        row = gui.Horiz(4)
        row.add_child(self.history)
        row.add_child(self.restore)
        self.log_button = gui.Button("日志")
        self.log_button.horizontal_padding_em = .3
        self.log_button.set_on_clicked(self.open_log)
        row.add_child(self.log_button)
        self.setup.add_child(row)
        self.unlocked(True)
        self.history.set_on_selection_changed(lambda *_: self.select_log())
        self.zone_box.set_on_selection_changed(lambda *_: self.preview_scene())
        self.layout_box.set_on_value_changed(lambda _: self.preview_scene())
        self.code_box.set_on_value_changed(lambda _: self.preview_scene())
        self.offset_box.set_on_value_changed(lambda _: self.preview_scene())
        self.timing_box.set_on_value_changed(lambda _: self.preview_scene())
        self.turn_box.set_on_selection_changed(lambda *_: self.preview_scene())

    def clear_trace(self):
        self.model.track.clear()
        if self.model.scene.has_geometry("track"):
            self.model.scene.remove_geometry("track")

    def preview_scene(self):
        if self.command and not self.finished:
            return
        task = self.code_box.text_value.strip()
        try:
            order = layout_order(task, self.layout_box.text_value.strip())
            offset, phase, stop = plate_settings(self.offset_box.text_value, self.timing_box.text_value)
        except ValueError as exc:
            self.hint.text = str(exc)
            return
        self.zone = self.zone_box.selected_index+1
        self.sim = make_sim(self.zone)
        world = World(self.sim, task=task, order=order, raw_stop_s=stop,
                      clockwise=bool(self.turn_box.selected_index))
        world.raw_offset, world.raw_phase_s = offset, phase
        self.snap = dict(self.sim.snapshot(), task_code=task, blocks=world.blocks(0.), raw_offset_mm=offset)
        self.clear_trace()
        self.model.update(self.snap, False)
        self.refresh(self.snap)
        self.mode.text = f"1005   /   赛前设置   /   启停区 {self.zone}"
        self.hint.text = "已预览首批摆盘 · 开赛自动录制"
        self.match_status.text = self.timer.text = ""
        self.window.set_needs_layout()

    def randomize(self):
        task, colors, turn = random_scene(random)
        self.code_box.text_value = task
        self.layout_box.text_value = colors
        self.turn_box.selected_index = turn
        self.preview_scene()

    def reopen(self):
        if self.recordings:
            path = self.recordings[self.history.selected_index]
            subprocess.Popen([sys.executable, str(Path(__file__).resolve()),
                              "--replay", str(path)], cwd=ROOT)

    def restore_settings(self):
        if not self.recordings:
            return
        path = self.recordings[self.history.selected_index]
        data = json.loads((path/"session.json").read_text(encoding="utf-8"))
        self.code_box.text_value = data["task_code"]
        self.layout_box.text_value = layout_colors(data["task_code"], data["raw_order"])
        self.zone_box.selected_index = data["zone"]-1
        self.turn_box.selected_index = int(data["clockwise"])
        self.fail_box.checked = data["fail_first_pick"]
        self.field_box.checked = data.get("field_1219", False)
        self.estimate_box.checked = data.get("estimate_servos", False)
        self.offset_box.text_value = ",".join(map(str, data.get("raw_offset_mm", (0., 0.))))
        self.timing_box.text_value = f"{data.get('raw_phase_s', 0.):g},{data.get('raw_stop_s', 4.):g}"
        speed = data["axis_rate"]
        if speed not in self.speeds:
            self.speeds.append(speed)
            self.speed_box.add_item(f"机构 {speed:g}x")
        self.speed_box.selected_index = self.speeds.index(speed)
        self.preview_scene()

    def select_log(self, path=None):
        if path is None and self.recordings and self.history.selected_index >= 0:
            path = self.recordings[self.history.selected_index]
        self.log_path = path.with_suffix(".log") if path else None
        self.log_button.enabled = bool(self.log_path and self.log_path.is_file())

    def open_log(self):
        try:
            path = self.log_path
            if os.name == "nt":
                os.startfile(path)
            else:
                subprocess.Popen(["xdg-open", path])
        except OSError as exc:
            self.hint.text = str(exc)[:32]

    def unlocked(self, enabled):
        for control in self.controls:
            control.enabled = enabled
        self.again.enabled = self.setup.visible = enabled
        if enabled:
            self.history.clear_items()
            self.recordings = []
            for manifest in sorted((ROOT/".local"/"runs").glob("*/manifest.json"), reverse=True):
                path = manifest.parent
                try:
                    if not (path/"cameras.bin").stat().st_size:
                        continue
                    data = json.loads((path/"session.json").read_text(encoding="utf-8"))
                    layout_colors(data["task_code"], data["raw_order"])
                    turn = "顺" if data["clockwise"] else "逆"
                    if not json.loads(manifest.read_text(encoding="utf-8"))["complete"]:
                        turn = "中断"
                    label = (f"{path.name[4:8]} {path.name[9:15]}  {turn} "
                             f"{data['task_code'][:3]}  {data['axis_rate']:g}x")
                except (OSError, ValueError, KeyError, TypeError):
                    continue
                self.recordings.append(path)
                self.history.add_item(label)
            if not self.recordings:
                self.history.add_item("暂无比赛录像")
            self.history.selected_index = (self.recordings.index(self.recording)
                                           if self.recording in self.recordings else 0)
        active = enabled and bool(self.recordings)
        self.history.enabled = self.restore.enabled = self.review_button.enabled = active
        if enabled:
            # 即使后台在创建录像前退出，本次运行的日志也能打开。
            self.select_log(self.recording)
        else:
            self.log_button.enabled = False
        self.window.set_needs_layout()
        self.window.post_redraw()

    def jump(self, key):
        self.seek(self.record.chapters[key])
        self.model.view({"原地转向": "pods", "夹爪闭合": "tool", "抬升校验": "tool",
                         "首次失败": "tool", "抬升判空": "tool", "高位对中": "tool",
                         "二批对中": "tool"}.get(key, "robot"))

    def toggle_play(self):
        if not self.playing and self.index == len(self.record.stamps)-1:
            self.seek(0)
        self.playing = not self.playing
        self.last = time.monotonic()
        self.refresh(self.snap)

    def seek(self, index, manual=True):
        import cv2
        index = max(0, min(index, len(self.record.stamps)-1))
        if manual:
            self.playing = False
            self.elapsed = self.record.stamps[index]-self.record.stamps[0]
        if self.index == index:
            if manual:
                self.refresh(self.snap)
            return False
        stamp, info, top, rear = self.record.frame(index)
        if "scene" not in info:
            raise ValueError("该记录没有 3D 场景，双摄台架请用 match_main.py --backend replay")
        self.index = index
        self.timeline.int_value = index
        self.progress.text = (f"{stamp-self.record.stamps[0]:.2f} / {self.record.duration:.2f} s"
                              f"      {index+1} / {len(self.record.stamps)}")
        self.snap = info["scene"]
        self.model.update(self.snap, False)
        images = []
        for data in (rear, top):
            frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
            if frame is None:
                raise ValueError("双摄回放图像无法解码")
            images.append(cv2.resize(frame, (416, 234), interpolation=cv2.INTER_AREA))
        self.upload(camera_rgb(np.vstack(images), self.width, self.height), index+1)
        self.refresh(self.snap)
        return True

    def show_cameras(self):
        if self.feed is None or not self.rx.images:
            return False
        rgb = preview_rgb(self.rx.images, self.width, self.height)
        self.rx.images = None
        if rgb is None:
            return False
        self.frames += 1
        self.upload(rgb, self.frames)
        if self.args.tcp and not self.rx.latest:
            self.mode.text = "接收双路图像   /   UDP"
        if self.frames == 1:
            print("[viewer] 已更新双相机画面", flush=True)
        return True

    def upload(self, rgb, number):
        # 单次上传对应同一对采集帧。静止观察时也能区分无运动和停更。
        import cv2
        for y in (0, self.height+CAMERA_LABEL_PX):
            cv2.putText(rgb, f"#{number:05d}", (max(168, self.width-73), y+16),
                        cv2.FONT_HERSHEY_SIMPLEX, .4, (210, 215, 222), 1, cv2.LINE_AA)
        self.feed.update_image(o3d.geometry.Image(rgb))

    def restart(self):
        if self.command and not self.finished:
            return
        task = self.code_box.text_value.strip()
        try:
            order = layout_order(task, self.layout_box.text_value.strip())
            offset, phase, stop = plate_settings(self.offset_box.text_value, self.timing_box.text_value)
        except ValueError as exc:
            self.hint.text = str(exc)
            self.window.set_needs_layout()
            return
        self.zone = 1 + self.zone_box.selected_index
        self.args.speed = self.speeds[self.speed_box.selected_index]
        self.recording = ROOT / ".local" / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        self.command = self.runner + ["--zone", str(self.zone), "--axis-rate", str(self.args.speed),
                                      "--task-code", task, "--raw-order", order,
                                      "--record-dir", self.recording.relative_to(ROOT).as_posix()]
        if self.turn_box.selected_index:
            self.command.append("--clockwise")
        if self.fail_box.checked:
            self.command.append("--fail-first-pick")
        if self.estimate_box.checked:
            self.command.append("--estimate-servos")
        if self.field_box.checked:
            self.command.append("--field-1219")
        self.command += [f"--raw-offset-mm={offset[0]},{offset[1]}",
                         "--raw-phase-s", str(phase), "--raw-stop-s", str(stop)]
        self.unlocked(False)
        turn = "顺时针" if self.turn_box.selected_index else "逆时针"
        self.hint.text = f"录制中   {turn}   机构 {self.args.speed:g}x"
        if self.estimate_box.checked:
            self.hint.text += "   舵机估时"
        self.rx.poll()
        self.sim = make_sim(self.zone)
        self.finished = False
        self.error = self.proc = self.rx.latest = self.rx.images = None
        self.frames = 0
        self.clear_trace()
        self.model.view("field")
        self.feed.update_image(o3d.geometry.Image(np.zeros(
            ((self.height+CAMERA_LABEL_PX)*2, self.width, 3), dtype=np.uint8)))
        self.mode.text_color = gui.Color(.28, .82, .78)
        self.match_status.text = self.timer.text = ""
        self.snap = self.sim.snapshot()
        self.refresh(self.snap)

    def command_axis(self, key, value):
        if self.demo:
            self.hold()
        self.plant.command(**{key: value})

    def start_demo(self):
        self.hold()
        self.demo = JointDemo(self.plant)
        self.refresh(self.sim.snapshot())

    def reset(self):
        self.hold()
        self.plant.command(**{k: s.reference for k, s in AXES.items()})

    def refresh(self, snap):
        if not is_centering(snap.get("stage")):
            self.center_origin = None
        elif self.record:
            self.center_origin = self.record.center_origins.get(self.index)
        elif self.center_origin is None:
            self.center_origin = snap["pose"][:2]
        if self.live:
            title = "闭环结束" if self.finished else ("正在接收" if self.rx and self.rx.latest else "等待反馈")
        else:
            title = "联动演示" if self.demo else "手动检查"
        if self.args.match and not self.command:
            title = "赛前设置"
        source = "UDP" if self.args.tcp else (f"启停区 {self.zone}" if self.zone else "场心")
        if self.record:
            title = "回放中" if self.playing else "已暂停"
            axes = self.record.settings.get("axis_rate")
            source = f"机构 {axes:g}x" if axes else "整场录像"
            if not self.record.complete:
                source = "中断录像"
        self.mode.text = f"1005   /   {title}   /   {source}"
        x, y, a = snap["pose"]
        self.pose.text = f"SW   X {x:.1f}   Y {y:.1f} mm   {a:.1f}°"
        if self.record:
            fwd, right = snap["pod_deg"]
            model = "偏置" if "pod_yaw_mm" in self.record.settings else "旧版"
            self.pose.text += f"\nOPS9 {model}   前 {fwd:.1f}°   右 {right:.1f}°"
        for name, fb in snap["joints"].items():
            unit = "°" if name.endswith("deg") else " mm"
            state = ("运动" if not fb["reached"] else "上限" if fb["upper"] else
                     "下限" if fb["lower"] else "到位")
            self.readouts[name].text = (f"{NAMES[name]}    {fb['position']:.1f} / "
                                        f"{fb['target']:.1f}{unit}    {state}")
            self.sliders[name].double_value = fb["target"]
        fl, fr, rl, rr = snap["wheel_deg"]
        fwd, right = snap["pod_deg"]
        self.wheels.text = (f"FL {fl:.1f}°     FR {fr:.1f}°\nRL {rl:.1f}°     RR {rr:.1f}°\n"
                            f"测量轮   前 {fwd:.1f}°   右 {right:.1f}°")
        if self.live and "station" in snap:
            elapsed = snap.get("elapsed_s", self.elapsed if self.record else None)
            if elapsed is not None:
                self.timer.text = timer_text(elapsed)
                self.timer.text_color = (gui.Color(1., .36, .26) if elapsed > LIMIT_S
                                         else gui.Color(.66, .85, .96))
            names = {"home": "启停区", "moving": "转场", "qr": "读码",
                     "raw": "原料区", "rough": "粗加工区", "temp": "暂存区"}
            text = names[snap["station"]] + "   " + snap.get("stage", "")
            if self.center_origin is not None:
                travel = math.dist(self.center_origin, (x, y))
                extension = snap["joints"]["extend_mm"]["position"]
                text += f"\n车身净移 {travel:.1f} mm    伸缩 {extension:.1f} mm"
            if snap.get("pick"):
                pick = snap["pick"]
                side = ("近", "右远", "左远")[pick["position"]]
                direction = {1: "逆时针", -1: "顺时针", 0: "方向待定"}[pick["direction"]]
                text += f"\n{direction}  色 {pick['color']}  {side}  换位 {pick['searches']}"
                if pick.get("failure"):
                    text += "\n" + pick["failure"] + "   保留目标"
            if snap.get("display"):
                code, picked, placed = snap["display"]
                text += f"\n{code}   抓 {picked}  放 {placed}"
            if self.record and self.index == len(self.record.stamps)-1 and self.record.final_display:
                code, picked, placed = self.record.final_display
                text = f"终场指令   {code}\n抓 {picked}   放 {placed}"
            self.match_status.text = text
        self.window.set_needs_layout()

    def check_build(self):
        # 只在 GUI 线程更新控件，构建期间仍可预览和修改场景。
        if not self.build.done():
            return False
        build, self.build = self.build, None
        try:
            self.runner = build.result()
        except (OSError, subprocess.CalledProcessError) as exc:
            self.recording = ROOT/".local"/"runs"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            self.recording.parent.mkdir(parents=True, exist_ok=True)
            self.recording.with_suffix(".log").write_bytes(
                (str(exc) + "\n").encode() + (getattr(exc, "stdout", None) or b""))
            self.select_log(self.recording)
            self.again.text = "构建失败"
            self.mode.text = "构建失败，请查看日志"
            self.hint.text = "检查 WSL 和 CMake 后重启窗口"
            self.window.set_needs_layout()
            return True
        self.again.enabled = True
        self.again.text = "开始比赛"
        self.window.set_needs_layout()
        if self.args.autostart:
            self.restart()
        return True

    def tick(self):
        if self.first_view and self.laid_out and self.model.widget.frame.height > 0:
            self.model.view(self.first_view)
            self.first_view = None
            return True
        now = time.monotonic()
        dt = now-self.last
        if dt < 1/self.args.hz or self.finished:
            return False
        self.last = now
        try:
            if self.record:
                if not self.playing:
                    return False
                self.elapsed += dt*self.args.speed
                if self.elapsed >= self.record.duration:
                    if self.loop.checked and self.record.duration > 0:
                        self.elapsed %= self.record.duration
                    else:
                        self.playing = False
                return self.seek(self.record.at(self.elapsed), manual=False)
            if self.live:
                if self.build is not None:
                    return self.check_build()
                if self.args.match and not self.command:
                    return False
                if self.command and not self.proc:
                    self.proc = start_backend(self.command, self.recording)
                snap = self.rx.poll()
                if self.proc and self.proc.poll() is not None:
                    if self.proc.stdin:
                        self.proc.stdin.close()
                    if self.proc.returncode or not snap or (self.args.match and not self.frames):
                        if self.proc.returncode:
                            raise RuntimeError(f"进程退出码 {self.proc.returncode}")
                        raise RuntimeError("未收到比赛数据")
                    self.finished = True
                    if self.args.match:
                        self.unlocked(True)
                        limit = "超时" if snap["elapsed_s"] > LIMIT_S else "限时内"
                        self.hint.text = f"流程完成 · {limit}   可回看或重新开赛"
            else:
                (self.demo or self.plant).tick(dt*self.args.speed)
                snap = self.sim.snapshot()
            if not snap or (snap == self.snap and not self.finished):
                return self.show_cameras() if self.live else False
            if self.live:
                self.show_cameras()
            self.model.update(snap, self.live)
            self.snap = snap
            self.refresh(snap)
            return True
        except Exception as exc:
            self.error = exc
            self.finished = True
            if self.args.match:
                stop_backend(self.proc)
                self.unlocked(True)
                self.hint.text = ("可查看日志或重新开赛" if self.log_button.enabled
                                  else "启动失败，请检查运行目录")
            self.mode.text = f"闭环中止 · {str(exc)[:24]}"
            self.mode.text_color = gui.Color(1., .36, .26)
            print(exc, flush=True)
            return True

    def run(self):
        with ThreadPoolExecutor(max_workers=1) as worker:
            self.run_window(worker)

    def run_window(self, worker):
        try:
            if self.live and not self.record:
                port = self.args.state_port
                self.rx = UdpState(port if port is not None else (0 if self.starts_process else 9100))
                port = self.rx.sock.getsockname()[1]
                print(f"[viewer] UDP 127.0.0.1:{port}", flush=True)
                if self.args.match:
                    self.again.enabled = False
                    self.again.text = "构建中"
                    self.build = worker.submit(drive_command, port, self.zone, True)
                elif self.args.drive:
                    self.command = drive_command(port, self.zone)
            gui.Application.instance.run()
            if self.error:
                raise self.error
        finally:
            if self.rx:
                self.rx.sock.close()
            stop_backend(self.proc)


def init_gui():
    app = gui.Application.instance
    app.initialize()
    win = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts"
    fonts = [win / "msyh.ttc", win / "simhei.ttf", win / "simsun.ttc",
             Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")]
    for file in fonts:
        if file.is_file():
            font = gui.FontDescription()
            # Open3D 0.19 的自定义码点表在构建字形图集前可能已释放。
            # 使用内置常驻范围，也覆盖来自历史录像、日志和子进程的中文。
            font.add_typeface_for_language(file.as_posix(), "zh_all")
            app.set_font(app.DEFAULT_FONT_ID, font)
            return
    print("[viewer] Chinese font missing. Install Microsoft YaHei or Noto Sans CJK.",
          file=sys.stderr)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--joints", action="store_true", help="手动检查运动副（默认）")
    mode.add_argument("--demo", action="store_true", help="按反馈循环演示机构")
    mode.add_argument("--drive", action="store_true", help="启动 C++ 和虚拟 407")
    mode.add_argument("--match", action="store_true", help="启动整场软件冒烟")
    mode.add_argument("--replay", type=Path, help="本机浏览整场记录，支持拖动进度和逐帧检查")
    mode.add_argument("--tcp", action="store_true", help="只监听已有仿真器的 UDP 状态")
    ap.add_argument("--clockwise", action="store_true", help="原料盘顺时针")
    ap.add_argument("--estimate-servos", action="store_true", help="仅两直线轴回传有效位置")
    ap.add_argument("--field-1219", action="store_true", help="场地档，实测轮序、噪声及前向少读")
    ap.add_argument("--raw-offset-mm", default="0,0", help="偏移原料盘，右,前")
    ap.add_argument("--raw-phase-s", type=float, default=0., help="第一次到站时盘面已运行秒数")
    ap.add_argument("--raw-stop-s", type=float, default=4., help="每次停留秒数")
    ap.add_argument("--fail-first-pick", action="store_true", help="模拟首次空抓")
    ap.add_argument("--autostart", action="store_true", help="跳过赛前设置")
    ap.add_argument("--task-code", default=G.TASK, help="整场任务码")
    ap.add_argument("--raw-order", default="123+123", help="整场两批原料摆放次序")
    ap.add_argument("--at", type=float, default=0., help="回放起始秒数")
    ap.add_argument("--speed", type=float, default=1., help="机构或录像倍速")
    ap.add_argument("--zone", type=int, choices=(1, 2), help="启停区，drive 默认 1")
    ap.add_argument("--state-port", type=int, help="UDP 观察端口")
    ap.add_argument("--hz", type=float, default=30.)
    args = ap.parse_args()
    if not all(math.isfinite(v) and v > 0 for v in (args.hz, args.speed)):
        ap.error("hz 与 speed 必须为正数")
    if args.match and args.speed > 10:
        ap.error("机构倍率不能超过 10")
    if not math.isfinite(args.at) or args.at < 0 or (args.at and not args.replay):
        ap.error("--at 需要回放模式和非负起始秒数")
    if not G.RIG_PATH.is_file():
        ap.error(f"缺少 {G.RIG_PATH}，请用 sw_joint_export.py 从总装 1005 导出")
    init_gui()
    Inspector(args).run()


if __name__ == "__main__":
    main()
