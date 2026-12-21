"""共用图像与传感器输入。台架和回放没有导航、串口写入或执行器命令出口。"""
from collections import Counter
from contextlib import ExitStack, contextmanager, nullcontext
import json
import math
from numbers import Real
import os
from pathlib import Path
import re
import select
import socket
import subprocess
import sys
from threading import Event, Thread
import time

import cv2
import numpy as np

import camera
from cameras import TOP_FOCAL
from course import center
from match_clock import MatchClock
import geometry as G
from session_log import Recorder, pairs, arrivals, check_record, observation_line
from workcell import WorkcellVision, preview_pair


PI = Path(__file__).resolve().parents[1]


def replay_decision(folder):
    """按原始单调时钟逐拍复算相同决策输入，检查第一处指令分歧。"""
    sys.path.insert(0, str(PI/"decision"))
    from engine import DecisionEngine, Snapshot
    import commands
    import match_params
    engine = DecisionEngine(match_params.load(folder/"params.json"))
    ticks = actions = 0
    with (folder/"decision.jsonl").open(encoding="utf-8") as f:
        for ticks, line in enumerate(f, 1):
            values, expected = json.loads(line)
            snap = Snapshot(**values)
            actual = [commands.fmt_cmd(c, snap.now) for c in engine.tick(snap)]
            if actual != expected:
                raise RuntimeError(f"决策第 {ticks} 拍分歧，原始 {expected}，复算 {actual}")
            actions += len(actual)
    if not ticks:
        raise ValueError("决策轨迹为空")
    return dict(ticks=ticks, commands=actions, final=engine.state.value)


def replay_wire(folder, zone, tolerance, pod_yaw_mm, trajectory=None, linear_only=False):
    binary = PI/"motion/build/sim_replay_v2"
    pose = center(G.start_pose(zone)) if zone else (0., 0., 0.)
    command = [binary, *map(str, pose), str(tolerance)]
    if trajectory is not None:
        command.append("--trajectory")
    if linear_only:
        command.append("--linear-only")
    command.append(G.pod_option(pod_yaw_mm))
    with (folder/"wire.bin").open("rb") as data:
        result = subprocess.run(command, stdin=data, stdout=subprocess.PIPE, check=True)
    data = json.loads(result.stdout)
    if trajectory is not None:
        trajectory.extend(data.pop("trajectory"))
    if data["bad"] or data["crc_errors"]:
        raise ValueError(f"上行帧损坏或采样间隔异常 {data}")
    if data["encoder"] and data["imu"] and not data["pairs"]:
        raise ValueError("编码器和 IMU 无可配对样本，请核对原始时间戳和 --pair-us")
    if not data["pairs"]:
        data["center"] = None
    return data


class PoseAudit:
    """仿真同一时钟域的离线核对。按编码器时间插值，不向控制器提供真值。"""
    def __init__(self, samples):
        self.samples = iter(samples)
        self.a = next(self.samples, None)
        self.b = next(self.samples, None)
        self.n = self.skipped = 0
        self.sum_sq = self.peak = self.yaw_peak = self.at = 0.

    def add(self, stamp, scene):
        # u32 时间差，录制时间单调且相邻观测须短于半个计时器周期。
        t = round(stamp*1e6)
        while self.b and 0 < (t-self.b[0]) % 2**32 < 2**31:
            self.a, self.b = self.b, next(self.samples, None)
        if self.b:
            span = (self.b[0]-self.a[0]) % 2**32
            dt = (t-self.a[0]) % 2**32
            if dt <= span and 0 < span <= 20000:
                x, y, th = (u+(v-u)*dt/span for u, v in zip(self.a[1:], self.b[1:]))
                tx, ty, tt = center(scene["pose"])
                distance = math.hypot(x-tx, y-ty)*1000.
                self.n += 1
                self.sum_sq += distance**2
                if distance > self.peak:
                    self.peak, self.at = distance, scene.get("elapsed_s", 0.)
                self.yaw_peak = max(self.yaw_peak, abs(math.remainder(th-tt, math.tau)))
                return
        self.skipped += 1

    def report(self):
        if not self.n:
            return dict(samples=0, skipped=self.skipped)
        return dict(samples=self.n, skipped=self.skipped, peak_mm=round(self.peak, 3),
                    rms_mm=round(math.sqrt(self.sum_sq/self.n), 3), at_s=round(self.at, 2),
                    peak_yaw_deg=round(math.degrees(self.yaw_peak), 4))


def decode(jpeg):
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (720, 1280, 3):
        raise ValueError("相机输入必须为 1280×720 BGR")
    return image


class GrabTiming:
    """按主机上两次 grab 返回时刻统计，不推算曝光时刻或传感器丢帧数。"""
    def __init__(self):
        self.samples = []

    def add(self, stamp, mode, times):
        if not isinstance(times, list) or len(times) != 2 or not all(
                isinstance(t, Real) and not isinstance(t, bool) and math.isfinite(t)
                for t in (stamp, *times)):
            raise ValueError("双摄 grab_times 缺失或不是两个有限时刻")
        top, rear = map(float, times)
        if rear < top or stamp != (rear if mode == "qr" else top):
            raise ValueError("双摄 grab_times 顺序或观测时间戳异常")
        if self.samples:
            prev_top, prev_rear = self.samples[-1]
            if top < prev_rear or top <= prev_top or rear <= prev_rear:
                raise ValueError("双摄 grab_times 与上一对重复、倒序或重叠")
        self.samples.append((top, rear))

    def report(self):
        def stats(seconds):
            if not len(seconds):
                return dict(p95_ms=None, max_ms=None)
            return dict(p95_ms=round(float(np.percentile(seconds, 95))*1000, 3),
                        max_ms=round(float(seconds.max())*1000, 3))

        def stream(ts):
            if len(ts) < 2:
                return dict(fps=None, interval=None)
            return dict(fps=round(float((len(ts)-1)/(ts[-1]-ts[0])), 3),
                        interval=stats(np.diff(ts)))

        top, rear = np.asarray(self.samples, dtype=float).reshape(-1, 2).T
        return dict(grab_timing=dict(pairs=len(top), top=stream(top), rear=stream(rear),
                                     rear_minus_top=stats(rear-top)))


class Monitor:
    def __init__(self, args, stack):
        self.vision = WorkcellVision(None, None, args.top_focal or TOP_FOCAL, bool(args.viewer_port))
        self.sock = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        self.port = args.viewer_port
        self.modes = Counter()
        self.hits = Counter()
        self.codes = set()

    def process(self, t, info, top, rear):
        mode = info["mode"]
        name = mode or "idle"
        self.modes[name] += 1
        # 空闲和跳过的帧只供显示。送给检测器会重置多数投票及跟踪器。
        if not mode and not self.port:
            return None
        top, rear = decode(top), decode(rear)
        result = None
        if mode:
            result = self.vision.process(top, rear, mode, info["station"], t)
            if result.measure is not None:
                self.hits[name] += 1
            if mode == "qr" and result.measure:
                self.codes.add(result.measure)
        if self.port:
            addr = ("127.0.0.1", self.port)
            if "scene" in info:
                self.sock.sendto(json.dumps(info["scene"]).encode("ascii"), addr)
            preview = result.preview if result else preview_pair(top, rear)
            if len(preview) <= 65506:
                self.sock.sendto(b"V"+preview, addr)
        return result

    def report(self):
        return dict(frames=dict(self.modes), measurements=dict(self.hits), qr=sorted(self.codes))


def replay(args, monitor):
    folder = args.source
    if not folder or args.record_dir or args.serial or args.camera_config:
        raise ValueError("回放只接受本地 --source，不接外设或写入记录")
    meta = json.loads((folder/"session.json").read_text(encoding="utf-8"))
    version = meta.get("version")
    if version not in (1, 2):
        raise ValueError("未知录像格式")
    report = {}
    if version == 2:
        report["complete"] = check_record(folder)
    focal = meta.get("top_focal", TOP_FOCAL)
    if args.top_focal is None:
        monitor.vision.focal = focal
    tolerance = meta.get("pair_us", 0) if args.pair_us is None else args.pair_us
    if not (100 <= monitor.vision.focal <= 5000 and 0 <= tolerance < 2500):
        raise ValueError("回放焦距或时间窗口越界")
    audit = None
    if (folder/"wire.bin").stat().st_size:
        report["arrival"] = arrivals(folder)
        arms = args.pod_yaw_mm if args.pod_yaw_mm is not None else meta.get("pod_yaw_mm", (0., 0.))
        trace = [] if meta.get("backend") == "sim" and meta.get("zone") else None
        linear_only = meta.get("estimate_servos") is True
        report["odom"] = replay_wire(folder, meta.get("zone"), tolerance, arms, trace, linear_only)
        report["odom"]["axes_feedback"] = "linear" if linear_only else "all"
        if trace:
            audit = PoseAudit(trace)
        report["odom"]["pod_yaw_mm"] = arms
    if (folder/"decision.jsonl").is_file():
        report["decision"] = replay_decision(folder)
    epoch = origin = None
    clock = MatchClock()
    compare = version == 2 and monitor.vision.focal == focal
    timing = GrabTiming() if version == 2 and meta.get("backend") == "bench" else None
    with ((folder/"vision.jsonl").open("rb") if compare else nullcontext()) as expected:
        checked = 0
        for stamp, info, top, rear in pairs(folder):
            if timing is not None:
                timing.add(stamp, info["mode"], info.get("grab_times"))
            if epoch is None:
                origin = stamp
                epoch = time.monotonic()-stamp
            if "scene" in info:
                scene = info["scene"]
                if audit:
                    audit.add(stamp, scene)
                clock.update(scene.get("elapsed_s", stamp-origin), scene)
            if args.viewer_port:
                time.sleep(max(0., epoch+stamp-time.monotonic()))
            result = monitor.process(stamp, info, top, rear)
            if expected and result:
                checked += 1
                if expected.readline() != observation_line(result):
                    raise RuntimeError(f"视觉第 {checked} 帧分歧，{stamp:.6f} s，模式 {result.mode}")
        if expected and expected.read(1):
            raise ValueError("视觉记录多于已处理的图像")
    if "odom" not in report and "decision" not in report and not monitor.modes:
        raise ValueError("记录没有可回放数据")
    if audit:
        report["pose_error"] = audit.report()
    if clock.last:
        report["sampled_timing"] = clock.report()
    report["vision_checked"] = checked if compare else None
    if timing is not None:
        report.update(timing.report())
    return report


@contextmanager
def passive_wire(path, recorder):
    """只读 CDC。保留原始分块与接收时刻，结束时恢复终端属性。"""
    import termios
    import tty
    if not path.is_char_device():
        raise ValueError("请显式指定 CDC 字符设备")
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    stop, errors = Event(), []

    def collect():
        try:
            while not stop.is_set():
                if select.select([fd], [], [], .05)[0]:
                    data = os.read(fd, 4096)
                    if not data:
                        raise RuntimeError("台架 USB 断开")
                    recorder.wire(time.monotonic(), data)
        except Exception as exc:
            errors.append(exc)
            stop.set()

    try:
        original = termios.tcgetattr(fd)
        tty.setraw(fd, termios.TCSANOW)
        reader = Thread(target=collect, daemon=True)
        reader.start()
        try:
            yield stop
        finally:
            stop.set()
            reader.join()
            termios.tcsetattr(fd, termios.TCSANOW, original)
            if errors:
                raise errors[0]
    finally:
        os.close(fd)


def open_cameras(path, stack, *, identities=None):
    config = camera.load_cameras(path)
    roles = ("top", "rear")
    specs = [camera.resolve(role=role, conf=config, verbose=False)[0] for role in roles]
    def path_of(spec):
        return os.path.realpath(f"/dev/video{spec}" if isinstance(spec, int) else spec)

    nodes = [path_of(spec) for spec in specs]
    if nodes[0] == nodes[1]:
        raise ValueError("两路相机解析到了同一设备")
    caps = []
    for role, spec, node in zip(roles, specs, nodes):
        cap = camera.open_cap(spec, 1280, 720, 30, probe=False)
        stack.callback(cap.release)
        caps.append(cap)
        if identities is not None:
            # by-id 路径可能带序列号。未解析成标准节点时也不回填原路径。
            safe_node = node if re.fullmatch(r"/dev/video[0-9]+", node) else None
            identities[role] = dict(node=safe_node, format=camera.describe(cap))
    return caps


def bench(args, monitor, stack):
    if args.source or not args.record_dir or not (args.serial or args.camera_config):
        raise ValueError("台架需要新建的 --record-dir 和明确的 --serial 或 --camera-config")
    if args.record_dir.exists():
        raise FileExistsError(args.record_dir)
    identities = {}
    caps = open_cameras(args.camera_config, stack, identities=identities) if args.camera_config else []
    mode = "" if args.observe == "idle" else args.observe
    recorder = Recorder(args.record_dir, {"backend": "bench", "top_focal": args.top_focal,
                                          "cameras": identities, "observe": args.observe,
                                          "pair_us": args.pair_us,
                                          "pod_yaw_mm": args.pod_yaw_mm or (0., 0.)})
    stack.callback(recorder.close)
    stop = stack.enter_context(passive_wire(args.serial, recorder)) if args.serial else Event()
    start = time.monotonic()
    timing = GrabTiming()
    while not stop.is_set() and time.monotonic()-start < args.seconds:
        if not caps:
            stop.wait(.05)
            continue
        times, images = [], []
        for cap in caps:
            if not cap.grab():
                raise RuntimeError("相机取帧失败")
            times.append(time.monotonic())
        for cap in caps:
            ok, frame = cap.retrieve()
            if not ok or frame.shape != (720, 1280, 3):
                raise RuntimeError("UVC 取帧失败或分辨率不符")
            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
            if not ok:
                raise RuntimeError("UVC 图像编码失败")
            images.append(jpg.tobytes())
        stamp = times[1] if mode == "qr" else times[0]
        timing.add(stamp, mode, times)
        recorder.pair(stamp, mode, args.station, *images, grab_times=times)
        result = monitor.process(stamp, dict(mode=mode, station=args.station), *images)
        if result is not None:
            recorder.observation(result)
    recorder.complete = not stop.is_set()
    report = timing.report()
    report["seconds"] = round(time.monotonic()-start, 2)
    report["max_grab_gap_ms"] = report["grab_timing"]["rear_minus_top"]["max_ms"]
    return report


def run_input(args):
    if not (math.isfinite(args.seconds) and args.seconds > 0 and 0 <= args.viewer_port <= 65535):
        raise ValueError("检查监听时限和观察端口")
    with ExitStack() as stack:
        monitor = Monitor(args, stack)
        extra = replay(args, monitor) if args.backend == "replay" else bench(args, monitor, stack)
    print(json.dumps(dict(backend=args.backend, **monitor.report(), **extra)), flush=True)
