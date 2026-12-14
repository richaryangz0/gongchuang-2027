#!/usr/bin/env python3
"""跑真实 Pi 决策进程与 C++ 底盘闭环的整场软件冒烟。所有对端仅绑定本机。"""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing, contextmanager
import json
import math
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import time

import cv2
import geometry as G
from f407sim import STATE_DISARMED
from match_world import World, validate_scene
from match_clock import MatchClock, LIMIT_S
from cameras import REAR_FOCAL, TOP_FOCAL
from sim_main import NAV_BIN, make_sim, map_center
from transport import PtyLink


PI = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PI / "motion"), str(PI / "vision/detect")]
from course import center, laser, route_data
from handling import Handling, Step, STOW
from match_vision import VisionNode
from firmware import Firmware407
from session_log import Recorder
from mechanism import AXES

DECISION = PI / "decision/main.py"
ACTION_TIME = dict(align_s=.05, grasp_close_s=.1, lift_s=.1, verify_timeout_s=35.,
                   pick_s=.25, place_s=.25, retry_cooldown_s=.25)


@contextmanager
def child(args, **kwargs):
    with subprocess.Popen(args, **kwargs) as proc:
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()


class Lines:
    """为本机 socket/子进程 stdout 保留分段的文本行。"""
    def __init__(self):
        self.buf = b""

    def push(self, data):
        *lines, self.buf = (self.buf + data).split(b"\n")
        if len(self.buf) > 4096:
            raise RuntimeError("本机进程返回了超长行")
        return [line.decode("utf-8") for line in lines if line]


class Match:
    def __init__(self, args, sim, pty, nav, obs, cmd, viewer):
        self.args = args
        self.sim = sim
        self.pty = pty
        self.nav = nav
        self.obs = obs
        self.cmd = cmd
        self.viewer = viewer
        self.world = World(sim, args.fail_first_pick, args.clockwise, args.task_code, args.raw_order)
        self.arm = Handling(sim.mechanism)
        self.vision = VisionNode(args, obs, cmd, self.send_view)
        self.action = None
        self.preparing = False
        self.nav_lines, self.cmd_lines = Lines(), Lines()
        self.anchors, self.routes = route_data(args.zone, G.start_pose(args.zone))
        self.legs = deque()
        self.destination = None
        self.leg = None
        self.departed = False
        self.last_station = "home"
        self.result = None
        self.pending_display = None
        self.uplink = deque()
        self.nav_result = None
        self.trace = []
        self.clock = MatchClock()
        self.start = None

    def snapshot(self, now):
        state = self.sim.snapshot()
        state.update(elapsed_s=now-self.start if self.start is not None else 0.,
                     task_code=self.world.task, blocks=self.world.blocks(now), station=self.world.station,
                     stage=self.arm.step.name if self.arm.step else "")
        return state

    def send_view(self, data):
        if self.viewer and len(data) <= 65507:
            self.viewer.sendto(data, ("127.0.0.1", self.args.viewer_port))

    def arm_tick(self, worker, now):
        step = self.arm.step
        measurement = self.vision.tick(worker, now, self.arm, self.world.station, self.snapshot)
        self.arm.tick(now, measurement)
        if step and self.arm.step is None:
            if self.action:
                self.cmd.sendall(f"action_done {self.action}\n".encode("ascii"))
                self.action = None
            elif self.preparing:
                self.cmd.sendall(b"arrived 1\n")
                self.preparing = False

    def nav_send(self, line):
        self.nav.stdin.write(line.encode("ascii") + b"\n")
        self.nav.stdin.flush()

    def advance_leg(self):
        if self.leg is not None or not self.legs or self.arm.step:
            return
        if not self.departed:
            self.nav_send("depart")
            self.departed = True
        mode, pose = self.leg = self.legs.popleft()
        xyz = laser(pose) if mode == "goal" else center(pose)
        self.nav_send(mode + " " + " ".join(f"{v:.9f}" for v in xyz))

    def on_nav(self, line, now):
        if line == "ready":
            self.start = now
            self.cmd.sendall(b"motion_feedback 1\nf407 ARMED\nstart\n")
        elif line == "arrived":
            if self.leg is None:
                raise RuntimeError("运动进程报告了未下发的导航到位")
            tag, pose = self.leg
            self.leg = None
            actual = map_center(self.sim)
            target = center(pose)
            error = math.dist(actual[:2], target[:2])
            if error > .025:
                raise RuntimeError(f"估计到位但模型中心偏离 {error*1000:.1f} mm")
            if not self.legs:
                self.world.arrive(self.destination, now)
                self.last_station = self.destination
                self.trace.append(self.destination)
                self.destination = None
                self.arm.start(self.arm.prepare(self.last_station), now)
                self.preparing = self.arm.step is not None
                if not self.preparing:
                    self.cmd.sendall(b"arrived 1\n")
                print("[match] 到位", self.last_station, f"{error*1000:.1f} mm", flush=True)
        elif line.startswith("{"):
            self.nav_result = json.loads(line)
        else:
            raise RuntimeError(f"无法识别运动进程状态 {line!r}")

    def on_cmd(self, line, now):
        kind, stamp, *args = line.split()
        if kind == "nav":
            xyz = list(map(float, args))
            target = next((k for k, a in self.anchors.items()
                           if math.dist(xyz, list(a.values())) < .002), None)
            if self.destination or (self.last_station, target) not in self.routes:
                raise RuntimeError(f"无效工位转场 {self.last_station} → {target}")
            self.world.depart()
            self.arm.start(iter([Step("收车", {**STOW, "gimbal_deg": G.START_GIMBAL_DEG})]), now)
            self.destination = target
            self.legs.extend(self.routes[self.last_station, target])
        elif kind == "align":
            if self.world.station != "raw" or not all(math.isfinite(float(v)) for v in args):
                raise RuntimeError(f"无效对准 {line}")
        elif kind == "pick":
            self.arm.start(self.arm.pick(int(args[0])), now)
            self.action = stamp
        elif kind == "place":
            if args[0] != self.world.station:
                raise RuntimeError(f"放置指令发往错误工位 {line}")
            self.arm.start(self.arm.place(int(args[1])), now)
            self.action = stamp
        elif kind == "show_stats":
            code, picked, placed = args
            reading = self.world.station == "raw" and self.sim.display is None
            expected = [self.world.task, 0, 0] if reading else self.world.result()
            if [code, int(picked), int(placed)] != expected:
                raise RuntimeError("决策进程显示的计数与独立计分不一致")
            self.pending_display = (expected, now + 1.)
            self.nav_send(f"display {code} {picked} {placed}")
            if not reading:
                self.clock.update(now-self.start, self.snapshot(now))
                self.result = expected
        else:
            raise RuntimeError(f"未接入的决策指令 {line!r}")

    def run(self, decision, worker):
        start = last = next_view = time.monotonic()
        cmd_open = True
        while True:
            now = time.monotonic()
            samples = self.sim.tick(now, now - last)
            if samples:
                self.uplink.append((now+self.args.link_delay_ms/1000., b"".join(samples)))
            while self.uplink and self.uplink[0][0] <= now:
                _, data = self.uplink.popleft()
                sent = self.pty.send(data)
                if self.args.recorder:
                    self.args.recorder.wire(now, sent)
            self.sim.feed(self.pty.recv(), now)
            if self.pending_display:
                expected, deadline = self.pending_display
                if self.sim.display == expected:
                    self.pending_display = None
                    print("[match] 虚拟屏收到 DISPLAY", expected, flush=True)
                    if self.result:
                        self.send_view(json.dumps(self.snapshot(now)).encode("ascii"))
                        self.nav_send("quit")
                elif now > deadline:
                    raise RuntimeError("虚拟 LCD 未接收决策层统计")
            last = now
            self.world.tick(now)
            self.advance_leg()
            if cmd_open and self.result is None:
                self.arm_tick(worker, now)
            if now >= next_view:
                scene = self.snapshot(now)
                if self.start is not None and self.result is None:
                    self.clock.update(scene["elapsed_s"], scene)
                if self.viewer:
                    self.send_view(json.dumps(scene).encode("ascii"))
                next_view = now + 1. / 30.
            readable, _, _ = select.select([self.nav.stdout] + ([self.cmd] if cmd_open else []),
                                           [], [], .002)
            if self.cmd in readable:
                data = self.cmd.recv(4096)
                cmd_open = bool(data)
                for line in self.cmd_lines.push(data):
                    self.on_cmd(line, now)
                if not cmd_open and self.result is None:
                    raise RuntimeError("决策进程在输出比赛结果前断开")
            if self.nav.stdout in readable:
                data = os.read(self.nav.stdout.fileno(), 4096)
                for line in self.nav_lines.push(data):
                    self.on_nav(line, now)
                if not data:
                    if self.nav.wait(timeout=2) or self.result is None or not self.nav_result:
                        raise RuntimeError("运动进程在完成比赛前退出")
                    break
            if now - start > self.args.seconds or (decision.poll() not in (None, 0)):
                raise RuntimeError(f"比赛未完成，工位 {self.world.station}，已转场 {self.trace}")
        if (self.sim.state != STATE_DISARMED or not self.nav_result["disarmed"]
                or self.nav_result["display_frames"] != 2
                or self.sim.bad_frame_count or self.sim.reject_count):
            raise RuntimeError("虚拟 407 发生协议错误或结束时未撤销会话")
        if self.world.failed_attempts != int(self.args.fail_first_pick):
            raise RuntimeError(f"意外抓取失败次数 {self.world.failed_attempts}")
        if decision.wait(timeout=2):
            raise RuntimeError("决策进程未正常退出")
        timing = self.clock.report()
        if self.clock.last[0] > LIMIT_S:
            print(f"[match] 已超出初赛时限 {timing['overrun_s']} s，流程跑通，比赛超时", flush=True)
        print(json.dumps({"zone": self.args.zone, "stations": self.trace, "timing": timing,
                          "firmware": self.args.firmware, "profile": self.args.profile,
                          "pod_yaw_mm": self.args.pod_yaw_mm, "camera": self.vision.stats(),
                          "display": self.result, "stacks": {
                              ring: [b.color for b in stack]
                              for ring, stack in self.world.temp.items()},
                          "failed_attempts": self.world.failed_attempts,
                          "contacts": len(self.world.events), "gap_mm": round(self.world.min_gap, 2),
                          "seconds": round(now - start, 2), "nav": self.nav_result}), flush=True)


def parse_config(ap):
    """配置复用命令行的类型、范围及未知参数检查，显式命令行覆盖配置。"""
    cli = sys.argv[1:]
    config = ap.parse_args(cli).config
    if config is None:
        return ap.parse_args(cli)
    values = json.loads(config.read_text(encoding="utf-8"))
    if not isinstance(values, dict) or "config" in values:
        ap.error("设备配置须为单层 JSON 对象")
    opts = []
    for key, value in values.items():
        name = "--"+key.replace("_", "-")
        if key in ("clockwise", "fail_first_pick") and type(value) is bool:
            if value:
                opts.append(name)
        else:
            opts.append(f"{name}={value}")
    return ap.parse_args(opts+cli)


def pod_calibration(value):
    try:
        arms = tuple(map(float, value.split(",")))
        G.pod_option(arms)
        return arms
    except ValueError as exc:
        raise argparse.ArgumentTypeError("OPS9 标定请写为前向,右向两个数，单位 mm/rad") from exc


def main():
    ap = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    ap.add_argument("--zone", choices=(1, 2), default=1, type=int)
    ap.add_argument("--viewer-port", default=0, type=int)
    ap.add_argument("--seconds", default=600., type=float)
    ap.add_argument("--nav-bin", default=NAV_BIN, type=Path)
    ap.add_argument("--fail-first-pick", action="store_true")
    ap.add_argument("--clockwise", action="store_true")
    ap.add_argument("--capture-dir", type=Path)
    ap.add_argument("--axis-rate", type=float, default=1.)
    ap.add_argument("--profile", choices=("braking", "legacy"), default="braking",
                    help="平移速度规划，legacy 保留旧版比例控制供对照")
    ap.add_argument("--rear-focal", type=float, default=REAR_FOCAL)
    ap.add_argument("--top-focal", type=float, help="下视去畸变焦距，px")
    ap.add_argument("--config", type=Path)
    ap.add_argument("--backend", choices=["sim", "bench", "replay"], default="sim")
    ap.add_argument("--firmware", choices=["native", "python"], default="native")
    ap.add_argument("--task-code", default=G.TASK, help="只用于生成场景和独立计分")
    ap.add_argument("--raw-order", default="123+123", help="两批各槽放第几件目标物块，如 231+312")
    ap.add_argument("--seed", type=int, default=407)
    ap.add_argument("--slip", type=float, default=0.)
    ap.add_argument("--gyro-bias", type=float, default=0.)
    ap.add_argument("--gyro-noise", type=float, default=0.)
    ap.add_argument("--camera-drop", type=float, default=0.)
    ap.add_argument("--link-delay-ms", type=float, default=0.)
    ap.add_argument("--stall-axis", choices=sorted(AXES))
    ap.add_argument("--record-dir", type=Path)
    ap.add_argument("--source", type=Path)
    ap.add_argument("--serial", type=Path)
    ap.add_argument("--camera-config", type=Path)
    ap.add_argument("--observe", choices=["qr", "near", "ring", "stack"], default="qr")
    ap.add_argument("--station", choices=["raw", "rough", "temp"], default="raw")
    ap.add_argument("--imu-offset-us", type=int, default=0, help="模拟 IMU 相对编码器的时间戳偏差")
    ap.add_argument("--pair-us", type=int, help="允许的最大采样时差，默认严格同戳，回放沿用记录")
    ap.add_argument("--pod-yaw-mm", type=pod_calibration, metavar="FWD,RIGHT",
                    help="只改里程计的偏航补偿量 (mm/rad)，不改变虚拟测量轮")
    args = parse_config(ap)
    if args.backend != "replay" and args.pair_us is None:
        args.pair_us = 0
    if args.top_focal is not None and not 100 <= args.top_focal <= 5000:
        ap.error("检查下视焦距")
    if args.top_focal is None and args.backend != "replay":
        args.top_focal = TOP_FOCAL
    if not (0 <= args.slip <= 1 and 0 <= args.gyro_noise <= 100
            and abs(args.gyro_bias) <= 500 and 0 <= args.camera_drop <= 1
            and 0 <= args.link_delay_ms <= 1000 and abs(args.imu_offset_us) < 2500
            and (args.pair_us is None or 0 <= args.pair_us < 2500)):
        ap.error("检查打滑、噪声、延时、丢帧率和采样配对窗口")
    if not 0 < args.axis_rate <= 10 or not 100 <= args.rear_focal <= 5000:
        ap.error("检查机构倍率和焦距")
    cv2.setNumThreads(1)
    if args.backend != "sim":
        from devices import run_input
        return run_input(args)
    if args.source or args.serial or args.camera_config:
        ap.error("仿真模式不允许传入真实设备或回放源")
    if (not math.isfinite(args.seconds) or args.seconds <= 0
            or not 0 <= args.viewer_port <= 65535 or not args.nav_bin.is_file()):
        ap.error("检查时限、UDP 端口和 sim_nav_v2 构建产物")

    validate_scene(args.task_code, args.raw_order)
    if args.pod_yaw_mm is None:
        args.pod_yaw_mm = G.POD_YAW_MM
    if args.capture_dir:
        args.capture_dir.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        server = stack.enter_context(socket.socket())
        server.bind(("127.0.0.1", 0))
        server.listen(1)
        server.settimeout(5.)
        pty = stack.enter_context(closing(PtyLink()))
        tmp = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        params = tmp / "match.json"  # JSON 是 YAML 的子集，沿用真实参数读取入口。
        anchors, _ = route_data(args.zone, G.start_pose(args.zone))
        params.write_text(json.dumps({"start_zone": args.zone, "anchors": anchors,
                                      "action_durations": ACTION_TIME}), encoding="utf-8")
        args.recorder = None
        trace = []
        if args.record_dir:
            options = ("backend", "zone", "seed", "firmware", "profile", "axis_rate", "slip", "gyro_bias",
                       "gyro_noise", "camera_drop", "link_delay_ms", "stall_axis", "top_focal",
                       "rear_focal", "clockwise", "fail_first_pick", "task_code", "raw_order",
                       "imu_offset_us", "pair_us")
            metadata = {k: getattr(args, k) for k in options}
            metadata["sensor_pod_yaw_mm"] = G.POD_YAW_MM
            metadata["pod_yaw_mm"] = args.pod_yaw_mm
            args.recorder = Recorder(args.record_dir, metadata)
            stack.callback(args.recorder.close)
            (args.record_dir/"params.json").write_bytes(params.read_bytes())
            trace = ["--trace", args.record_dir/"decision.jsonl"]
        decision = stack.enter_context(child(
            [sys.executable, DECISION, "--obs-host", "127.0.0.1", "--obs-port", "0",
             "--cmd-port", str(server.getsockname()[1]), "--params", params, *trace],
            stdout=subprocess.PIPE))
        if not select.select([decision.stdout], [], [], 5.)[0]:
            raise RuntimeError("决策进程没有公开仿真观测端口")
        port = int(decision.stdout.readline())
        obs = stack.enter_context(socket.create_connection(("127.0.0.1", port), timeout=2.))
        cmd = stack.enter_context(server.accept()[0])
        cmd.settimeout(2.)
        sim = make_sim(args.zone, Firmware407) if args.firmware == "native" else make_sim(args.zone)
        sim.mechanism.speed_scale = args.axis_rate
        sim.mechanism.stalled = args.stall_axis
        sim.slip, sim.gyro_bias_dps = args.slip, args.gyro_bias
        sim.imu_offset_us = args.imu_offset_us
        sim.gyro_noise_dps = args.gyro_noise
        sim.sensor_rng.seed(args.seed)
        start = ",".join(map(str, map_center(sim)))
        nav_cmd = [args.nav_bin, str(pty.master), "--stream", start, str(args.pair_us)]
        if args.profile == "braking":
            nav_cmd.append("braking")
        nav_cmd.append(G.pod_option(args.pod_yaw_mm))
        nav = stack.enter_context(child(
            nav_cmd, pass_fds=(pty.master,),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE))
        viewer = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) \
            if args.viewer_port else None
        worker = stack.enter_context(ThreadPoolExecutor(max_workers=2))
        Match(args, sim, pty, nav, obs, cmd, viewer).run(decision, worker)
        if args.recorder:
            args.recorder.complete = True


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, OSError, ValueError) as exc:
        print(f"[match] {exc}", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(130)
