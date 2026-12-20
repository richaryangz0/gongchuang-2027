#!/usr/bin/env python3
"""跑真实 Pi 决策进程与 C++ 底盘闭环的整场软件冒烟。所有对端仅绑定本机。"""
import argparse
from dataclasses import asdict, replace
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, closing
import json
import math
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time

import cv2
import geometry as G
from f407sim import STATE_DISARMED
from match_world import World, validate_scene, grip_xyz, raw_offset
from match_clock import MatchClock, LIMIT_S
from cameras import REAR_FOCAL, TOP_FOCAL
from sim_main import NAV_BIN, make_sim, map_center
from transport import PtyLink


PI = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PI / "motion"), str(PI / "vision/detect")]
from competition_io import CompetitionIO, child, launch_decision
from arm_config import load_arm_config
from course import center
from match_vision import VisionNode
from relative_motion import NearCalibration
from firmware import Firmware407
from field_profile import FIELD_CONFIG, field_plant, GYRO_BIAS, GYRO_NOISE
from session_log import Recorder
from mechanism import AXES


class Match:
    def __init__(self, args, sim, pty, nav, obs, cmd, viewer):
        self.args = args
        self.sim = sim
        self.pty = pty
        self.viewer = viewer
        self.world = World(sim, args.fail_first_pick, args.clockwise, args.task_code, args.raw_order,
                           args.raw_stop_s)
        self.world.raw_offset = args.raw_offset_mm
        self.world.raw_phase_s = args.raw_phase_s
        self.locks = []
        self.arrivals = []
        self.vision = VisionNode(args, obs, cmd, self.send_view)
        self.io = CompetitionIO(args.zone, G.start_pose(args.zone),
                                G.START_GIMBAL_DEG, nav, cmd, self.observe, args.calibration,
                                args.estimate_servos)
        self.program = self.io.program
        self.program.near_setup = (args.top_focal, args.near)
        self.arm = self.program.arm
        self.pick_log = []
        self.error_mm = 0.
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
                     raw_offset_mm=self.world.raw_offset,
                     stage=self.arm.step.name if self.arm.step else "")
        if self.program.servo:
            servo = self.program.servo
            state["stage"] = "高位移车对中" if servo.last_mm is None else f"高位对中 {servo.last_mm:.1f} mm"
        if self.program.raw_action:
            state["pick"] = dict(color=self.arm.color, position=self.arm.position,
                                 direction=self.pick_log[-1]["direction"], searches=self.arm.searches,
                                 failure=self.arm.failure)
        return state

    def send_view(self, data):
        if self.viewer and len(data) <= 65507:
            self.viewer.sendto(data, ("127.0.0.1", self.args.viewer_port))

    def observe(self, event, value, now):
        if event == "depart":
            self.world.depart()
        elif event == "waypoint":
            actual = map_center(self.sim)
            self.error_mm = math.dist(actual[:2], value[:2])*1000
            self.goal_yaw = value[2]
            self.error_deg = math.degrees(math.remainder(actual[2]-self.goal_yaw, math.tau))
            if self.error_mm > 25:
                raise RuntimeError(f"估计到位但模型中心偏离 {self.error_mm:.1f} mm")
        elif event == "station":
            self.world.arrive(value, now)
            self.arrivals.append(dict(station=value, mm=round(self.error_mm, 3),
                                      yaw_deg=round(self.error_deg, 3),
                                      within_20mm_3deg=self.error_mm <= 20 and abs(self.error_deg) <= 3))
            self.trace.append(value)
            print("[match] 到位", value, f"{self.error_mm:.1f} mm", flush=True)
        elif event == "near_lock":
            # 独立评分，禁止将盘位、方向或槽号送回运动端。
            point = grip_xyz(self.sim.snapshot())
            ref = next((self.world.raw_xyz(i, now) for i, block in self.world.raw.items()
                        if block.color == value["current"]), None)
            residual = math.dist(point[:2], ref[:2]) if ref else math.inf
            yaw = math.degrees(math.remainder(map_center(self.sim)[2]-self.goal_yaw, math.tau))
            value = dict(value, model_mm=round(residual, 3) if ref else None,
                         yaw_deg=round(yaw, 3), within_3mm_1deg=residual <= 3 and abs(yaw) <= 1)
            self.locks.append(value)
            print("[near]", value, flush=True)
        elif event == "seek":
            color, position, direction = value
            self.pick_log.append(dict(color=color, predicted=position, direction=direction,
                                      start_s=round(now-self.start, 3)))
        elif event == "pick_result":
            ok, position, searches = value
            self.pick_log[-1].update(ok=ok, actual=position, searches=searches,
                                     end_s=round(now-self.start, 3))
            if not ok:
                self.pick_log[-1]["failure"] = self.arm.failure
            print("[pick]", self.pick_log[-1], flush=True)
        elif event == "display":
            reading = self.world.station == "raw" and self.sim.display is None
            expected = [self.world.task, 0, 0] if reading else self.world.result()
            if value != expected:
                raise RuntimeError("决策进程显示的计数与独立计分不一致")
            self.pending_display = (expected, now+1.)
            if not reading:
                self.clock.update(now-self.start, self.snapshot(now))
                self.result = expected

    def run(self, decision, worker):
        start = last = next_view = next_check = time.monotonic()
        while True:
            now = time.monotonic()
            # 在线窗口独占 stdin 写端。退出时先让 ExitStack 回收子进程、排空录像队列。
            if self.args.watch_viewer and now >= next_check:
                next_check = now + .1
                if select.select([sys.stdin], [], [], 0)[0] and not os.read(sys.stdin.fileno(), 1):
                    raise RuntimeError("在线窗口已关闭，保留中断录像")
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
                elif now > deadline:
                    raise RuntimeError("虚拟 LCD 未接收决策层统计")
            last = now
            self.world.tick(now)
            if self.program.ready and not self.program.started:
                self.start = now
                self.program.start()
            measure = None
            if not self.program.final_requested:
                measure = self.vision.tick(worker, now, self.arm, self.program.station, self.snapshot,
                                           self.program.servo)
            self.program.tick(now, measure)
            if now >= next_view:
                scene = self.snapshot(now)
                if self.start is not None and self.result is None:
                    self.clock.update(scene["elapsed_s"], scene)
                if self.viewer:
                    self.send_view(json.dumps(scene).encode("ascii"))
                next_view = now + 1. / 30.
            if self.io.poll(now):
                self.nav_result = self.io.result
                break
            if now - start > self.args.seconds or (decision.poll() not in (None, 0)):
                raise RuntimeError(f"比赛未完成，工位 {self.world.station}，已转场 {self.trace}")
        if len(self.locks) != 2:
            raise RuntimeError("两批原料伺服未完成")
        if self.pending_display or not self.result or self.sim.display != self.result:
            raise RuntimeError("虚拟屏未收到完整终场统计")
        if (self.sim.state != STATE_DISARMED or not self.nav_result["disarmed"]
                or not self.io.axes.command_id or not self.io.axes.last
                or self.nav_result["axes_targets"] != self.io.axes.command_id
                or self.io.axes.last.command_id != self.io.axes.command_id
                or self.nav_result["display_frames"] != 2
                or self.sim.bad_frame_count or self.sim.reject_count):
            raise RuntimeError("虚拟 407 发生协议错误或结束时未撤销会话")
        if self.args.fail_first_pick and not self.world.failed_attempts:
            raise RuntimeError(f"意外抓取失败次数 {self.world.failed_attempts}")
        if decision.wait(timeout=2):
            raise RuntimeError("决策进程未正常退出")
        timing = self.clock.report()
        if self.clock.last[0] > LIMIT_S:
            print(f"[match] 已超出初赛时限 {timing['overrun_s']} s，流程跑通，比赛超时", flush=True)
        print(json.dumps({"zone": self.args.zone, "stations": self.trace, "timing": timing,
                          "raw_stop_s": self.world.raw_stop_s,
                          "raw_grips": self.world.raw_grips,
                          "firmware": self.args.firmware, "profile": self.args.profile,
                          "near_locks": self.locks, "station_errors": self.arrivals,
                          "field_1219": self.args.field_1219,
                          "pod_yaw_mm": self.args.pod_yaw_mm, "camera": self.vision.stats(),
                          "display": self.result, "stacks": {
                              ring: [b.color for b in stack]
                              for ring, stack in self.world.temp.items()},
                          "deferred_frames": self.arm.deferred,
                          "estimate_servos": self.args.estimate_servos,
                          "wheel_speed_writes": getattr(self.sim, "speed_writes", 0),
                          "finger_checks": self.world.fingers.checks,
                          "failed_attempts": self.world.failed_attempts, "picks": self.pick_log,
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
        if key in ("clockwise", "fail_first_pick", "estimate_servos", "field_1219") and type(value) is bool:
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
    ap.add_argument("--watch-viewer", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--seconds", default=600., type=float)
    ap.add_argument("--nav-bin", default=NAV_BIN.with_name("motion_main"), type=Path)
    ap.add_argument("--raw-offset-mm", type=raw_offset, default=(0., 0.))
    ap.add_argument("--raw-phase-s", type=float, default=0.)
    ap.add_argument("--field-1219", action="store_true", help="12 月 19 日场地测量轮、安装方向及陀螺噪声")
    ap.add_argument("--fail-first-pick", action="store_true")
    ap.add_argument("--clockwise", action="store_true")
    ap.add_argument("--raw-stop-s", type=float, default=4., help="仅模拟场地每转 120° 的停留秒数")
    ap.add_argument("--capture-dir", type=Path)
    ap.add_argument("--axis-rate", type=float, default=1.)
    ap.add_argument("--arm-config", type=Path, help="Pi 机械臂标定 JSON，开赛时读取")
    ap.add_argument("--estimate-servos", action="store_true", help="只回传两直线轴，Pi 估算三路舵机时间")
    ap.add_argument("--profile", choices=("braking", "legacy"), default="braking",
                    help="平移速度规划，legacy 保留旧版比例控制供对照")
    ap.add_argument("--rear-focal", type=float, default=REAR_FOCAL)
    ap.add_argument("--top-focal", type=float, help="下视去畸变焦距，px")
    ap.add_argument("--top-intrinsics", type=Path, help="只读 UVC 台架的下视内参 YAML")
    ap.add_argument("--near-config", type=Path, help="Pi 端原料高位相机标定 JSON")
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
    ap.add_argument("--observe", choices=["qr", "near", "centering", "ring", "stack"], default="qr")
    ap.add_argument("--station", choices=["raw", "rough", "temp"], default="raw")
    ap.add_argument("--imu-offset-us", type=int, default=0, help="模拟 IMU 相对编码器的时间戳偏差")
    ap.add_argument("--pair-us", type=int, help="允许的最大采样时差，默认严格同戳，回放沿用记录")
    ap.add_argument("--pod-yaw-mm", type=pod_calibration, metavar="FWD,RIGHT",
                    help="只改里程计的偏航补偿量 (mm/rad)，不改变虚拟测量轮")
    args = parse_config(ap)
    if not math.isfinite(args.raw_stop_s) or args.raw_stop_s <= 0:
        ap.error("检查原料盘停留时间")
    if args.watch_viewer:
        # WSL 向同一 Windows 日志转发两条流时可能交错，子进程共用一条管道。
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
    if args.backend != "replay" and args.pair_us is None:
        args.pair_us = 0
    if args.top_focal is not None and not 100 <= args.top_focal <= 5000:
        ap.error("检查下视焦距")
    if args.top_focal is None and args.backend != "replay":
        args.top_focal = TOP_FOCAL
    if args.observe == "centering" and args.station != "raw":
        ap.error("高位对中仅适用于原料工位")
    if args.top_intrinsics and (args.backend != "bench" or not args.camera_config):
        ap.error("下视内参仅用于带相机的只读台架，录像回放沿用录制时的内参")
    if args.backend == "replay" and args.near_config:
        ap.error("回放自动使用录像内的原料高位标定")
    try:
        args.near = (NearCalibration.from_dict(json.loads(args.near_config.read_text(encoding="utf-8")))
                     if args.near_config else NearCalibration())
        if args.backend == "sim" or (args.backend == "bench" and args.observe == "centering"):
            args.near.scale(args.top_focal)
    except (OSError, ValueError) as exc:
        ap.error(str(exc))
    if not (0 <= args.slip <= 1 and 0 <= args.gyro_noise <= 100
            and abs(args.gyro_bias) <= 500 and 0 <= args.camera_drop <= 1
            and 0 <= args.link_delay_ms <= 1000 and abs(args.imu_offset_us) < 2500
            and (args.pair_us is None or 0 <= args.pair_us < 2500)):
        ap.error("检查打滑、噪声、延时、丢帧率和采样配对窗口")
    if not 0 <= args.raw_phase_s < 3*args.raw_stop_s + 8.:
        ap.error("原料盘初相需要在一整圈内")
    if args.field_1219:
        if args.backend != "sim" or args.firmware != "native" or args.profile != "braking":
            ap.error("场地档仅适用于 native 整场仿真和 braking 规划")
        if args.gyro_bias or args.gyro_noise:
            ap.error("场地档已包含静置偏置与噪声")
        args.gyro_bias, args.gyro_noise = GYRO_BIAS, GYRO_NOISE
    if not 0 < args.axis_rate <= 10 or not 100 <= args.rear_focal <= 5000:
        ap.error("检查机构倍率和焦距")
    # 720p 地胶仿射投影与双摄 MJPEG 都在 100 ms 对中有效期内完成。
    # 限制并行度，为串口时钟和决策进程留出余量。
    cv2.setNumThreads(2)
    if args.backend != "sim":
        from devices import run_input
        return run_input(args)
    if args.source or args.serial or args.camera_config:
        ap.error("仿真模式不允许传入真实设备或回放源")
    if (not math.isfinite(args.seconds) or args.seconds <= 0
            or not 0 <= args.viewer_port <= 65535 or not args.nav_bin.is_file()):
        ap.error("检查时限、UDP 端口和 motion_main 构建产物")

    validate_scene(args.task_code, args.raw_order)
    if args.pod_yaw_mm is None:
        args.pod_yaw_mm = G.POD_YAW_MM
    if args.capture_dir:
        args.capture_dir.mkdir(parents=True, exist_ok=True)
    with ExitStack() as stack:
        pty = stack.enter_context(closing(PtyLink()))
        args.recorder = None
        base = load_arm_config(args.arm_config) if args.arm_config else load_arm_config()
        args.calibration = replace(base, lift_mm_s=base.lift_mm_s*args.axis_rate,
                                   gimbal_deg_s=base.gimbal_deg_s*args.axis_rate,
                                   tray_deg_s=base.tray_deg_s*args.axis_rate,
                                   jaw_deg_s=base.jaw_deg_s*args.axis_rate)
        if args.record_dir:
            options = ("backend", "zone", "seed", "firmware", "profile", "axis_rate", "slip", "gyro_bias",
                       "gyro_noise", "camera_drop", "link_delay_ms", "stall_axis", "top_focal",
                       "rear_focal", "clockwise", "fail_first_pick", "task_code", "raw_order", "raw_stop_s",
                       "imu_offset_us", "pair_us", "field_1219", "raw_offset_mm", "raw_phase_s")
            metadata = {k: getattr(args, k) for k in options}
            metadata["sensor_pod_yaw_mm"] = G.POD_YAW_MM
            metadata["arm_config"] = asdict(args.calibration)
            metadata["near_calibration"] = asdict(args.near)
            metadata["estimate_servos"] = args.estimate_servos
            metadata["pod_yaw_mm"] = args.pod_yaw_mm
            if args.field_1219:
                metadata["field_calibration"] = FIELD_CONFIG.name
                metadata["refine_still"] = True
            args.recorder = Recorder(args.record_dir, metadata)
            stack.callback(args.recorder.close)
        decision, obs, cmd = launch_decision(stack, args.zone, G.start_pose(args.zone), args.record_dir)
        if args.field_1219:
            sim = field_plant(args.zone)
        elif args.firmware == "native":
            sim = make_sim(args.zone, Firmware407)
            sim.enable_wheel_bus()
        else:
            sim = make_sim(args.zone)
        sim.mechanism.speed_scale = args.axis_rate
        sim.linear_only = args.estimate_servos
        sim.mechanism.stalled = args.stall_axis
        sim.slip, sim.gyro_bias_dps = args.slip, args.gyro_bias
        sim.imu_offset_us = args.imu_offset_us
        sim.gyro_noise_dps = args.gyro_noise
        sim.sensor_rng.seed(args.seed)
        # 导航使用赛前配置的名义起姿。模型真值只用于独立验收和绘制。
        start = ",".join(map(str, center(G.start_pose(args.zone))))
        mode = "--stream-linear" if args.estimate_servos else "--stream-axes"
        nav_cmd = [args.nav_bin, str(pty.master), mode, start, str(args.pair_us)]
        if args.nav_bin.name == "motion_main":
            nav_cmd.insert(1, "--match-pty")
        if args.profile == "braking":
            nav_cmd.append("braking")
        nav_cmd.append(G.pod_option(args.pod_yaw_mm))
        if args.field_1219:
            nav_cmd.append(f"--field-config={FIELD_CONFIG}")
            nav_cmd.append("--refine-still")
        if args.record_dir:
            # ExitStack 先回收导航进程，再归档日志，最后关闭 Recorder。
            nav_cmd.append(f"--pty-log={stack.enter_context(args.recorder.motion_log())}")
        nav = stack.enter_context(child(
            nav_cmd, pass_fds=(pty.master,),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE))
        viewer = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM)) \
            if args.viewer_port else None
        worker = stack.enter_context(ThreadPoolExecutor(max_workers=3))
        try:
            Match(args, sim, pty, nav, obs, cmd, viewer).run(decision, worker)
        except RuntimeError as exc:
            # 上层可能只看见五轴反馈超时。保留独立的 407 故障位供排查。
            if sim.faults:
                detail = "，会话指令超时" if sim.faults & 1 else ""
                raise RuntimeError(f"{exc}。虚拟 407 故障 0x{sim.faults:04X}{detail}") from exc
            raise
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
