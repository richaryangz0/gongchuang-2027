#!/usr/bin/env python3
"""近点移车对中。仅内存中的 F407 Core，没有真实串口入口。"""
import argparse
import ctypes as ct
import json
import math
from pathlib import Path
import struct
import sys

import cv2

PI = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PI / "motion"), str(PI / "vision/detect"), str(PI / "decision")]
import geometry as G
from cameras import SyntheticCapture, TOP_FOCAL
from f407sim import (build_frame, TYPE_CONTROL, TYPE_SESSION_CMD, TYPE_ENCODER, TYPE_IMU,
                     STATE_ARMED, STATE_DISARMED)
from firmware import Firmware407
from handling import GIMBAL_ZERO, OPEN, PIVOT_Y, RAW, TOOL_MIN_RADIUS, above
from match_world import World
from obs_client import fmt_grasp
from pick import PickMachine
from raw_alignment import NearAlignment
from raw_light import LitCamera
from relative_motion import CameraPlane, NearCalibration, RelativeMotion, high_center, normalize_plate
from workcell import Observation, WorkcellVision
from sim_main import make_sim

ZERO = (0, 0, 0, 0)


def control(op, token=0):
    return build_frame(TYPE_CONTROL, 1, struct.pack("<BBHI", op, 2, 0, token))


def command(token, seq, wheels):
    return build_frame(TYPE_SESSION_CMD, seq, struct.pack("<IBB4h3H", token, 1, 0, *wheels, 0, 0, 0))


class Bridge:
    def __init__(self):
        lib = self.lib = ct.CDLL(str(PI / "motion/build/libsim_raw_servo.so"))
        ptr, dbl, buf = ct.c_void_p, ct.c_double, ct.c_char_p
        for func, result, args in (
                (lib.gc_servo_create, ptr, [dbl, dbl]),
                (lib.gc_servo_free, None, [ptr]),
                (lib.gc_servo_pair, ct.c_bool, [ptr, buf, buf, ptr]),
                (lib.gc_servo_wheels, ct.c_bool, [buf, dbl, ptr])):
            func.argtypes, func.restype = args, result
        self.odom = lib.gc_servo_create(*G.POD_YAW_MM)
        if not self.odom:
            raise MemoryError()

    def close(self):
        self.lib.gc_servo_free(self.odom)
        self.odom = None

    def observe(self, frames):
        pair = {f[2]: f for f in frames}
        enc, imu = pair.get(TYPE_ENCODER, b""), pair.get(TYPE_IMU, b"")
        pose = (ct.c_double*3)()
        if (len(enc) != 32 or len(imu) != 28 or
                not self.lib.gc_servo_pair(self.odom, enc, imu, pose)):
            raise RuntimeError("缺少同步编码器和 IMU")
        return tuple(pose)

    def drive(self, stamp, error, confidence, calibration=NearCalibration()):
        if error is None:
            return ZERO
        x, y = error
        scale = calibration.scale(TOP_FOCAL)
        line = fmt_grasp(stamp, x, y, calibration.top_depth_mm, -x/scale, -y/scale, confidence)
        wheels = (ct.c_int16*4)()
        if not self.lib.gc_servo_wheels(line.encode("ascii"), scale, wheels):
            return ZERO
        return tuple(wheels)


def run(dx_mm=35., dy_mm=0., clockwise=False, start_s=0., lighting=None, out=None,
        normalize=True, preview=None):
    sim = Firmware407(boot_id=1005)
    sim.pose = [-dx_mm/1000., .905-dy_mm/1000., 0.]
    sim.mechanism.command(**above(RAW), jaw_deg=OPEN)
    sim.mechanism.tick(4.)
    sim.time_constant_s = .035
    sim.slip = .04
    world = World(sim, clockwise=clockwise)
    world.arrive("raw", -start_s)
    camera = (LitCamera(*lighting, "top", G.TASK, TOP_FOCAL) if lighting else
              SyntheticCapture("top", G.TASK, TOP_FOCAL))
    vision = WorkcellVision(None, None, TOP_FOCAL)
    tracker = RelativeMotion()
    align = NearAlignment()
    bridge = Bridge()
    history = []
    sim.tick(0., 0.)
    sim.feed(control(1), 0.)
    token = sim.token
    sim.feed(command(token, 0, ZERO) + control(2, token), 0.)
    wheels = ZERO
    try:
        for tick in range(1, 1401):
            t = tick*.005
            frames = sim.tick(t, .005)
            if sim.state != STATE_ARMED or sim.reject_count:
                raise RuntimeError(f"虚拟会话异常 {sim.state} {sim.faults} {sim.reject_count}")
            x, y, theta = bridge.observe(frames)
            if tick % 10 == 0:
                # 真值只进渲染器和事后评分。云台、升降、伸缩均在初始高位。
                camera.snap = dict(sim.snapshot(), blocks=world.blocks(t))
                ok, top = camera.read()
                if not ok:
                    raise RuntimeError("下视取帧失败")
                if out and tick == 10:
                    out.with_suffix(".jpg").write_bytes(camera.jpeg)
                if preview is not None:
                    preview(top)
                if normalize:
                    top = normalize_plate(top)
                if top is None:
                    vision.tracker.lost()
                    obs = Observation(t, "near", [])
                else:
                    obs = vision.process(top, None, "near", "raw", t)
                plane = CameraPlane(t, x-RAW[1]*math.sin(theta), y+RAW[1]*math.cos(theta), theta)
                center = vision.near.error(obs)
                motion = tracker.update(t, obs.color, center, plane, t)
                error = align.update(motion, obs.color, center, t)
                wheels = bridge.drive(t, error, obs.block_conf, vision.near)
                old_turn = any(line.split()[2] == "1" for line in obs.lines
                               if line.startswith("turntable "))
                history.append(dict(t=round(t, 3), rejected=top is None,
                                    color=obs.color, center=obs.center_mm,
                                    speed=motion.speed, moving=motion.state, old_turn=old_turn,
                                    direction=align.direction, wheels=wheels, pose_mm=(x, y)))
            if tick % 2 == 0:
                sim.feed(command(token, tick//2, wheels), t)
            if align.locked or align.conflict:
                break
    finally:
        sim.feed(control(3), t)
        bridge.close()
    if sim.state != STATE_DISARMED or any(sim.targets):
        raise RuntimeError("虚拟会话未撤销")
    if out:
        out.write_text(json.dumps(history, ensure_ascii=False, indent=1), encoding="utf-8")
    pick = PickMachine(tuple(map(int, G.TASK.split("+")[0])))
    known = align.seed_pick(pick)
    return dict(locked=align.locked, direction=align.direction, colors=align.colors,
                seen=pick.seen, predicted=pick.locate(pick.current_target()) if known else None,
                conflict=align.conflict, trace=history,
                residual_mm=round(math.hypot(sim.pose[0], sim.pose[1]-.905)*1000., 2))


def sweep(moving, clockwise, preview=None):
    """相机与物块近似同速。这里只测识别，不将运动中的臂用作移车参考。"""
    sim = make_sim(None)
    sim.pose = [0., .905, 0.]
    world = World(sim, clockwise=clockwise)
    world.arrive("raw", -4. if moving else 0.)
    camera = SyntheticCapture("top", G.TASK, TOP_FOCAL)
    vision = WorkcellVision(None, None, TOP_FOCAL)
    tracker = RelativeMotion()
    arm = sim.mechanism
    arm.command(**above(RAW), jaw_deg=OPEN)
    arm.tick(4.)
    # R100、8 s/圈的切向速度约 78.5 mm/s。相机到云台轴 180 mm。
    arm.axes["gimbal_deg"].speed = 25.
    arm.axes["extend_mm"].speed = 6.
    arm.command(gimbal_deg=above(RAW)["gimbal_deg"] + (12 if clockwise else -12),
                extend_mm=above(RAW)["extend_mm"] + 4.)
    rows = []
    for i in range(9):
        t = i*.05
        if i:
            arm.tick(.05)
        camera.snap = dict(sim.snapshot(), blocks=world.blocks(t))
        ok, image = camera.read()
        if not ok:
            raise RuntimeError("下视取帧失败")
        if preview is not None:
            preview(image)
        obs = vision.process(image, None, "near", "raw", t)
        # 从虚拟关节位置反馈重建镜头平面。实机伺服目标不能冒充位置反馈。
        angle = math.radians(arm.axes["gimbal_deg"].feedback().position + GIMBAL_ZERO)
        r = TOOL_MIN_RADIUS + arm.axes["extend_mm"].feedback().position
        pose = CameraPlane(t, r*math.cos(angle), PIVOT_Y+r*math.sin(angle), angle-math.pi/2.)
        motion = tracker.update(t, obs.color, high_center(obs.center_mm), pose, t)
        rows.append(dict(t=t, center=obs.center_mm, speed=motion.speed, state=motion.state,
                         vx=motion.vx, old_still=obs.measure is not None))
    return rows


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--lighting", type=Path, help="可选的 Embodied-Intelligence simulator.yaml")
    ap.add_argument("--unfiltered", action="store_true", help="对照组，跳过白盘归一与暗光拒绝")
    ap.add_argument("--replay", action="store_true", help="在输出目录生成可逐帧查看的离线网页")
    args = ap.parse_args()
    lights = {"plain": None}
    if args.lighting:
        import yaml
        presets = yaml.safe_load(args.lighting.read_text(encoding="utf-8-sig"))["lighting"]["presets"]
        for key in ("default", "dim", "ambient_only"):
            lights[key] = (presets[key], presets["default"])
    args.out.mkdir(parents=True)
    cv2.setNumThreads(1)
    report = None
    if args.replay:
        from raw_replay import Replay
        report = Replay()
    for cw in (False, True):
        for moving in (False, True):
            name = ("cw" if cw else "ccw") + ("-turn" if moving else "-rest")
            rows = sweep(moving, cw, report.frame if report else None)
            if report:
                report.save(name, rows)
            (args.out / (name+".json")).write_text(json.dumps(rows, indent=1), encoding="utf-8")
            print(name, [r["state"] for r in rows], flush=True)
    for label, light in lights.items():
        for case, dx, dy, cw, phase in (("fixed", 35, 10, False, 0.),
                                        ("cw", -35, -10, True, 3.6),
                                        ("ccw", 35, 10, False, 3.6)):
            name = case + "-" + label
            result = run(dx, dy, cw, phase, light, args.out / (name+".json"),
                         normalize=not args.unfiltered, preview=report.frame if report else None)
            trace = result.pop("trace")
            if report:
                report.save(name, trace, result)
            print(name, trace[-1]["t"], result, flush=True)
    if report:
        report.write(args.out / "index.html", not args.unfiltered)
