"""C++ Pi 联调进程 + PTY + F407 C 核心 + 四台虚拟 PD42。"""
from contextlib import closing
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM), str(SIM.parents[1]/"tools")]
from chassis_calibrate import solve, sample, update_bias
from chassis_replay import replay, trace_diagnostics
from f407_link import (Client, CONTROL, DISPLAY, match_inputs, WHEEL_FAULT,
                       monitor_wheel_fault, wheel_fault, Decoder)
from firmware import Firmware407
from transport import PtyLink

BIN = SIM.parent/"motion/build/chassis_v2"


class ChassisTests(unittest.TestCase):
    def test_inputs_without_motion(self):
        sim = Firmware407(boot_id=88)
        sim.enable_wheel_bus(chassis_only=True)
        sent = []

        class Port:
            last = time.monotonic()

            def read(self):
                time.sleep(.001)
                now = time.monotonic()
                frames = sim.tick(now, now-self.last)
                self.last = now
                return b"".join(frames)

            def write(self, data):
                sent.append((data[2], data[6] if data[2] == CONTROL else None))
                sim.feed(data)

        client = Client(Port())
        self.assertTrue(match_inputs(client, .15, chassis=True))
        self.assertEqual(sim.display, ["156+123+516+231", 8, 5])
        sim.gyro_bias_dps = -.4
        still = sample(client, .6, 88, stationary=True)
        self.assertEqual(still["delta"], [0, 0])
        self.assertAlmostEqual(still["angle"]/still["seconds"], -.4, delta=.01)
        self.assertEqual(sent, [(CONTROL, 1), (CONTROL, 3), (DISPLAY, None), (DISPLAY, None)])
        self.assertEqual(sim.speed_writes, 0)

    def test_refresh_bias_only(self):
        old = "chassis-v1 1 .000045 -.000046 .004 .034 -.49 -1.0058\n1 -1 1 -1\n"
        self.assertEqual(update_bias(old, -.4), old.replace("-.49", "-0.4"))
        for invalid in (old.replace(".004 ", ".4 "), old+" extra", old.replace("-.49", "nan")):
            with self.assertRaises(ValueError):
                update_bias(invalid, -.4)
        with self.assertRaises(ValueError):
            update_bias(old, math.nan)

    def test_manual_calibration(self):
        def sample(delta, angle):
            return dict(delta=delta, angle=angle+3, seconds=6, noise=.1)

        runs = [sample((0, 0), 0), sample((0, -6000), 0), sample((7500, 0), 0),
                sample((1250, -200), -90), sample((-1250, 200), 90)]
        f, sx, sy, ax, ay, bias, gain = solve(runs, 300, 90)
        self.assertEqual((f, bias, gain), (1, .5, -1))
        self.assertAlmostEqual(sx, -.00005)
        self.assertAlmostEqual(sy, .00004)
        self.assertAlmostEqual(ax, .01/(math.pi/2))
        self.assertAlmostEqual(ay, .05/(math.pi/2))
        runs[2] = runs[1]
        with self.assertRaises(ValueError):
            solve(runs, 300, 90)

    def trial(self, mode, value, fault=None, timeout=19, trace=None, loss=(0.,)*4):
        sim = Firmware407(boot_id=88, fast=mode == "--fast-forward-mm")
        sim.wheel_slip = loss
        sim.enable_wheel_bus(chassis_only=True, installed=True,
                             drop_speed_ack=2 if fault == "ack" else 0,
                             drop_disable_ack=1 if fault == "disable" else 0,
                             moving_at_verify=4 if fault == "moving" else 0)
        sim.imu_offset_us = 1200
        # 仿真装配独立于 Pi 标定文件。两轮通道互换，右向和陀螺原始轴为负。
        sim.forward_channel = 1
        sim.pod_mm_per_count = (.0452261, -.0464231)
        sim.gyro_bias_dps = -.4935124
        sim.gyro_gain = -1.00584798
        with closing(PtyLink()) as link, tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp)/"pods.cfg"
            config.write_text("chassis-v1 1 0.0000452261 -0.0000464231 0.004208064 "
                              "0.034591477 -0.4935124 -1.00584798\n1 -1 1 -1\n")
            args = [BIN, link.path, mode, str(value)]
            if mode != "--jog":
                args.append(config)
            if trace:
                args.extend(("--log", trace))
            with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
                start = last = time.monotonic()
                directions = [0]*4
                reports = []
                try:
                    while proc.poll() is None and time.monotonic()-start < timeout:
                        now = time.monotonic()
                        frames = sim.tick(now, now-last)
                        reports.extend(f for f in frames if f[2] == WHEEL_FAULT)
                        last = now
                        if fault == "startup" or (fault == "encoder" and sim.speed_writes):
                            frames = [f for f in frames if f[2] != 0x14]
                        link.send(b"".join(frames))
                        commands = link.recv()
                        if fault == "startup":
                            self.assertFalse(commands, "未收到编码器时不得申请武装")
                        sim.feed(commands, now)
                        for i, steps in enumerate(sim.wheel_steps):
                            if steps and not directions[i]:
                                directions[i] = 1 if steps > 0 else -1
                        time.sleep(.001)
                    out, err = proc.communicate(timeout=.3)
                finally:
                    if proc.poll() is None:
                        proc.kill()
                self.assertEqual(proc.returncode, 1 if fault else 0, (out, err))
                result = json.loads(out)
                self.assertEqual(result["stopped"], fault not in ("ack", "startup", "disable", "moving"))
                self.assertEqual(result["reached"], fault in (None, "disable", "moving"))
                if fault == "startup":
                    self.assertEqual((sim.speed_writes, result["pairs"]), (0, 0))
                    return
                self.assertEqual(result["max_skew_us"], 1200)
                self.assertGreater(sim.speed_writes, 0)
                self.assertEqual(sim.wheel_steps, [0]*4)
                self.assertEqual(sim.axis_id, 0)
                self.assertEqual(sim.faults, 4 if fault in ("ack", "disable", "moving") else 0)
                self.assertEqual(result["faults"], sim.faults)
                if not sim.faults:
                    self.assertFalse(reports)
                if sim.faults:
                    self.assertFalse(sim.capabilities & 4)
                    self.assertEqual(sim.token, 0)
                    self.assertGreaterEqual(len(reports), 2)
                    self.assertEqual(len({f[6:-2] for f in reports}), 1)
                    self.assertEqual(err.count(b"WHEEL_FAULT"), 1)
                    # 故障后另接只读客户端，从重发的诊断帧与同启动号 STATUS 取证。
                    class Monitor:
                        def read(self):
                            return reports[-1] + sim._status_frame(round(last*1e6))
                    report = monitor_wheel_fault(Client(Monitor()), .2)
                    stage, addr, code = {"ack": (3, 2, 1), "disable": (5, 1, 1),
                                         "moving": (8, 4, 5)}[fault]
                    self.assertEqual(report["address"], addr)
                    self.assertEqual(report["boot"], 88)
                    self.assertIn(f"stage={stage};cause={code};addr={addr}", err.decode())
                    if fault == "moving":
                        self.assertEqual((report["stop_pass"], report["rpm"]), (1, 1))
                        self.assertEqual(report["rx"], "C5 04 29 01 00 01 F4 5C")
                    else:
                        self.assertEqual((report["rpm"], report["rx"]), (None, ""))
                        self.assertGreaterEqual(report["elapsed_us"], 30000)
                    if trace:
                        self.assertEqual(trace.read_text().count(",WHEEL_FAULT,"), 1)
                print(mode, value, fault, result, "SW", sim.pose, "F1", sim.speed_writes)
                return directions, sim.pose

    def test_driving(self):
        directions, pose = self.trial("--forward-mm", 50)
        self.assertEqual(directions, [1, 1, 1, 1])
        self.assertAlmostEqual(pose[1], .050, delta=.006)
        directions, pose = self.trial("--right-mm", 50)
        self.assertEqual(directions, [1, -1, -1, 1])
        self.assertAlmostEqual(pose[0], .050, delta=.006)
        directions, pose = self.trial("--yaw-deg", 10)
        self.assertEqual(directions, [1, -1, 1, -1])
        self.assertAlmostEqual(pose[2], -math.radians(10), delta=.028)

    def test_jog(self):
        self.assertEqual(self.trial("--jog", 3)[0], [0, 0, 1, 0])

    def test_forward_half_meter(self):
        directions, pose = self.trial("--forward-mm", 500)
        self.assertEqual(directions, [1, 1, 1, 1])
        self.assertAlmostEqual(pose[1], .50, delta=.006)

    def test_forward_field_length(self):
        directions, pose = self.trial("--forward-mm", 2400, timeout=40)
        self.assertEqual(directions, [1, 1, 1, 1])
        self.assertAlmostEqual(pose[1], 2.4, delta=.006)
        self.assertLess(abs(pose[0]), .01)

    def test_yaw_full_turn(self):
        directions, pose = self.trial("--yaw-deg", 360, timeout=28)
        self.assertEqual(directions, [1, -1, 1, -1])
        self.assertAlmostEqual(pose[2], -2 * math.pi, delta=.035)
        self.assertLess(math.hypot(*pose[:2]), .01)

    def test_drop_speed_ack(self):
        self.trial("--forward-mm", 50, "ack")

    def test_wheel_fault_wire_format(self):
        data = bytes.fromhex("02 08 05 03 58 00 00 00 11 00 00 00 80 07 00 00 "
                             "34 00 12 07 29 01 08 00 E1 FF 28 0A C5 03 29 01 FF E1 D2 5C 01 00 00 00")
        report = wheel_fault(data)
        self.assertEqual((report["wheel"], report["rpm"], report["limit_steps_s"]), ("左前", -31, 2600))
        self.assertEqual((report["tec"], report["rec"], report["lec"], report["bus_off"]),
                         (18, 7, 3, True))
        for bad in (data[:-1], data[:22]+b"\x09"+data[23:], b"\x01"+data[1:]):
            with self.assertRaises(ValueError):
                wheel_fault(bad)
        self.assertFalse(Decoder().feed(b"\xaa\x55\x18\x28\0\0"+data+b"\0\0"))

    def test_separate_start_and_stop_faults(self):
        rows = [(20000, 0, 0, 0, 0., (2300,)*4), (40000, 0, 0, 0, .05, (2600,)*4)]
        init = [(10, 0, 0), (100, 2, 0)]
        start = trace_diagnostics(100, rows, init+[(156100, 3, 4)], 2600)
        self.assertEqual(start["first_fault_after_arm_ms"], 156.)
        self.assertIsNone(start["first_fault_after_disarm_ms"])
        self.assertEqual(start["peak_switch_step_delta"], 300)
        self.assertEqual(start["samples_at_wheel_limit"], 1)
        stop = trace_diagnostics(100, rows, init+[(220100, 0, 0), (316100, 3, 4)], 2600)
        self.assertEqual(stop["first_fault_after_disarm_ms"], 96.)

    def test_cross_track_and_yaw_during_cruise(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"uneven.evlog"
            # 对角轮损失叠加左侧损失，在一个闭环里同时激发横移和航向误差。
            self.trial("--fast-forward-mm", 1500, trace=trace, loss=(.06, 0., .02, .04))
            summary, rows = replay(trace, fast=True)
            self.assertTrue(summary["stopped"])
            self.assertLess(abs(summary["peak_y_mm"]), 7.)
            self.assertLess(summary["peak_delta_w_rad_s"], .03)
            self.assertLess(max(abs(r["pi_yaw_deg"]) for r in rows), 1.)

    def test_arrival_does_not_prove_stop(self):
        for fault in ("disable", "moving"):
            with self.subTest(fault=fault), tempfile.TemporaryDirectory() as tmp:
                trace = Path(tmp)/"stop.evlog"
                self.trial("--forward-mm", 50, fault, trace=trace)
                summary, _ = replay(trace)
                self.assertFalse(summary["stopped"])
                self.assertIn(4, summary["status_faults"])

    def test_fast_forward(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"short.evlog"
            _, pose = self.trial("--fast-forward-mm", 500, trace=trace)
            self.assertAlmostEqual(pose[1], .50, delta=.006)
            lines = trace.read_text().splitlines()
            self.assertIn("reached=1;stopped=1;faults=0", lines[-1])
            self.assertTrue(any("vx_cmd=0.2000" in line for line in lines))
            with self.assertRaisesRegex(ValueError, "快档"):
                replay(trace)
            summary, rows = replay(trace, fast=True)
            self.assertTrue(summary["stopped"])
            self.assertAlmostEqual(rows[-1]["model_x_mm"], 500., delta=12.)
            self.assertLess(abs(rows[-1]["model_y_mm"]), 10.)
            _, slipped = replay(trace, fast=True, loss=(.05, 0., .05, 0.))
            self.assertLess(slipped[-1]["model_yaw_deg"], -1.)
            self.assertEqual(slipped[-1]["pi_y_mm"], rows[-1]["pi_y_mm"])
            # 旧日志的 F 行没有 MOTION 位。即使看到 DISARMED 也不能判停车。
            trace.write_text("\n".join(lines[:-1]))
            self.assertIsNone(replay(trace, fast=True)[0]["stopped"])
            trace.write_text("\n".join(row for row in lines if not row.startswith("C,")))
            with self.assertRaisesRegex(ValueError, "同戳"):
                replay(trace, fast=True)

    def test_drop_encoder(self):
        self.trial("--forward-mm", 50, "encoder")

    def test_no_encoder_at_start(self):
        self.trial("--jog", 1, "startup")


if __name__ == "__main__":
    unittest.main(verbosity=2)
