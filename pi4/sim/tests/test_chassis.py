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
from unittest.mock import patch

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM), str(SIM.parents[1]/"tools")]
from chassis_calibrate import record, solve, sample, update_bias
from ops9_audit import audit, fit, index_window
from chassis_replay import read_trace, replay, trace_diagnostics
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
        # 安装倾斜 sin=0.2，三轴各自带零偏。若只看 Z，会误把倾角算进增益。
        z = math.sqrt(.96)
        for run in runs:
            a = run["angle"]-3
            run.update(gravity=[.2, 0., z], angles=[-18+.2*a, -9., 3+z*a], angle=3+z*a)
        self.assertAlmostEqual(solve(runs, 300, 90)[-1], -1.)
        runs[2] = runs[1]
        with self.assertRaises(ValueError):
            solve(runs, 300, 90)

    def test_z_pulse_brackets(self):
        self.assertIsNone(index_window([(1, 3, 1)]))
        self.assertEqual(index_window([(4090, 4100, 1), (-3, 7, 1)]), [4093, 4])
        self.assertEqual(index_window([(1907, 1891, 1), (-2187, -2196, 1)]), [1900, 1907])
        self.assertEqual(index_window([(100, 103, 1), (4250, 4255, 1)]), [])
        self.assertEqual(index_window([(100, 103, 1), (4196, 4199, 2)]), [])

    def test_passive_record_to_cpp_replay(self):
        sim = Firmware407(boot_id=88)
        sim.enable_wheel_bus(chassis_only=True)
        sim.pod_mm_per_count = (.045, .045)

        class Reader:
            # 只有 read。任何下行尝试都应使本测试失败。
            now = 0.

            def read(self):
                self.now += .005
                sim.pod_disp[1] = 225 * min(4, max(self.now-5, 0))
                return b"".join(sim.tick(self.now, .005))

        reader = Reader()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"record.jsonl"
            cfg = Path(tmp)/"pods.cfg"
            cfg.write_text("chassis-v1 0 .000045 .000045 0 0 0 1\n1 -1 1 -1\n")
            with path.open("x") as out, patch("chassis_calibrate.time") as clock:
                clock.monotonic.side_effect = lambda: reader.now
                record(Client(reader), 11, 88, out)
            result = audit(path, cfg)
            self.assertTrue(result["passive"])
            self.assertEqual(result["raw_counts"], [0, 20000])
            self.assertAlmostEqual(result["center_mm"][1], 900.)

    def test_offline_calibration_requires_continuity_and_bidirectional_repeats(self):
        with tempfile.TemporaryDirectory() as tmp:
            config = Path(tmp)/"pods.cfg"
            config.write_text("chassis-v1 1 .000045 -.000046 .004 .034 0 -1\n1 -1 1 -1\n")
            path = Path(tmp)/"test.jsonl"
            rows = []
            for k in range(900):
                us = (2**32-500000+k*5000) % 2**32
                n = min(20000, max(0, k-400)*100)
                if not k % 4:
                    rows.append(["status", k*.005, dict(boot_id=9, capabilities=7,
                                state=0, token=0, faults=0, wheel=[0]*4)])
                rows.append(["encoder", k*.005, [us, -n, 0, n//4096, 0, k, 0]])
                rows.append(["imu", k*.005, [us, 0, 0, 8192, 0, 0, 0, 0, k]])
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
            r = audit(path, config)
            self.assertEqual(r["raw_counts"], [-20000, 0])
            self.assertAlmostEqual(r["center_mm"][1], 920)
            self.assertEqual(len(r["z_intervals"][0]), 3)
            self.assertAlmostEqual(r["projected_counts"][1], -20000)
            with self.assertRaises(ValueError):
                audit(path, config, end_s=2.9)
            rows[0][2]["boot_id"] += 1
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
            with self.assertRaisesRegex(ValueError, "启动号"):
                audit(path, config)
            rows[0][2]["boot_id"] -= 1
            del rows[1001]
            path.write_text("".join(json.dumps(row)+"\n" for row in rows))
            with self.assertRaisesRegex(ValueError, "缺帧"):
                audit(path, config)
        runs = [(dict(r, boot=i+1, center_mm=[0, 920*s], projected_counts=[0, -20000*s]),
                 900*s) for i, s in enumerate([1, -1]*3)]
        self.assertAlmostEqual(fit(runs, 1)["candidate_mm_per_count"], -.045)
        with self.assertRaisesRegex(ValueError, "三趟"):
            fit(runs[:-1], 1)
        with self.assertRaisesRegex(ValueError, "重复"):
            fit(runs+[runs[-1]], 1)
        with self.assertRaisesRegex(ValueError, "留一"):
            fit(runs[:-1]+[(runs[-1][0], -915)], 1)
        with self.assertRaisesRegex(ValueError, "极差"):
            fit(runs[:-1]+[(runs[-1][0], -1000)], 1)

    def trial(self, mode, value, fault=None, timeout=19, trace=None, loss=(0.,)*4,
              bias=0., batch_ms=0, route=None, text=None, clear=False):
        sim = Firmware407(boot_id=88)
        sim.wheel_slip = loss
        sim.enable_wheel_bus(chassis_only=True, installed=True,
                             drop_speed_ack=2 if fault == "ack" else 0,
                             drop_disable_ack=1 if fault == "disable" else 0,
                             moving_at_verify=4 if fault == "moving" else 0)
        sim.imu_offset_us = 1200
        if fault == "stall":
            # Issue #98：开始运动 1 s 后接地停滞，轮子照转、车体不动。
            sim.stall_after_motion_s = 1.0
        # 仿真装配独立于 Pi 标定文件。两轮通道互换，右向和陀螺原始轴为负。
        sim.forward_channel = 1
        sim.pod_mm_per_count = (.0452261, -.0464231)
        sim.gyro_bias_dps = -.4935124 + bias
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
            if route is not None:
                args = [BIN.with_name("motion_main"), "--chassis-route", link.path, config, trace, *route]
                if clear:
                    args.append("--clear-fault")
            with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
                start = last = sent = time.monotonic()
                pending = []
                directions = [0]*4
                reports = []
                cutoff = False
                injected = False
                try:
                    while proc.poll() is None and time.monotonic()-start < timeout:
                        now = time.monotonic()
                        frames = sim.tick(now, now-last)
                        reports.extend(f for f in frames if f[2] == WHEEL_FAULT)
                        last = now
                        if fault == "startup" or (fault == "encoder" and sim.speed_writes):
                            frames = [f for f in frames if f[2] != 0x14]
                        if fault == "imu" and any(sim.wheel_steps):
                            cutoff = True
                        if cutoff:
                            frames = [f for f in frames if f[2] != 0x13]
                        pending.extend(frames)
                        if (now-sent)*1000 >= batch_ms:
                            link.send(b"".join(pending))
                            pending.clear()
                            sent = now
                        commands = link.recv()
                        if fault in ("startup", "unstable"):
                            self.assertFalse(commands, "传感器缺失或校零失败时不得申请武装")
                        sim.feed(commands, now)
                        # Issue #94：把 407 诊断文本夹在二进制帧之间注入一次。
                        if text and not injected and any(sim.wheel_steps):
                            pending.append(text)
                            injected = True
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
                self.assertEqual(result["stopped"], fault not in ("ack", "startup", "disable", "moving", "unstable"))
                self.assertEqual(result["reached"], fault in (None, "disable", "moving"))
                if fault in ("startup", "unstable"):
                    self.assertEqual((sim.speed_writes, result["pairs"]), (0, 0))
                    return
                if mode != "--jog":
                    self.assertAlmostEqual(result["gyro_bias_dps"], sim.gyro_bias_dps, delta=.008)
                if batch_ms:
                    self.assertGreater(result["pairs"], 150*result["active_seconds"])
                self.assertEqual(result["max_skew_us"], 1200)
                if fault == "stall":
                    self.assertIn("车体没有移动", err.decode())
                    self.assertLess(result["active_seconds"], 8.)
                if text:
                    self.assertEqual(result["crc_errors"], 0)
                if route == ("--zero",):
                    self.assertEqual(directions, [0]*4)
                else:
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
                        self.assertEqual((report["stop_pass"], report["rpm"]), (1, 2))
                        self.assertEqual(report["rx"], "C5 04 29 01 00 02 F5 5C")
                    else:
                        self.assertEqual((report["rpm"], report["rx"]), (None, ""))
                        self.assertGreaterEqual(report["elapsed_us"], 30000)
                    if trace:
                        self.assertEqual(trace.read_text().count(",WHEEL_FAULT,"), 1)
                print(mode, value, fault, result, "SW", sim.pose, "F1", sim.speed_writes)
                return directions, sim.pose

    def test_observed_diagonal_demand_is_not_arrival(self):
        from route_check import run
        with tempfile.TemporaryDirectory() as tmp:
            control = run("nudge", Path(tmp)/"nudge.evlog")
            blocked = run("blocked", Path(tmp)/"blocked.evlog")
        self.assertTrue(control["passed"], control)
        self.assertFalse(blocked["passed"], blocked)
        self.assertTrue(blocked["stop_verified"], blocked)
        self.assertFalse(blocked["pi"]["reached"])
        self.assertIn("车体没有移动", blocked["reason"])
        self.assertLess(blocked["pi"]["active_seconds"], 4.5)
        trace = blocked["trace"]
        self.assertGreater(trace["matched"], 0)
        self.assertEqual(trace["unmatched"], 0)
        # 原先会一直给出近 45° 的两轮指令，直到整段超时。
        self.assertLess(trace["tail_fl_rr"], .1*trace["tail_commands"])
        self.assertGreater(trace["tail_forward_mm_s"] + trace["tail_right_mm_s"], 25.)
        self.assertLess(trace["last_500ms_peak_mm"], 1.)

    def test_motion_main_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            self.trial("--forward-mm", 50, trace=root/"zero.evlog", route=("--zero",))
            trial = ("--forward-mm", "50", "--yaw-deg", "90", "--forward-mm", "50")
            log = root/"route.evlog"
            _, pose = self.trial("--forward-mm", 50, trace=log, route=trial)
            self.assertAlmostEqual(pose[0], .050, delta=.006)
            self.assertAlmostEqual(pose[1], .050, delta=.006)
            # 无级速度：同一段 50 mm 用 --speed-mmps 给 120 mm/s，
            # 段内纵向指令必须抬到默认短程档 0.05 m/s 之上。
            speed_log = root/"speed.evlog"
            self.trial("--forward-mm", 50, trace=speed_log,
                       route=("--forward-mm", "50", "--speed-mmps", "120"))
            vx = [float(row.split("vx_cmd=")[1].split(";")[0])
                  for row in speed_log.read_text().splitlines() if "vx_cmd=" in row]
            self.assertGreater(max(vx), .10)
            rows = log.read_text()
            self.assertEqual(rows.count(",SESSION_ARMED,"), 1)
            self.assertEqual(rows.count(",LEG_END,"), 3)
            self.assertIn("reached=1;stopped=1", rows)
            records = [line.split(",") for line in rows.splitlines()]
            written = {row[3]: row[5:] for row in records
                       if row[0] == "C" and row[2] == "pi:link" and any(map(int, row[5:]))}
            self.assertTrue(any(row[0] == "F" and written.get(row[3]) == row[7:]
                                for row in records))
            drop = root/"drop.evlog"
            self.trial("--forward-mm", 50, "imu", trace=drop, route=trial)
            rows = drop.read_text()
            self.assertNotIn(",LEG_END,", rows)
            self.assertIn("reached=0;stopped=1", rows)

    def test_clear_fault_is_noop_when_clean(self):
        # 带 --clear-fault 但 407 本来没锁存时，不得发 CLEAR，也不得影响正常流程。
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"noclear.evlog"
            self.trial("--forward-mm", 50, trace=trace,
                       route=("--forward-mm", "50"), clear=True)
            rows = trace.read_text()
            self.assertNotIn("SESSION_CLEAR", rows)
            self.assertIn("reached=1;stopped=1", rows)

    def test_f407_text_is_logged(self):
        # Issue #94：407 的诊断文本夹在二进制帧之间，要按行进 evlog，且不计坏帧。
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"text.evlog"
            text = b"wfault boot=88 stage=8 cause=5 addr=4\r\nimutrace ok\r\n"
            self.trial("--forward-mm", 50, trace=trace,
                       route=("--forward-mm", "50"), text=text)
            rows = trace.read_text()
            self.assertEqual(rows.count(",F407_TEXT,"), 2)
            self.assertIn("wfault boot=88 stage=8 cause=5 addr=4", rows)
            self.assertIn("imutrace ok", rows)

    def test_motion_main_stall_fails_fast(self):
        # Issue #98：给了平移速度但车体不走时，1 s 内报错撤销，
        # 不能像实车末段那样空转到整段超时（24 s）。
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"stall.evlog"
            _, pose = self.trial("--forward-mm", 300, fault="stall", trace=trace,
                                 route=("--forward-mm", "300"))
            self.assertLess(math.hypot(pose[0], pose[1]), .12)
            self.assertNotIn(",LEG_END,", trace.read_text())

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
        # 零偏与配置相差 0.1°/s，按 10 ms 分批送达。以模型真值判横偏。
        directions, pose = self.trial("--forward-mm", 2400, timeout=40, bias=.1, batch_ms=10)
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
            summary, rows = replay(trace)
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

    def test_trace_uses_v2_wheel_envelope(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"envelope.evlog"
            rows = ("# EVLOG v1 src=pi run=chassis mono=us\n"
                    "F,100,pi:link,1,2,0\n"
                    "E,200,pi:chassis,1,CHASSIS_SAMPLE,x_m=0;y_m=0;yaw_rad=0;w_cmd=0\n"
                    "C,200,pi:chassis,1,1,6400,-6400,4001,-4001\n")
            trace.write_text(rows)
            self.assertEqual(read_trace(trace)[1][0][-1], (6400, -6400, 4001, -4001))
            for speed in (-6401, 6401):
                trace.write_text(rows.replace("-4001", str(speed)))
                with self.assertRaisesRegex(ValueError, "轮速"):
                    read_trace(trace)

    def test_fast_forward(self):
        with tempfile.TemporaryDirectory() as tmp:
            trace = Path(tmp)/"short.evlog"
            _, pose = self.trial("--fast-forward-mm", 500, trace=trace)
            self.assertAlmostEqual(pose[1], .50, delta=.006)
            lines = trace.read_text().splitlines()
            self.assertIn("reached=1;stopped=1;faults=0", lines[-1])
            self.assertTrue(any("vx_cmd=0.2000" in line for line in lines))
            # 2026-12-20 起 407 只有一套 6400 步/s 包络，回放不再需要区分快档构建。
            summary, rows = replay(trace)
            self.assertTrue(summary["stopped"])
            self.assertAlmostEqual(rows[-1]["model_x_mm"], 500., delta=12.)
            self.assertLess(abs(rows[-1]["model_y_mm"]), 10.)
            _, slipped = replay(trace, loss=(.05, 0., .05, 0.))
            self.assertLess(slipped[-1]["model_yaw_deg"], -1.)
            self.assertEqual(slipped[-1]["pi_y_mm"], rows[-1]["pi_y_mm"])
            # 旧日志的 F 行没有 MOTION 位。即使看到 DISARMED 也不能判停车。
            trace.write_text("\n".join(lines[:-1]))
            self.assertIsNone(replay(trace)[0]["stopped"])
            trace.write_text("\n".join(row for row in lines if not row.startswith("C,")))
            with self.assertRaisesRegex(ValueError, "同戳"):
                replay(trace)

    def test_drop_encoder(self):
        self.trial("--forward-mm", 50, "encoder")

    def test_bias_refresh_before_arm(self):
        self.trial("--forward-mm", 50, "unstable", bias=1.)
        self.trial("--forward-mm", 50, bias=.1)

    def test_no_encoder_at_start(self):
        self.trial("--jog", 1, "startup")


if __name__ == "__main__":
    unittest.main(verbosity=2)
