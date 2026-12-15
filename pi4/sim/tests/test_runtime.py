"""WSL 无硬件联测。只创建临时 PTY、内存帧和临时目录。"""
from concurrent.futures import Future
from contextlib import closing, ExitStack
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM), str(SIM.parent/"motion"), str(SIM.parent/"vision/detect")]
import devices
import geometry as G
import test_f407sim as contract
from cameras import SyntheticCapture, REAR_FOCAL, TOP_FOCAL
from f407sim import STATE_DISARMED, POD_MM_PER_COUNT, build_frame
from firmware import Firmware407
from handling import LOOK_QR
from match_vision import VisionNode
from match_world import World
from match_clock import MatchClock, timer_text
from session_log import Recorder, arrivals, check_record, pairs, PairIndex
from sim_main import make_sim, NAV_BIN
from transport import PtyLink


class NativeTests(contract.SimTests):
    """两套端点复用所有可观察的协议断言。C 解析器和真实计数器另测。"""
    endpoint = Firmware407

    def test_stream_recovers_from_noise_and_split_frames(self):
        s = self.sim
        bad = bytearray(contract.control(1))
        bad[-1] ^= 1
        s.feed(b"x"*4096 + b"\xaa", 0.)
        s.feed(b"\x55\x10\x41" + bad + contract.control(3)[:3], .001)
        s.feed(contract.control(3)[3:], .002)
        self.assertEqual((s.state, s.bad_frame_count), (STATE_DISARMED, 2))
        s.feed(contract.control(1)[:6], .003)
        s.tick(.008, .005)
        self.assertEqual(s.bad_frame_count, 3)
        s.feed(contract.control(1)[6:], .009)
        self.assertEqual(s.state, STATE_DISARMED)

    def test_counter_and_clock_wrap(self):
        s = self.sim
        # TIM3 的相邻计数差小于半量程。跨过 16 位零点后反向回退。
        for i, count in enumerate((22000, 44000, 65535, 65539, 65520)):
            s.pod_disp = [count*POD_MM_PER_COUNT, -count*POD_MM_PER_COUNT]
            stamp = 2**32-10000+i*5000
            enc = s.tick(stamp/1e6, 0)[0]
            self.assertEqual(struct.unpack_from("<Iii", enc, 6),
                             (stamp & 0xffffffff, count, -count))

    def test_display_isolated_instances_and_slip(self):
        code = "234+312+423+213"
        self.sim.feed(build_frame(0x15, 65535, struct.pack("<16sHH", code.encode(), 8, 5)), 0.)
        self.assertEqual(self.sim.display, [code, 8, 5])
        other = Firmware407()
        self.assertIsNone(other.display)
        self.assertEqual(other.state, STATE_DISARMED)
        self.arm()
        self.sim.slip = 1.
        self.drive([1000]*4)
        self.assertEqual(self.sim.pod_disp, [0., 0.])
        self.assertEqual(self.sim.snapshot()["wheel_deg"], [112.5]*4)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"session"
        self.args = SimpleNamespace(source=self.path, viewer_port=0, top_focal=None, pair_us=None,
                                    pod_yaw_mm=None,
                                    record_dir=None, serial=None, camera_config=None)

    def replay(self):
        with ExitStack() as stack:
            monitor = devices.Monitor(self.args, stack)
            return dict(**devices.replay(self.args, monitor), **monitor.report())

    def test_no_motion_before_stow_feedback(self):
        s = Firmware407(boot_id=41)
        with closing(PtyLink()) as link, subprocess.Popen(
                [NAV_BIN, str(link.master), "--stream", "0.15,2.25,-1.623"],
                pass_fds=(link.master,), stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=subprocess.PIPE) as nav:
            start = last = time.monotonic()
            armed, moved, released = None, False, False
            try:
                while time.monotonic()-start < 5.:
                    now = time.monotonic()
                    link.send(b"".join(s.tick(now, now-last)))
                    last = now
                    s.feed(link.recv(), now)
                    if s.state == contract.STATE_ARMED and armed is None:
                        armed = now
                    if any(s.targets):
                        moved = True
                        break
                    if armed and now-armed > .25 and not released:
                        nav.stdin.write(b"depart\n")
                        nav.stdin.flush()
                        released = True
                    time.sleep(.001)
            finally:
                nav.terminate()
            self.assertTrue(released, "未收到收车到位就开始驱动底盘")
            self.assertTrue(moved, "收车完成后仍未起步")

    def test_pose_audit_wrap_gap_and_peak(self):
        audit = devices.PoseAudit([(2**32-2500, 1.1, 1.2, np.pi/2),
                                   (2500, 1.3, 1.2, np.pi/2),
                                   (42500, 1.2, 1.2, np.pi/2)])
        for delta, x in ((0, 0.), (1000, 0.), (7000, 0.), (50000, 0.)):
            audit.add((2**32+delta)/1e6, dict(pose=[x, 0., 360.], elapsed_s=delta/1000.))
        self.assertEqual(audit.report(), dict(samples=2, skipped=2, peak_mm=40., rms_mm=28.284,
                                              at_s=1., peak_yaw_deg=0.))

    def test_pure_turn_odometry_uses_recorded_pod_geometry(self):
        # 独立合成 90° 转动。若没有补偿，横向测量轮会让估计中心偏出约 49 mm。
        frames = []
        for i in range(201):
            stamp = 5000*i
            count = [round(a*1024/29*i/200) for a in (4.208064, 34.591477)]
            enc = struct.pack("<IiiIIHH", stamp, *count, 0, 0, i, 0)
            imu = struct.pack("<I7hH", stamp, 0, 0, 8192, 0, 0, 5895, 0, i)
            frames.extend((build_frame(contract.TYPE_ENCODER, i, enc),
                           build_frame(contract.TYPE_IMU, i, imu)))
        with closing(Recorder(self.path, {"backend": "sim", "pod_yaw_mm": G.POD_YAW_MM})) as log:
            log.wire(0., b"".join(frames))
            log.complete = True
        report = self.replay()["odom"]
        self.assertEqual(report["pairs"], 201)
        x, y, heading = report["center"]
        self.assertAlmostEqual(heading, np.pi/2, delta=.00001)
        self.assertLess(np.hypot(x, y), .0001)
        self.args.pod_yaw_mm = (0., 0.)
        old = self.replay()["odom"]
        self.assertGreater(np.hypot(*old["center"][:2]), .045)
        with self.assertRaises(ValueError):
            G.pod_option([0, float("nan")])

    def test_passive_capture_skew_wrap_and_no_downlink(self):
        s = Firmware407()
        s.imu_offset_us = -700
        s.tick(0., 0.)
        raw = b"".join(b"".join(s.tick((2**32 + dt)/1e6, 0)) for dt in (-5000, 0, 5000))
        with closing(Recorder(self.path, {"backend": "bench", "pair_us": 700})) as log:
            with closing(PtyLink()) as link:
                with devices.passive_wire(Path(link.path), log):
                    self.assertEqual(link.send(raw), raw)
                    time.sleep(.1)
                    self.assertEqual(link.recv(), b"")
            log.complete = True
        self.assertEqual((self.path/"wire.bin").read_bytes(), raw)
        report = self.replay()
        self.assertEqual(report["arrival"]["bytes"], len(raw))
        self.assertEqual(report["odom"]["pairs"], 3)
        self.assertEqual(report["odom"]["max_skew_us"], 700)
        self.args.pair_us = 699
        with self.assertRaisesRegex(ValueError, "配对"):
            self.replay()
        self.args.pair_us = 700
        (self.path/"wire.bin").write_bytes(raw[:-1]+bytes([raw[-1]^1]))
        with self.assertRaisesRegex(ValueError, "上行帧"):
            self.replay()

    def test_separate_layout_and_scene_replay(self):
        code = "234+312+423+213"
        sim = make_sim(None)
        sim.pose = [0., .905, 0.]
        world = World(sim, task=code, order="231+312")
        self.assertEqual([b.color for b in world.raw.values()], [3, 4, 2])
        self.assertEqual(world.raw[2].slot, 0)
        with self.assertRaises(ValueError):
            World(sim, order="111+123")
        sim.mechanism.command(tray_deg=LOOK_QR)
        sim.mechanism.tick(3.)
        scene = sim.snapshot()
        scene.update(blocks=world.blocks(0.), task_code=code, station="raw", stage="远程读码")
        top = SyntheticCapture("top", code, TOP_FOCAL)
        rear = SyntheticCapture("rear", code, REAR_FOCAL)
        top.snap = rear.snap = scene
        with ExitStack() as stack:
            monitor = devices.Monitor(self.args, stack)
            log = stack.enter_context(closing(Recorder(self.path, {"backend": "sim"})))
            for i, mode in enumerate(["qr", "", "qr", "", "qr"]):
                top.read()
                rear.read()
                log.pair(i*.05, mode, "raw", top.jpeg, rear.jpeg, scene=scene)
                result = monitor.process(i*.05, dict(mode=mode, station="raw"), top.jpeg, rear.jpeg)
                if result:
                    log.observation(result)
            log.complete = True
        report = self.replay()
        self.assertEqual((report["vision_checked"], report["qr"]), (3, [code]))
        self.assertEqual(next(pairs(self.path))[1]["scene"], json.loads(json.dumps(scene)))
        index = PairIndex(self.path)
        self.assertEqual((index.at(-1), index.at(.11), index.at(1.)), (0, 2, 4))
        self.assertEqual(index.frame(4)[2:], (top.jpeg, rear.jpeg))
        self.assertEqual(index.frame(1)[1]["mode"], "")
        self.assertEqual(index.chapters["远程读码"], 0)
        with self.assertRaises(FileExistsError):
            Recorder(self.path, {})
        truth = self.path/"vision.jsonl"
        truth.write_bytes(truth.read_bytes().replace(code.encode(), G.TASK.encode()))
        with self.assertRaisesRegex(RuntimeError, "视觉第 3 帧分歧"):
            self.replay()
        truth.write_bytes(b"")
        with self.assertRaisesRegex(ValueError, "长度"):
            check_record(self.path)

    def test_gripper_preview_continues_during_slow_detection(self):
        args = SimpleNamespace(task_code=G.TASK, top_focal=TOP_FOCAL, rear_focal=REAR_FOCAL,
                               viewer_port=1, capture_dir=None, seed=1, recorder=None, camera_drop=0.)
        sent = []
        vision = VisionNode(args, None, None, sent.append)
        # 模拟一次耗时很长的检测。采集按独立节拍完成，检测积压不能导致预览冻结。
        blocked = vision.detecting = Future()
        arm = SimpleNamespace(step=SimpleNamespace(watch="qr"), started=0.)
        sim = make_sim(None)
        sim.pose = [.88, .92, 0.]

        def snapshot(t):
            sim.pose[0] = .88-t*.15
            return dict(sim.snapshot(), station="moving", blocks=[])

        def submit(fn, *values):
            self.assertEqual(fn, vision.capture)
            result = Future()
            result.set_result(fn(*values))
            return result

        worker = SimpleNamespace(submit=submit)
        for i in range(9):
            vision.tick(worker, i*.06, arm, "moving", snapshot)
        self.assertIs(vision.detecting, blocked)
        self.assertEqual(len(sent), 7)
        images = [cv2.imdecode(np.frombuffer(data[1:], np.uint8), 1) for data in sent]
        for start in (0, 234):
            self.assertEqual(len({im[start:start+234].tobytes() for im in images}), len(sent))

    def test_grasp_votes_agree_before_transfer(self):
        args = SimpleNamespace(task_code=G.TASK, top_focal=TOP_FOCAL, rear_focal=REAR_FOCAL,
                               viewer_port=0, capture_dir=None, seed=1, recorder=None)
        sent = []
        vision = VisionNode(args, SimpleNamespace(sendall=sent.append), None, None)
        vision.vision.grip_color = 5

        def frame(stamp, value):
            result = SimpleNamespace(mode="verify", measure=value, stamp=stamp,
                                     lines=[f"grasp_ok {stamp} {int(value)} 0.9"])
            return vision.deliver(result, "raw")

        for i, value in enumerate([True, True, False, False, False, False, False]):
            self.assertIsNone(frame(i*.1, value))
        self.assertIsNone(frame(6*.1, False))  # 同一帧重送不能凑够 6 票
        self.assertIsNone(frame(.1, True))      # 迟到的反向帧不覆盖当前结论
        self.assertIs(frame(.7, False), False)
        self.assertEqual(vision.missed_color, 5)
        self.assertEqual(len(sent), 4)
        self.assertTrue(all(b" 0 0.9" in line for line in sent))
        with self.assertRaisesRegex(RuntimeError, "停止后盘交接"):
            frame(.8, True)
        vision.lift.reset()
        sent.clear()
        for stamp in (1., 1.1, 1.6, 1.7):
            self.assertIsNone(frame(stamp, True))
        self.assertEqual(sent, [])  # 采集断流后重新积累
        self.assertIsNone(frame(1.8, True))
        self.assertEqual(len(sent), 1)
        with self.assertRaisesRegex(RuntimeError, "停止后盘交接"):
            frame(2.2, True)

    def test_competition_time_does_not_follow_preview_or_axis_speed(self):
        clock = MatchClock()
        scene = make_sim(None).snapshot()
        scene.update(station="raw", stage="")
        for t in (0., 15., 22.9):
            clock.update(t, scene)
        self.assertFalse(clock.motion_warnings)
        clock.update(23., scene)
        self.assertEqual(clock.motion_warnings[0]["threshold_s"], 23.)
        scene.update(station="rough", stage="等待放置")
        scene["joints"]["jaw_deg"]["position"] = 3.
        clock.update(24., scene)
        clock.update(39., scene)
        self.assertEqual(clock.motion_warnings[-1]["threshold_s"], 15.)
        scene["station"] = "home"
        clock.update(182., scene)
        result = clock.report()
        self.assertEqual(result["at_limit"]["station"], "rough")
        self.assertEqual(result["station_s"]["rough"], 158.)
        self.assertEqual(result["overrun_s"], 2.)
        self.assertIn("超时", timer_text(182.))

    def test_viewer_eof_flushes_incomplete_recording(self):
        with subprocess.Popen([sys.executable, SIM/"match_main.py", "--watch-viewer",
                               "--record-dir", self.path, "--seconds", "20"],
                              stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                              stderr=subprocess.PIPE) as proc:
            try:
                camera = self.path/"cameras.bin"
                until = time.monotonic()+12.
                while (not camera.exists() or camera.stat().st_size < 900000):
                    if proc.poll() is not None or time.monotonic() > until:
                        self.fail("未采集到双摄样本")
                    time.sleep(.05)
                proc.stdin.close()
                self.assertNotEqual(proc.wait(timeout=6.), 0)
                self.assertIn("保留中断录像", proc.stderr.read().decode())
            finally:
                if proc.poll() is None:
                    proc.terminate()
        record = PairIndex(self.path)
        self.assertFalse(record.complete)
        self.assertGreater(len(record.stamps), 0)
        self.assertGreater(arrivals(self.path)["chunks"], 0)

    def test_truncated_pair_and_no_real_devices(self):
        self.path.mkdir()
        (self.path/"cameras.bin").write_bytes(b"partial")
        with self.assertRaisesRegex(ValueError, "截断"):
            list(pairs(self.path))
        self.args.serial = self.path/"not-a-device"
        with self.assertRaisesRegex(ValueError, "回放"):
            self.replay()
        with patch.object(devices.camera, "load_cameras", return_value={}), \
                patch.object(devices.camera, "resolve", side_effect=[(0, {}), ("/dev/video0", {})]), \
                patch.object(devices.camera, "open_cap") as cap:
            with self.assertRaisesRegex(ValueError, "同一设备"):
                devices.open_cameras(None, None)
            cap.assert_not_called()

    def test_decision_divergence(self):
        self.path.mkdir()
        (self.path/"params.json").write_text("{}")
        trace = self.path/"decision.jsonl"
        trace.write_text(json.dumps([{"now": 1.}, []])+"\n")
        self.assertEqual(devices.replay_decision(self.path)["commands"], 0)
        trace.write_text(json.dumps([{"now": 1.}, ["pick 1.000 1"]])+"\n")
        with self.assertRaisesRegex(RuntimeError, "决策第 1 拍分歧"):
            devices.replay_decision(self.path)


if __name__ == "__main__":
    unittest.main(verbosity=2)
