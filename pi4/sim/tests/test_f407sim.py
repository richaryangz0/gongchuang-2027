#!/usr/bin/env python3
"""虚拟 v2 端点，使用同一人工单调时基，不依赖机器运行速度。"""
import binascii
import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from f407sim import (MAX_WHEEL_STEPS, SimF407, build_frame, crc16_ccitt_false,
                     TYPE_CONTROL, TYPE_SESSION_CMD, TYPE_STATUS, TYPE_ENCODER, TYPE_IMU,
                     STATE_READY, STATE_ARMED, STATE_DISARMED, STATE_FAULT)


def control(op, token=0, reserved=0):
    return build_frame(TYPE_CONTROL, 1, struct.pack("<BBHI", op, 2, reserved, token))


def command(token, seq, wheels=(0, 0, 0, 0), mode=1, flags=0, servo=0):
    payload = struct.pack("<IBB4h3H", token, mode, flags, *wheels, 0, 0, servo)
    return build_frame(TYPE_SESSION_CMD, seq, payload)


class SimTests(unittest.TestCase):
    endpoint = SimF407

    def setUp(self):
        self.sim = self.endpoint(boot_id=12345)
        self.sim.tick(0, 0)
        self.sim.feed(control(1), 0)
        self.token = self.sim.token
        self.assertNotEqual(self.token, 0)
        self.assertEqual(self.sim.state, STATE_READY)

    def arm(self, seq=0):
        self.sim.feed(command(self.token, seq) + control(2, self.token), 0)
        self.assertEqual(self.sim.state, STATE_ARMED)

    def test_axes_are_atomic_session_bound_and_separate_from_watchdog(self):
        s = self.sim
        goal = (-65000, 145000, 190000, 25000, -120000)

        def frame(i=1, token=self.token, positions=goal):
            return build_frame(0x16, 42, struct.pack("<II5i", token, i, *positions))

        before = s.mechanism.snapshot()
        s.feed(frame(), 0.)  # 未武装
        self.arm()
        s.feed(frame(token=self.token ^ 1) + frame(2) + build_frame(0x16, 1, bytes(27)), .01)
        for i, invalid in enumerate((-135001, 145001, -1, 25001, 135001)):
            bad = list(goal)
            bad[i] = invalid
            s.feed(frame(positions=bad), .02)
        self.assertEqual(s.reject_count, 9)
        self.assertEqual(before, s.mechanism.snapshot())
        self.assertEqual(s.axis_id, 0)
        s.feed(frame() + frame(), .03)
        self.assertEqual(s.reject_count, 10)
        self.assertEqual(s.axis_id, 1)
        self.assertEqual(s.mechanism.axes["tray_deg"].target, -120.)
        frames = {f[2]: f for f in s.tick(.04, .01)}
        self.assertTrue(frames[TYPE_STATUS][6+18] & 8)
        b = frames[0x17]
        self.assertEqual(len(b), 46)
        self.assertEqual(crc16_ccitt_false(b[2:-2]), int.from_bytes(b[-2:], "little"))
        header = struct.unpack_from("<III5i6B", b, 6)
        self.assertEqual(header[:3], (self.token, 1, 40000))
        self.assertEqual(header[3:8], (-750, 145000, 4271, 450, -900))
        self.assertEqual(header[8:], (31, 31, 2, 0, 2, 0))
        s.feed(frame(2), .19)
        s.tick(.20, .16)
        self.assertEqual((s.axis_id, s.state), (0, STATE_FAULT))
        self.assertTrue(s.mechanism.settled())
        self.assertEqual(s.mechanism.axes["tray_deg"].position, -.9)
        self.assertNotIn(0x17, [f[2] for f in s.tick(.22, .02)])

    def test_axes_do_not_replay_across_sessions(self):
        s = self.sim
        self.arm()
        def frame(token):
            return build_frame(0x16, 0, struct.pack("<II5i", token, 1, 135000, 0, 0, 0, 135000))
        s.feed(frame(self.token), .01)
        s.tick(.02, .01)
        s.feed(control(3) + control(1), .03)
        self.assertTrue(s.mechanism.settled())
        self.assertNotEqual(s.token, self.token)
        s.feed(command(s.token, 0) + control(2, s.token) + frame(self.token), .04)
        self.assertEqual((s.reject_count, s.axis_id), (1, 0))
        s.feed(frame(s.token), .05)
        self.assertEqual(s.axis_id, 1)
        self.assertFalse(s.mechanism.settled())

    def test_new_session_can_reuse_first_id_in_one_batch(self):
        self.arm()
        s = self.sim
        def target(token, angle):
            return build_frame(0x16, 0, struct.pack("<II5i", token, 1, angle, 0, 0, 0, 0))
        s.feed(target(self.token, 135000), .01)
        s.tick(.02, .01)
        token = ((self.token + 0x9e3779b9) & 0xffffffff) or 1
        s.feed(control(3) + control(1) + command(token, 0) + control(2, token)
               + target(token, -135000), .03)
        self.assertEqual((s.reject_count, s.token, s.axis_id), (0, token, 1))
        self.assertEqual(s.mechanism.axes["gimbal_deg"].target, -135.)

    def test_zero_and_arm_window(self):
        s = self.sim
        s.feed(control(2, self.token), 0)
        s.feed(command(self.token, 1, [1]*4), 0)
        self.assertEqual(s.reject_count, 2)
        s.feed(command(self.token, 2), 0)
        s.feed(control(2, self.token), .100001)
        self.assertEqual(s.state, STATE_READY)
        s.feed(command(self.token, 3), .2)
        s.feed(control(2, self.token), .3)
        self.assertEqual(s.state, STATE_ARMED)

    def test_disarm_restart_and_legacy_stop(self):
        self.arm()
        s = self.sim
        s.feed(command(self.token, 1, [1]*4), 0)
        s.feed(control(1), .01)
        self.assertEqual(s.targets, [0]*4)
        self.assertNotEqual(self.token, s.token)
        self.assertIsNone(s.last_session_seq)
        s.feed(command(self.token, 1, mode=0), .02)  # 旧 token 也能撤销
        self.assertEqual((s.state, s.token), (STATE_DISARMED, 0))
        s.feed(control(1) + build_frame(1, 0, bytes(16)), .03)
        self.assertEqual(s.state, STATE_DISARMED)

    def test_seq_wrap_reject_duplicates_and_expire(self):
        self.arm(65535)
        s = self.sim
        s.feed(command(self.token, 0, [4000]*4), 0)
        self.assertEqual(s.targets, [4000]*4)
        for seq in (0, 65535, 32768):
            s.feed(command(self.token, seq), .19)
        s.feed(command(self.token ^ 1, 1), .199999)
        self.assertEqual(s.reject_count, 4)
        self.assertEqual(s.state, STATE_ARMED)
        s.feed(command(self.token, 1), .2)  # 收包前已超时
        self.assertEqual((s.state, s.faults, s.token), (STATE_FAULT, 1, 0))
        self.assertEqual(s.targets, [0]*4)
        s.feed(control(1) + control(3), .21)
        self.assertEqual(s.state, STATE_FAULT)
        s.feed(control(4), .22)
        self.assertEqual(s.state, STATE_DISARMED)

    def test_wheel_envelope_bounds(self):
        """包络边界：等于上限合法，超过 1 步整帧拒绝（PR #104 审查补充）。"""
        self.arm()
        s = self.sim
        s.feed(command(self.token, 1, [MAX_WHEEL_STEPS]*4), 0)
        self.assertEqual(s.targets, [MAX_WHEEL_STEPS]*4)
        before = s.reject_count
        s.feed(command(self.token, 2, [MAX_WHEEL_STEPS + 1]*4), .01)
        self.assertEqual(s.reject_count, before + 1)
        self.assertEqual(s.targets, [MAX_WHEEL_STEPS]*4)  # 拒绝后保留上一组合法目标

    def test_invalid_fields_do_not_feed_watchdog(self):
        self.arm()
        s = self.sim
        s.feed(control(3, reserved=1) + command(self.token, 1, flags=1) +
               command(self.token, 1, servo=1, mode=0) +
               # 越界按包络定义取，不写死数字（2026-12-20 包络 4000 → 6400）
               command(self.token, 1, [-(MAX_WHEEL_STEPS + 1)]*4) +
               build_frame(TYPE_SESSION_CMD, 1, bytes(19)), .19)
        self.assertEqual(s.reject_count, 5)
        s.tick(.2, .01)
        self.assertEqual(s.state, STATE_FAULT)

    def test_stream_recovers_from_noise_and_split_frames(self):
        s = self.sim
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29b1)
        with self.assertRaises(ValueError):
            build_frame(1, 2, bytes(65))
        s.feed(b"x"*4096 + b"\xaa", 0)
        self.assertEqual(s.rx_buf, b"\xaa")
        s.feed(b"\x55\x10\x41" + control(1)[:-1] + b"\x00" + control(3)[:3], .001)
        s.feed(control(3)[3:], .002)
        self.assertEqual(s.bad_frame_count, 2)
        self.assertEqual(s.state, STATE_DISARMED)
        s.feed(control(1)[:6], .003)
        s.tick(.008, .005)
        self.assertEqual(s.bad_frame_count, 3)
        self.assertFalse(s.rx_buf)

    def test_telemetry_rates_layout_and_age(self):
        self.arm()
        frames = []
        for ms in range(2, 1001, 2):
            if ms % 10 == 0:
                self.sim.feed(command(self.token, ms//10), ms/1000)
            frames.extend(self.sim.tick(ms/1000, .002))
        sizes = {TYPE_STATUS: 40, TYPE_IMU: 20, TYPE_ENCODER: 24}
        for f in frames:
            self.assertEqual(f[:2], b"\xaa\x55")
            self.assertEqual(len(f), sizes[f[2]]+8)
            self.assertEqual(f[3], sizes[f[2]])
            self.assertEqual(binascii.crc_hqx(f[2:-2], 0xffff), int.from_bytes(f[-2:], "little"))
        for kind, n in ((TYPE_STATUS, 50), (TYPE_ENCODER, 200), (TYPE_IMU, 200)):
            self.assertEqual(sum(f[2] == kind for f in frames), n)
        last = frames[-1][6:-2]
        self.assertEqual(struct.unpack_from("<BBHIIIHBB", last),
                         (2, STATE_ARMED, 0, self.token, 12345, 0, 100, 1 | 2 | 8, 0))
        self.assertEqual(struct.unpack_from("<4h", last, 32), (0,)*4)

    def drive(self, wheels, start=0):
        for i in range(1, 201):
            t = start + i*.005
            if i % 2:
                self.sim.feed(command(self.token, round(start*100) + (i+1)//2, wheels), t-.005)
            frames = self.sim.tick(t, .005)
        return {f[2]: f[6:-2] for f in frames}

    def test_straight_and_snapshot(self):
        self.arm()
        frames = self.drive([1000]*4)
        s = self.sim
        self.assertEqual(s.wheel_steps, [1000]*4)
        self.assertAlmostEqual(s.body_v[0], math.pi/40)
        self.assertAlmostEqual(s.pose[1], math.pi/40)
        self.assertEqual((s.pose[0], s.pose[2]), (0, 0))
        self.assertEqual(struct.unpack("<IiiIIHH", frames[TYPE_ENCODER]),
                         (1_000_000, 1766, 0, 0, 0, 199, 0))
        snap = s.snapshot()
        self.assertAlmostEqual(snap["pose"][1], 25*math.pi)
        self.assertEqual(snap["wheel_deg"], [112.5]*4)
        self.assertAlmostEqual(snap["pod_deg"][0], 4500/29)
        self.assertEqual(snap["pod_deg"][1], 0)

    def test_turn_then_strafe(self):
        self.arm()
        frames = self.drive([1000, -1000, 1000, -1000])
        s = self.sim
        self.assertEqual(s.pose[:2], [0, 0])
        self.assertAlmostEqual(s.body_v[2], 0.324866877646)
        self.assertAlmostEqual(s.pose[2], -0.324866877646)
        self.assertEqual(struct.unpack("<I7hH", frames[TYPE_IMU]),
                         (1_000_000, 0, 0, 8192, 0, 0, 1219, -3920, 199))
        self.assertEqual(struct.unpack_from("<ii", frames[TYPE_ENCODER], 4), (31, 253))
        for actual, arm in zip(s.snapshot()["pod_deg"], (4.208064, 34.591477)):
            self.assertAlmostEqual(actual, math.degrees(-s.pose[2])*arm/29.)
        frames = self.drive([1000, -1000, -1000, 1000], 1)
        self.assertAlmostEqual(s.pose[0], math.pi/40 * math.cos(s.pose[2]))
        self.assertAlmostEqual(s.pose[1], math.pi/40 * math.sin(s.pose[2]))
        self.assertEqual(struct.unpack_from("<ii", frames[TYPE_ENCODER], 4), (31, 2018))
        self.drive([1000]*4, 2)
        self.assertAlmostEqual(s.pose[0], math.pi/40 * (math.cos(s.pose[2])-math.sin(s.pose[2])))
        self.assertAlmostEqual(s.pose[1], math.pi/40 * (math.cos(s.pose[2])+math.sin(s.pose[2])))

    def test_turn_and_reverse_rolls_both_pods(self):
        self.arm()
        frames = self.drive([-1000, 1000, -1000, 1000])
        self.assertEqual(struct.unpack_from("<ii", frames[TYPE_ENCODER], 4), (-31, -253))
        frames = self.drive([1000, -1000, 1000, -1000], 1)
        self.assertEqual(struct.unpack_from("<ii", frames[TYPE_ENCODER], 4), (0, 0))
        for angle in self.sim.snapshot()["pod_deg"]:
            self.assertAlmostEqual(angle, 0.)

    def test_counter_and_clock_wrap(self):
        s = self.sim
        s.pod_disp = [n * 58 * math.pi / 4096 for n in (2**31, -2**31-1)]
        frames = s.tick((2**32 + 123) / 1e6, 0)
        self.assertEqual(struct.unpack_from("<Iii", frames[0], 6),
                         (123, -2**31, 2**31-1))


if __name__ == "__main__":
    unittest.main(verbosity=2)
