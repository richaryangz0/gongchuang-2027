#!/usr/bin/env python3
"""原料对中的可观测性、移车和换色回归，只使用虚拟 407。"""
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from raw_alignment_bench import run, sweep, ZERO, PickMachine
from relative_motion import CameraPlane, Motion, NearCalibration, RelativeMotion, normalize_plate
from raw_alignment import NearAlignment, reach_margin
from near_servo import NearServo
from workcell import Observation


class AlignmentTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)

    def test_rotate_translate_and_timestamp(self):
        tracker = RelativeMotion()
        def observe(t, center=(5., 3.), pose=None, color=1, delay=0.):
            return tracker.update(t, color, center, pose or CameraPlane(t, 0., 0., 0.), t+delay)

        self.assertEqual(observe(0.).state, "unknown")
        # 同一世界点 (5, -3)，相机转 90° 且右移 2 mm。
        p = CameraPlane(.05, 2., 0., math.pi/2.)
        self.assertAlmostEqual(observe(.05, (-3., 3.), p).speed, 0.)
        self.assertEqual(observe(.1).state, "still")
        for row in (observe(.1), observe(.15), observe(.2, color=2),
                    observe(.25, delay=.101), observe(.3, pose=p),
                    observe(.35, center=None), observe(.4), observe(.6)):
            self.assertEqual(row.state, "unknown")
        self.assertEqual(observe(.65, (6.2, 3.)).state, "unknown")
        self.assertEqual(observe(.7, (25., 3.)).state, "unknown")

    def test_measured_high_camera(self):
        cfg = NearCalibration(188., 90., 3., 4.)
        obs = Observation(0., "centering", [], color=1, center_mm=(0., 0.), block_conf=1.)
        self.assertEqual(cfg.error(obs), (-3., 4.))
        obs.center_mm = (15., 0.)
        right, down = cfg.error(obs)
        self.assertAlmostEqual(right, -3.)
        self.assertLess(down, -5.)  # 图像右侧在车前
        lines = []
        servo = NearServo(lines.append, 0., 900., cfg)
        for i in range(31):
            t = .005*i
            servo.pose(t, 1.2, 2.105, math.pi/2)
            if i and i % 10 == 0:
                obs.stamp = t
                servo.tick(t+.01, obs)
        self.assertAlmostEqual(float(lines[0].split()[1]), .2)
        self.assertEqual(lines[-1].split()[0], "grasp")
        _, x, y, depth, du, dv, _ = map(float, lines[-1].split()[1:])
        self.assertEqual((x, depth, du), (-3., 128., 15.))
        # fmt_grasp 在线上以 0.01 mm 和 0.01 px 为单位取舍。
        self.assertEqual((y, dv), (round(down, 2), round(-down/.2, 2)))

    def test_bad_camera_config_never_starts(self):
        lines = []
        data = vars(NearCalibration())
        for bad in ({}, {**data, "focal": 800}, {**data, "lens_to_plate_mm": 60.},
                    {**data, "grip_right_mm": math.nan}, {**data, "image_right_ccw_deg": True}):
            with self.assertRaises(ValueError):
                NearCalibration.from_dict(bad)
        for bad in (0., math.nan, 10000.):
            with self.assertRaises(ValueError):
                NearServo(lines.append, 0., bad)
        self.assertFalse(lines)

    def test_block_velocity_independent_of_camera(self):
        # 采样 20 Hz，mm/s。相机与物块等速时图像静止，物块实际仍在动。
        for camera_v, block_v, expected in ((70., 70., "moving"), (40., -72., "moving"),
                                            (50., 0., "still"), (0., 0., "still"),
                                            (50., 24., "unknown")):
            tracker = RelativeMotion()
            for t in (0., .05, .10):
                frame = CameraPlane(t, camera_v*t, 0., 0.)
                result = tracker.update(t, 1, ((block_v-camera_v)*t, 0.), frame, t+.01)
            self.assertEqual(result.state, expected)
            self.assertAlmostEqual(result.speed, abs(block_v))
            self.assertAlmostEqual(result.vx, block_v)

    def test_exposure_time_and_interlocks(self):
        sent = []
        servo = NearServo(sent.append, 0., 640.)

        def frame(t, x, confidence=1., age=.01):
            obs = Observation(t, "centering", [], color=1, center_mm=(x, 0.), block_conf=confidence)
            servo.tick(t+age, obs)

        for i in range(81):
            t = i*.005
            servo.pose(t, 1.2-.02*t, 2.105, math.pi/2)
            if i in (10, 20, 30):
                frame(t-.0025, 15.-20.*(t-.0025))
        self.assertTrue(sent[-1].startswith("grasp "))
        self.assertAlmostEqual(servo.camera(.25).x_mm, -1195.)
        frame(.25, 20.)
        self.assertEqual(sent[-1], "near_stop")
        frame(.30, 0., .49)
        frame(.35, 0., age=.101)
        self.assertFalse(servo.finishing)
        self.assertEqual(servo.requests, 1)
        with self.assertRaises(RuntimeError):
            servo.tick(14., None)
        with self.assertRaises(RuntimeError):
            servo.report(14.)

    def test_passing_through_center_must_stop_first(self):
        sent = []
        servo = NearServo(sent.append, 0., 850.)
        for i in range(161):
            t = i*.005
            # 两者同速 8 mm/s，低于盘动判据，图像始终在中心。
            servo.pose(t, 1.2-.008*min(t, .45), 2.105, math.pi/2)
            if i % 10 == 0:
                servo.tick(t+.01, Observation(t, "centering", [], color=1,
                                             center_mm=(0., 0.), block_conf=1.))
                if t < .55:
                    self.assertFalse(servo.finishing)
        self.assertTrue(servo.finishing)
        self.assertEqual(sent[-1], "near_end")

    def test_mid_window_wobble_and_gap_prevent_lock(self):
        for gap in (False, True):
            servo = NearServo(lambda _: None, 0., 850.)
            for i in range(141):
                t = i*.005
                if gap and 1 < i % 10 < 9:
                    continue
                # 每次曝光光轴都回到同一点，帧间移开 1 mm 或缺少采样。
                servo.pose(t, 1.2+(.001 if not gap and i % 10 == 5 else 0.), 2.105, math.pi/2)
                if i % 10 == 0:
                    servo.tick(t+.01, Observation(t, "centering", [], color=1,
                                                 center_mm=(0., 0.), block_conf=1.))
            self.assertFalse(servo.finishing)
            self.assertEqual(servo.align.centered, 0)

    def test_missing_pose_no_lock(self):
        sent = []
        servo = NearServo(sent.append, 0., 640.)
        for i in range(8):
            t = .1*i
            servo.pose(t, 1.2, 2.105, math.pi/2)
            servo.tick(t+.01, Observation(t, "centering", [], color=1, center_mm=(0., 0.), block_conf=1.))
        self.assertFalse(servo.finishing)
        self.assertTrue(all(line == "near_stop" for line in sent[1:]))
        self.assertEqual(servo.unknown, 8)

    def test_no_chase_or_guess_across_occlusion(self):
        a = NearAlignment()
        still, move = Motion("still", 0.), Motion("moving", 78., 78.)
        self.assertEqual(a.update(still, 1, (5., 0.), 0.), (5., 0.))
        for t in (.05, .1):
            self.assertIsNone(a.update(move, 1, (8., 0.), t))
        self.assertIsNone(a.update(still, 1, (6., 0.), .2))
        self.assertIsNone(a.update(Motion(), 0, None, .25))
        for t in (9., 9.05):
            self.assertIsNone(a.update(move, 5, (4., 0.), t))
        for t in (9.1, 9.15, 9.2):
            a.update(still, 5, (0., 0.), t)
        self.assertTrue(a.locked)
        pick = PickMachine([1, 5, 6])
        self.assertFalse(a.seed_pick(pick))
        self.assertEqual(pick.seen, [5])
        self.assertEqual(pick.remaining, [1, 5, 6])
        self.assertIsNone(pick.direction)

    def test_direction_conflict_freezes(self):
        a = NearAlignment()
        for i, v in enumerate((70., 70., -70., -70.)):
            self.assertIsNone(a.update(Motion("moving", 70., v), 5, (5., 0.), .05*i))
        self.assertTrue(a.conflict)
        self.assertIsNone(a.update(Motion("still", 0.), 6, (5., 0.), .3))

    def test_plate_requires_reference(self):
        for image in (np.full((90, 160, 3), 60, np.uint8),
                      np.full((90, 160, 3), (10, 20, 210), np.uint8)):
            self.assertIsNone(normalize_plate(image))
        image = np.full((90, 160, 3), 150, np.uint8)
        self.assertTrue(np.all(normalize_plate(image) >= 239))

    def test_all_three_planar_limits(self):
        self.assertAlmostEqual(reach_margin(0., 0.)[0], 5.846, places=3)
        self.assertGreater(min(reach_margin(2., 1.)), 0.)
        self.assertLess(reach_margin(3., 1.)[0], 0.)
        self.assertLess(reach_margin(2., 1.5)[0], 0.)
        self.assertLess(reach_margin(0., 5.)[0], 0.)
        for invalid in (-1., math.inf, math.nan):
            with self.assertRaises(ValueError):
                reach_margin(invalid, 1.)
            with self.assertRaises(ValueError):
                reach_margin(1., invalid)

    def test_moving_camera_with_and_without_turn(self):
        for cw in (True, False):
            rest = sweep(False, cw)
            self.assertTrue(all(r["state"] == "still" for r in rest[2:]))
            rows = sweep(True, cw)
            self.assertTrue(any(r["old_still"] for r in rows))
            for row in rows[1:]:
                self.assertEqual(row["state"], "moving")
                self.assertAlmostEqual(row["speed"], 100.*math.tau/8., delta=3.)
                self.assertEqual(row["vx"] < 0., cw)

    def test_stationary_block_while_car_moves(self):
        r = run(35., 10.)
        self.assertTrue(r["locked"])
        self.assertEqual(r["seen"], [1])
        self.assertIsNone(r["predicted"])
        self.assertLess(r["residual_mm"], 2.5)
        self.assertTrue(any(row["old_turn"] for row in r["trace"]))
        self.assertFalse(any(row["moving"] == "moving" for row in r["trace"]))
        self.assertEqual(r["trace"][-1]["wheels"], ZERO)
        # 逻辑轮序 FL FR RL RR。先前后再左右，每拍都不能有对角轮抵消。
        active = [row["wheels"] for row in r["trace"] if row["wheels"] != ZERO]
        self.assertTrue(active)
        self.assertEqual(len(set(active[0])), 1)
        self.assertEqual(active[-1][0], -active[-1][1])
        for fl, fr, rl, rr in active:
            self.assertEqual((fl, fr), (rr, rl))
            self.assertEqual(abs(fl), abs(fr))

    def test_turn_during_alignment(self):
        for cw, color in ((True, 6), (False, 5)):
            sign = -1. if cw else 1.
            r = run(35.*sign, 10.*sign, cw, 3.6)
            self.assertTrue(r["locked"])
            self.assertEqual(r["direction"], "cw" if cw else "ccw")
            self.assertEqual(r["seen"], [1, color])
            self.assertEqual(r["predicted"], 2 if cw else 1)
            self.assertLess(r["residual_mm"], 2.5)
            rows = r["trace"]
            self.assertTrue(any(any(row["wheels"]) for row in rows if row["t"] <= .4))
            for row in rows:
                if .45 <= row["t"] < 3.2 or row["moving"] != "still":
                    self.assertEqual(row["wheels"], ZERO)
            self.assertTrue(any(any(row["wheels"]) and row["color"] == color
                                for row in rows if row["t"] >= 3.2))


if __name__ == "__main__":
    unittest.main(verbosity=2)
