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
from relative_motion import CameraPlane, Motion, RelativeMotion, normalize_plate
from raw_alignment import NearAlignment, reach_margin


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
