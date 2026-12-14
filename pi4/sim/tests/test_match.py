#!/usr/bin/env python3
"""无硬件的工位闭环回归。使用同一套正解、图像投影和 Pi 检测器。"""
import math
from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

SIM = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SIM), str(SIM.parent/"motion"), str(SIM.parent/"vision/detect")]
import geometry as G
from cameras import SyntheticCapture, REAR_FOCAL, TOP_FOCAL, plane_board
from course import route_data
from handling import Handling, LOOK_QR, OPEN, RAW, TRANSFER, TRAY_INDEX, above, inverse
from match_world import World, footprint_gap, grip_xyz, pocket_xyz, vehicle_point
from sim_main import make_sim
from workcell import WorkcellVision


class MatchTests(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        self.sim = make_sim(None)
        self.sim.pose = [0., .905, 0.]
        self.axes = self.sim.mechanism
        self.world = World(self.sim)
        self.world.arrive("raw", 0.)
        self.top = SyntheticCapture("top", G.TASK, TOP_FOCAL)
        self.rear = SyntheticCapture("rear", G.TASK, REAR_FOCAL)
        self.vision = WorkcellVision(self.top, self.rear, TOP_FOCAL, preview=True)

    def pose(self, stamp=0., **goals):
        self.axes.command(**goals)
        self.axes.tick(6.)
        self.world.tick(stamp)
        snap = self.sim.snapshot()
        snap.update(blocks=self.world.blocks(stamp))
        self.top.snap = self.rear.snap = snap
        return snap

    def test_remote_qr_requires_camera_and_votes(self):
        self.pose(tray_deg=TRAY_INDEX[0])
        for n in range(4):
            self.assertIsNone(self.vision.read("qr", "raw", n/10.).measure)
        self.pose(tray_deg=LOOK_QR)
        for n in range(2):
            self.assertIsNone(self.vision.read("qr", "raw", .5+n/10.).measure)
        qr = self.vision.read("qr", "raw", .7)
        self.assertEqual(qr.measure, G.TASK)
        u, v = self.rear.project(plane_board(80, 80)).mean(axis=0)
        self.assertAlmostEqual(u, 640., delta=3.)
        self.assertAlmostEqual(v, 360., delta=20.)
        self.assertEqual(cv2.imdecode(np.frombuffer(qr.preview, np.uint8), 1).shape, (468, 416, 3))
        self.assertLess(len(qr.preview), 65507)
        self.rear.texture[:] = 255
        self.vision.voter.reset()
        for n in range(5):
            self.assertIsNone(self.vision.read("qr", "raw", 1.+n/10.).measure)

    def test_cameras_move_independently_after_qr(self):
        def live(tray, jaw):
            self.pose(tray_deg=tray, jaw_deg=jaw, **above(RAW))
            obs = self.vision.read("", "raw")
            self.assertEqual(obs.lines, [])
            return np.vsplit(cv2.imdecode(np.frombuffer(obs.preview, np.uint8), 1), 2)

        a, b = live(LOOK_QR, OPEN)
        c, d = live(TRAY_INDEX[0], OPEN)
        self.assertGreater(cv2.absdiff(a, c).mean(), 5)
        self.assertLess(cv2.absdiff(b, d)[10:].mean(), .1)
        e, f = live(TRAY_INDEX[0], 12.)
        self.assertLess(cv2.absdiff(c, e)[:-10].mean(), .1)
        self.assertGreater(cv2.absdiff(d, f).mean(), 2)
        self.assertGreater(cv2.absdiff(e, f).mean(), 20)

    def test_no_qr_does_not_advance(self):
        arm = Handling(self.axes)
        arm.start(arm.prepare("raw"), 0.)
        arm.tick(.1)
        self.assertFalse(arm.step.watch)
        self.axes.tick(2.)
        arm.tick(2.)
        arm.tick(3.)
        self.assertEqual(arm.step.watch, "qr")
        with self.assertRaisesRegex(RuntimeError, "远程读码"):
            arm.tick(15.)

    def test_observed_lift_and_failed_grip(self):
        for miss in (False, True):
            with self.subTest(miss=miss):
                self.world = World(self.sim, fail_first=miss)
                self.world.arrive("raw", 0.)
                self.pose(jaw_deg=OPEN, **inverse(*RAW))
                for n in range(5):
                    base = self.vision.read("baseline", "raw", .05*n)
                self.assertTrue(base.measure)
                self.pose(.4, jaw_deg=0.)
                self.pose(.7, lift_mm=145.)
                for n in range(4):
                    obs = self.vision.read("verify", "raw", .7 + n*.1)
                self.assertEqual(bool(self.world.held), not miss)
                self.assertEqual(obs.measure, not miss)
                self.assertEqual(len(self.world.raw), 3 if miss else 2)

    def test_late_close_cannot_relearn_next_block_during_lift(self):
        # 复现第二块空抓后，下一块转进夹爪相机并长时间停留的情形。
        self.pose(3., jaw_deg=OPEN, **inverse(*RAW))
        for n in range(5):
            base = self.vision.read("baseline", "raw", 3.+n*.1)
        self.assertTrue(base.measure)
        self.pose(4.3, jaw_deg=0.)  # 停顿在 4 s 结束，合拢时物块已离开
        self.assertIsNone(self.world.held)
        for i in range(35):
            stamp = 4.7+i*.1
            self.pose(stamp, lift_mm=145.)
            obs = self.vision.read("verify", "raw", stamp)
            if i >= self.vision.grip.miss_tol:
                self.assertIs(obs.measure, False)
        self.assertNotEqual(obs.color, self.vision.grip_color)
        self.assertNotEqual(obs.color, 0)
        self.assertIsNone(self.vision.grip.baseline)
        # 下一次夹持仍可以重新建基线。
        self.pose(8., jaw_deg=OPEN, **inverse(*RAW))
        for i in range(5):
            base = self.vision.read("baseline", "raw", 8.+i*.1)
        self.assertTrue(base.measure)
        self.assertEqual(self.vision.grip_color, obs.color)

    def test_near_color_and_ring_from_pixels(self):
        self.pose(**above(RAW), jaw_deg=OPEN)
        for n in range(4):
            obs = self.vision.read("near", "raw", n/10.)
        self.assertEqual(obs.color, 1)
        self.assertLess(math.hypot(*obs.measure), 2.)
        self.top.snap["blocks"] = []
        self.assertIsNone(self.vision.read("near", "raw", .5).measure)
        self.sim.pose = [.004, -.85, math.pi]
        self.pose(**above((0., 275., -82.)))
        obs = self.vision.read("ring", "rough", .6)
        self.assertAlmostEqual(obs.measure[0], 4., delta=1.5)

    def test_same_handoff_for_all_rotated_pockets(self):
        self.sim.pose = [-.85, .004, math.pi/2]
        for i, angle in enumerate(TRAY_INDEX):
            snap = self.pose(**inverse(*TRANSFER), tray_deg=angle)
            point = vehicle_point(snap["pose"], TRANSFER)
            self.assertLess(math.dist(grip_xyz(snap), point), .02)
            self.assertLess(math.dist(pocket_xyz(snap["pose"], angle, i), point), .02)
            self.assertGreater(math.dist(pocket_xyz(snap["pose"], angle, (i+1)%3), point), 70.)

    def test_jaw_needs_spatial_contact(self):
        self.pose(**above(RAW), jaw_deg=OPEN)
        self.pose(jaw_deg=0.)
        self.assertIsNone(self.world.held)
        self.assertEqual(self.world.failed_attempts, 1)
        self.assertFalse(self.world.events)

    def test_route_and_collision_guard(self):
        for zone in (1, 2):
            _, route = route_data(zone, G.start_pose(zone))
            self.assertEqual(route["home", "raw"][-1][1], (0., 905., 0.))
            self.assertEqual(route["temp", "home"][0], ("translate", (0., 0., 0.)))
            self.assertEqual(route["temp", "raw"][0], ("translate", (0., 0., 0.)))
        self.assertGreater(footprint_gap((-850, 0, 90), (-1125, 0), (75, 290)), 0)
        with self.assertRaisesRegex(RuntimeError, "地标"):
            self.world.clearance((-925., 0., 135.))
        self.world.placed_xyz["test"] = (-850., 65., -82.)
        with self.assertRaisesRegex(RuntimeError, "物料"):
            self.world.clearance((-850., 0., 90.))


if __name__ == "__main__":
    unittest.main(verbosity=2)
