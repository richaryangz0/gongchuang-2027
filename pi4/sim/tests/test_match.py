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
from competition import Competition
from course import center, route_data
from handling import Handling, LOOK_QR, OPEN, RAW, TRANSFER, TRAY_INDEX, above, inverse, raw_target
from match_world import World, footprint_gap, grip_xyz, pocket_xyz, vehicle_point
from sim_main import make_sim, map_center
from workcell import WorkcellVision, StopEdge, Observation, WorkcellFeedback
from finger_contact import FingerGuard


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

    def test_pi_can_finish_without_reading_the_virtual_screen(self):
        nav, status = [], []
        pi = Competition(self.axes, 1, G.start_pose(1), G.START_GIMBAL_DEG, nav.append, status.append)
        with self.assertRaises(RuntimeError):
            pi.start()
        pi.on_nav("ready", 0.)
        pi.start()
        self.assertEqual(status[:2], ["motion_feedback 1", "indexed_pick 1"])
        pi.station = "raw"
        pi.preparing = True
        pi.on_cmd(f"show_stats 1 {G.TASK} 0 0", 1.)
        self.assertEqual(nav, [f"display {G.TASK} 0 0"])
        with self.assertRaises(RuntimeError):
            pi.on_cmd("pick_at 2 1 0 0", 1.1)
        pi.on_nav("display_sent", 1.1)
        self.assertFalse(pi.finished)
        pi.preparing = False
        pi.station = "home"
        pi.on_cmd(f"show_stats 2 {G.TASK} 6 6", 2.)
        self.assertFalse(pi.finished)
        self.assertNotIn("quit", nav)
        pi.on_nav("display_sent", 2.1)
        self.assertEqual(nav[-1], "quit")
        self.assertTrue(pi.finished)
        with self.assertRaises(RuntimeError):
            pi.on_nav("display_sent", 2.2)

    def test_pi_refuses_to_finish_on_silent_writer(self):
        pi = Competition(self.axes, 1, G.start_pose(1), 0., lambda _: None, lambda _: None)
        pi.on_nav("ready", 0.)
        pi.start()
        pi.on_cmd(f"show_stats 1 {G.TASK} 6 6", 1.)
        with self.assertRaisesRegex(RuntimeError, "DISPLAY"):
            pi.tick(2.1)
        self.assertFalse(pi.finished)

    def test_lost_target_and_empty_lift_keep_slot_free(self):
        for lost in (True, False):
            status = []
            pi = Competition(self.axes, 1, G.start_pose(1), 0., lambda _: None, status.append)
            pi.on_nav("ready", 0.)
            pi.start()
            pi.station = pi.arm.station = "raw"
            pi.on_cmd("pick_at 2.100 4 1 -1", 2.1)
            for i in range(1, 90):
                self.axes.tick(.2)
                if not pi.arm.step:
                    break
                watch = pi.arm.step.watch
                t = 2.1+i*.2
                measure = {"block:4": (0., 0., t, t-.1), "baseline:4": None if lost else 200.,
                           "verify": False}.get(watch)
                pi.tick(2.1+i*.2, measure)
            self.assertFalse(pi.arm.slots)
            self.assertEqual(status.count("verify_ready 2.100"), int(not lost))
            self.assertEqual(status[-1], "pick_done 2.100 0 1")
            self.assertEqual(pi.arm.failure, "夹持前丢失" if lost else "抬升判空")
            if not lost:
                # 验空后停在实际抓取点，远点不能作为近点上报。重试重新观察同一位置。
                self.assertEqual(WorkcellFeedback.mode(pi.arm, "raw"), "")
                for axis, value in above(raw_target(1)).items():
                    self.assertAlmostEqual(self.axes.axes[axis].position, value)
                self.assertEqual(self.axes.axes["jaw_deg"].position, OPEN)
                pi.on_cmd("pick_at 22.000 4 0 -1", 22.)
                self.assertEqual(pi.arm.position, 1)
                self.assertEqual(pi.arm.step.watch, "block:4")
                self.assertFalse(pi.arm.step.targets)
                pi.tick(22.1, (0., 0., 22.1, None))
                self.assertEqual(pi.arm.step.watch, "block:4")
                self.assertFalse(pi.arm.slots)

    def test_entering_at_probe_deadline_holds_high_for_a_fresh_stop(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4, 0, 1), 0.)
        self.axes.tick(4.)
        arm.tick(.1)
        arm.tick(1.)  # 第一处未找到，换位
        self.axes.tick(4.)
        arm.tick(2.)
        self.assertEqual(arm.position, 1)
        for t, dist in ((2.75, 20.), (2.83, 14.), (2.9, 8.)):
            arm.observe_target(t, 4, (dist, 0.))
            arm.tick(t)
        self.assertEqual(arm.step.watch, "block:4")
        self.assertEqual(arm.position, 1)
        self.assertEqual(self.axes.axes["lift_mm"].target, 145.)
        arm.tick(3.1, (1., 1., 3.1, 2.9))
        self.assertEqual(arm.step.name, "视觉对准")
        self.assertEqual(arm.position, 1)

    def test_absent_or_outgoing_target_cannot_extend_search(self):
        for color, pairs in ((4, [(1., 4.), (1.05, 10.)]), (3, [(1., 12.), (1.05, 4.)]),
                             (4, [(1., 12.), (1., 4.)])):
            arm = Handling(self.axes)
            arm.station = "raw"
            arm.start(arm.pick(4, 0, 1), 0.)
            self.axes.tick(4.)
            arm.tick(.25)
            for t, dist in pairs:
                arm.observe_target(t, color, (dist, 0.))
            arm.tick(1.11)
            self.assertEqual(arm.position, 1)
            self.assertEqual(arm.step.name, "接近抓取点")

    def test_new_batch_forgets_previous_long_stop(self):
        arm = Handling(self.axes)
        arm.pick_window(.1, .1, 0.)
        arm.pick_window(9.8, 9.8, 9.7)
        self.assertGreater(arm.dwell_s, 6.)
        arm.start(arm.prepare("raw"), 40.)
        self.assertEqual(arm.dwell_s, arm.config.stop_s)
        self.assertIsNone(arm.pick_window(42., 42., 40.))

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
                self.assertEqual(self.world.raw_grips, [] if miss else [
                    {"block": "1-1", "stop": 0, "phase_s": .4}])

    def test_recentered_far_grip_uses_same_color_and_baseline(self):
        # 夹爪偏 3 mm，合爪带回中心约 48 px，超过跟踪器日常的 40 px 窗口。
        x, y, z = raw_target(2)
        self.pose(jaw_deg=OPEN, **inverse(x+3., y, z))
        color = self.world.raw[1].color
        for n in range(5):
            base = self.vision.read(f"baseline:{color}", "raw", n*.05)
        self.assertTrue(base.measure)
        self.pose(.4, jaw_deg=0.)
        self.assertEqual(self.world.held.color, color)
        self.pose(.7, lift_mm=145.)
        for n in range(6):
            vote = self.vision.read("verify", "raw", .7+n*.1)
        self.assertTrue(vote.measure)
        self.assertEqual(self.vision.grip.baseline, base.measure)
        self.assertEqual(self.vision.grip.track_px, self.vision.track_px)

    def test_late_close_is_a_collision(self):
        self.pose(3., jaw_deg=OPEN, **inverse(*RAW))
        with self.assertRaisesRegex(RuntimeError, "夹指与物料 1-1 干涉"):
            self.pose(4.3, jaw_deg=0.)

    def test_turn_during_baseline_aborts_without_closing(self):
        for sign in (-1, 1):
            self.world.direction = sign
            vision = WorkcellVision(self.top, self.rear, TOP_FOCAL)
            self.pose(4., jaw_deg=OPEN, **inverse(*RAW))
            self.assertIsNone(vision.read("baseline:1", "raw", 4.).measure)
            # 盘以约 78.5 mm/s 起转，50 ms 后同色物块仍在画面内。
            self.top.snap["blocks"] = self.world.blocks(4.05)
            self.assertIs(vision.read("baseline:1", "raw", 4.05).measure, False)
            self.assertIsNone(vision.grip.baseline)

    def test_sweep_between_clear_endpoints_and_overhead_clearance(self):
        for sign in (-1, 1):
            guard = FingerGuard()
            def sample(y, z):
                guard.check((0., 0., z), 0., 0., [("1-2", (0., sign*y, 8.))])
            sample(-85., 62.)
            sample(85., 62.)
            sample(85., 8.)
            with self.assertRaisesRegex(RuntimeError, "1-2"):
                sample(-85., 8.)

    def test_stop_edge_needs_motion_then_stable_view(self):
        edge = StopEdge()
        def sample(t, x, color=1, stable=False):
            return edge.update(Observation(t, "near", [], (x, 0.) if stable else None,
                                           color=color, center_mm=(x, 0.)))
        self.assertIsNone(sample(0., 0., stable=True))
        self.assertIsNone(sample(.1, 8., 2))
        self.assertIsNone(sample(.5, 10.))
        self.assertIsNone(sample(.6, 2.))
        self.assertIsNone(sample(.6, 2., stable=True))
        self.assertEqual(sample(.72, 2., stable=True), .5)
        # 正常切换到抓前复查视角不应丢失本停起点，也不能跨视角计算速度。
        block = Observation(.8, "block:1", [], (30., 0.), color=1, center_mm=(30., 0.))
        self.assertEqual(edge.update(block), .5)
        # 近点已取走，空槽不能阻止同一停顿内复查另一处物料。
        for t in (4., 4.1):
            edge.update(Observation(t, "near", [], None))
        other = Observation(4.3, "block:2", [], (1., 0.), color=2, center_mm=(1., 0.))
        self.assertEqual(edge.update(other), .5)

    def test_short_window_stays_up_and_does_not_allocate_pocket(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4, 1, 1), 0.)
        self.axes.tick(5.)
        arm.tick(2.)
        self.assertEqual(arm.step.watch, "block:4")
        arm.tick(2.1, (0., 0., 2.1, 0.))
        self.assertEqual(arm.step.watch, "block:4")
        arm.tick(3., (0., 0., 3., 0.))
        self.assertEqual(arm.position, 2)
        self.assertEqual(self.axes.axes["lift_mm"].target, 145.)
        self.assertFalse(arm.slots)
        self.assertIsNone(arm.pick_window(3., 3., None))
        self.assertIsNone(arm.pick_window(3., 2., 2.))
        self.assertIsNone(arm.pick_window(3., 3., 4.))
        self.assertIsNone(arm.pick_window(34., 34., 0.))
        self.assertIsNone(arm.pick_window(3., 3., 2.9))  # 未满最短周期，不能重开窗口
        self.assertIsNotNone(Handling(self.axes).pick_window(3., 3., 2.9))

    def test_late_baseline_forces_open_retreat(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4, 0, 1), 0.)
        self.axes.tick(5.)
        arm.tick(1.)
        arm.tick(1.1, (0., 0., 1.1, .9))
        self.axes.tick(1.)
        arm.tick(1.2)
        self.assertEqual(arm.step.name, "下降抓取")
        self.axes.tick(3.)
        arm.tick(3.4)
        arm.tick(3.5, 225.)
        self.assertFalse(arm.accepted)
        self.assertEqual(arm.step.targets, {"lift_mm": 145., "jaw_deg": OPEN})

    def test_three_misses_do_not_force_a_full_revolution_at_near(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4, 2, 1), 0.)
        for i in range(1, 12):
            self.axes.tick(3.)
            arm.tick(float(i))
            if not arm.step:
                break
        self.assertFalse(arm.accepted)
        self.assertEqual(arm.searches, 2)
        self.assertEqual(arm.failure, "三处未定位")
        arm.start(arm.pick(4, 2, 1), 12.)
        self.axes.tick(3.)
        arm.tick(13.)
        self.assertEqual(arm.position, 2)
        self.assertEqual(arm.step.watch, "block:4")
        arm.tick(14.)
        self.assertEqual(arm.position, 0)
        self.assertEqual(arm.step.name, "接近抓取点")

    def test_retry_uses_remaining_time_and_fresh_observation(self):
        for direction in (-1, 1):
            for now, expected in ((.2, 0), (3., direction % 3)):
                arm = Handling(self.axes)
                arm.station = "raw"
                arm.last_stop = 0.
                arm.start(arm.pick(4, 0, direction), now)
                self.assertEqual(arm.position, expected)
                self.axes.tick(5.)
                arm.tick(now+.1)
                self.assertEqual(arm.step.name, "定位物块")
                self.assertEqual(self.axes.axes["lift_mm"].target, 145.)
                if now == 3.:
                    arm.tick(7., (0., 0., 7., 0.))  # 老停位不能周期外推
                    self.assertEqual(arm.step.name, "定位物块")
                    arm.tick(8., (0., 0., 8., 7.8))
                else:
                    arm.tick(.4, (0., 0., .4, 0.))
                self.assertEqual(arm.step.name, "视觉对准")

    def test_unknown_direction_returns_to_near_observation(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4), 0.)
        self.axes.tick(5.)
        arm.tick(.1)
        arm.tick(1., (0., 0., 1., None))
        self.assertFalse(arm.accepted)
        self.assertEqual(arm.searches, 0)
        self.assertEqual(arm.step.name, "回观察位")

    def test_stop_estimate_rejects_old_and_skipped_edges(self):
        arm = Handling(self.axes)
        self.assertAlmostEqual(arm.pick_window(.2, .2, 0.), 4.)
        self.assertIsNone(arm.pick_window(7., 7., 0.))
        self.assertIsNotNone(arm.pick_window(9., 9., 8.7))
        self.assertAlmostEqual(arm.dwell_s, 8.7-arm.config.turn_s-arm.config.drift_s)
        self.assertIsNone(arm.pick_window(9., 9., 0.))
        self.assertIsNone(arm.pick_window(10., 10., 9.8))
        self.assertEqual(arm.last_stop, 8.7)
        self.assertAlmostEqual(arm.pick_window(26.3, 26.3, 26.1), 30.1)
        self.assertEqual(arm.dwell_s, arm.config.stop_s)

    def test_second_raw_arrival_starts_with_configured_budget(self):
        arm = Handling(self.axes)
        # 走真实的两次进站顺序。第一批学习到约 6.92 s 的窗口。
        list(arm.prepare("raw"))
        arm.pick_window(.2, .2, 0.)
        edge = 7. + arm.config.turn_s
        arm.stop_end = arm.pick_window(edge+.2, edge+.2, edge)
        self.assertAlmostEqual(arm.dwell_s, 7. - arm.config.drift_s)
        self.assertIsNotNone(arm.stop_end)
        list(arm.prepare("rough"))
        list(arm.prepare("temp"))
        arm.retry_pose = (1, 2)
        arm.start(arm.prepare("raw"), 99.)
        self.assertEqual(arm.batch, 2)
        self.assertIsNone(arm.retry_pose)
        self.assertIsNone(arm.pick_window(99.2, 99.2, 98.9))
        self.assertIsNone(arm.last_stop)
        self.assertIsNone(arm.stop_end)
        self.assertIsNone(arm.pick_window(101.5, 101.5, 100.))
        self.assertEqual(arm.dwell_s, arm.config.stop_s)
        # 同一批重新观察到相邻停稳沿后仍能学习长停。
        self.assertIsNotNone(arm.pick_window(101.5+edge, 101.5+edge, 100.+edge))

    def test_reentry_without_prepare_needs_new_stop_evidence(self):
        for reason in ("lost", "change", "gap", "moving", "jump"):
            with self.subTest(reason=reason):
                edge = StopEdge()
                def sample(t, x, color=1, stable=False):
                    center = None if x is None else (x, 0.)
                    return edge.update(Observation(t, "near", [], center if stable else None,
                                                   color=color, center_mm=center))
                sample(0., 10.)
                sample(.1, 2.)
                self.assertEqual(sample(.2, 2., stable=True), 0.)
                if reason == "lost":
                    self.assertIsNone(sample(.25, None, 0))
                elif reason == "change":
                    self.assertIsNone(sample(.25, 2., 3))
                elif reason == "moving":
                    self.assertIsNone(sample(.25, 6.))
                elif reason == "jump":
                    self.assertIsNone(sample(.25, 22.))
                # 间断后只有静止画面，不能用旧起点放行，也不能重新开窗。
                again = .5 if reason == "gap" else .30
                self.assertIsNone(sample(again, 2., stable=True))
                sample(again+.1, 10.)
                self.assertAlmostEqual(sample(again+.2, 10., stable=True), again)

    def test_same_color_after_occlusion_stays_high_until_fresh_stop(self):
        arm = Handling(self.axes)
        list(arm.prepare("raw"))
        arm.pick_window(.2, .2, 0.)
        edge = 7. + arm.config.turn_s
        arm.start(arm.pick(4), edge-.5)
        self.axes.tick(5.)
        arm.tick(edge-.1)
        self.assertEqual(arm.step.watch, "block:4")
        feedback = WorkcellFeedback(self.vision, None, None)

        def observe(offset, x, stable=False):
            center = None if x is None else (x, 0.)
            frame = Observation(edge+offset, "block:4", [], center if stable else None,
                                color=4 if center else 0, center_mm=center)
            return feedback.deliver(frame, "raw")

        observe(0., 8.)
        observe(.1, 0.)
        visible = observe(.2, 0., True)
        # 对照：旧窗口尚有充足余量，若沿用原起点就会放行。
        self.assertIsNotNone(arm.pick_window(edge+.2, *visible[2:]))
        self.assertAlmostEqual(arm.dwell_s, 7. - arm.config.drift_s)
        observe(.25, None)
        arm.tick(edge+.3, observe(.3, 0., True))
        self.assertEqual(arm.step.watch, "block:4")
        self.assertIsNone(arm.stop_end)
        self.assertEqual(self.axes.axes["lift_mm"].target, 145.)
        self.assertFalse(arm.slots)

    def test_shorter_observed_cycle_shrinks_same_batch_window(self):
        arm = Handling(self.axes)
        list(arm.prepare("raw"))
        arm.pick_window(.2, .2, 0.)
        edge = 7. + arm.config.turn_s
        self.assertIsNotNone(arm.pick_window(edge+1.5, edge+1.5, edge))
        # 只有观察到缩短后的下一次停稳，才能测出前一个周期已经变短。
        fresh = edge + arm.config.stop_s + arm.config.turn_s
        self.assertIsNone(arm.pick_window(fresh+1.5, fresh+1.5, fresh))
        self.assertEqual(arm.dwell_s, arm.config.stop_s)
        self.assertEqual(arm.last_stop, fresh)
        self.assertEqual(arm.batch, 1)

    def test_field_dwell_independent_of_arm(self):
        for bad in (0., -1., math.inf, math.nan):
            with self.assertRaises(ValueError):
                World(self.sim, raw_stop_s=bad)
        for hold in (4., 5., 6., 7.):
            world = World(self.sim, raw_stop_s=hold)
            world.arrive("raw", 0.)
            self.assertEqual(world.raw_xyz(0, 0.), world.raw_xyz(0, hold))
            self.assertNotEqual(world.raw_xyz(0, hold), world.raw_xyz(0, hold+.1))
            self.assertAlmostEqual(world.raw_xyz(0, hold+8/3)[0], 100*math.sin(math.tau/3))
            self.assertEqual(Handling(self.axes).config.stop_s, 4.)

    def test_same_stop_second_pick_needs_time_and_vision(self):
        from dataclasses import replace
        from arm_config import load_arm_config
        c = load_arm_config()
        fast = replace(c, lift_mm_s=c.lift_mm_s*4, jaw_deg_s=c.jaw_deg_s*4)
        for dwell, expected in ((5., 2), (7., 1)):
            arm = Handling(self.axes, fast)
            arm.station = "raw"
            arm.slots = [(0, 2)]
            arm.pick_window(.2, .2, 0.)
            edge = dwell + c.turn_s
            arm.pick_window(edge+.2, edge+.2, edge)
            # 前一件已经交接，距本次停稳 4.5 秒。短停等下一槽，长停可复查原位。
            arm.start(arm.pick(3, 1, 1), edge+4.5)
            self.assertEqual(arm.position, expected)
            self.axes.tick(5.)
            arm.tick(edge+4.6)
            self.assertEqual(arm.step.name, "定位物块")
            arm.tick(edge+4.7, (0., 0., edge+4.7, edge))
            self.assertEqual(arm.step.name, "视觉对准" if dwell == 7 else "定位物块")
            self.assertEqual(arm.slots, [(0, 2)])

    def test_next_stop_can_be_used_without_waiting_for_near(self):
        arm = Handling(self.axes)
        arm.station = "raw"
        arm.start(arm.pick(4, 0, 1), 0.)
        self.axes.tick(5.)
        arm.tick(2.)
        arm.tick(3., (0., 0., 3., 0.))
        self.axes.tick(5.)
        arm.tick(4.)
        self.assertEqual(arm.position, 1)
        arm.tick(8., (0., 0., 8., 7.8))
        self.assertEqual(arm.step.name, "视觉对准")

    def test_empty_grip_cannot_relearn_next_block_during_lift(self):
        # 复现第二块空抓后，下一块转进夹爪相机并长时间停留的情形。
        self.pose(3., jaw_deg=OPEN, **inverse(*RAW))
        for n in range(5):
            base = self.vision.read("baseline", "raw", 3.+n*.1)
        self.assertTrue(base.measure)
        self.world.fail_first = True
        self.pose(3.5, jaw_deg=0.)
        self.pose(3.9, lift_mm=145.)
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

    def test_raw_stale_frames_cannot_confirm_stillness(self):
        self.pose(**above(RAW), jaw_deg=OPEN)
        for t in (0., .1, .2):
            obs = self.vision.read("near", "raw", t)
        self.assertIsNotNone(obs.measure)
        for t in (.2, .15):
            with self.subTest(stamp=t):
                stale = self.vision.read("near", "raw", t)
                self.assertIsNone(stale.measure)
                self.assertEqual(stale.lines, [])
        fresh = self.vision.read("near", "raw", .3)
        self.assertIsNotNone(fresh.measure)
        self.assertEqual([line.split()[0] for line in fresh.lines], ["turntable", "block"])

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

    def test_absolute_tray_and_arbitrary_retrieval(self):
        from itertools import permutations
        self.assertEqual(TRAY_INDEX, (-120., 0., 120.))
        for start in TRAY_INDEX:
            for end in TRAY_INDEX:
                self.axes.command(tray_deg=start)
                self.axes.tick(4.)
                self.axes.command(tray_deg=end)
                self.axes.tick(abs(end-start)/180.)  # 90°/s，绝对角路径的中点
                self.assertAlmostEqual(self.axes.snapshot()["tray_deg"]["position"], (start+end)/2.)
        for order in permutations([1, 2, 3]):
            arm = Handling(self.axes)
            arm.station = "temp"
            arm.slots = [(0, 1), (1, 2), (2, 3)]
            for color in order:
                steps = arm.place(color, requested_color=color)
                self.assertEqual(next(steps).targets["tray_deg"], TRAY_INDEX[color-1])
                arm.observation = (0., 0.)
                list(steps)
                self.assertNotIn((color-1, color), arm.slots)
                arm.station = "raw"
                load = arm.pick(color)
                empty = min(set(range(3)) - {k for k, _ in arm.slots})
                self.assertEqual(next(load).targets["tray_deg"], TRAY_INDEX[empty])
                arm.station = "temp"
            self.assertFalse(arm.slots)

    def test_jaw_needs_spatial_contact(self):
        self.pose(**above(RAW), jaw_deg=OPEN)
        self.pose(jaw_deg=0.)
        self.assertIsNone(self.world.held)
        self.assertEqual(self.world.failed_attempts, 1)
        self.assertFalse(self.world.events)

    def test_nominal_start_matches_unperturbed_assembly(self):
        for zone in (1, 2):
            nav_start = center(G.start_pose(zone))
            model = make_sim(zone)
            np.testing.assert_allclose(nav_start, map_center(model), rtol=0, atol=1e-12)
            model.pose[0] += .01
            self.assertAlmostEqual(nav_start[0]-map_center(model)[0], .01)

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
