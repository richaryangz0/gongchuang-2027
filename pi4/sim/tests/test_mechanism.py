"""无窗口、无 SW 依赖。锁定 1005 配合和虚拟执行元件的输入输出。"""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import geometry as G
from mechanism import AXES, JointDemo, Mechanism, SEQUENCE
from rig import forward
from sim_main import make_sim, map_center


def fk(pose=(0, 0, 0), wheel=(0,)*4, pod=(0, 0), **targets):
    values = {k: s.reference for k, s in AXES.items()}
    return forward(pose, wheel, pod, {**values, **targets})


def xyz(matrix, point):
    return (matrix @ [*point, 1])[:3]


class ComponentTests(unittest.TestCase):
    def test_command_feedback_and_hold(self):
        sim = make_sim(None)
        plant = sim.mechanism
        plant.command(lift_mm=0., extend_mm=190.)
        self.assertFalse(sim.snapshot()["joints"]["lift_mm"]["reached"])
        sim.tick(.5, .5)
        fb = sim.snapshot()["joints"]
        self.assertEqual(fb["lift_mm"]["position"], 105.)
        self.assertAlmostEqual(fb["extend_mm"]["position"], 53.271232217)
        plant.hold()
        plant.tick(3.)
        self.assertEqual(plant.snapshot()["lift_mm"]["target"], 105.)
        plant.command(lift_mm=0., extend_mm=190.)
        plant.tick(5.)
        fb = plant.snapshot()
        self.assertTrue(fb["lift_mm"]["lower"] and fb["extend_mm"]["upper"])
        self.assertTrue(all(a["reached"] for a in fb.values()))

    def test_rejection_atomic(self):
        plant = Mechanism()
        before = plant.snapshot()
        for bad in [-.001, 190.001, math.nan, math.inf, "0", True]:
            with self.assertRaises(ValueError):
                plant.command(lift_mm=10., extend_mm=bad)
        with self.assertRaises(ValueError):
            plant.command(lift_mm=100, bad_axis=0)
        for dt in (-1, math.nan, math.inf):
            with self.assertRaises(ValueError):
                plant.tick(dt)
        self.assertEqual(before, plant.snapshot())

    def test_demo_waits_for_feedback(self):
        plant = Mechanism()
        demo = JointDemo(plant)
        demo.tick(.1)
        demo.tick(.1)
        self.assertEqual(demo.index, 1)
        self.assertEqual(plant.snapshot()["gimbal_deg"]["position"], 15.)
        indices = set()
        for _ in range(500):
            demo.tick(.05)
            indices.add(demo.index)
        self.assertEqual(indices, set(range(len(SEQUENCE))))

    def test_assembly_reference_and_input_validation(self):
        self.assertEqual(len(fk()), 14)
        for matrix in fk().values():
            np.testing.assert_allclose(matrix, np.eye(4), atol=1e-10)
        for kwargs in ({"lift_mm": 146}, {"pod": [0]}, {"wheel": [0]*3},
                       {"pose": [0, math.nan, 90]}, {"jaw_deg": math.inf}):
            with self.assertRaises(ValueError):
                fk(**kwargs)

    def test_cartesian_chain(self):
        a = fk(gimbal_deg=90., extend_mm=0.)
        b = fk(gimbal_deg=90., lift_mm=0., extend_mm=190.)
        for k in ("tool", "jaw0", "jaw1", "camera"):
            np.testing.assert_allclose(b[k][:3, 3]-a[k][:3, 3],
                                       [159.37065, 103.44561, -145], atol=.001)
        np.testing.assert_allclose(b["lift"][:3, 3]-a["lift"][:3, 3], [0, 0, -145])
        for k in ("tower", "body", "tray", "wheel0", "pod1"):
            np.testing.assert_array_equal(b[k], a[k])
        np.testing.assert_allclose(xyz(b["tower"], G.GIMBAL_AXIS), G.GIMBAL_AXIS, atol=1e-9)

    def test_opposed_jaws(self):
        closed = fk(extend_mm=135., lift_mm=30.)
        opened = fk(extend_mm=135., lift_mm=30., jaw_deg=25.)
        for i, axis in enumerate(G.JAW_AXES):
            k = f"jaw{i}"
            np.testing.assert_allclose(xyz(opened[k], axis), xyz(closed[k], axis))
            tip = np.array(axis)-[0, 0, 42]
            delta = xyz(opened[k], tip)-xyz(closed[k], tip)
            self.assertAlmostEqual(delta @ G.CROSS_DIR, (2*i-1)*42*math.sin(math.radians(25)), 5)
            self.assertAlmostEqual(delta @ G.EXTEND_DIR, 0., 6)

    def test_independent_tray_wheels_and_chassis(self):
        m = fk(wheel=[90, 0, 0, 0], pod=[90, 90], tray_deg=90.)
        for k in ("wheel1", "wheel2", "wheel3", "tool", "tower", "body"):
            np.testing.assert_array_equal(m[k], np.eye(4))
        np.testing.assert_allclose(xyz(m["tray"], (44, -80, 0)), [0, -36, 0], atol=1e-8)
        for k, pivot, direction in (("wheel0", G.WHEEL_AXES[0], [0, -1, 0]),
                                    ("pod0", G.POD_AXES[0], [0, -1, 0]),
                                    ("pod1", G.POD_AXES[1], [-1, 0, 0])):
            np.testing.assert_allclose(xyz(m[k], np.array(pivot)-[0, 0, 1])-pivot,
                                       direction, atol=1e-8)
        pose = fk(pose=(1050., -1050., 90.))
        for matrix in pose.values():
            np.testing.assert_allclose(xyz(matrix, (0, 85, 0)), [965, -1050, 0], atol=1e-8)

    def test_starts_and_lane(self):
        self.assertEqual(2*G.FIELD_PAD_CENTER-G.FIELD_PAD_SIZE, 400)
        self.assertEqual(G.FIELD_RING_PITCH, 150)
        self.assertEqual(1200-(G.RAW_CENTER[1]-G.RAW_RADIUS), 80)
        for zone, y, theta in ((1, 2.25, -93.), (2, .15, 87.)):
            sim = make_sim(zone)
            np.testing.assert_allclose(map_center(sim), [.15, y, math.radians(theta)])
            self.assertEqual(sim.snapshot()["joints"]["gimbal_deg"]["position"], -3.75)


if __name__ == "__main__":
    unittest.main(verbosity=2)
