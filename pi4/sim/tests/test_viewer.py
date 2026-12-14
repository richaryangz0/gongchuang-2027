"""Windows 本地 1005 网格与初赛场景检查，不需要打开 SW 或窗口。"""
import json
import socket
from types import SimpleNamespace
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import geometry as G
from sim_main import make_sim
from sw_joint_export import sw_matrix

try:
    import open3d
except ImportError:
    open3d = None


class TransformTest(unittest.TestCase):
    def test_sw_row_vector_metres_to_column_mm(self):
        m = sw_matrix([0, 1, 0, -1, 0, 0, 0, 0, 1, .09, -.04, .2, 1, 0, 0, 0])
        np.testing.assert_allclose(m @ [20, 0, 0, 1], [90, -20, 200, 1])


@unittest.skipUnless(open3d is not None, "本地 3D 需要 Open3D")
class SceneTest(unittest.TestCase):
    def test_preview_udp_and_image_widgets(self):
        import cv2
        import viewer
        from open3d.visualization import gui
        rx = viewer.UdpState(0)
        self.addCleanup(rx.sock.close)
        frame = np.zeros((468, 416, 3), np.uint8)
        frame[:234, :, 0] = 220
        frame[234:, :, 2] = 235
        ok, jpg = cv2.imencode(".jpg", frame)
        self.assertTrue(ok)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            tx.sendto(b"V"+jpg.tobytes(), rx.sock.getsockname())
            tx.sendto(b'{"joints":{},"stage":"qr"}', rx.sock.getsockname())
        self.assertEqual(rx.poll()["stage"], "qr")
        widgets = [gui.ImageWidget(open3d.geometry.Image(np.zeros((180, 320, 3), np.uint8)))
                   for _ in range(2)]
        inspector = SimpleNamespace(rx=rx, feeds=widgets, width=320, height=180, frames=0)
        self.assertTrue(viewer.Inspector.show_cameras(inspector))
        self.assertIsNone(rx.images)

    def test_surface(self):
        import field
        mesh = field.surface()
        v = np.asarray(mesh.vertices)
        c = np.asarray(mesh.vertex_colors)
        blue = v[np.all(c == field.BLUE, axis=1), :2]
        self.assertEqual(len(blue), 16)
        self.assertEqual(set(blue[:, 0]), {900, 1200})
        self.assertEqual(set(blue[:, 1]), {-1200, -900, 900, 1200})
        pads = v[np.all(c == field.YELLOW, axis=1), :2]
        self.assertEqual(set(np.abs(pads).flatten()), {200, 650})
        ink = v[np.all(c == field.BLACK, axis=1), :2]
        for x, y in [(-1125, i) for i in (-150, 0, 150)]+[(i, -1125) for i in (-150, 0, 150)]:
            r = np.linalg.norm(ink-[x, y], axis=1)
            np.testing.assert_allclose(r[r < 60].max(), 47.5, atol=.01)

    def test_raw_and_qr(self):
        import field
        raw, qr = field.raw_station(), field.board()
        self.assertEqual(raw.get_min_bound()[1], 1120)
        self.assertEqual(raw.get_max_bound()[2]-G.GROUND_Z, 150)
        np.testing.assert_allclose(qr.get_max_bound()-qr.get_min_bound(), [2.5, 297, 210])


@unittest.skipUnless(open3d is not None and G.RIG_PATH.is_file(), "需要本地 joints1005.npz 和 Open3D")
class RigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import viewer
        cls.meshes = viewer.load_rig(G.RIG_PATH)
        with np.load(G.RIG_PATH) as data:
            cls.members = json.loads(data["members"].item())

    def test_no_duplicate_static_parts(self):
        self.assertEqual(len(self.meshes), 15)
        self.assertEqual(self.members["tray_camera"], ["夹爪相机1005-1"])
        self.assertLess(self.meshes["body"].get_max_bound()[2], 85)
        self.assertGreater(self.meshes["tower"].get_max_bound()[2], 300)
        names = [n for group in self.members.values() for n in group]
        self.assertEqual(len(names), len(set(names)))
        self.assertFalse(any("比赛物块" in n or "示例" in n for n in names))
        self.assertTrue(any("MGN9C" in n for n in self.members["lift"]))
        self.assertTrue(any("滑块)" in n for n in self.members["tool"]))

    def test_axes_and_wheel_order(self):
        for i, axis in enumerate(G.WHEEL_AXES):
            mesh = self.meshes[f"wheel{i}"]
            center = mesh.get_axis_aligned_bounding_box().get_center()
            self.assertEqual(np.sign(center[0]), np.sign(axis[0]))
            np.testing.assert_allclose(center[1:], axis[1:], atol=1)
            self.assertAlmostEqual(mesh.get_min_bound()[2], G.GROUND_Z, delta=1)
        for i in range(2):
            mesh = self.meshes[f"pod{i}"]
            self.assertAlmostEqual(mesh.get_min_bound()[2], -87.7, delta=.3)
        np.testing.assert_allclose(self.meshes["lift"].get_min_bound()[1], -148.099, atol=.3)
        np.testing.assert_allclose(self.meshes["jaw0"].get_min_bound(),
                                   [31.245, -81.088, 111.944], atol=.3)

    def test_fit_both_start_zones(self):
        import viewer
        for zone in (1, 2):
            matrices = viewer.transforms(make_sim(zone).snapshot())
            self.assertEqual(matrices.keys(), self.meshes.keys())
            for k, m in matrices.items():
                v = np.asarray(self.meshes[k].vertices) @ m[:3, :3].T + m[:3, 3]
                self.assertLessEqual(np.abs(v[:, :2]-G.STARTS[zone]).max(), 150., k)
                self.assertLessEqual(v[:, 2].max()-G.GROUND_Z, 400., k)

    def test_mirror(self):
        for i, sign in enumerate((-1, 1)):
            points = np.asarray(self.meshes[f"jaw{i}"].vertices)
            fingers = points[points[:, 2] < 120]
            transverse = (fingers-G.GIMBAL_AXIS) @ G.CROSS_DIR
            self.assertGreater((sign*transverse).min(), 0)
            if not i:
                first = transverse
            else:
                np.testing.assert_allclose([transverse.min(), transverse.max()],
                                           [-first.max(), -first.min()], atol=.5)


if __name__ == "__main__":
    unittest.main(verbosity=2)
