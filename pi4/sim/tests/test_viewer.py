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
    def test_centering_readout_uses_each_batch_and_recorded_origin(self):
        from unittest.mock import Mock
        from viewer import Inspector
        v = Inspector.__new__(Inspector)
        v.args = SimpleNamespace(match=False, tcp=True)
        v.zone = 2
        v.live = True
        v.finished = v.playing = False
        v.rx = v.record = v.center_origin = None
        v.window, v.mode, v.pose, v.wheels, v.match_status = (Mock() for _ in range(5))
        s = make_sim(2).snapshot()
        v.sliders = {k: Mock() for k in s["joints"]}
        v.readouts = {k: Mock() for k in s["joints"]}
        s.update(station="raw", stage="高位移车对中", pose=[10., 10., 0.])
        v.refresh(s)
        s.update(stage="高位对中 1.7 mm", pose=[13., 14., 1.])
        v.refresh(s)
        self.assertIn("车身净移 5.0 mm", v.match_status.text)
        v.refresh(dict(s, stage="夹爪闭合"))
        self.assertNotIn("车身净移", v.match_status.text)
        v.refresh(s)
        self.assertIn("车身净移 0.0 mm", v.match_status.text)
        v.record = SimpleNamespace(settings={}, complete=True, stamps=range(6),
                                   center_origins={3: [13., 2.]})
        v.index, v.elapsed, v.timer = 3, 2., Mock()
        v.refresh(s)
        self.assertIn("车身净移 12.0 mm", v.match_status.text)

    def test_builtin_chinese_ranges_with_fallback(self):
        from unittest.mock import patch
        import viewer
        with patch.object(viewer, "gui") as gui, patch.object(
                Path, "is_file", lambda p: p.name == "simhei.ttf"):
            viewer.init_gui()
            app = gui.Application.instance
            font = gui.FontDescription.return_value
            path, lang = font.add_typeface_for_language.call_args.args
            self.assertEqual((Path(path).name, lang), ("simhei.ttf", "zh_all"))
            font.add_typeface_for_code_points.assert_not_called()
            app.set_font.assert_called_once_with(app.DEFAULT_FONT_ID, font)

    def test_match_editor_plate_bounds(self):
        from viewer import plate_settings
        self.assertEqual(plate_settings("-20，7", "3.7,5"), ((-20., 7.), 3.7, 5.))
        for offset, timing in [("50,50", "1,4"), ("0,0", "20,4"), ("nan,1", "0,4"),
                               ("0,0", "0,inf"), ("1,2", "-1,4"), ("1,2", "0,0")]:
            with self.assertRaises(ValueError):
                plate_settings(offset, timing)

    def test_window_backend_keeps_logs_and_stdin(self):
        import tempfile
        from viewer import start_backend, stop_backend
        with tempfile.TemporaryDirectory() as tmp:
            recording = Path(tmp)/"runs"/"test"
            script = ("import sys; print('out', flush=True); print('err', file=sys.stderr); "
                      "sys.stdin.read(); sys.exit(7)")
            proc = start_backend([sys.executable, "-c", script], recording)
            stop_backend(proc)
            self.assertEqual(proc.returncode, 7)
            self.assertFalse(recording.exists())
            self.assertEqual(recording.with_suffix(".log").read_text().splitlines(), ["out", "err"])

    def test_background_build_and_history_log(self):
        from concurrent.futures import Future
        import tempfile
        from unittest.mock import Mock, patch
        import viewer
        inspector = viewer.Inspector.__new__(viewer.Inspector)
        inspector.build = Future()
        inspector.again = Mock(enabled=False)
        inspector.args = SimpleNamespace(autostart=True)
        inspector.log_button = Mock()
        inspector.window = inspector.mode = inspector.hint = Mock()
        inspector.restart = Mock()
        self.assertFalse(inspector.check_build())
        inspector.restart.assert_not_called()
        inspector.build.set_result(["run"])
        self.assertTrue(inspector.check_build())
        self.assertEqual(inspector.runner, ["run"])
        self.assertTrue(inspector.again.enabled)
        inspector.restart.assert_called_once()
        with tempfile.TemporaryDirectory() as tmp, patch.object(viewer, "ROOT", Path(tmp)):
            inspector.again.enabled = False
            inspector.build = Future()
            inspector.build.set_exception(viewer.subprocess.CalledProcessError(2, ["cmake"], b"failed"))
            self.assertTrue(inspector.check_build())
            self.assertFalse(inspector.again.enabled)
            self.assertTrue(inspector.log_button.enabled)
            self.assertIn(b"failed", inspector.log_path.read_bytes())
            inspector.recordings = [Path(tmp)/"old", inspector.recording]
            inspector.history = SimpleNamespace(selected_index=0)
            inspector.select_log()
            self.assertFalse(inspector.log_button.enabled)
            inspector.history.selected_index = 1
            inspector.select_log()
            self.assertTrue(inspector.log_button.enabled)

    def test_editor_round_trip(self):
        import random
        from viewer import layout_colors, layout_order, random_scene
        rng = random.Random(14)
        turns = set()
        for _ in range(100):
            task, colors, turn = random_scene(rng)
            self.assertEqual(layout_colors(task, layout_order(task, colors)), colors)
            turns.add(turn)
        self.assertEqual(turns, {0, 1})
        self.assertEqual(layout_order("516+231+615+321", "651+156"), "312+231")
        with self.assertRaises(ValueError):
            layout_order("516+231+615+321", "511+156")

    def test_preview_udp_and_image_widget(self):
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
        rgb = viewer.preview_rgb(rx.images, 320, 180)
        rear, gripper = np.vsplit(rgb, 2)
        self.assertEqual(len(rear), 180+viewer.CAMERA_LABEL_PX)
        # JPEG 色度采样会混合拼接缝两侧最外一行，在每幅图内多处验证通道。
        for y in (viewer.CAMERA_LABEL_PX+8, 90, -8):
            np.testing.assert_allclose(rear[y, 160], [0, 0, 220], atol=3)
            np.testing.assert_allclose(gripper[y, 160], [235, 0, 0], atol=3)
        widget = gui.ImageWidget(open3d.geometry.Image(np.zeros_like(rgb)))
        inspector = viewer.Inspector.__new__(viewer.Inspector)
        inspector.rx, inspector.feed = rx, widget
        inspector.width, inspector.height, inspector.frames = 320, 180, 0
        inspector.args = SimpleNamespace(tcp=True)
        self.assertTrue(viewer.Inspector.show_cameras(inspector))
        self.assertIsNone(rx.images)

    def test_block_profile_figure_5(self):
        import field
        block = field.block(0., 0., 0., (1., 0., 0.))
        xyz = np.asarray(block.vertices)
        self.assertTrue(block.is_watertight())
        self.assertEqual(set(xyz[:, 2]), {0., 8., 52., 60.})
        for z, r in ((0., 25.), (8., 25.), (52., 15.), (60., 15.)):
            radii = np.linalg.norm(xyz[xyz[:, 2] == z, :2], axis=1)
            np.testing.assert_allclose(radii[radii > 0], r)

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

    def test_ops9_tread_center_matches_yaw_arms(self):
        # 从两排外滚子的顶点核对中面，忽略突出的轮毂轴。
        with np.load(G.RIG_PATH) as data:
            for i, sign in enumerate((-1, 1)):
                v = data[f"pod{i}_v"]
                radial = np.delete(v-np.asarray(G.POD_AXES[i]), i, axis=1)
                tread = v[np.linalg.norm(radial, axis=1) > 26., i]
                center = (tread.min()+tread.max())/2.
                self.assertAlmostEqual(sign*center, G.POD_YAW_MM[i], delta=.1)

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

    def test_rear_lens_matches_exit_face(self):
        vertices = np.asarray(self.meshes["tray_camera"].vertices)
        axial = vertices @ G.REAR_FORWARD
        front = vertices[axial > axial.max()-.01]
        radii = np.linalg.norm(front-G.REAR_LENS, axis=1)
        self.assertEqual(len(front), 35)
        self.assertLess(radii.min(), .01)
        np.testing.assert_allclose(radii[radii > .01], 6., atol=.01)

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
