import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np

TOOLS = Path(__file__).resolve().parents[1] / 'tools'


def load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class VisionToolsTests(unittest.TestCase):
    def test_color_threshold_is_editable(self):
        tool = load('detect_preview')
        with tempfile.TemporaryDirectory() as directory:
            colors = tool.load_colors(str(Path(directory) / 'absent.yaml'))
            colors['red'][0][0] = 165
            self.assertEqual(colors['red'][0][0], 165)
            self.assertEqual(tool.DEFAULT['red'][0][0], 170)

    def test_red_two_bands_survive_save_reload(self):
        tool = load('detect_preview')
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / 'colors.yaml')
            colors = tool.load_colors(path)
            tool.save(colors, path, 80, 0.85)
            restored = tool.load_colors(path)
            samples = np.array([[[175, 200, 200], [5, 200, 200], [80, 200, 200]]], dtype=np.uint8)
            self.assertEqual(tool.make_mask(samples, restored['red']).tolist(), [[255, 255, 0]])

    def test_partial_colors_keep_other_defaults(self):
        tool = load('detect_preview')
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'colors.yaml'
            path.write_text('yellow: {h0: 21, h1: 34, s0: 90, s1: 255, v0: 80, v1: 255}\n', encoding='utf-8')
            restored = tool.load_colors(str(path))
            self.assertEqual(set(restored), set(tool.ORDER))
            self.assertEqual(restored['yellow'][0], [21, 34])

    def test_homography_matches_independent_planar_transform(self):
        tool = load('calibrate_homography')
        pts = np.array([[0, 0], [100, 0], [0, 100], [100, 100], [50, 20], [20, 60]], dtype=float)
        expected = np.column_stack((2 * pts[:, 0] + 10, 3 * pts[:, 1] - 5))
        matrix, errors = tool.solve(pts, expected)
        q = matrix @ np.array([30., 70., 1.])
        np.testing.assert_allclose(q[:2] / q[2], [70, 205], atol=1e-6)
        self.assertLess(float(errors.max()), 1e-6)


if __name__ == '__main__':
    unittest.main()
