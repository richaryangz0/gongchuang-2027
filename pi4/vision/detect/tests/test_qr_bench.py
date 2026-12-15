#!/usr/bin/env python3
"""#68 离线统计回归。只用临时目录、仓库码图和可控解码序列。"""
import contextlib
import io
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tools"))
import qr_bench as bench  # noqa: E402

CODE = "452+321+254+312"


class BenchTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.report = self.root / "report.md"

    def run_bench(self, *args):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(out):
            rc = bench.main(["--dir", str(self.root), "--out", str(self.report), *args])
        return rc, out.getvalue()

    def image(self, name, good=False):
        path = self.root / name
        path.parent.mkdir(parents=True, exist_ok=True)
        if good:
            shutil.copyfile(HERE / "fixtures/qr_452.png", path)
        else:
            self.assertTrue(cv2.imwrite(str(path), np.full((150, 150, 3), 255, np.uint8)))

    def test_repeat_with_failures_and_angles(self):
        self.image("d200_a00_01.png", True)
        self.image("d200_a15_01.png")
        for args in ([], [], ["--no-failures"]):
            rc, out = self.run_bench("--expect", CODE, *args)
            self.assertEqual(rc, 1)
            self.assertIn("TOTAL | 2 | 1 | 50.0%", out)
            self.assertIn("d200_a00 | 1 | 1 | 100.0%", out)
            self.assertIn("d200_a15 | 1 | 0 | 0.0%", self.report.read_text())
        self.assertEqual(len(list((self.root / "failures").rglob("*.png"))), 1)

    def test_corrupt_inputs(self):
        (self.root / "x_01.png").write_bytes(b"")
        (self.root / "x_02.png").write_bytes(b"broken")
        rc, out = self.run_bench()
        self.assertEqual(rc, 1)
        self.assertIn("TOTAL | 2 | 0 | 0.0% | 0 | - | 0 | 2", out)
        self.image("x_03.png", True)
        rc, out = self.run_bench("--expect", CODE)
        self.assertEqual(rc, 1)
        self.assertIn("TOTAL | 3 | 1 | 33.3% | 1 | 0 | 0 | 2", out)

    def test_grouping_and_same_name(self):
        self.assertEqual(bench.group_of("a/d200-a00-12.jpg", "a", 0, "-"), "d200-a00")
        self.assertEqual(bench.group_of("a/d200_a00.jpg", "a", 0, "_"), "d200_a00")
        self.assertEqual(bench.group_of("a/b/x.jpg", "a", 3, "_"), "b")
        for folder in ("left", "right"):
            self.image(folder + "/f_1.jpg")
        self.run_bench()
        for folder in ("left", "right"):
            self.assertTrue((self.root / "failures" / folder / "f_1.jpg").is_file())

    def test_empty_input_and_only_outputs(self):
        self.assertEqual(self.run_bench()[0], 1)
        self.image("failures/f.png", True)
        self.assertEqual(self.run_bench()[0], 1)

    def test_box_wrong_and_miss_are_independent(self):
        self.image("x_1.png", True)
        self.image("x_2.png")
        self.image("x_3.png")
        with patch.object(bench.detect_qr, "decode_qr", side_effect=[
            ("", None, 1, -1), ("other", None, 2, 0), (CODE, None, 3, 1)
        ]):
            rc, out = self.run_bench("--expect", CODE)
        self.assertEqual(rc, 1)
        self.assertIn("TOTAL | 3 | 1 | 33.3% | 1 | 1 | 1 | 0", out)

    def test_real_vote_and_capture_times(self):
        for n in (1, 2, 10):
            self.image(f"test_{n}.png", True)
        # 序号缺口不能让相隔太远的票凑成 3/5。
        self.assertEqual(self.run_bench("--vote", "--expect", CODE)[0], 1)
        (self.root / "test_10.png").rename(self.root / "test_3.png")
        meta = self.root / "frames.csv"
        meta.write_text("path,t_ms,visible,reason\ntest_1.png,10,1,\n"
                        "test_2.png,80,1,\ntest_3.png,130,1,\n")
        args = ("--vote", "--expect", CODE, "--metadata", str(meta), "--timeout-ms")
        rc, out = self.run_bench(*args, "130")
        self.assertEqual(rc, 0, out)
        self.assertIn("TOTAL | 1 | 1 | 100.0% | 0 | 0 | 0", out)
        self.assertIn("test | 10 | 130 | 通过", out)
        rc, out = self.run_bench(*args, "129")
        self.assertEqual(rc, 1)
        self.assertIn("TOTAL | 1 | 0 | 0.0% | 0 | 1 | 0", out)

    def test_voter_resets_between_bursts_and_directories(self):
        for f in ("g/a/run_1.png", "g/a/run_2.png", "g/b/run_3.png", "g/b/other_4.png"):
            self.image(f, True)
        rc, out = self.run_bench("--expect", CODE, "--vote", "--group-depth", "1")
        self.assertEqual(rc, 1)
        self.assertIn("g | 3 | 0 | 0.0% | 0 | - | 3", out)

    def test_misses_consume_votes_and_short_clip_is_not_a_timeout(self):
        seq = [(i, bench.Frame(Path(str(i)), t_ms=i * 10, text=t))
               for i, t in enumerate([CODE, CODE, "", "", "", CODE])]
        self.assertEqual(bench.vote(seq, CODE, 60), (0, None, "未锁定"))
        self.assertEqual(bench.vote(seq, CODE, 50), (0, None, "超时"))

    def test_invalid_metadata_cannot_produce_a_pass(self):
        self.image("x_1.png", True)
        self.image("x_2.png", True)
        meta = self.root / "frames.csv"
        for tail in ["", "x_1.png,20,1", "x_2.png,5,1", "x_2.png,,1",
                     "x_2.png,nan,1", "x_2.png,20,2", "extra.png,30,1"]:
            with self.subTest(tail=tail):
                meta.write_text("path,t_ms,visible\nx_1.png,10,1\n" + tail)
                rc, out = self.run_bench("--expect", CODE, "--metadata", str(meta),
                                         "--vote", "--timeout-ms", "100")
                self.assertEqual(rc, 1)
                self.assertIn("QR bench 失败", out)
                self.assertFalse(self.report.exists())

    def test_duplicate_frame_numbers_are_rejected(self):
        self.image("run_01.png", True)
        self.image("run_1.png", True)
        rc, out = self.run_bench("--vote", "--expect", CODE)
        self.assertEqual(rc, 1)
        self.assertIn("帧号重复", out)

    def test_no_expect_and_manual_labels(self):
        self.image("x.png", True)
        meta = self.root / "frames.csv"
        meta.write_text("path,visible,reason\nx.png,1,反光|右侧\n")
        rc, out = self.run_bench("--metadata", str(meta))
        self.assertEqual(rc, 0)
        self.assertIn("TOTAL | 1 | 1 | 100.0% | 1 | - | 0 | 0 | 1/1", out)
        self.assertIn(r"反光\|右侧", out)
        self.assertNotIn("连拍回放", out)

    def test_first_wrong_lock_cannot_be_replaced(self):
        for i in range(6):
            self.image(f"run_{i}.png")
        responses = [(t, None, 1, 0) for t in ["wrong"] * 3 + [CODE] * 3]
        with patch.object(bench.detect_qr, "decode_qr", side_effect=responses):
            rc, out = self.run_bench("--expect", CODE, "--vote")
        self.assertEqual(rc, 1)
        self.assertIn("TOTAL | 1 | 0 | 0.0% | 1 | - | 0", out)


if __name__ == "__main__":
    unittest.main()
