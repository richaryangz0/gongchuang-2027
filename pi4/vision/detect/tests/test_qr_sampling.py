#!/usr/bin/env python3
"""obs_client 二维码采样回归。模拟帧到达时刻，不打开相机或网络。"""
import contextlib
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import detect_disk  # noqa: E402
import detect_qr  # noqa: E402
import obs_client  # noqa: E402

TEXT = "452+321+254+312"


def replay(times, *args, missing=()):
    """运行真实入口和投票器，返回解码次数、QR 观测行以及盘心检测次数。"""
    image = np.full((720, 1280, 3), 255, np.uint8)
    qr = cv2.imread(str(HERE / "fixtures/qr_452.png"))
    h, w = qr.shape[:2]
    y, x = (720 - h) // 2, (1280 - w) // 2
    image[y:y + h, x:x + w] = qr
    clock = Mock()
    clock.monotonic.return_value = 0.0
    arrivals = iter(enumerate(times))

    def read():
        index, stamp = next(arrivals, (None, None))
        if stamp is None:
            return False, None
        clock.monotonic.return_value = stamp
        return True, None if index in missing else image

    output = io.StringIO()
    argv = ["obs_client", "--dry-run", "--seconds", "0", *args]
    with (
        patch.object(sys, "argv", argv),
        patch.object(obs_client, "time", clock),
        patch.object(obs_client, "open_source", return_value=(read, lambda: None, "fake")),
        patch.object(obs_client.camera, "resolve", return_value=(0, {"port": 6001})),
        patch.object(detect_qr, "detect_qr", wraps=detect_qr.detect_qr) as decode,
        patch.object(detect_disk, "detect_disk", return_value=None) as disk,
        contextlib.redirect_stdout(output), contextlib.redirect_stderr(io.StringIO()),
    ):
        obs_client.main()
    lines = [s for s in output.getvalue().splitlines() if s.startswith("qr ")]
    return decode.call_count, lines, disk.call_count


class QrSampling(unittest.TestCase):
    def test_rear_rate_and_phase(self):
        # 第 3 次成功解码开始发观测。下标从 0 开始，首帧时间会改变入选的原始帧。
        for fps, phase, first, stride in (
            (30, 0.001, 29, 10),
            (60, 0.001, 58, 20),
            (60, 0.020, 57, 20),
            (59.94, 0.001, 58, 20),
        ):
            with self.subTest(fps=fps, phase=phase):
                times = [phase + n / fps for n in range(120)]
                calls, lines, _ = replay(times, "--camera", "rear")
                expected = [f"qr {times[n]:.3f} {TEXT}" for n in range(first, 120, stride)]
                self.assertEqual(calls, len(expected) + 2)
                self.assertEqual(lines, expected)

    def test_image(self):
        self.assertEqual(replay([0.0], "--source", "qr", "--image", "fake"),
                         (1, [f"qr 0.000 {TEXT}"], 0))

    def test_missing_frame_does_not_advance_sampling(self):
        args = ("--source", "qr", "--qr-every", "2", "--qr-k", "1")
        calls, lines, _ = replay([0.0, 0.04, 0.08, 0.12], *args, missing={1})
        self.assertEqual((calls, lines), (1, [f"qr 0.080 {TEXT}"]))

    def test_jitter_and_other_sources(self):
        times = [.002 + n / 60 + (.001 if n % 3 else -.001) for n in range(48)]
        calls, _, disks = replay(times, "--source", "all", "--video", "fake", "--qr-every", "4")
        self.assertEqual(disks, 24)
        self.assertEqual(calls, disks // 4)
        self.assertEqual(replay(times, "--source", "disk"), (0, [], disks))


if __name__ == "__main__":
    unittest.main()
