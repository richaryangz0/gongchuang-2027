#!/usr/bin/env python3
"""WSL/Linux 软件联测。设备全部由测试创建，拒绝外接串口。"""
from contextlib import closing
import json
import math
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest

SIM = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SIM))
from f407sim import SimF407, STATE_DISARMED, TYPE_IMU, build_frame
from sim_main import NAV_BIN
from transport import PtyLink, TcpServer


class LinkTests(unittest.TestCase):
    def test_pty_lifetime_and_existing_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "port"
            with subprocess.Popen([sys.executable, SIM / "sim_main.py", "--pty", path,
                                   "--seconds", ".3", "--viewer-port", "0"],
                                  stdout=subprocess.PIPE) as proc:
                self.assertIn(b"PTY", proc.stdout.readline())
                self.assertTrue(path.is_symlink() and path.exists())
                self.assertEqual(proc.wait(timeout=4), 0)
            self.assertFalse(path.is_symlink())
            path.write_text("keep")
            with self.assertRaises(FileExistsError):
                PtyLink(path)
            self.assertEqual(path.read_text(), "keep")

    def test_tcp_loopback(self):
        with closing(TcpServer(0)) as server, socket.create_connection(
                ("127.0.0.1", server.port), timeout=2) as client:
            hello = build_frame(0x10, 0, struct.pack("<BBHI", 1, 2, 0, 0))
            client.sendall(hello)
            data = b""
            until = time.monotonic()+2
            while len(data) < len(hello) and time.monotonic() < until:
                data += server.recv()
            self.assertEqual(data, hello)
            server.send(hello)
            self.assertEqual(client.recv(len(hello), socket.MSG_WAITALL), hello)

    def test_imu_dropout_ends_motion(self):
        # 有 STATUS 和 ENCODER 但没有 IMU，不能拿目标轮速当反馈继续走。
        s = SimF407(boot_id=10)
        with closing(PtyLink()) as link, subprocess.Popen(
                [NAV_BIN, str(link.master), "1.2,1.74,1.5707963"],
                pass_fds=(link.master,), stdout=subprocess.PIPE,
                stderr=subprocess.PIPE, text=True) as proc:
            last = time.monotonic()
            deadline = last + 6
            dropped = False
            while proc.poll() is None and time.monotonic() < deadline:
                now = time.monotonic()
                frames = s.tick(now, now-last)
                last = now
                s.feed(link.recv(), now)
                if any(s.targets):
                    dropped = True
                link.send(b"".join(f for f in frames if not dropped or f[2] != TYPE_IMU))
                time.sleep(.001)
            out, err = proc.communicate(timeout=1)
            self.assertTrue(dropped, err)
            self.assertEqual(proc.returncode, 1, out)
            self.assertIn("断流", err)
            self.assertEqual(json.loads(out)["arrived"], 0)
            self.assertEqual((s.state, s.targets), (STATE_DISARMED, [0]*4))

    def test_nav_feedback_and_viewer_truth(self):
        self.check_route(1)

    def test_zone2_departure(self):
        self.check_route(2)

    def check_route(self, zone):
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            udp.bind(("127.0.0.1", 0))
            udp.settimeout(.1)
            args = [sys.executable, SIM / "sim_main.py", "--demo", "--zone", str(zone), "--seconds", "40",
                    "--viewer-port", str(udp.getsockname()[1])]
            poses = []
            with subprocess.Popen(args, stdout=subprocess.PIPE, text=True) as proc:
                while proc.poll() is None:
                    try:
                        snap = json.loads(udp.recv(4096))
                        poses.append(snap["pose"])
                    except socket.timeout:
                        pass
                output = proc.communicate(timeout=2)[0]
                print(output, flush=True)
                self.assertEqual(proc.returncode, 0)
        result = json.loads(output.splitlines()[-1])
        self.assertEqual(result["arrived"], 2)
        self.assertTrue(result["disarmed"])
        self.assertEqual(result["final_state"], STATE_DISARMED)
        for key in ("bad_encoder", "rejected", "rx_errors", "crc_errors"):
            self.assertEqual(result[key], 0, key)
        for key in ("pairs", "encoder", "imu", "commands", "status"):
            self.assertGreater(result[key], 100, key)
        x, y, th = result["truth"]
        # 导航到位阈值为估计车中心 5mm/0.05rad；独立真值另留采样误差余量。
        self.assertLess(math.hypot(x-1.2, y-1.2), .008)
        self.assertLess(abs(th), .06)
        ex, ey, eth = result["center"]
        self.assertLess(math.hypot(x-ex, y-ey), .003)
        self.assertLess(abs(th-eth), .02)
        self.assertGreater(len(poses), 100)
        self.assertEqual(poses[0][:2], [1050., 1050. if zone == 1 else -1050.])
        self.assertTrue(any(abs(px-925) < 10 and abs(py) < 10 for px, py, _ in poses))
        self.assertTrue(all(abs(px) > 800 or abs(py) < 25 for px, py, _ in poses))
        # 初始 300 mm 方框随车一起转。检查每个观察样本，防止起步原地转向扫出界。
        for px, py, heading in poses:
            a = math.radians(heading-(183. if zone == 1 else 3.))
            r = 150*(abs(math.cos(a))+abs(math.sin(a)))
            self.assertLessEqual(max(abs(px), abs(py))+r, 1200.01)
            self.assertTrue(abs(px)-r >= 650 or abs(py)+r <= 200)
        px, py, deg = poses[-1]
        self.assertAlmostEqual(px, (1.2-x)*1000, delta=1)
        self.assertAlmostEqual(py, (y-1.2)*1000, delta=1)
        self.assertAlmostEqual(deg, 90-math.degrees(th), delta=1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
