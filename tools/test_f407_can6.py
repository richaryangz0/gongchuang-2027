"""无硬件的 PC 诊断工具验证，通过分块的 USB 输出模拟 407。"""
import contextlib
import io
import unittest
from unittest.mock import patch

import f407_can6
import f407_can_load
import f407_can6_speed
import f407_match_frames
import f407_wheel_bench


class DiagnosticPeer:
    def __init__(self, missing=0, needs_ext=0, bad_checksum=0):
        self.missing = missing
        self.needs_ext = needs_ext
        self.bad_checksum = bad_checksum
        self.sent = []
        self.incoming = []

    def reset_input_buffer(self):
        self.incoming.clear()

    def write(self, command):
        command = command.decode().strip()
        self.sent.append(command)
        if command == "CAN6?":
            self.incoming.extend([b"CAN6 READ", b"Y 1 500\r\n"])
            return
        _, mode, value = command.split()
        address = int(value, 16)
        prefix = f"CAN6 {mode} {value}"
        if address == self.missing or (address == self.needs_ext and mode == "S"):
            self.incoming.extend([b"CAN6 ERR 00080030 1C000009\r\n",
                                  f"{prefix} TX_ERROR\r\n".encode()] if address == self.missing else
                                 [f"{prefix} NO_REPLY\r\n".encode()])
            return
        payload = bytes((0xc5, address, 0x29, 1, 0xff, 0xe1))
        checksum = (sum(payload) + int(address == self.bad_checksum)) % 256
        raw = (payload + bytes((checksum, 0x5c))).hex().upper()
        self.incoming.append(f"{prefix} OK {mode} {0x110+address:08X} -31 {raw}\r\n".encode())

    def read_until(self, *args, **kwargs):
        return self.incoming.pop(0)


class Can6Tests(unittest.TestCase):
    def run_probe(self, peer, rounds=3, fallback=False):
        output = io.StringIO()
        with contextlib.redirect_stdout(output), patch.object(f407_can6.time, "sleep"):
            code = f407_can6.probe_nodes(peer, [1, 2, 3, 4, 5, 6], {5, 6}, rounds, fallback)
        return code, output.getvalue()

    def test_six_nodes(self):
        peer = DiagnosticPeer()
        code, output = self.run_probe(peer)
        self.assertEqual(code, 0)
        self.assertEqual(peer.sent, ["CAN6?"] + [
            "R E 01", "R E 02", "R E 03", "R E 04", "R S 05", "R S 06"] * 3)
        self.assertIn("通过 6/6", output)

    def test_missing_node_is_failure(self):
        code, output = self.run_probe(DiagnosticPeer(missing=6))
        self.assertEqual(code, 1)
        self.assertIn("通过 5/6", output)
        self.assertIn("LEC=ACK 错误 TEC=8 REC=0", output)

    def test_fallback_determines_format_for_later_rounds(self):
        peer = DiagnosticPeer(needs_ext=5)
        code, output = self.run_probe(peer, fallback=True)
        self.assertEqual(code, 0)
        self.assertEqual(peer.sent.count("R S 05"), 1)
        self.assertEqual(peer.sent.count("R E 05"), 3)
        self.assertIn("NO_REPLY", output)

    def test_bad_frame_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "回包校验失败"):
            self.run_probe(DiagnosticPeer(bad_checksum=4))

    def test_match_reads_signed_position(self):
        raw = "C5012A01FFFFFFFFED5C"
        reply = f"CAN6 E 01 OK E 00000001 -1 {raw}"
        self.assertEqual(f407_match_frames.read_reply(reply, 1, "E", 0x2a), ("OK", "E", 1, -1))
        with self.assertRaises(ValueError):
            f407_match_frames.read_reply(reply.replace("-1 ", "1 "), 1, "E", 0x2a)
        with self.assertRaises(ValueError):
            f407_match_frames.read_reply(reply[:-4] + "EC5C", 1, "E", 0x2a)

    def test_match_preview_expected_formats(self):
        wheel = f407_match_frames.expected_preview(1, "E")
        arm = f407_match_frames.expected_preview(5, "S")
        self.assertEqual([x[2][2] for x in wheel], [0x62, 0xf1, 0xfa, 0xfa, 0xfc])
        self.assertEqual([x[2][2] for x in arm],
                         [0x62, 0xf1, 0x62, 0xf2, 0x91, 0x92, 0x93, 0xfa, 0xfa, 0xfc])
        self.assertEqual(wheel[0][:2], ("E", 0x1001))
        self.assertEqual(arm[0][:2], ("S", 0x005))

    def test_load_uses_measured_rate_and_per_node_counts(self):
        low = f407_can_load.parse_stage(
            "CAN6 LOAD M 100 5000000 498 170000 600 83 83 83 83 83 83 DONE", "M", 100, 5)
        self.assertTrue(low.passed)
        self.assertAlmostEqual(low.rate, 99.6)
        saturated = f407_can_load.parse_stage(
            "CAN6 LOAD M 500 5000000 1500 300000 600 250 250 250 250 250 250 DONE", "M", 500, 5)
        self.assertFalse(saturated.passed)
        self.assertEqual(saturated.rate, 300)
        fault = f407_can_load.parse_stage(
            "CAN6 LOAD M 100 110100 12 5000 600 2 2 2 2 2 1 TX_ERROR", "M", 100, 5)
        self.assertFalse(fault.passed)
        self.assertEqual(fault.sent - fault.ok, 1)
        with self.assertRaises(ValueError):
            f407_can_load.parse_stage(
                "CAN6 LOAD M 100 5000000 498 170000 600 83 83 83 83 81 85 DONE", "M", 100, 5)

    def test_load_sweep_sets_local_bitrate_and_stops_after_failed_stage(self):
        class LoadPeer(DiagnosticPeer):
            def write(self, command):
                self.sent.append(command.decode().strip())
                responses = {
                    b"LOAD?\n": b"CAN6 LOAD READY\r\n",
                    b"B 1000\n": b"CAN6 BITRATE OK\r\n",
                    b"L M 025 05\n": b"CAN6 LOAD M 25 5000000 125 30000 500 21 21 21 21 21 20 DONE\r\n",
                    b"L M 050 05\n": b"CAN6 LOAD M 50 110100 12 5000 600 2 2 2 2 2 1 TX_ERROR\r\n",
                }
                self.incoming.append(responses[command])
        peer = LoadPeer()
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            code = f407_can_load.sweep(peer, (25, 50, 100), 5, "M", 1000)
        self.assertEqual(code, 1)
        self.assertEqual(peer.sent, ["LOAD?", "B 1000", "L M 025 05", "L M 050 05"])
        self.assertIn("最高通过档位 25 次/秒", output.getvalue())

    def test_wheel_probe_and_run_are_separate(self):
        class WheelPeer(DiagnosticPeer):
            def write(self, command):
                self.sent.append(command)
                responses = {
                    b"WHEEL?\n": b"WHEEL READY 1 20 600\r\n",
                    b"WHEEL ARM\n": b"WHEEL ARMED\r\n",
                    b"WHEEL GO\n": b"WHEEL RESULT PASS\r\n",
                }
                self.incoming.append(responses[command])
        with contextlib.redirect_stdout(io.StringIO()):
            peer = WheelPeer()
            self.assertEqual(f407_wheel_bench.bench(peer), 0)
            self.assertEqual(peer.sent, [b"WHEEL?\n"])
            peer = WheelPeer()
            self.assertEqual(f407_wheel_bench.bench(peer, run=True), 0)
            self.assertEqual(peer.sent, [b"WHEEL?\n", b"WHEEL ARM\n", b"WHEEL GO\n"])


    def test_speed_six_addresses_in_one_usb_line(self):
        class SpeedPeer(DiagnosticPeer):
            result = b"CAN6 SPEED RESULT 3F 3F 3F 3F 00\r\n"

            def write(self, command):
                self.sent.append(command)
                responses = {
                    b"SPEED?\n": b"CAN6 SPEED READY 6 20 600\r\n",
                    b"V +10 -12 +14 -16 +18 -20\n": b"CAN6 SPEED ARMED\r\n",
                    b"GO6\n": self.result,
                }
                self.incoming.append(responses[command])
        rpm = f407_can6_speed.targets("10,-12,14,-16,18,-20")
        with contextlib.redirect_stdout(io.StringIO()):
            probe = SpeedPeer()
            self.assertEqual(f407_can6_speed.bench(probe), 0)
            self.assertEqual(probe.sent, [b"SPEED?\n"])
            motion = SpeedPeer()
            self.assertEqual(f407_can6_speed.bench(motion, rpm), 0)
            self.assertEqual(motion.sent, [b"SPEED?\n", b"V +10 -12 +14 -16 +18 -20\n", b"GO6\n"])
            bad_stop = SpeedPeer()
            bad_stop.result = b"CAN6 SPEED RESULT 3F 3F 3F 1F 20\r\n"
            with self.assertRaisesRegex(ValueError, "未确认失能"):
                f407_can6_speed.bench(bad_stop, rpm)
        self.assertEqual(f407_can6_speed.targets("10,0,-14,16"), [10, 0, -14, 16, 0, 0])


if __name__ == "__main__":
    unittest.main()
