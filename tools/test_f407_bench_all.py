"""BenchAll 上位机的只读约束和故障中止，使用分段 CDC 文本。"""
import contextlib
import io
import unittest
from unittest.mock import patch

from f407_bench_all import check


class Port:
    def __init__(self, fault=""):
        self.fault = fault
        self.sent = []
        self.ready = b"BENCHALL READY 4 CAN6_RO IMU ENC LCD SERVO ARM5_6\r\n"
        self.queries = 0
        self.tick = 0
        self.buf = bytearray()

    def reset_input_buffer(self):
        self.buf.clear()

    def write(self, packet):
        self.sent.append(packet)
        if packet == b"?\n":
            self.buf.extend(self.ready)
            return
        if packet == b"CAN6?\n":
            self.buf.extend(b"CAN6 READY 1 500\r\n")
            return
        verb, mode, num = packet.decode().strip().split()
        addr = int(num)
        assert verb == "R" and addr == self.queries % 6 + 1
        assert mode == ("E" if addr <= 4 else "S")
        self.queries += 1
        if self.fault == "can" and addr == 5:
            self.buf.extend(b"CAN6 ERR 00080030 00000000\r\nCAN6 S 05 TX_ERROR\r\n")
            return
        rpm = int(self.fault == "rpm")
        raw = bytes((0xc5, addr, 0x29, 1, 0, rpm))
        raw += bytes((sum(raw) % 256, 0x5c))
        self.buf.extend(f"CAN6 {mode} {num} OK {mode} 00000001 {rpm} {raw.hex().upper()}\r\n".encode())

    def read_until(self, sep, size):
        if not self.buf:
            for _ in range(5):
                pwm = 750 if self.fault == "pwm" else 0
                self.buf.extend(f"io enc=1,-2 z=3,4 pwm={pwm},0,0\r\n".encode())
                self.buf.extend(b"imu g=0,0,0 a=0,0,1000 t=360 seq=12\r\n")
            boot = 1 + int(self.tick > 0 and self.fault == "boot")
            gap = 23000 if self.fault == "gap" else 5020
            us = (0xffff0000 + 1000000 * self.tick) & 0xffffffff
            self.buf.extend((f"bench boot={boot} who=70 addr=68 imu={200*self.tick} err=0 can=1 "
                             f"ok={self.queries} fault=0 esr=00000000 valid=1 gap_us={gap} us={us}\r\n").encode())
            self.tick += 1
        n = min(size, 13, self.buf.index(sep) + 1)
        chunk = self.buf[:n]
        del self.buf[:n]
        return chunk


class ReadOnlyTest(unittest.TestCase):
    @patch("f407_bench_all.time.sleep", return_value=None)
    def test_pass(self, _):
        p = Port()
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(check(p), 18)
        self.assertEqual(len(p.sent), 20)
        p = Port()
        p.ready = b"BENCHALL READY 6 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP HOME91\r\n"
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(check(p), 18)

    @patch("f407_bench_all.time.sleep", return_value=None)
    def test_early_stop(self, _):
        # 第二条状态行已排在第一条转速回包之前，应在发第二笔前中止。
        for fault, queries in [("pwm", 0), ("rpm", 1), ("can", 5), ("boot", 1), ("gap", 1)]:
            with self.subTest(fault=fault), contextlib.redirect_stdout(io.StringIO()):
                p = Port(fault)
                with self.assertRaises(ValueError):
                    check(p)
                self.assertEqual(p.queries, queries)


if __name__ == "__main__":
    unittest.main()
