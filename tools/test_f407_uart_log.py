"""CMake invokes this on Linux with the firmware queue test executable."""
import binascii
import io
import json
import os
import pty
import select
import subprocess
import sys
import termios
import unittest
from unittest.mock import patch

import f407_uart_log as uart

FIXTURES = []
NS = 1000000000


def line(boot, seq, msg, us=123):
    body = f"L1 {boot} {us} {seq} {msg}".encode()
    return body + b" *%04X\r\n" % binascii.crc_hqx(body, 0xffff)


class TestUART(unittest.TestCase):
    def test_fragmentation_crc_wrap_reset(self):
        m = uart.Monitor()
        payload = b"partial\r\n" + b"".join(FIXTURES)
        rows = [r for b in payload for r in m.feed(bytes([b]), NS, 123)]
        self.assertEqual(len(rows), 4)
        self.assertEqual(m.stats["prefix"], 1)
        self.assertEqual(rows[-1]["seq"], 1)
        self.assertEqual(rows[-1]["us"], 1500000)
        self.assertTrue(m.healthy(0, 2*NS))
        self.assertFalse(m.healthy(0, 3*NS))
        broken = FIXTURES[0].replace(b"bench", b"beAch")
        list(m.feed(broken + b"z"*5000 + b"\n" + line(123, 4, "OK") + line(1, 0, "reset"), NS, 444))
        self.assertEqual(m.stats["bad"], 2)
        self.assertEqual(m.stats["missing"], 2)
        self.assertEqual(m.stats["resets"], 1)
        self.assertFalse(m.healthy(0, 2*NS))

    def test_timeout_and_dma_error(self):
        m = uart.Monitor()
        self.assertFalse(m.healthy(0, 30*NS))
        list(m.feed(b"".join(FIXTURES), NS, 0))
        hb = m.last["text"].replace("dmaerr=0", "dmaerr=1")
        list(m.feed(line(123, 2, hb, 2500000), 2*NS, 0))
        self.assertFalse(m.healthy(0, 3*NS))
        self.assertEqual(m.stats["dmaerr"], 1)

    def test_linux_rx_only(self):
        master, slave = pty.openpty()
        self.addCleanup(os.close, master)
        self.addCleanup(os.close, slave)
        path = os.ttyname(slave)
        old = termios.tcgetattr(slave)
        with uart.reader(path) as fd:
            self.assertEqual(termios.tcgetattr(fd)[4:6], [termios.B921600]*2)
            with self.assertRaises(BlockingIOError), uart.reader(path):
                self.fail("second reader acquired port")
            output = io.StringIO()
            os.write(master, b"".join(FIXTURES))
            result = uart.collect(fd, .07, output)
            self.assertTrue(result["uart_ok"])
            self.assertEqual(result["usb"], 0)
            self.assertEqual(json.loads(output.getvalue().splitlines()[0])["boot"], 123)
            self.assertFalse(select.select([master], [], [], 0)[0], "unexpected bytes from Pi")
            self.assertFalse(uart.collect(fd, .02, output)["uart_ok"])
        self.assertEqual(termios.tcgetattr(slave), old)
        with self.assertRaises(ValueError):
            uart.check_port(path)

    def test_reject_console_and_getty(self):
        with patch.object(uart.Path, "resolve", return_value=uart.Path("/dev/ttyAMA0")), \
                patch.object(uart.Path, "read_text", return_value="ttyAMA0"):
            with self.assertRaisesRegex(ValueError, "控制台"):
                uart.check_port("/dev/ttyAMA0")
        with patch.object(uart.Path, "resolve", return_value=uart.Path("/dev/ttyAMA0")), \
                patch.object(uart.Path, "read_text", return_value=""), \
                patch.object(uart.Path, "exists", return_value=True), \
                patch.object(uart.subprocess, "run") as run:
            run.return_value.stdout = "active\n"
            with self.assertRaisesRegex(ValueError, "登录服务"):
                uart.check_port("/dev/ttyAMA0")
            run.return_value.stdout = "inactive\n"
            self.assertEqual(str(uart.check_port("/dev/ttyAMA0")), "/dev/ttyAMA0")


if __name__ == "__main__":
    FIXTURES = subprocess.check_output([sys.argv.pop(), "--sample"]).splitlines(keepends=True)
    unittest.main()
