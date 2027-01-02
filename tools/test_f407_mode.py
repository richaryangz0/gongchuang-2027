import struct
import unittest
from unittest.mock import patch

import f407_mode as mode
from f407_link import STATUS, encode


def status_frame(boot=0xAB123456, caps=7):
    payload = bytearray(40)
    payload[0], payload[18] = 2, caps
    struct.pack_into("<I", payload, 8, boot)
    return encode(STATUS, payload)


class Port:
    def __init__(self, active=b"", after=b"", challenge=b"@GC407 WAIT 1 AB123456\r\n"):
        self.rx, self.after, self.challenge = active, after, challenge
        self.tx = []
        self.now = 0.

    def write(self, data):
        self.tx.append(data)
        if len(self.tx) == 2:
            self.rx = self.after
        return len(data)

    def read(self, n):
        self.now += .03
        # Fragment both binary frames and text lines.
        data, self.rx = self.rx[:4], self.rx[4:]
        return data

    def readline(self, n):
        return self.challenge


class ModeTests(unittest.TestCase):
    def choose(self, port, desired=None):
        with patch.object(mode.time, "monotonic", lambda: port.now):
            return mode.select_mode(port, desired)

    def test_passive(self):
        for data, label in [(b"", "silent"), (status_frame(), "chassis")]:
            port = Port(data)
            self.assertEqual(self.choose(port)["mode"], label)
            self.assertFalse(port.tx)

    def test_fresh(self):
        for name, response in [("chassis", status_frame()),
                               ("bench", b"bench boot=2870096982 who=70 addr=68 imu=120 valid=1\r\n")]:
            port = Port(after=response)
            result = self.choose(port, name)
            self.assertTrue(result["selected"])
            self.assertEqual(result["boot"], 0xAB123456)
            self.assertEqual(port.tx, [b"@GC407?\n", f"@GC407 {name.upper()} 1 AB123456\n".encode()])

    def test_no_hot_switch(self):
        for active in [status_frame(), b"invalid\n", status_frame()[:-1]]:
            port = Port(active)
            with self.assertRaises(ValueError):
                self.choose(port, "bench")
            self.assertFalse(port.tx)
        port = Port(status_frame())
        self.assertFalse(self.choose(port, "chassis")["selected"])
        self.assertFalse(port.tx)
        port = Port(status_frame(caps=3))
        with self.assertRaises(ValueError):
            self.choose(port, "chassis")
        self.assertFalse(port.tx)

    def test_bad_offer(self):
        for offer in [b"", b"@GC407 WAIT 1 00000000\r\n", b"@GC407 WAIT 2 AB123456\r\n"]:
            port = Port(challenge=offer)
            with self.assertRaises(ValueError):
                self.choose(port, "chassis")
            self.assertEqual(port.tx, [b"@GC407?\n"])

    def test_wrong_boot_or_missing_stream(self):
        for stream in [status_frame(123), b"", b"bench boot=2870096982 who=70 addr=68 imu=100\n"]:
            port = Port(after=stream)
            with self.assertRaises(ValueError):
                self.choose(port, "chassis")
            self.assertEqual(len(port.tx), 2)

    def test_no_still_on_active(self):
        for key in ["state", "faults", "token"]:
            port = Port(status_frame())
            info = self.choose(port)
            info["status"][key] = 1
            with self.assertRaises(ValueError):
                mode.check_still(port, info, 6)
            self.assertFalse(port.tx)


if __name__ == "__main__":
    unittest.main()
