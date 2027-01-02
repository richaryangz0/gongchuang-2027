"""只用内存模拟串口，绝不打开设备。"""
import contextlib
import io
import struct
import sys
import unittest
from unittest.mock import patch

import f407_arm_step as arm


class MockPort:
    def __init__(self):
        self.now = 1.0
        self.rx = []
        self.commands = []
        self.ticket = None
        self.ready = arm.READY
        self.bad = None
        self.go = False
        self.mode = 0
        self.auto = 0
        self.seek_speed = 0
        self.seek_pos = 0
        self.home = 0
        self.n = 0
        self.timeout = 2000
        self.boot = "101"

    def sleep(self, delta):
        self.now += delta

    def reset_input_buffer(self):
        self.rx.clear()

    def read_until(self, end, size):
        self.now += 0.002
        if not self.rx:
            return b""
        return (self.rx.pop(0) + "\r\n").encode()

    def status(self):
        return f"bench boot={self.boot} can=1 esr=00000000 stop=0 sfail=0 act=0 watch=0"

    def reply(self, fn):
        run = 0
        pos = 0
        if self.go:
            self.n += 1
            if self.bad == "reset":
                self.boot = "102"
                self.rx.append(self.status())
            if self.bad == "silent":
                return
            if self.bad == "guard":
                self.rx.append("GUARD stall")
            if self.n < 15 or self.bad == "running":
                self.home, run = 1, 2
            else:
                self.home = 2
            if self.bad == "idle":
                self.home, run = 0, 0
            if self.bad == "stale":
                self.home, run = 2, 0
            if self.bad == "regress" and self.n >= 15:
                self.home, run = 0, 0
            if self.bad == "notfound":
                self.home = 3
            pos = self.seek_pos
            if self.bad == "jump":
                pos = 9000
        body = {
            0x20: b"\x0c\x0a", 0x23: b"\x00\x6C", 0x2B: struct.pack(">i", -1), 0x24: struct.pack(">f", 22.8),
            0x29: struct.pack(">h", self.seek_speed if run else 0), 0x2A: struct.pack(">i", pos), 0x2C: bytes([run]),
            0x94: struct.pack(">BBhiIiB", self.auto, self.home, 300, -17, self.timeout, 2500, 0),
            0x96: bytes([self.home]),
            0x32: bytes([self.mode, 0, 0, 1, 0xc2, 0, 1, 0xf4]) + bytes(36),
        }.get(fn, b"\0")
        if self.bad == "spike" and self.go and fn == 0x29:
            self.rx.append("CAN6 S 06 OK S 00000001 -157 C5062901FF63575C")
            return
        if self.bad in ("residual", "late_error") and fn == 0x2B and (self.go or self.bad == "residual"):
            self.rx.append("CAN6 S 06 OK S 00000001 -30042 C5062B01FFFF8AA6255C")
            return
        if self.bad == "stall" and fn == 0x2D:
            body = b"\x01"
        raw = arm.frame(fn, b"\1" + body)
        value = arm.number(body) if fn in (0x23, 0x2A, 0x2B, 0x24, 0x29) else body[0]
        self.rx.append(f"CAN6 S 06 OK S 00000001 {value} {raw.hex().upper()}")

    def write(self, raw):
        cmd = raw.decode().rstrip("\n")
        self.commands.append(cmd)
        if cmd == "?":
            self.rx.extend([self.ready, "read: test"])
        elif cmd == "CAN6?":
            self.rx.extend(["CAN6 READY 1 500", self.status()])
        elif cmd.startswith("p 6 "):
            self.reply(int(cmd[4:], 16))
        elif cmd.startswith("prep "):
            _, ms, step = cmd.split(" ", 2)
            tx, self.ack = arm.encode(step)
            if self.bad == "ticket":
                tx = arm.frame(0x92, b"\x02")
            self.rx.append(f"TICKET 101 3 {ms} {tx.hex().upper()}")
            self.ticket = step
        elif cmd == "go 101 3":
            assert not self.go and self.ticket
            self.go = True
            if self.bad == "short":
                return len(raw) - 1
            if self.ticket[0] == "c":
                self.mode = int(self.ticket[-1])
            if self.ticket[0] == "t" and self.bad != "ignored":
                self.timeout = int(self.ticket[4:])
            self.rx.append({"reject": "REJECT ticket", "fault": "MOTOR H addr=6 FAULT fn=91",
                            "echo": self.ack[:-2] + "00", "busy": "CAN6 BUSY"}.get(self.bad, self.ack))
        elif cmd == "finish 101 3":
            self.rx.append("STEP drive stopped")
        elif cmd == "b 6":
            self.rx.extend(["STOP queued", "MOTOR X addr=6 OK fn=93 raw=C50693015F5C",
                            "MOTOR B addr=6 OK fn=FC raw=C506FC01C85C"])
        else:
            raise AssertionError(cmd)
        return len(raw)


class SingleStepTest(unittest.TestCase):
    def sim(self, bad=None):
        self.p = MockPort()
        self.p.bad = bad
        self.log = []
        p = patch.object(arm, "time", monotonic=lambda: self.p.now, sleep=self.p.sleep)
        p.start()
        self.addCleanup(p.stop)
        return arm.Bench(self.p, self.log.append)

    def test_identify(self):
        self.sim().identify()
        self.assertEqual(self.p.commands, ["?", "CAN6?"])

    def test_readonly(self):
        state = self.sim().run()
        self.assertEqual((state["mode"], state["left"], state["timeout_ms"]), (0, -17, 2000))
        self.assertTrue(all(x.startswith("p 6 ") for x in self.p.commands[2:]))
        self.sim().run("H 6 2")
        self.assertFalse(self.p.ticket)

    def test_vectors(self):
        self.assertEqual(arm.encode("h 6 2 0 10")[0].hex(), "c5069102000000000a0000685c")
        self.assertEqual(arm.encode("H 6 0")[0].hex(), "c50692005d5c")
        self.assertEqual(arm.encode("k 6 5 1280")[0][3:11], bytes.fromhex("0164000500000500"))
        for line in ["h 5 2 0 5", "h 6 1 0 5", "h 6 3 0 5", "h 6 2 0 16", "H 6 3",
                     "c 6 1", "k 6 10 51200", "H 6 2\nH 6 0", "u 6 1", "L 6 1"]:
            with self.assertRaises(ValueError):
                arm.encode(line)

    def test_vendor_vectors(self):
        # 厂家上位机 COM11 实收，期望值不经过被测编码函数生成。
        pairs = [
            ("25 300", "C50691020000000019012CA45C", "C5069101020000000019012CA55C"),
            ("8 1000", "C5069102000000000803E8515C", "C506910102000000000803E8525C"),
        ]
        for params, raw, ack in pairs:
            expected = "MOTOR H addr=6 OK fn=91 raw=" + ack
            self.assertEqual(arm.encode("h 6 2 0 " + params), (bytes.fromhex(raw), expected))
        for rpm in range(1, 26):
            tx, _ = arm.encode(f"h 6 2 0 {rpm} 300")
            self.assertEqual(tx[3:11], bytes([2, 0, 0, 0, 0, rpm, 1, 44]))
        for params in ("0 300", "26 300", "8 0", "25.5 300", "25 65836", "25 300 92"):
            with self.assertRaises(ValueError):
                arm.encode("h 6 2 0 " + params)

    def test_offline_cli(self):
        with patch.object(sys, "argv", ["arm", "--offline", "--home-rpm", "25"]), \
                patch.dict(sys.modules, {"serial": None}), contextlib.redirect_stdout(io.StringIO()) as out:
            arm.main()
        self.assertIn("C5 06 91 02 00 00 00 00 19 01 2C A4 5C", out.getvalue())
        self.assertIn("PI_ALARM_MM 5", out.getvalue())
        for arg in (["--execute"], ["--port", "not-a-port"]):
            with patch.object(sys, "argv", ["arm", "--offline", "--home-rpm", "25", *arg]), \
                    contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exc:
                arm.main()
            self.assertEqual(exc.exception.code, 2)

    def test_seek_25_only_one_command(self):
        b = self.sim()
        self.p.home = 2  # 仅在接下来确实看到运行再完成时允许
        self.p.seek_speed = 25
        self.p.seek_pos = 4 * 1280
        state = b.run("h 6 2 0 25 300", True)
        self.assertEqual(state["home"], 2)
        self.assertEqual([x for x in self.p.commands[2:] if not x.startswith("p 6 ")],
                         ["prep 2000 h 6 2 0 25 300", "go 101 3", "finish 101 3"])
        self.assertTrue(any("physical_switch=unverified" in line for line in self.log))

    def test_seek_bad_evidence(self):
        for fault in ("idle", "stale", "regress", "notfound", "jump", "running"):
            b = self.sim(fault)
            self.p.home = 2
            with self.subTest(fault=fault), self.assertRaises((ValueError, TimeoutError)):
                b.run("h 6 2 0 25 300", True)
            self.assertEqual(self.p.commands[-1], "b 6")
            self.assertNotIn("finish 101 3", self.p.commands)
            self.assertEqual(self.p.commands.count("go 101 3"), 1)

    def test_seek_limits_and_direction(self):
        # 2027-01-01 起监护上限固定 100 RPM（与 407 固件一致）：反向和超上限立即中止，
        # 设定 12 读到 13 这类正常超调放行，不再按「超过本次设定」判故障。
        for speed in (-1, 101):
            b = self.sim()
            self.p.seek_speed = speed
            with self.assertRaisesRegex(ValueError, "反转或超速"):
                b.run("h 6 2 0 12 300", True)
            self.assertEqual(self.p.commands[-3:], ["go 101 3", "p 6 29", "b 6"])
        for pos in (-500, 6401):
            b = self.sim()
            self.p.seek_pos = pos
            with self.assertRaises(ValueError):
                b.run("h 6 2 0 25 300", True)
            self.assertEqual(self.p.commands[-2:], ["p 6 2A", "b 6"])

    def test_seek_long_only_with_budget(self):
        step = "h 6 2 0 25 300"
        for cmd, ms, mm in [(step, 2000, 190), (step, 15000, 191), ("c 6 7", 15000, 21),
                            ("H 6 0", 15000, 21), ("j 6 5 1200", 15000, 21),
                            ("h 6 2 0 10", 15000, 21), (step, 15000, float("nan"))]:
            with self.assertRaises(ValueError):
                self.sim().run(cmd, True, ms, mm)
            self.assertFalse(self.p.commands)
        with self.assertRaisesRegex(ValueError, "驱动器回零超时"):
            self.sim().run(step, True, 15000, 190)
        self.assertFalse(self.p.ticket)
        b = self.sim()
        self.p.timeout = 15000
        self.p.seek_pos = 160 * 1280
        self.assertEqual(b.run(step, True, 15000, 190)["home"], 2)
        self.assertEqual(self.p.commands.count("go 101 3"), 1)

    def test_seek_block_auto_or_old_firmware(self):
        b = self.sim()
        self.p.auto = 1
        with self.assertRaisesRegex(ValueError, "上电自动"):
            b.run("h 6 2 0 25 300", True)
        self.assertFalse(self.p.ticket)
        b = self.sim()
        self.p.ready = "BENCHALL READY 5 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP"
        with self.assertRaisesRegex(ValueError, "BenchAll 6"):
            b.run("h 6 2 0 25 300", True)
        self.assertEqual(self.p.commands, ["?"])

    def test_unknown_frame(self):
        line = "CAN6 S 06 OK S 00000001 0 C506960100625C"
        self.assertEqual(arm.decode(line, 0x96), b"\0")
        for bad in [line[:-2], line.replace(" S 06", " S 05"), line.replace("625C", "605C"),
                    line.replace(" 0 C5", " 2 C5"), line.replace("00000001", "00000002")]:
            with self.assertRaises(ValueError):
                arm.decode(bad, 0x96)

    def test_pd35_v12_capture(self):
        # 6 号面板设置后，实际 32h 长度为 50 B。94h 记录的原点与当前位置不同。
        frames = {0x32: (7, "C506320107000001C20001F4000200100BB8000001F40000000C000001F409C401"
                             "00000000040000001E000000000000785C"),
                  0x94: (0, "C50694010000012C000119B5000027100000000000935C"),
                  0x2A: (20604, "C5062A010000507CC25C"),
                  0x23: (29, "C5062301001D0C5C")}
        b = self.sim()
        original = b.read

        def replay(fn):
            if fn not in frames:
                return original(fn)
            value, raw = frames[fn]
            return arm.decode(f"CAN6 S 06 OK S 00000001 {value} {raw}", fn)

        b.read = replay
        state = b.snapshot()
        self.assertEqual((state["mode"], state["can_kbps"], state["timeout_ms"]), (7, 500, 10000))
        self.assertEqual((state["position"], state["left"], state["phase_ma"]), (20604, 72117, 29))
        with self.assertRaisesRegex(ValueError, "点动模式"):
            b.run("k 6 5 1280", True)
        self.assertFalse(self.p.ticket)

    def test_no_legacy_fallback(self):
        b = self.sim()
        self.p.ready = "BENCHALL READY 4 CAN6_RO IMU ENC LCD SERVO ARM5_6"
        with self.assertRaises(ValueError):
            b.run("h 6 2 0 10", True)
        self.assertEqual(self.p.commands, ["?"])

    def test_steps(self):
        for step in ["h 6 2 0 10", "H 6 2", "t 6 1500", "c 6 7", "k 6 5 1280"]:
            self.sim().run(step, True)
            writes = [x for x in self.p.commands[2:] if not x.startswith("p 6 ")]
            self.assertEqual(writes, [f"prep 2000 {step}", "go 101 3", "finish 101 3"])

    def test_refusal(self):
        for bad in ("ticket", "stall"):
            with self.assertRaises(ValueError):
                self.sim(bad).run("h 6 2 0 10", True)
            self.assertFalse(self.p.go)

    def test_stop_on_uncertainty(self):
        for bad in ("echo", "busy", "reject", "fault", "guard", "reset", "silent",
                    "short", "running", "jump"):
            with self.subTest(bad=bad), self.assertRaises((ValueError, TimeoutError)):
                self.sim(bad).run("h 6 2 0 10", True)
            self.assertEqual(self.p.commands.count("go 101 3"), 1)
            self.assertEqual(self.p.commands[-1], "b 6")
            self.assertTrue(any(line.startswith("RX MOTOR B addr=6") for line in self.log))
            self.assertEqual(sum(x.startswith("prep ") for x in self.p.commands), 1)

    def test_single_turn_spike(self):
        # 复放真机首次转速读数。下一条必须是刹车，不能等到第二帧转速已归零。
        with self.assertRaisesRegex(ValueError, "-157 RPM"):
            self.sim("spike").run("H 6 0", True, ms=1500)
        self.assertEqual(self.p.commands[-3:], ["go 101 3", "p 6 29", "b 6"])

    def test_residual_before_and_after_start(self):
        with self.assertRaisesRegex(ValueError, "有残留"):
            self.sim("residual").run("c 6 0", True)
        self.assertFalse(self.p.ticket)
        with self.assertRaisesRegex(ValueError, "-30042"):
            self.sim("late_error").run("H 6 0", True)
        self.assertEqual(self.p.commands[-2:], ["p 6 2B", "b 6"])
        self.assertNotIn("finish 101 3", self.p.commands)

    def test_idle_is_not_homed(self):
        with self.assertRaisesRegex(ValueError, "未观察到新的回零完成"):
            self.sim("idle").run("H 6 0", True)
        self.assertIn("finish 101 3", self.p.commands)
        self.assertEqual(self.p.commands.count("go 101 3"), 1)

    def test_post_read_no_retry(self):
        with self.assertRaisesRegex(ValueError, "写后回读"):
            self.sim("ignored").run("t 6 1500", True)
        self.assertEqual(self.p.commands.count("go 101 3"), 1)
        self.assertNotIn("b 6", self.p.commands)


if __name__ == "__main__":
    unittest.main()
