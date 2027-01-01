#!/usr/bin/env python3
"""Pi 5 GPIO15 只读采集 F407 USART1 日志。独立于 /dev/ttyACM*，无需第三方包。"""
import argparse
import binascii
import contextlib
import fcntl
import json
import math
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import termios
import time

MASK = 0xFFFFFFFF
HEADER = re.compile(rb"L1 ([0-9]{1,10}) ([0-9]{1,10}) ([0-9]{1,10}) ([ -~]+)")
HEARTBEAT = re.compile(r"uart role=(bench|inputs|chassis) usb=([01]) state=\d+ isr=\d+ "
                       r"sysclk=\d+ drop=(\d+) dmaerr=(\d+)")


def decode(raw):
    """One complete CRLF line, including the CRC over everything before ' *'."""
    if len(raw) > 384 or not raw.endswith(b"\r\n"):
        return None
    body, sep, check = raw[:-2].rpartition(b" *")
    if not sep or check != b"%04X" % binascii.crc_hqx(body, 0xFFFF):
        return None
    match = HEADER.fullmatch(body)
    if not match:
        return None
    boot, us, seq = map(int, match.groups()[:3])
    if max(boot, us, seq) > MASK:
        return None
    return dict(boot=boot, us=us, seq=seq, text=match[4].decode("ascii"))


class Monitor:
    def __init__(self):
        self.buffer = bytearray()
        self.overlong = False
        self.last = None
        self.last_heartbeat = None
        self.first_heartbeat = None
        self.stats = dict(lines=0, bad=0, prefix=0, missing=0, disorder=0, resets=0,
                          heartbeats=0, max_gap_us=0, drop=0, dmaerr=0)

    def feed(self, chunk, rx_ns, wall_ns):
        for part in chunk.splitlines(keepends=True):
            if not self.overlong:
                self.buffer.extend(part[:385 - len(self.buffer)])
                self.overlong = len(self.buffer) > 384
            if not part.endswith(b"\n"):
                continue
            record = None if self.overlong else decode(bytes(self.buffer))
            if record is None:
                # 接入时可能正处于半行。只豁免首个没有 L1 头的残片，保留原始证据。
                prefix = not self.last and not self.stats["prefix"] and not self.buffer.startswith(b"L1 ")
                self.stats["prefix" if prefix else "bad"] += 1
                record = {"invalid_hex": self.buffer.hex(), "truncated": self.overlong}
            else:
                self.observe(record, rx_ns)
            self.buffer.clear()
            self.overlong = False
            yield dict(record, rx_monotonic_ns=rx_ns, rx_unix_ns=wall_ns)

    def observe(self, record, rx_ns):
        s, last = self.stats, self.last
        if last and record["boot"] != last["boot"]:
            s["resets"] += 1
            self.last_heartbeat = None
        elif last:
            step = (record["seq"] - last["seq"]) & MASK
            if not 0 < step < 0x80000000:
                s["disorder"] += 1
            else:
                s["missing"] += step - 1
        self.last = record
        s["lines"] += 1
        message = record["text"]
        if message.startswith("uart "):
            hb = HEARTBEAT.fullmatch(message)
            if not hb or not record["boot"]:
                s["bad"] += 1
                return
            if self.last_heartbeat is not None:
                gap = (record["us"] - self.last_heartbeat) & MASK
                s["max_gap_us"] = max(s["max_gap_us"], gap)
                if gap < 1000000:
                    s["disorder"] += 1
            self.last_heartbeat = record["us"]
            if self.first_heartbeat is None:
                self.first_heartbeat = rx_ns
            self.last_rx_ns = rx_ns
            s.update(boot=record["boot"], role=hb[1], usb=int(hb[2]),
                     drop=max(s["drop"], int(hb[3])), dmaerr=max(s["dmaerr"], int(hb[4])))
            s["heartbeats"] += 1

    def healthy(self, start_ns, end_ns):
        s = self.stats
        return (s["heartbeats"] >= 2 and self.first_heartbeat - start_ns <= 1500000000
                and end_ns - self.last_rx_ns <= 1500000000 and s["max_gap_us"] <= 1100000
                and not any(s[k] for k in ("bad", "missing", "disorder", "resets", "drop", "dmaerr")))


def check_port(port):
    device = Path(port).resolve(strict=True)
    if device != Path("/dev/ttyAMA0"):
        raise ValueError(f"{port} 指向 {device}，本工具仅用于 Pi 5 排针 UART0，请核对映射")
    active = Path("/sys/class/tty/console/active").read_text().split()
    if device.name in active or any(Path("/dev", d).resolve() == device for d in active):
        raise ValueError(f"{device} 正被系统控制台占用")
    if Path("/run/systemd/system").exists():
        result = subprocess.run(["systemctl", "show", "--value", "-p", "ActiveState",
                                 f"serial-getty@{device.name}.service"],
                                capture_output=True, text=True, timeout=3, check=True)
        if result.stdout.strip() not in ("inactive", "failed"):
            raise ValueError(f"{device} 有活动的 serial-getty 登录服务")
    return device


@contextlib.contextmanager
def reader(path):
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = termios.tcgetattr(fd)
        raw = termios.tcgetattr(fd)
        raw[:6] = [0, 0, termios.CLOCAL | termios.CREAD | termios.CS8, 0,
                   termios.B921600, termios.B921600]
        raw[6][termios.VMIN], raw[6][termios.VTIME] = 1, 0
        termios.tcsetattr(fd, termios.TCSANOW, raw)
        try:
            termios.tcflush(fd, termios.TCIFLUSH)
            yield fd
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, old)
    finally:
        os.close(fd)


def collect(fd, seconds, output):
    monitor = Monitor()
    start = time.monotonic_ns()
    end = start + int(seconds * 1e9)
    while (remaining := end - time.monotonic_ns()) > 0:
        if not select.select([fd], [], [], remaining / 1e9)[0]:
            break
        chunk = os.read(fd, 4096)
        if not chunk:
            raise OSError("串口断开")
        for record in monitor.feed(chunk, time.monotonic_ns(), time.time_ns()):
            print(json.dumps(record, separators=(",", ":")), file=output, flush=True)
    return dict(monitor.stats, uart_ok=monitor.healthy(start, time.monotonic_ns()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", default="/dev/ttyAMA0")
    ap.add_argument("--seconds", type=float, default=60)
    ap.add_argument("--out", type=Path, default=Path("f407-uart-" + time.strftime("%Y%m%d-%H%M%S") + ".jsonl"))
    args = ap.parse_args()
    if not math.isfinite(args.seconds) or not 3 <= args.seconds <= 86400:
        ap.error("--seconds 需在 3 到 86400 之间")
    try:
        device = check_port(args.port)
        with reader(device) as fd, args.out.open("x", encoding="utf-8") as output:
            result = collect(fd, args.seconds, output)
    except (ValueError, OSError, termios.error, subprocess.SubprocessError) as exc:
        print(f"采集失败，{exc}", file=sys.stderr)
        return 2
    print(json.dumps(dict(result, path=str(args.out)), ensure_ascii=False))
    return 0 if result["uart_ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
