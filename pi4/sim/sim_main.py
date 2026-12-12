#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sim_main.py -- 比赛仿真器入口（sim-F407 v2 端点，TCP/pty 可选）

跑法：
    python sim_main.py --tcp 9000           # TCP 端点（Pi 侧 socat pty 桥接）
    python sim_main.py --pty /tmp/ttyV407   # 直接创建虚拟串口（Linux/Pi 上）
"""
import argparse
import time

from f407sim import SimF407
from transport import TcpServer


def main():
    ap = argparse.ArgumentParser(description="比赛仿真器（虚拟 407 v2 端点）")
    ap.add_argument("--tcp", type=int, default=9000, help="TCP 端口（默认 9000）")
    ap.add_argument("--pty", default=None, help="创建虚拟串口（Linux，如 /tmp/ttyV407）")
    ap.add_argument("--seconds", type=float, default=0, help="限时退出（0=不限）")
    args = ap.parse_args()

    sim = SimF407()

    if args.pty:
        import os
        master, slave = None, None
        import pty
        master, slave = pty.openpty()
        name = args.pty
        try:
            os.remove(name)
        except FileNotFoundError:
            pass
        import os as _os
        _os.symlink(_os.ttyname(slave), name)
        print("[sim] pty: %s -> %s" % (name, _os.ttyname(slave)))

        def pump():
            import select
            while True:
                r, _, _ = select.select([master], [], [], 0.05)
                if r:
                    sim.feed(_os.read(master, 4096))
                out = sim.tick(time.monotonic(), 0.005)
                if out:
                    _os.write(master, b"".join(out))
                time.sleep(0.002)
        threading.Thread(target=pump, daemon=True).start()
    else:
        server = TcpServer(args.tcp, on_rx=sim.feed,
                           on_connect=lambda a: print("[sim] Pi 已连接: %s" % (a,)))
        server.start()
        print("[sim] TCP 0.0.0.0:%d 等待 Pi（socat pty 桥接）" % args.tcp)

        last = time.monotonic()
        deadline = None if args.seconds <= 0 else time.monotonic() + args.seconds
        try:
            while True:
                now = time.monotonic()
                dt = now - last
                last = now
                frames = sim.tick(now, min(dt, 0.05))
                if frames:
                    server.send(b"".join(frames))
                if deadline and now >= deadline:
                    break
                time.sleep(0.002)
        except KeyboardInterrupt:
            pass
        server.stop()


if __name__ == "__main__":
    main()
