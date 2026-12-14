#!/usr/bin/env python3
"""虚拟 407。--demo / --nav 由 WSL 内的 C++ 控制器驱动，--pty / --tcp 供外部对端使用。"""
import argparse
from contextlib import ExitStack, closing
import json
import math
from pathlib import Path
import socket
import subprocess
import sys
import time

from f407sim import SimF407
import geometry as G
from mechanism import Mechanism
from transport import PtyLink, TcpServer

VIEWER_STATE_HZ = 30.0
NAV_BIN = Path(__file__).resolve().parents[1] / "motion" / "build" / "sim_nav_v2"
# 地图系激光点 (m, m, rad)。先到二维码旁，转向中央横向车道，再驶向场心。
DEMO = [(0.415, 1.2, 0.), (1.34, 1.2, 0.)]


def make_sim(zone, factory=SimF407):
    if zone is None:
        return factory()
    x, y, heading = G.start_pose(zone)
    sim = factory(mechanism=Mechanism(gimbal_deg=G.START_GIMBAL_DEG))
    sim.pose = [x/1000, y/1000, math.radians(heading)]
    return sim


def parse_goal(text):
    xyz = tuple(float(v) for v in text.split(","))
    if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz):
        raise argparse.ArgumentTypeError("目标需要有限的 x_m,y_m,theta_rad")
    return xyz


def map_center(sim):
    """SW 场心 x右 y上 → 地图右下角 x左 y上。返回车中心，未加激光点杆臂。"""
    x, y, heading = sim.pose
    return [1.2 - x, 1.2 + y, math.remainder(math.pi / 2 - heading, math.tau)]


def run(sim, link, viewer, args, proc):
    start = last = next_view = time.monotonic()
    while True:
        data = link.recv()
        now = time.monotonic()
        # 先用前一拍目标积分已经过去的时间，禁止新命令提前生效。
        frames = sim.tick(now, now - last)
        last = now
        if data:
            sim.feed(data, now)
        link.send(b"".join(frames))
        done = proc is not None and proc.poll() is not None
        if viewer and (now >= next_view or done):
            viewer.sendto(json.dumps(sim.snapshot()).encode("ascii"),
                          ("127.0.0.1", args.viewer_port))
            next_view = now + 1.0 / VIEWER_STATE_HZ
        if done:
            output = proc.communicate()[0]
            if output:
                result = json.loads(output)
                result.update(truth=map_center(sim), final_state=sim.state,
                              rejected=sim.reject_count,
                              rx_errors=sim.bad_frame_count, seconds=round(now-start, 3))
                print(json.dumps(result), flush=True)
            return proc.returncode
        if args.seconds and now - start >= args.seconds:
            if proc is not None:
                print("[sim] 限时内未完成目标", file=sys.stderr)
                return 1
            return 0
        time.sleep(0.001)


def main():
    ap = argparse.ArgumentParser(description="比赛仿真器（虚拟 407 v2 端点）")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--tcp", type=int, help="TCP 端口（默认 9000）")
    mode.add_argument("--pty", help="创建虚拟串口链接（Linux，仅接受不存在的路径）")
    mode.add_argument("--demo", action="store_true", help="内置 C++ 闭环两段转向演示")
    mode.add_argument("--nav", type=parse_goal, action="append",
                      help="地图系激光点 x_m,y_m,theta_rad，可重复")
    ap.add_argument("--viewer-port", type=int, default=9100, help="本机 UDP 状态口，0 关闭")
    ap.add_argument("--zone", type=int, choices=(1, 2), help="启停区，demo 默认 1，其余默认场心")
    ap.add_argument("--seconds", type=float, default=0, help="限时退出（0 不限）")
    args = ap.parse_args()
    if not math.isfinite(args.seconds) or args.seconds < 0 or not 0 <= args.viewer_port <= 65535:
        ap.error("请检查运行时间和 UDP 端口")
    goals = DEMO if args.demo else args.nav
    sim = make_sim(args.zone or (1 if args.demo else None))
    if goals and not NAV_BIN.is_file():
        ap.error("请先构建 pi4/motion/build/sim_nav_v2，见 pi4/sim/README.md")
    with ExitStack() as stack:
        viewer = None
        if args.viewer_port:
            viewer = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        proc = None
        if goals or args.pty:
            link = stack.enter_context(closing(PtyLink(args.pty)))
            print("[sim] PTY", link.path, flush=True)
            if goals:
                targets = [",".join(map(str, p)) for p in goals]
                initial = ",".join(map(str, map_center(sim)))
                start_mode = "--depart-zone" if args.demo else "--start-center"
                proc = subprocess.Popen([NAV_BIN, str(link.master), start_mode, initial, *targets,
                                         G.pod_option(G.POD_YAW_MM)],
                                        pass_fds=(link.master,), stdout=subprocess.PIPE, text=True)
        else:
            link = stack.enter_context(closing(TcpServer(9000 if args.tcp is None else args.tcp)))
            print("[sim] TCP 0.0.0.0:%d" % link.port, flush=True)
        try:
            return run(sim, link, viewer, args, proc)
        finally:
            if proc is not None:
                if proc.poll() is None:
                    proc.terminate()
                proc.wait()
                proc.stdout.close()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
