"""#97 场地档，单会话方环和对中故障注入。仅创建本进程的 PTY。"""
from contextlib import closing
import json
import math
import os
from pathlib import Path
import select
import subprocess
import sys
import time

import geometry as G
from field_profile import FIELD_CONFIG, field_plant
from f407sim import STATE_DISARMED, TYPE_IMU
from sim_main import NAV_BIN, map_center
from transport import PtyLink

SIM = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM.parent/"motion"))
from competition_io import child


def square():
    # 出发内收后，保持车头方向平移。转向目标需从车中心换成激光点。
    yield "translate", .4, 2., 0.
    for i, (x, y) in enumerate(((2., 2.), (2., .4), (.4, .4), (.4, 2.))):
        yield "translate", x, y, -i*math.pi/2
        yield "goal", x, y, -(i+1)*math.pi/2


def run(dropout=False, log=None):
    s = field_plant(None)
    s.pose = [.925, .925, math.pi/2]
    s.mechanism.speed_scale = 4.
    route = list(square())
    results = []
    with closing(PtyLink()) as link, child(
            [NAV_BIN.with_name("motion_main"), "--match-pty", str(link.master),
             "--stream-axes", ".275,2.125,0", "0", "braking", G.pod_option(G.POD_YAW_MM),
             f"--field-config={FIELD_CONFIG}"] + ([f"--pty-log={log}"] if log else []),
            pass_fds=(link.master,),
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as nav:
        def send(line):
            nav.stdin.write((line+"\n").encode())
            nav.stdin.flush()

        def advance():
            if len(results) == len(route):
                send("quit")
                return
            mode, x, y, th = route[len(results)]
            if mode == "goal":
                x += .14*math.cos(th)
                y += .14*math.sin(th)
            send(f"{mode} {x} {y} {th}")

        departed = moved = next_leg = False
        image = camera_zero = cut = zero = disarmed = None
        buf = summary = b""
        start = last = time.monotonic()
        while nav.poll() is None:
            now = time.monotonic()
            if now-start > (10. if dropout else 100.):
                raise TimeoutError(f"未完成场地测试，到位 {len(results)} 次")
            frames = s.tick(now, now-last)
            last = now
            link.send(b"".join(f for f in frames if cut is None or f[2] != TYPE_IMU))
            s.feed(link.recv(), now)
            if select.select([nav.stdout], [], [], 0)[0]:
                buf += os.read(nav.stdout.fileno(), 8192)
            while b"\n" in buf:
                data, buf = buf.split(b"\n", 1)
                line = data.decode()
                if line == "ready":
                    send("axes 1 0 145000 3271 0 -120000")
                elif line.startswith("axes 1 ") and not departed and line.split()[10] == "31":
                    departed = True
                    send("depart")
                    if dropout:
                        send("near_begin 0.3")
                    else:
                        advance()
                elif line.startswith("near_pose ") and image is None:
                    image = now
                    send(f"grasp {now:.6f} 20 0 107 -66.67 0 1")
                elif line == "arrived":
                    _, x, y, th = route[len(results)]
                    a, b, h = map_center(s)
                    results.append(dict(x_mm=round(1000*a, 2), y_mm=round(1000*b, 2),
                                        error_mm=round(1000*math.hypot(a-x, b-y), 2),
                                        yaw_deg=round(math.degrees(math.remainder(h-th, math.tau)), 3)))
                    advance()
                elif line.startswith("{"):
                    summary = data+b"\n"
            if image is not None and not next_leg:
                moved |= any(s.targets)
                if moved and not any(s.targets) and camera_zero is None:
                    camera_zero = now
                if now-image > .18:
                    if camera_zero is None or any(s.targets):
                        raise RuntimeError("单帧未驱动或图像停更后未清零")
                    send("near_end")
                    send("translate 2 2 0")
                    next_leg = True
            if next_leg and cut is None and any(s.targets):
                cut = now
            if cut is not None:
                if zero is None and not any(s.targets):
                    zero = now
                if s.state == STATE_DISARMED and disarmed is None:
                    disarmed = now
            time.sleep(.001)
        out, err = nav.communicate()
        if nav.returncode != int(dropout) or (dropout and "断流" not in err.decode()):
            raise RuntimeError(err.decode())
        stats = json.loads((summary+buf+out).splitlines()[-1])
    if not stats["disarmed"] or s.state != STATE_DISARMED or any(s.targets) or s.faults:
        raise RuntimeError("407 未确认撤销或存在故障")
    if dropout:
        if cut is None or zero is None or disarmed is None or results or stats["arrived"]:
            raise RuntimeError("断流注入无效或虚假到站")
        return dict(stats, image_to_zero_ms=round((camera_zero-image)*1000, 1),
                    dropout_to_zero_ms=round((zero-cut)*1000, 1),
                    dropout_to_disarmed_ms=round((disarmed-cut)*1000, 1),
                    dropout_to_exit_ms=round((last-cut)*1000, 1))
    if len(results) != len(route) or stats["arrived"] != len(route):
        raise RuntimeError("方环未走完")
    first, end = results[0], results[-1]
    gap = math.hypot(end["x_mm"]-first["x_mm"], end["y_mm"]-first["y_mm"])
    yaw = end["yaw_deg"]-first["yaw_deg"]
    return dict(stats, waypoints=results, elapsed_s=round(last-start, 2),
                closure_mm=round(gap, 2), closure_deg=round(yaw, 3),
                passed=gap <= 10. and abs(yaw) <= 2. and results[1]["error_mm"] <= 10.)


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, help="可选的全新虚拟串口事件日志路径")
    result = run(log=parser.parse_args().log)
    print(json.dumps(result, ensure_ascii=False), flush=True)
    sys.exit(0 if result["passed"] else 1)
