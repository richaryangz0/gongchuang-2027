"""#98 同入口底盘验收。只运行新建 PTY 或读取本地 EVLOG，不接收设备路径。"""
import argparse
from contextlib import closing
import csv
import json
import math
from pathlib import Path
import subprocess
import time

from field_profile import FIELD_CONFIG, field_plant
from f407sim import STATE_ARMED, STATE_DISARMED, STEPS_PER_MOTOR_REV, WHEEL_RADIUS_M
from sim_main import NAV_BIN
from transport import PtyLink


def audit(path):
    """按线上序号对比写入与 STATUS 给定回显。末段位移只用 Pi 记录的里程计。"""
    sent, echoes, poses, legs = {}, [], [], []
    armed = 0
    end = None
    with path.open(encoding="ascii") as f:
        if f.readline().strip() != "# EVLOG v1 src=pi run=chassis mono=us":
            raise ValueError("需要底盘会话日志")
        for kind, stamp, source, seq, *data in csv.reader(f):
            if source == "pi:link":
                if kind == "C":
                    if seq in sent:
                        raise ValueError("本工具只分析单次短路线，不跨序号回绕")
                    sent[seq] = (int(stamp), tuple(map(int, data[1:])))
                elif kind == "F" and int(data[0]) == STATE_ARMED and any(map(int, data[3:])):
                    echoes.append((seq, tuple(map(int, data[3:]))))
                elif kind == "E" and data[0] == "SESSION_ARMED":
                    armed += 1
            elif source == "pi:chassis" and kind == "E":
                fields = dict(v.split("=") for v in data[1].split(";"))
                if data[0] == "LEG_BEGIN":
                    poses = []
                elif data[0] == "LEG_END":
                    legs.append(int(fields["index"]))
                elif data[0] == "CHASSIS_SAMPLE":
                    poses.append((int(stamp), float(fields["x_m"]), float(fields["y_m"])))
                elif data[0] == "CHASSIS_END":
                    end = fields
    if not poses or not sent or not end or armed != 1 or legs != list(range(1, len(legs)+1)):
        raise ValueError("底盘日志不完整或包含多个会话")
    matched = sum(seq in sent and sent[seq][1] == target for seq, target in echoes)
    t, x, y = poses[-1]
    start, x0, y0 = next(p for p in poses if p[0] >= t-2_000_000)
    last_half = [(u, v) for ts, u, v in poses if ts >= t-500_000]
    # FL/FR/RL/RR 的安装极性为 + - + -，映射到车体系前/右。
    wheels = [(a, -b, c, -d) for ts, (a, b, c, d) in sent.values() if start <= ts <= t]
    diagonal = sum(min(abs(a), abs(d)) > 300 and max(abs(b), abs(c)) < 50
                   and a*d > 0 for a, b, c, d in wheels)
    k = math.tau*WHEEL_RADIUS_M*1000/(4*STEPS_PER_MOTOR_REV*max(1, len(wheels)))
    return dict(completed=len(legs), reached=bool(int(end["reached"])),
                stopped=bool(int(end["stopped"])), matched=matched, unmatched=len(echoes)-matched,
                tail_s=(t-start)/1e6, tail_pi_mm=round(1000*math.hypot(x-x0, y-y0), 3),
                last_500ms_peak_mm=round(1000*max(math.hypot(x-u, y-v) for u,v in last_half), 3),
                tail_commands=len(wheels), tail_fl_rr=diagonal,
                tail_forward_mm_s=round(k*sum(a+b+c+d for a, b, c, d in wheels), 2),
                tail_right_mm_s=round(k*sum(a-b-c+d for a, b, c, d in wheels), 2))


def run(scenario, path, side_mm=1600):
    """独立评分。只向 Pi 发送虚拟 407 的上行字节，不提供模型真值。"""
    sim = field_plant(None, chassis_only=True)
    square = scenario in ("square", "gyro")
    if scenario == "gyro":
        # 灵敏度偏差假设。传感器少读约 1.5%，Pi 标定文件不变。
        sim.gyro_gain *= 1.015
    elif scenario not in ("square", "nudge", "blocked"):
        raise ValueError("未知场景")
    route = (["--forward-mm", str(side_mm), "--yaw-deg", "90"]*4 if square
             else ["--forward-mm", "100"])
    nudged = False
    with closing(PtyLink()) as link, subprocess.Popen(
            [NAV_BIN.with_name("motion_main"), "--chassis-route", link.path, FIELD_CONFIG,
             path, *route], stdout=subprocess.PIPE, stderr=subprocess.PIPE) as proc:
        start = last = time.monotonic()
        try:
            while proc.poll() is None:
                now = time.monotonic()
                if now-start > (160. if square else 10.):
                    raise TimeoutError("虚拟底盘进程未退出")
                if not square and not nudged and sim.pose[1] >= .091:
                    # 最后约 9 mm 处横向扰动 9 mm，测量轮也应观测到它。
                    sim.pose[0] -= .009
                    sim.pod_disp[1] -= 9.
                    nudged = True
                    if scenario == "blocked":
                        sim.slip = 1.  # 只构造“给定存在但位移停滞”，不推断物理原因
                link.send(b"".join(sim.tick(now, now-last)))
                last = now
                sim.feed(link.recv(), now)
                time.sleep(.001)
            out, err = proc.communicate()
        finally:
            if proc.poll() is None:
                proc.kill()
    if proc.returncode not in (0, 1) or not out or (not square and not nudged):
        raise RuntimeError(err.decode() or "虚拟试验未执行")
    result = json.loads(out)
    trace = audit(path)
    forward, right, yaw = sim.pose[1], sim.pose[0], -sim.pose[2]
    xy = 1000*math.hypot(forward-(0. if square else .1), right)
    angle = math.degrees(yaw-(math.tau if square else 0.))
    stopped = (result["stopped"] and trace["stopped"] and not sim.faults and not sim.token
               and sim.state == STATE_DISARMED and not any(sim.targets) and not any(sim.wheel_steps))
    passed = (proc.returncode == 0 and result["reached"] and trace["reached"] and stopped
              and trace["completed"] == len(route)//2 and trace["matched"] and not trace["unmatched"]
              and not result["crc_errors"] and xy <= 10. and abs(angle) <= 2.)
    return dict(scenario=scenario, pi=result, trace=trace, reason=err.decode().strip(),
                model_xy_error_mm=round(xy, 3), model_yaw_error_deg=round(angle, 3),
                stop_verified=stopped, passed=bool(passed))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scenario", choices=("square", "gyro", "nudge", "blocked", "audit"))
    parser.add_argument("log", type=Path, help="audit 只读已有文件，其他场景必须给新日志路径")
    parser.add_argument("--side-mm", type=int, default=1600)
    args = parser.parse_args()
    if args.scenario == "audit":
        print(json.dumps(audit(args.log)))
        return
    if not 100 <= args.side_mm <= 1600:
        parser.error("方环边长须在 100..1600 mm 内")
    if args.log.exists():
        parser.error("日志已存在")
    result = run(args.scenario, args.log, args.side_mm)
    print(json.dumps(result, ensure_ascii=False))
    raise SystemExit(0 if result["passed"] else 1)


if __name__ == "__main__":
    main()
