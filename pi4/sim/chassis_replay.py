"""离线复算 chassis_v2 的 EVLOG。只给内存中的虚拟 407 喂帧，不打开串口。"""
import argparse
import csv
import json
import math
from pathlib import Path
import struct

from f407sim import build_frame, STATE_ARMED, STATE_DISARMED, TYPE_CONTROL, TYPE_SESSION_CMD
from firmware import Firmware407


def read_trace(path):
    samples, commands, statuses = {}, {}, []
    end = None
    with path.open(encoding="ascii") as source:
        if source.readline().strip() != "# EVLOG v1 src=pi run=chassis mono=us":
            raise ValueError("需要 chassis_v2 的 EVLOG v1 文件")
        for row in csv.reader(source):
            kind, stamp, src, _, *data = row
            t = int(stamp)
            if kind == "F" and src == "pi:link":
                statuses.append((t, int(data[0]), int(data[1])))
            if src != "pi:chassis":
                continue
            if kind == "E" and data[0] == "CHASSIS_SAMPLE":
                fields = dict(item.split("=") for item in data[1].split(";"))
                values = [float(fields[k]) for k in ("x_m", "y_m", "yaw_rad", "w_cmd")]
                if t in samples or not all(map(math.isfinite, values)):
                    raise ValueError("重复采样或非法位姿")
                samples[t] = values
            elif kind == "E" and data[0] == "CHASSIS_END":
                end = dict(item.split("=") for item in data[1].split(";"))
            elif kind == "C":
                wheels = tuple(map(int, data[1:]))
                if (data[0] != "1" or len(wheels) != 4 or max(map(abs, wheels)) > 4000
                        or t in commands):
                    raise ValueError("非法或重复轮速目标")
                commands[t] = wheels
    arm = next((t for t, state, _ in statuses if state == STATE_ARMED), None)
    if not commands or samples.keys() != commands.keys() or arm is None:
        raise ValueError("缺少 ARMED、采样或同戳轮速指令")
    prev = arm
    for t in commands:
        if not 0 < t - prev <= 100_000:
            raise ValueError("目标时间倒退或超过控制节拍上限，不能插值补齐")
        prev = t
    return arm, [(t-arm, *samples[t], wheels) for t, wheels in commands.items()], statuses, end


def trace_diagnostics(arm, samples, statuses, limit):
    """仅依据 Pi 收到的状态、发出的目标。无法从 STATUS 判断具体 CAN 事务。"""
    disarm = fault = None
    for t, state, bits in statuses:
        if t < arm:
            continue
        if bits:
            fault = t
            break
        if state == STATE_DISARMED and disarm is None:
            disarm = t
    switches, peak_dw, peak_jump = 0, 0., 0
    for a, b in zip(samples, samples[1:]):
        peak_dw = max(peak_dw, abs(b[4]-a[4]))
        if bool(a[4]) != bool(b[4]):
            switches += 1
            peak_jump = max(peak_jump, max(abs(x-y) for x, y in zip(a[5], b[5])))
    return dict(first_fault_after_arm_ms=None if fault is None else (fault-arm)/1000.,
                first_fault_after_disarm_ms=None if fault is None or disarm is None
                else (fault-disarm)/1000.,
                heading_switches=switches, peak_delta_w_rad_s=round(peak_dw, 5),
                peak_switch_step_delta=peak_jump if switches else None,
                samples_at_wheel_limit=sum(max(map(abs, row[5])) == limit for row in samples))


def replay(path, *, fast=False, loss=(0., 0., 0., 0.)):
    """按原控制周期零阶保持目标。重建虚拟会话，不使用实机 token 或串口时序。"""
    if len(loss) != 4 or any(not 0 <= v <= 1 for v in loss):
        raise ValueError("四个轮的损失比例需在 0..1 之间")
    arm, samples, statuses, end = read_trace(path)
    sim = Firmware407(boot_id=1, fast=fast)
    sim.enable_wheel_bus(chassis_only=True, installed=True)
    sim.wheel_slip = loss
    sim.tick(0., 0.)
    sim.feed(build_frame(TYPE_CONTROL, 0, struct.pack("<BBHI", 1, 2, 0, 0)), 0.)

    def command(seq, wheels):
        data = struct.pack("<IBB4h3H", sim.token, 1, 0, *wheels, 0, 0, 0)
        return build_frame(TYPE_SESSION_CMD, seq, data)

    sim.feed(command(0, (0,)*4) +
             build_frame(TYPE_CONTROL, 1, struct.pack("<BBHI", 2, 2, 0, sim.token)), 0.)
    now, rows = 0, []
    for seq, (t, x, y, yaw, w, wheels) in enumerate(samples, 1):
        # 先积分上一目标，到样本时刻再给新目标。车体系前/右/顺时针为正。
        while now < t:
            dt = min(t-now, 1000)
            now += dt
            sim.tick(now*1e-6, dt*1e-6)
        right, forward, ccw = sim.pose
        rows.append(dict(t_s=t*1e-6, pi_x_mm=x*1000, pi_y_mm=y*1000,
                         pi_yaw_deg=math.degrees(yaw), model_x_mm=forward*1000,
                         model_y_mm=right*1000, model_yaw_deg=-math.degrees(ccw),
                         yaw_cmd_rad_s=w, peak_steps_s=max(map(abs, wheels))))
        sim.feed(command(seq, wheels), t*1e-6)
        if sim.faults or sim.reject_count or sim.state != STATE_ARMED:
            raise ValueError(f"虚拟 407 拒绝第 {seq} 组给定，检查快档选择和时间戳")

    peak = max(rows, key=lambda r: abs(r["pi_y_mm"]))
    final = rows[-1]
    return dict(samples=len(rows), fast=fast, loss=loss,
                status_faults=sorted({fault for _, _, fault in statuses}),
                # 老日志没有能力位和完整停车回执，不能用 DISARMED 推测停车。
                stopped=None if end is None else bool(int(end["stopped"])),
                peak_t_s=peak["t_s"], peak_x_mm=peak["pi_x_mm"], peak_y_mm=peak["pi_y_mm"],
                **trace_diagnostics(arm, samples, statuses, 2600 if fast else 1066),
                max_xy_gap_mm=max(math.hypot(r["pi_x_mm"]-r["model_x_mm"],
                                             r["pi_y_mm"]-r["model_y_mm"]) for r in rows),
                last_sample=final), rows


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("trace", type=Path)
    ap.add_argument("--fast", action="store_true", help="选择 2600 步/s 的虚拟 407")
    ap.add_argument("--loss", type=float, nargs=4, metavar=("FL", "FR", "RL", "RR"),
                    default=(0.,)*4, help="分别损失的滚动比例，默认均为零")
    ap.add_argument("--csv", type=Path, help="导出每个指令时刻的对照，文件须不存在")
    args = ap.parse_args()
    try:
        summary, rows = replay(args.trace, fast=args.fast, loss=args.loss)
        if args.csv:
            with args.csv.open("x", encoding="ascii", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
    except (ValueError, KeyError, IndexError, OSError) as exc:
        ap.error(str(exc))
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
