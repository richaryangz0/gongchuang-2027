"""手推标定两路 OPS9 和 MPU6050。只读取 v2 遥测，全程不发控制帧。"""
import argparse
import json
import math
from pathlib import Path
import statistics
import struct
import time

from f407_link import Client, SerialPort, ENCODER, IMU, STATUS, status


def sample(client, seconds, boot, *, stationary=False):
    counts, rates = [], []
    last_status = None
    start = time.monotonic()

    def observe(kind, seq, data):
        nonlocal last_status
        if kind == STATUS:
            st = status(data)
            if (st["boot_id"] != boot or st["state"] or st["faults"] or
                    not st["capabilities"] & 2 or any(st["wheel"])):
                raise ValueError("407 重启、会话活跃、IMU 无效或固件故障")
            last_status = time.monotonic()
        if kind == ENCODER:
            stamp, a, b, _, _, _, reserved = struct.unpack("<IiiIIHH", data)
            if reserved:
                raise ValueError("编码器帧格式不符")
            if stationary and counts and any(
                    abs(((v-counts[0][i]+2**31) % 2**32) - 2**31) > 10
                    for i, v in enumerate((a, b), 1)):
                raise ValueError("静置期间测量轮移动")
            counts.append((stamp, a, b))
        if kind == IMU:
            stamp, _, _, _, _, _, gz, _, _ = struct.unpack("<I7hH", data)
            rates.append((stamp, gz / 65.5))

    while time.monotonic() - start < seconds:
        client.poll(observe)
        if time.monotonic() - (last_status or start) > .15:
            raise ValueError("STATUS 断流")
    if last_status is None:
        raise ValueError("缺失 STATUS")
    for samples in (counts, rates):
        if len(samples) < seconds*150 or any(
                not 0 < ((b[0]-a[0]) & 0xffffffff) <= 30000 for a, b in zip(samples, samples[1:])):
            raise ValueError("采样不足或时间戳异常")
        if ((samples[-1][0]-samples[0][0]) & 0xffffffff) < (seconds-.1)*1e6:
            raise ValueError("采样时间覆盖不足")
    delta = [((counts[-1][i]-counts[0][i]+2**31) % 2**32) - 2**31 for i in (1, 2)]
    angle = sum((a[1]+b[1])*.5*((b[0]-a[0]) & 0xffffffff)*1e-6 for a, b in zip(rates, rates[1:]))
    duration = ((rates[-1][0]-rates[0][0]) & 0xffffffff)*1e-6
    if stationary:
        halves = (rates[:len(rates)//2], rates[len(rates)//2:])
        first, second = (statistics.mean(g for _, g in group) for group in halves)
        if (abs(first-second) > .05 or statistics.pstdev(g for _, g in rates) > .5 or
                abs(angle/duration) > 10.):
            raise ValueError("静置零偏不稳定，请检查振动、温漂和采样")
    return dict(delta=delta, angle=angle, seconds=duration,
                noise=statistics.pstdev(g for _, g in rates), frames=[len(counts), len(rates)])


def solve(runs, distance_mm, degrees):
    still, front, right, turn, back = runs
    bias = still["angle"]/still["seconds"]
    if max(map(abs, still["delta"])) > 10 or still["noise"] > 1 or abs(bias) > 10:
        raise ValueError("静置样本异常")
    f = int(abs(front["delta"][1]) > abs(front["delta"][0]))
    scales = []
    for run, axis in ((front, f), (right, 1-f)):
        delta = run["delta"][axis]
        if (not delta or abs(run["delta"][1-axis]) > abs(delta)*.1 or
                abs(run["angle"]-bias*run["seconds"]) > 3):
            raise ValueError("平移时串轴、偏航过大或没有计数")
        scale = distance_mm / 1000 / delta
        if not .00002 <= abs(scale) <= .00008:
            raise ValueError("每计数距离异常，核对推行距离与轮子压紧状态")
        scales.append(scale)
    angles = [r["angle"]-bias*r["seconds"] for r in (turn, back)]
    if angles[0]*angles[1] >= 0 or abs(sum(angles)) > degrees*.05:
        raise ValueError("双向旋转的符号或幅值不一致")
    gain = 2*degrees/(angles[0]-angles[1])
    if not .8 <= abs(gain) <= 1.2:
        raise ValueError("陀螺积分与独立角度基准不一致")
    arms = []
    for axis, scale in zip((f, 1-f), scales):
        a, b = (r["delta"][axis]*scale / math.radians(degrees) for r in (turn, back))
        if abs(a+b) > .01 or abs(a-b) > .5:
            raise ValueError("双向偏航补偿不一致，检查旋转中心")
        arms.append((a-b)/2)
    return [f, *scales, *arms, bias, gain]


def update_bias(config, new_bias):
    """只替换 chassis-v1 的原始 gz 零偏（°/s），保留轮序、比例、杆臂、增益和极性。"""
    fields = config.split()
    if (len(fields) != 12 or fields[0] != "chassis-v1" or fields[1] not in ("0", "1")
            or any(v not in ("1", "+1", "-1") for v in fields[8:])):
        raise ValueError("需要有效的 chassis-v1 标定文件")
    front, right, arm_f, arm_r, old, gain = map(float, fields[2:8])
    if not (all(.00002 <= abs(v) <= .00008 for v in (front, right))
            and abs(arm_f) <= .25 and abs(arm_r) <= .25 and .8 <= abs(gain) <= 1.2
            and abs(old) <= 10 and abs(new_bias) <= 10):
        raise ValueError("标定参数超出底盘程序范围")
    fields[6] = format(new_bias, ".10g")
    return " ".join(fields[:8])+"\n"+" ".join(fields[8:])+"\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True)
    ap.add_argument("--distance-mm", type=float, default=300)
    ap.add_argument("--degrees", type=float, default=90)
    inputs = ap.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--signs", help="按左前、右前、左后、右后填实测推算的前进极性，如 +-+-")
    inputs.add_argument("--bias-from", type=Path, help="静置 6 s，只复核零偏并另写一份配置")
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if ((args.signs is not None and (len(args.signs) != 4 or set(args.signs) - set("+-")))
            or not 150 <= args.distance_mm <= 1000
            or not 45 <= args.degrees <= 180 or args.output.exists()):
        ap.error("请使用四个 +/-、150–1000 mm、45–180° 和新文件名")
    transport = SerialPort(args.port)
    try:
        client = Client(transport)
        boot = client.expect(lambda s: s["state"] == 0 and s["capabilities"] & 2)["boot_id"]
        if args.bias_from:
            config = args.bias_from.read_text(encoding="ascii")
            print("保持车体静止，正在只读采样 6 秒", flush=True)
            still = sample(client, 6., boot, stationary=True)
            bias = still["angle"]/still["seconds"]
            updated = update_bias(config, bias)
            with args.output.open("x", encoding="ascii") as f:
                f.write(updated)
            print(json.dumps(dict(boot=boot, previous_dps=float(config.split()[6]),
                                  measured_dps=bias, output=str(args.output), **still)))
            return
        runs = []
        for action in ("保持静止", f"向前推 {args.distance_mm} mm", f"向右推 {args.distance_mm} mm",
                       f"从上方看顺时针绕中心转 {args.degrees}°", f"逆时针转回 {args.degrees}°"):
            input(f"{action}。就位后按回车，看到开始后执行，6 秒内完成并停稳。")
            transport.port.reset_input_buffer()
            client.decoder.buf.clear()
            print("开始", flush=True)
            runs.append(sample(client, 6., boot))
            print("采样结束", json.dumps(runs[-1]))
    finally:
        transport.close()
    values = solve(runs, args.distance_mm, args.degrees)
    with args.output.open("x", encoding="ascii") as f:
        print("chassis-v1", *values, file=f)
        print(*(1 if s == "+" else -1 for s in args.signs), file=f)
    print("已写入", args.output)


if __name__ == "__main__":
    main()
