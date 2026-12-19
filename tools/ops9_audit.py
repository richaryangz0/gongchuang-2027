"""离线复核逐拍 OPS9 + MPU6050 录制，单位 mm。只打印结果，不写入底盘配置。"""
import argparse
import json
import math
from pathlib import Path
import statistics
import subprocess

BIN = Path(__file__).resolve().parents[1]/"pi4/motion/build/ops9_replay"


def delta(a, b):
    return (a-b+2**31) % 2**32 - 2**31


def index_window(edges):
    """Z 累计变化前后两拍的计数包围过零点。返回共同相位区间，跨零时起点大于终点。"""
    if len(edges) < 2:
        return None
    origin = edges[0][0]
    lo, hi = -2048, 2047
    for a, b, pulses in edges:
        start = (a-origin+2048) % 4096 - 2048
        step = delta(b, a)
        if pulses != 1 or abs(step) >= 2048:
            return []
        low, high = sorted((start, start+step))
        lo, hi = max(lo, low), min(hi, high)
    return [(origin+lo) % 4096, (origin+hi) % 4096] if lo <= hi else []


def load(path, start_s=0., end_s=math.inf):
    """兼容只读手推和动力 USB 双向记录。主机秒仅用来裁剪，不作积分时间。"""
    enc, imu, status = [], [], []
    with path.open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            if len(row) == 3:
                kind, time, v = row
            else:
                time, channel, key, _, v = row
                if channel != "rx":
                    continue
                kind = {17: "status", 19: "imu", 20: "encoder"}.get(key)
            if not start_s <= time <= end_s:
                continue
            if kind == "status":
                status.append((time, v))
            elif kind == "encoder":
                if len(v) != 7 or v[-1]:
                    raise ValueError("编码器字段不合法")
                enc.append((time, v))
            elif kind == "imu":
                if len(v) != 9:
                    raise ValueError("IMU 字段不合法")
                imu.append((time, v))
    if not status or len({s["boot_id"] for _, s in status}) != 1 or not status[0][1]["boot_id"]:
        raise ValueError("记录缺少有效启动号或跨重启")
    for stream, seq in ((enc, 5), (imu, 8)):
        if len(stream) < 2 or any((b[seq]-a[seq]) % 65536 != 1 or
                                  not 0 < delta(b[0], a[0]) <= 30000
                                  for (_, a), (_, b) in zip(stream, stream[1:])):
            raise ValueError("传感器缺帧或时戳异常")
    if (any(not s["capabilities"] & 2 for _, s in status)
            or any(not 0 <= b[0]-a[0] <= .15 for a, b in zip(status, status[1:]))
            or status[0][0]-enc[0][0] > .15 or enc[-1][0]-status[-1][0] > .15):
        raise ValueError("IMU 无效或 STATUS 断流")
    return enc, imu, status


def audit(path, cfg, start_s=0., end_s=math.inf):
    enc, imu, status = load(path, start_s, end_s)
    first, last = enc[0][1], enc[-1][1]

    def moved(v, base):
        return any(abs(delta(v[k], base[k])) > 3 for k in (1, 2))

    begin = next((v[0] for _, v in enc if moved(v, first)), None)
    end = next((v[0] for _, v in reversed(enc) if v[1:3] != last[1:3]), None)
    if (begin is None or end is None or delta(begin, first[0]) < 1300000 or
            delta(last[0], end) < 750000 or delta(end, begin) <= 0):
        raise ValueError("缺少运动或静止端点，不用中断时的末帧标定")
    # 去掉长时间等候。尽量在手碰车之前估计一秒零偏，保留之后的扶正动作。
    preroll = min(4000000, delta(begin, first[0]))
    rates = {v[0]: v for _, v in imu}
    samples = []
    edges = [[], []]
    prev = first
    for _, v in enc:
        for k in (0, 1):
            if v[k+3] != prev[k+3]:
                edges[k].append((prev[k+1], v[k+1], delta(v[k+3], prev[k+3])))
        prev = v
        if delta(v[0], begin) < -preroll or delta(v[0], end) > 700000:
            continue
        if v[0] in rates:
            samples.append((*v[:3], *rates[v[0]][1:7]))
    if (not samples or delta(begin, samples[0][0]) < 1200000 or
            delta(samples[-1][0], end) < 600000):
        raise ValueError("同戳样本未覆盖起止点")
    payload = "".join(" ".join(map(str, row))+"\n" for row in samples)
    p = subprocess.run([BIN, cfg], text=True, input=payload, capture_output=True, timeout=10)
    if p.returncode:
        raise ValueError(p.stderr.strip() or "没有可积分的配对")
    out = json.loads(p.stdout)
    phases = [index_window(e) for e in edges]
    out.update(boot=status[0][1]["boot_id"], onset_us=begin,
               faults=sorted({s["faults"] for _, s in status}),
               raw_counts=[delta(last[k], first[k]) for k in (1, 2)],
               z_intervals=[[abs(delta(b[1], a[1])) for a, b in zip(e, e[1:])] for e in edges],
               z_phase_counts=phases,
               max_gap_us=max(delta(b[0], a[0]) for a, b in zip(samples, samples[1:])),
               passive=all(not (s["state"] or s["token"] or s["faults"] or any(s["wheel"]))
                           for _, s in status))
    return out


def fit(runs, axis):
    """给定同一投影轴的独立有符号标距，检查双向一致性。绝不丢弃冲突样本。"""
    if len({(r["boot"], r["onset_us"]) for r, _ in runs}) != len(runs):
        raise ValueError("不能重复使用同一段记录")
    values = []
    for r, ref in runs:
        n, base = r["projected_counts"][axis], r["base_mm"][axis]
        if [] in r["z_phase_counts"]:
            raise ValueError("Z 相无法用同一过零相位解释，请检查反向经过、接线或采样")
        if (not r["passive"] or not math.isfinite(ref) or abs(ref) < 300 or
                abs(n) < 100 or ref*r["center_mm"][axis] <= 0 or
                abs(r["yaw_deg"]) > 1 or r["peak_deg"] > 5 or
                abs(r["center_mm"][1-axis]) > .05*abs(ref)):
            raise ValueError("需要只读、≥300 mm、转角及串轴受控的有效记录")
        scale = (ref-base)/n
        if not .02 <= abs(scale) <= .08:
            raise ValueError("标距与比例不相容")
        values.append(scale)
    if any(sum(sign*ref > 0 for _, ref in runs) < 3 for sign in (-1, 1)):
        raise ValueError("两个方向各需至少三趟")
    median = statistics.median(values)
    if abs(median) < .02 or (max(values)-min(values)) > .02*abs(median):
        raise ValueError("双向比例极差超过中位数的 2%，保留原标定")
    # 留一法。验收点不能参与自己的比例拟合。
    residuals = [r["base_mm"][axis]+r["projected_counts"][axis] *
                 statistics.median(values[:k]+values[k+1:])-ref
                 for k, (r, ref) in enumerate(runs)]
    if any(abs(d) > .01*abs(ref) for d, (_, ref) in zip(residuals, runs)):
        raise ValueError("留一预测误差超过 1%，保留原标定")
    return dict(candidate_mm_per_count=median, held_out_errors_mm=residuals)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("config", type=Path)
    ap.add_argument("logs", nargs="+", type=Path)
    ap.add_argument("--axis", choices=["forward", "right"], default="right")
    ap.add_argument("--reference-mm", type=float, nargs="+", help="逐趟有符号投影距离，前/右为正")
    ap.add_argument("--start-s", type=float, default=0.)
    ap.add_argument("--end-s", type=float, default=math.inf)
    ap.add_argument("--fit", action="store_true")
    args = ap.parse_args()
    refs = args.reference_mm
    if (refs and (len(refs) != len(args.logs) or not all(map(math.isfinite, refs)))) or (args.fit and not refs):
        ap.error("请逐一提供每个日志的标距")
    axis = int(args.axis == "right")
    runs = []
    try:
        for k, path in enumerate(args.logs):
            r = audit(path, args.config, args.start_s, args.end_s)
            if refs:
                r["error_mm"] = r["center_mm"][axis]-refs[k]
                runs.append((r, refs[k]))
            print(json.dumps(dict(file=path.name, **r), ensure_ascii=False))
        if args.fit:
            print(json.dumps(fit(runs, axis)))
    except (ValueError, OSError, KeyError, TypeError, subprocess.TimeoutExpired) as exc:
        ap.error(str(exc))


if __name__ == "__main__":
    main()
