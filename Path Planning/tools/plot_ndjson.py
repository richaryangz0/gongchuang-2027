#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""tools/plot_ndjson.py —— 回放 vision_main 的 NDJSON 遥测，画轨迹与航点（决策 #27 离线端）

用法:
    python3 tools/plot_ndjson.py /tmp/t5.ndjson [-o out.png]

输入行格式（见 include/vision/telemetry.h）:
    {"type":"map","points":[[x,y],...]}
    {"type":"pose","t":..,"ts":..,"x":..,"y":..,"th":..}
    {"type":"cmd","t":..,"mode":..,"w":[..]}
    {"type":"event","t":..,"name":".."}
Python 3.10 语法基线（决策 #17）。
"""
import argparse
import json


def load(path):
    poses, waypoints, events = [], [], []
    with open(path, encoding="utf-8") as f:
        for ln, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except json.JSONDecodeError as e:
                print(f"警告: 第 {ln} 行不是合法 JSON（{e}），跳过")
                continue
            t = obj.get("type")
            if t == "pose":
                poses.append(obj)
            elif t == "map":
                waypoints = obj.get("points", [])
            elif t == "event":
                events.append(obj)
    return poses, waypoints, events


def main():
    ap = argparse.ArgumentParser(description="NDJSON 遥测回放画图")
    ap.add_argument("file", help="telemetry NDJSON 文件")
    ap.add_argument("-o", "--output", help="保存为 PNG（不给则弹窗显示）")
    args = ap.parse_args()

    import matplotlib

    if args.output:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    poses, waypoints, events = load(args.file)
    if not poses:
        print("没有 pose 数据可画")
        return

    xs = [p["x"] for p in poses]
    ys = [p["y"] for p in poses]
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.plot(xs, ys, "-", lw=1, color="#4477aa", label="EKF 轨迹")
    ax.plot(xs[0], ys[0], "go", ms=10, label="起点")
    ax.plot(xs[-1], ys[-1], "rs", ms=10, label="终点")
    if waypoints:
        wx = [w[0] for w in waypoints]
        wy = [w[1] for w in waypoints]
        ax.plot(wx, wy, "y--o", ms=8, label="关键点")
        for i, (x, y) in enumerate(waypoints):
            ax.annotate(str(i), (x, y), textcoords="offset points", xytext=(6, 6))
    for ev in events:
        idx = min(range(len(poses)), key=lambda i: abs(poses[i]["t"] - ev["t"]))
        ax.plot(xs[idx], ys[idx], "kx", ms=10)
        ax.annotate(ev["name"], (xs[idx], ys[idx]), fontsize=8)
    ax.set_aspect("equal")
    ax.grid(True)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"轨迹回放: {args.file}  ({len(poses)} 点)")
    ax.legend()
    if args.output:
        fig.savefig(args.output, dpi=120, bbox_inches="tight")
        print(f"已保存: {args.output}")
    else:
        plt.show()


if __name__ == "__main__":
    main()
