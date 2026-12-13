#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""extract_diff.py -- 从差分 STL 提取动件三角面（根系坐标）

A−B 三角面差 = B 中被隐藏的动件几何（根系坐标真值）。
输出：动件 STL（root 系）+ bbox 报告。
"""
import struct
import sys

import numpy as np

OUT = r"D:\gongchuang\sw模型\仿真模型"


def load_tris(path):
    with open(path, "rb") as f:
        head = f.read(84)
        n = struct.unpack("<I", head[80:84])[0]
        data = np.frombuffer(f.read(n * 50), dtype=np.uint8).reshape(n, 50)
        # 每三角：法线 12B + 9 顶点 float + attr 2B
        verts = data[:, 12:48].copy().view("<f4").reshape(-1, 3, 3)
        attrs = data[:, 48:50].copy().view("<u2").reshape(-1)
        return verts, attrs


def tri_key(verts_row):
    """三角面指纹：顶点排序后取 hash（浮点量化）。"""
    v = np.round(np.sort(verts_row, axis=0) * 1000).astype(np.int64)
    return hash(v.tobytes())


def diff_tris(path_a, path_b):
    va, aa = load_tris(path_a)
    vb, ab = load_tris(path_b)
    ka = set(tri_key(t) for t in va)
    kb = set(tri_key(t) for t in vb)
    only_a = [i for i, t in enumerate(va) if tri_key(t) not in kb]
    return va[only_a]


def save_stl(tris, path):
    n = len(tris)
    with open(path, "wb") as f:
        f.write(b"\0" * 80)
        f.write(struct.pack("<I", n))
        for t in tris:
            normal = np.cross(t[1] - t[0], t[2] - t[0])
            nl = np.linalg.norm(normal)
            normal = normal / nl if nl > 0 else normal
            f.write(struct.pack("<3f", *normal))
            for v in t:
                f.write(struct.pack("<3f", *v))
            f.write(struct.pack("<H", 0))


def main():
    jobs = [
        ("grip_root.STL", "diff_car_all.stl", "diff_no_grip.stl"),
        ("lift_root.STL", "diff_no_grip.stl", "diff_no_lift.stl"),
        ("extend_root.STL", "diff_no_lift.stl", "diff_no_extend.stl"),
        ("gimbal_root.STL", "diff_no_extend.stl", "diff_body.stl"),
    ]
    for out, a, b in jobs:
        tris = diff_tris(OUT + "\\" + a, OUT + "\\" + b)
        path = OUT + "\\" + out
        save_stl(tris, path)
        mn, mx = tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)
        print("%-18s tris=%-6d x[%8.1f,%8.1f] y[%8.1f,%8.1f] z[%8.1f,%8.1f]"
              % (out, len(tris), mn[0], mx[0], mn[1], mx[1], mn[2], mx[2]))


if __name__ == "__main__":
    main()
