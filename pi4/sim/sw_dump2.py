#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_dump2.py -- 用 Component2::GetTotalTransform2 重 dump（组件→根总变换）

对照 sw_dump.py（Transform2 相对父 + 手工级联），定位嵌套子装配摆位错误。
同时做塔 STL 轴系校准分析：塔 STL bbox 经塔组件总变换 vs 塔内组件根位置。
"""
import json
import os
import sys

import numpy as np
import win32com.client

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sw_export import _get


def main():
    swApp = win32com.client.Dispatch("SldWorks.Application")
    # 找总装
    asm_path = None
    for d in (_get(swApp, "GetDocuments") or ()):
        p = _get(d, "GetPathName") or ""
        if p.lower().endswith(".sldasm") and "总装" in os.path.basename(p):
            asm_path = p
            break
    if not asm_path:
        sys.exit("找不到总装配")
    aerr = 0
    try:
        _get(swApp, "ActivateDoc3", asm_path, True, 0, aerr)
    except Exception:
        pass
    doc = swApp.ActiveDoc
    print("[dump2] 文档:", _get(doc, "GetPathName"))

    rows = []

    def walk(comp, depth):
        try:
            name = _get(comp, "Name2") or ""
        except Exception:
            return
        # GetTotalTransform2：组件 → 根装配（SW 保证语义）
        for attr in ("GetTotalTransform2", "TotalTransform2", "Transform2"):
            try:
                mt = _get(comp, attr)
                if mt is not None:
                    break
            except Exception:
                mt = None
        a = mt.ArrayData
        # ArrayData 0..8 旋转行主序，9..11 平移(米)（sw_dump 实证）
        T = [[a[0], a[1], a[2], a[9] * 1000.0],
             [a[3], a[4], a[5], a[10] * 1000.0],
             [a[6], a[7], a[8], a[11] * 1000.0],
             [0.0, 0.0, 0.0, 1.0]]
        rows.append({"name": name, "depth": depth, "T": T,
                     "attr": attr})
        try:
            for ch in (_get(comp, "GetChildren") or ()):
                walk(ch, depth + 1)
        except Exception:
            pass

    for c in (_get(doc, "GetComponents", True) or ()):
        walk(c, 0)

    out = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "sw_total_world.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump({"doc": _get(doc, "GetPathName"), "components": rows},
                  f, ensure_ascii=False, indent=1)
    print("[dump2] %d 组件 → %s" % (len(rows), out))

    # ---- 对照分析 ----
    total = {r["name"]: np.array(r["T"], float) for r in rows
             if r["attr"] == "GetTotalTransform2"}
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "sw_assembly_world.json"), encoding="utf-8") as f:
            old = {c["name"]: np.array(c["T"], float)
                   for c in json.load(f)["components"]}
    except Exception:
        old = {}

    print("\n[dump2] 关键组件 GetTotalTransform2 vs 级联(Transform2)对照：")
    for name in ["物块放置圆盘1005-1", "夹抓1005改-1",
                 "滑轨立柱1005-1/同步带压板1005-1",
                 "滑轨立柱1005-1/6mm同步带压板1005-1",
                 "滑轨立柱1005-1/滑台1005-1",
                 "滑轨立柱1005-1/夹抓1005改-1",
                 "滑轨立柱1005-1/滑轨底座1005-1",
                 "底盘1005-1/云台旋转底盘1005-1"]:
        w = total.get(name)
        o = old.get(name)
        if w is None:
            print("  %-40s GetTotalTransform2 缺失(attr=%s)"
                  % (name, next((r["attr"] for r in rows
                                 if r["name"] == name), "?")))
            continue
        ws = "(%.1f, %.1f, %.1f)" % (w[0, 3], w[1, 3], w[2, 3])
        os_ = ("(%.1f, %.1f, %.1f)" % (o[0, 3], o[1, 3], o[2, 3])
               if o is not None else "无")
        diff = "" if o is None else " d=%.1f" % float(
            np.linalg.norm(w[:3, 3] - o[:3, 3]))
        print("  %-40s total=%s cascade=%s%s" % (name, ws, os_, diff))

    # ---- 塔 STL 轴系校准：塔总成 STL bbox 经 total 变换 vs 塔内组件根位置 ----
    import struct
    stl = r"D:\gongchuang\sw模型\仿真模型\塔总成1005.STL"
    if os.path.exists(stl):
        with open(stl, "rb") as f:
            head = f.read(84)
            n = struct.unpack("<I", head[80:84])[0]
            data = np.frombuffer(f.read(n * 50), dtype=np.uint8).reshape(n, 50)
            v = data[:, 12:48].copy().view("<f4").reshape(-1, 3)
        W = total.get("滑轨立柱1005-1")
        if W is not None:
            wc = v @ W[:3, :3].T + W[:3, 3]
            print("\n[dump2] 塔 STL 经 GetTotalTransform2 后 bbox：")
            print("  x[%7.1f,%7.1f] y[%7.1f,%7.1f] z[%7.1f,%7.1f]"
                  % (wc[:, 0].min(), wc[:, 0].max(),
                     wc[:, 1].min(), wc[:, 1].max(),
                     wc[:, 2].min(), wc[:, 2].max()))
            for nm in ["滑轨立柱1005-1/滑轨底座1005-1",
                       "滑轨立柱1005-1/滑台1005-1",
                       "滑轨立柱1005-1/夹抓1005改-1"]:
                w2 = total.get(nm)
                if w2 is not None:
                    print("  %s 根位置 (%.1f, %.1f, %.1f)"
                          % (nm.split("/")[-1], w2[0, 3], w2[1, 3], w2[2, 3]))
            # 三种轴变换假设下的塔 STL bbox 对照
            print("\n[dump2] 塔 STL 轴假设检验（STL 顶点 → 假设文档系 → total 变换）：")
            variants = {
                "原样(文档=STL)": lambda p: p,
                "z-up→y-up (x,z,-y)": lambda p: np.stack(
                    [p[:, 0], p[:, 2], -p[:, 1]], axis=1),
                "y-up→z-up (x,-z,y)": lambda p: np.stack(
                    [p[:, 0], -p[:, 2], p[:, 1]], axis=1),
            }
            for label, fn in variants.items():
                pv = fn(v.astype(float))
                wc2 = pv @ W[:3, :3].T + W[:3, 3]
                # 组件根位置落在 STL bbox 内的比例
                pts = np.array([total[k][:3, 3] for k in total
                                if k.startswith("滑轨立柱1005-1/")])
                if len(pts):
                    lo, hi = wc2.min(axis=0), wc2.max(axis=0)
                    inside = ((pts >= lo - 5) & (pts <= hi + 5)).all(axis=1)
                    print("  %-22s 塔bbox z[%7.1f,%7.1f] 组件落内 %d/%d"
                          % (label, lo[2], hi[2], inside.sum(), len(pts)))


if __name__ == "__main__":
    main()
