#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_dump.py -- 从正在运行的 SolidWorks 读总装配的组件变换树（COM 桥）

前置：SolidWorks 已启动，且总装配是当前活动文档。
跑法：python sw_dump.py --out sw_assembly.json

输出 JSON：
    doc         活动装配文档路径
    components  组件树（深度优先）：
        name    组件名（SW 格式 "文件名-实例号"）
        path    零件/子装配文件全路径
        parent  父组件 name（顶层为 null）
        depth   层级（0=顶层）
        T       相对父的 4x4 行主序变换（平移已 ×1000 转 mm）

只导出"相对父"的原始变换，不在这里累计——级联留给 geometry/viewer，
避免脚本里再做一次可能猜错的变换约定。旋转矩阵列向量即 SW 组件的
x/y/z 轴在父装配系下的方向。

这是仿真器配套工具：读的是用户 SW 里的真实装配关系，
不产生任何写入（不存盘、不改模型）。
"""
import argparse
import json
import math
import sys

import numpy as np
import win32com.client


def _get(obj, name, *args):
    """pywin32 动态绑定下 SW 的无参方法/属性二义，统一自适应。"""
    v = getattr(obj, name)
    if callable(v):
        return v(*args)
    return v


def cascade(rows):
    """相对父 → 相对根：沿 parent 链级联 4x4。返回 name -> 4x4 ndarray（mm）。"""
    by_name = {r["name"]: r for r in rows}
    world = {}

    def resolve(name, stack=()):
        if name in world:
            return world[name]
        r = by_name[name]
        T = np.array(r["T"], float)
        p = r["parent"]
        if p is None or p not in by_name:
            world[name] = T
        else:
            world[name] = resolve(p, stack + (name,)) @ T
        return world[name]

    for r in rows:
        resolve(r["name"])
    return world


def walk(comp, parent_name, rows, depth):
    try:
        name = _get(comp, "Name2")
    except Exception:
        return
    mt = comp.Transform2
    a = mt.ArrayData
    # SW MathTransform.ArrayData 实测（总装1005 验证）：0..8 = 旋转 3x3（行主序），
    # 9..11 = 平移（米）。z 值合理性交叉验证：物块 48.1 / 屏 44.9 / pi壳 33mm。
    T = [[a[0], a[1], a[2], a[9] * 1000.0],
         [a[3], a[4], a[5], a[10] * 1000.0],
         [a[6], a[7], a[8], a[11] * 1000.0],
         [0.0, 0.0, 0.0, 1.0]]
    try:
        path = _get(comp, "GetPathName") or ""
    except Exception:
        path = ""
    rows.append({"name": name, "path": path, "parent": parent_name,
                 "depth": depth, "T": T})
    try:
        children = _get(comp, "GetChildren") or ()
    except Exception:
        children = ()
    for ch in children:
        walk(ch, name, rows, depth + 1)


def main():
    ap = argparse.ArgumentParser(description="SW 总装配组件变换树导出")
    ap.add_argument("--out", default="sw_assembly.json")
    ap.add_argument("--cascade", default=None,
                    help="附加输出：根系级联变换 JSON 路径（--cascade-out 或同 --out）")
    ap.add_argument("--cascade-out", default=None)
    args = ap.parse_args()

    try:
        swApp = win32com.client.Dispatch("SldWorks.Application")
    except Exception as e:
        sys.exit("[sw_dump] 连不上 SolidWorks COM：%s（确认 SW 已启动）" % e)

    doc = swApp.ActiveDoc
    if doc is None:
        sys.exit("[sw_dump] SW 没有打开的文档——请打开总装配并置为活动窗口")
    # pywin32 动态绑定对无参 propget/方法会二义：GetType 有时是属性有时是方法
    dtype = doc.GetType
    if callable(dtype):
        dtype = dtype()
    if dtype != 2:
        sys.exit("[sw_dump] 活动文档不是装配体（type=%d，1=零件 2=装配）"
                 "——请切到总装配窗口" % dtype)

    rows = []
    for c in (_get(doc, "GetComponents", True) or ()):
        walk(c, None, rows, 0)

    if not rows:
        sys.exit("[sw_dump] 装配体里没读到组件（被轻化/隐藏？请在 SW 里还原）")

    with open(args.out, "w", encoding="utf-8") as f:
        json.dump({"doc": _get(doc, "GetPathName"), "components": rows},
                  f, ensure_ascii=False, indent=1)

    print("[sw_dump] %d 组件 → %s" % (len(rows), args.out))
    print("[sw_dump] 文档: %s" % _get(doc, "GetPathName"))
    for r in rows:
        t = r["T"]
        ind = "  " * r["depth"]
        print("  %s%-42s t=(%9.1f, %9.1f, %9.1f)"
              % (ind, r["name"], t[0][3], t[1][3], t[2][3]))

    # ---- 级联到根系 + 接地一致性自检 ----
    world = cascade(rows)
    cpath = args.cascade_out or (args.cascade or
                                 args.out.replace(".json", "_world.json"))
    with open(cpath, "w", encoding="utf-8") as f:
        json.dump({"doc": _get(doc, "GetPathName"),
                   "frame": "SW装配系 x/y地面 z上 mm，组件根系变换",
                   "components": [
                       {"name": r["name"], "path": r["path"],
                        "depth": r["depth"],
                        "T": np.asarray(world[r["name"]]).tolist()}
                       for r in rows]},
                  f, ensure_ascii=False, indent=1)
    print("\n[sw_dump] 根系级联 → %s" % cpath)

    # 接地锚点：麦轮轴（联轴器）与 58mm 全向轮（半径 29）的轮底 z
    print("\n[sw_dump] 接地一致性检查（根系 z，轮底 = 轴心 z - 半径）：")
    for pat, radius in (("联轴器", 40.0), ("58mm全向轮", 29.0)):
        for r in rows:
            if pat in r["name"] and r["depth"] <= 2:
                w = world[r["name"]]
                zc = w[2, 3]
                print("  %-50s z=%9.1f 底=%9.1f"
                      % (r["name"], zc, zc - radius))
    # 旋转非单位阵的子装配（怀疑倒置/旋转嵌入的）
    print("\n[sw_dump] 顶层组件旋转角（绕 z，deg）与迹（判断是否旋转嵌入）：")
    for r in rows:
        if r["depth"] == 0:
            W = world[r["name"]]
            R = W[:3, :3]
            trace = np.trace(R)
            ang = math.degrees(math.acos(max(-1.0, min(1.0,
                              (trace - 1.0) / 2.0))))
            if ang > 1.0:
                print("  %-42s 旋转=%.1f° trace=%.3f"
                      % (r["name"], ang, trace))


if __name__ == "__main__":
    main()
