#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_diff_export.py -- 差分导出：动件几何以根系坐标直接提取

原理：总装文档 SaveAs STL = 根系坐标（车体静态实证）。
逐级隐藏动件并导出，两组 STL 的三角面差 = 被隐藏动件在根系坐标的几何。
夹爪/滑台/压板的位置、朝向全部是真值，不依赖任何变换语义推导。

输出：
    diff_car_all.stl      A=总装(藏物块)
    diff_no_grip.stl      B=A 再藏夹爪
    diff_no_lift.stl      C=B 再藏升降组
    diff_no_extend.stl    D=C 再藏伸缩组
    diff_body.stl         E=D 再藏云台（最终静态车体）
差分提取由 extract_diff.py 完成。
"""
import os
import sys
import threading

import win32com.client

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sw_export import _get, _variant_i4, _confirm_stl_prompt

OUT = r"D:\gongchuang\sw模型\仿真模型"
BLOCKS = ["比赛物块1005-1", "比赛物块1005-2", "比赛物块1005-3", "比赛物块1005-4"]
GRIP = ["夹抓1005改-1"]
LIFT = ["滑台1005-1", "滑块上1005-1", "滑块下1005-1", "同步带压板1005-1"]
EXTEND = ["6mm同步带压板1005-1", "滑台末端法兰1005-1", "滑块上远端轴1005-1"]
GIMBAL = ["云台旋转底盘1005-1"]


def set_visible(doc, base_names, visible):
    n = 0
    for c in (_get(doc, "GetComponents", False) or ()):
        try:
            name = _get(c, "Name2") or ""
        except Exception:
            continue
        if name.split("/")[-1] in base_names:
            try:
                cur = _get(c, "Visible")
                if callable(cur):
                    cur = cur()
                if bool(cur) != bool(visible):
                    setattr(c, "Visible", bool(visible))
                n += 1
            except Exception as e:
                print("  [warn] %s: %s" % (name, e))
    return n


def save_stl(doc, out_path):
    t = threading.Thread(target=_confirm_stl_prompt, daemon=True)
    t.start()
    try:
        _get(doc, "SaveAs3", out_path, 0, 0x3)
    except Exception as e:
        print("  SaveAs3 异常: %s" % e)
    t.join(3.0)
    ok = os.path.exists(out_path)
    print("  %s %s" % (out_path, "OK %d bytes" % os.path.getsize(out_path)
                       if ok else "失败"))
    return ok


def main():
    swApp = win32com.client.Dispatch("SldWorks.Application")
    asm_path = None
    for d in (_get(swApp, "GetDocuments") or ()):
        p = _get(d, "GetPathName") or ""
        if p.lower().endswith(".sldasm") and "总装" in os.path.basename(p):
            asm_path = p
            break
    if not asm_path:
        sys.exit("找不到总装配")
    aerr = _variant_i4()
    _get(swApp, "ActivateDoc3", asm_path, True, 0, aerr)
    doc = swApp.ActiveDoc
    print("[diff] 文档: %s" % _get(doc, "GetPathName"))

    stages = [
        ("diff_car_all.stl", BLOCKS),
        ("diff_no_grip.stl", BLOCKS + GRIP),
        ("diff_no_lift.stl", BLOCKS + GRIP + LIFT),
        ("diff_no_extend.stl", BLOCKS + GRIP + LIFT + EXTEND),
        ("diff_body.stl", BLOCKS + GRIP + LIFT + EXTEND + GIMBAL),
    ]
    prev = set()
    all_ok = True
    for fname, hide_list in stages:
        newly = set(hide_list) - prev
        if newly:
            n = set_visible(doc, newly, False)
            print("[diff] 隐藏 %s (%d)" % (sorted(newly), n))
            prev = set(hide_list)
        all_ok &= save_stl(doc, os.path.join(OUT, fname))

    # 恢复显示
    set_visible(doc, set(BLOCKS + GRIP + LIFT + EXTEND + GIMBAL), True)
    print("[diff] 显示状态已恢复")
    sys.exit(0 if all_ok else 1)


if __name__ == "__main__":
    main()
