#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_full_static.py -- 总装整体导出"静态车体" STL（隐藏动件 → SaveAs → 恢复）

原理（2026-12-13，底盘 STL 实证）：总装文档 SaveAs STL 的坐标系 = 总装根系，
所有零件位置正确，摆位零工作量。嵌套子装配（滑轨立柱内）的 Transform2 与
其导出 STL 对不上，所以放弃"子装配导出+组件变换摆放"，改为：
    1. 在总装里隐藏动件（云台/滑台/压板×2/夹抓/物块）
    2. 总装 SaveAs STL → 静态车体（含升降伸缩机构全部本体）
    3. 恢复显示状态

只改内存显示状态并 SaveAs 副本，不动用户磁盘模型。
动件（云台/压板/夹抓）已有零件级 STL，viewer 单独叠加动画。
"""
import os
import sys
import threading
import time

import win32com.client

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sw_export import (_get, _variant_i4, _confirm_stl_prompt,
                       _doc_by_path)

HIDE_COMPS = [
    # 云台（动件，独立 STL 叠加）
    "云台旋转底盘1005-1",
    # 升降动件链（滑台+滑块+压板）
    "滑台1005-1", "滑块上1005-1", "滑块下1005-1", "同步带压板1005-1",
    # 伸缩动件链
    "6mm同步带压板1005-1", "滑台末端法兰1005-1", "滑块上远端轴1005-1",
    # 夹爪（动件）
    "夹抓1005改-1",
    # 物块（场地上，独立渲染）
    "比赛物块1005-1", "比赛物块1005-2", "比赛物块1005-3", "比赛物块1005-4",
]


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else \
        r"D:\gongchuang\sw模型\仿真模型\车体静态1005.STL"
    swApp = win32com.client.Dispatch("SldWorks.Application")

    # 找总装配文档并激活
    asm_path = None
    for d in (_get(swApp, "GetDocuments") or ()):
        p = _get(d, "GetPathName") or ""
        if p.lower().endswith(".sldasm") and "总装" in os.path.basename(p):
            asm_path = p
            break
    if not asm_path:
        sys.exit("[full] 找不到打开的总装配文档")
    aerr = _variant_i4()
    _get(swApp, "ActivateDoc3", asm_path, True, 0, aerr)
    doc = swApp.ActiveDoc
    print("[full] 文档: %s" % _get(doc, "GetPathName"))

    # 隐藏动件
    hidden = []
    for c in (_get(doc, "GetComponents", False) or ()):
        try:
            name = _get(c, "Name2") or ""
        except Exception:
            continue
        base = name.split("/")[-1]
        if base in HIDE_COMPS:
            try:
                _set_vis(c, False)
                hidden.append(name)
            except Exception as e:
                print("[full] 隐藏失败 %s: %s" % (name, e))
    print("[full] 已隐藏 %d 组件" % len(hidden))
    if len(hidden) < len(HIDE_COMPS):
        missing = set(HIDE_COMPS) - {h.split("/")[-1] for h in hidden}
        print("[full] 未找到: %s" % sorted(missing))

    # 导出（确认弹框交给后台线程）
    ok = False
    confirmer = threading.Thread(target=_confirm_stl_prompt, daemon=True)
    confirmer.start()
    try:
        _get(doc, "SaveAs3", out, 0, 0x3)
    except Exception as e:
        print("[full] SaveAs3 异常: %s" % e)
    confirmer.join(3.0)
    ok = os.path.exists(out)
    print("[full] 导出 %s: %s" % (out, "成功 %d bytes" % os.path.getsize(out)
                                  if ok else "失败"))

    # 恢复显示
    for c in (_get(doc, "GetComponents", False) or ()):
        try:
            name = _get(c, "Name2") or ""
        except Exception:
            continue
        if name.split("/")[-1] in HIDE_COMPS:
            try:
                _set_vis(c, True)
            except Exception:
                pass
    print("[full] 显示状态已恢复")
    sys.exit(0 if ok else 1)


def _set_vis(comp, visible):
    """隐藏/显示组件。Component2::Visible 属性（SW2014+），失败则报。"""
    cur = _get(comp, "Visible")
    if callable(cur):
        cur = cur()
    if bool(cur) == bool(visible):
        return
    setattr(comp, "Visible", bool(visible))


if __name__ == "__main__":
    main()
