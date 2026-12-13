#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_export.py -- 从正在运行的 SolidWorks 把指定组件导出为 STL（只另存副本）

前置：SW 已打开总装配（活动文档），要导出的组件在装配树里。
跑法：python sw_export.py "底盘1005-1" 底盘1005.STL
      python sw_export.py --list          # 列出装配里所有顶层/子装配组件名

注意：
    * 只做 SaveAs 副本到目标路径，不改用户模型、不存原文件。
    * 导出的是组件文档（零件/子装配）自己的坐标系，单位随 SW 文档（mm）。
      组件相对装配的摆位由 sw_assembly_world.json 负责，两者分开。
"""
import argparse
import os
import sys

import pythoncom
import win32com.client

# swSaveAsOptions: Silent=0x1, Copy=0x2
OPT_SILENT_COPY = 0x3


def _get(obj, name, *args):
    v = getattr(obj, name)
    return v(*args) if callable(v) else v


def find_component(asm, key):
    """按名字找组件：Name2 精确匹配（如 '底盘1005-1'），子装配内组件的
    Name2 形如 '父/子-实例'，也可精确匹配；精确无果再退化为子串。"""

    def walk(comp):
        try:
            name = _get(comp, "Name2") or ""
        except Exception:
            return
        yield name, comp
        try:
            for ch in (_get(comp, "GetChildren") or ()):
                yield from walk(ch)
        except Exception:
            pass

    comps = []
    for c in (_get(asm, "GetComponents", False) or ()):
        comps.extend(walk(c))
    # GetComponents(False) 含全部层级 + walk 递归会重复，按名字去重
    seen, uniq = set(), []
    for n, c in comps:
        if n not in seen:
            seen.add(n)
            uniq.append((n, c))
    exact = [(n, c) for n, c in uniq if n == key]
    if exact:
        return exact
    return [(n, c) for n, c in uniq if key in n]


def _variant_i4():
    return win32com.client.VARIANT(pythoncom.VT_BYREF | pythoncom.VT_I4, 0)


def _opened_paths(swApp):
    try:
        return {os.path.normpath(_get(d, "GetPathName") or "")
                for d in (_get(swApp, "GetDocuments") or ())}
    except Exception:
        return set()


def _doc_by_path(swApp, path):
    """从已打开文档列表按路径取 ModelDoc2（GetDocuments 里的对象是正规 dispatch）。"""
    want = os.path.normpath(path).lower()
    try:
        for d in (_get(swApp, "GetDocuments") or ()):
            p = _get(d, "GetPathName") or ""
            if os.path.normpath(p).lower() == want:
                return d
    except Exception:
        pass
    return None


def _confirm_stl_prompt(timeout_s=10):
    """SW 导出 STL 会弹"保存 xxx.STL？"确认框：枚举 SW 弹窗找"是(Y)"按钮，
    PostMessage BM_CLICK 确认（鼠标注入会被 DPI/焦点问题丢弃，消息直发最稳）。"""
    import time as _t
    import win32gui
    end = _t.time() + timeout_s
    while _t.time() < end:
        hits = _find_button_hwnd_by_title("是(Y)")
        if hits:
            win32gui.PostMessage(hits[0], 0x00F5, 0, 0)   # BM_CLICK
            return True
        _t.sleep(0.3)
    return False


def _find_button_hwnd_by_title(text):
    """枚举所有可见窗口的子按钮，按文本找（STL 确认框挂在 SW 主窗口下）。"""
    import win32gui
    hits = []

    def child_cb(h, _):
        try:
            t = win32gui.GetWindowText(h)
        except Exception:
            return True
        if text in t:
            hits.append(h)
        return True

    def top_cb(h, _):
        try:
            if win32gui.IsWindowVisible(h):
                win32gui.EnumChildWindows(h, child_cb, None)
        except Exception:
            pass
        return True

    win32gui.EnumWindows(top_cb, None)
    return hits


def export_component(swApp, comp, out_path):
    doc = None
    path = _get(comp, "GetPathName") or ""

    # 组件文档未加载/未激活：OpenDoc6 打开（落进已打开列表）再按路径取正规对象
    err, warn = _variant_i4(), _variant_i4()
    before = _opened_paths(swApp)
    if os.path.normpath(path) not in before:
        _get(swApp, "OpenDoc6", path, 2, 1, "", err, warn)
    doc = _doc_by_path(swApp, path)
    opened = doc is not None and os.path.normpath(path) not in before

    if doc is None:
        return "无法加载组件文档（OpenDoc6 err=%s）path=%s" % (err.value, path)

    # SW 的 SaveAs3 仅对激活文档可靠（底盘导出实证）：激活后直接用 ActiveDoc
    try:
        adoc = swApp.ActiveDoc
        apath = _get(adoc, "GetPathName") if adoc is not None else ""
        if apath and os.path.normpath(apath).lower() \
                != os.path.normpath(path).lower():
            aerr = _variant_i4()
            _get(swApp, "ActivateDoc3", path, True, 0, aerr)
            adoc = swApp.ActiveDoc
            apath2 = _get(adoc, "GetPathName") if adoc is not None else ""
            if apath2 and os.path.normpath(apath2).lower() \
                    == os.path.normpath(path).lower():
                doc = adoc
    except Exception:
        pass

    # 本机 SW 类型库 dispatch 不暴露 Extension；SaveAs3 五参签名不可用
    # （DISP_E_BADPARAMCOUNT），三参 SaveAs3(Name, Version, Options) 可行，
    # 但 STL 导出确认框会阻塞调用 → 起后台线程轮询并 BM_CLICK"是(Y)"。
    import threading
    confirmer = threading.Thread(target=_confirm_stl_prompt, daemon=True)
    confirmer.start()
    ok = _get(doc, "SaveAs3", out_path, 0, OPT_SILENT_COPY)
    confirmer.join(3.0)

    if opened:
        _get(swApp, "CloseDoc", path)
    if not ok:
        return "SaveAs 失败 err=%s warn=%s" % (err.value, warn.value)
    if not os.path.exists(out_path):
        return "SaveAs 返回成功但文件不存在"
    return None


def main():
    ap = argparse.ArgumentParser(description="SW 组件 STL 导出（副本）")
    ap.add_argument("key", nargs="?", help="组件名关键字（如 底盘1005-1）")
    ap.add_argument("out", nargs="?", help="输出 STL 路径")
    ap.add_argument("--list", action="store_true", help="列出全部组件名")
    args = ap.parse_args()

    swApp = win32com.client.Dispatch("SldWorks.Application")
    asm = None
    dtype = 0
    try:
        asm = swApp.ActiveDoc
        dtype = _get(asm, "GetType") if asm is not None else 0
    except Exception:
        asm = None
    if asm is None or dtype != 2:
        # 活动文档不是装配体：在打开文档里找回总装配（名字含"总装"的 SLDASM）
        try:
            for d in (_get(swApp, "GetDocuments") or ()):
                p = _get(d, "GetPathName") or ""
                if p.lower().endswith(".sldasm") and "总装" in os.path.basename(p):
                    aerr = _variant_i4()
                    _get(swApp, "ActivateDoc3", p, True, 0, aerr)
                    asm = swApp.ActiveDoc
                    dtype = _get(asm, "GetType")
                    break
        except Exception:
            pass
    if asm is None or dtype != 2:
        sys.exit("[sw_export] 找不到已打开的总装配文档")

    if args.list:
        for c in (_get(asm, "GetComponents", False) or ()):
            try:
                print(_get(c, "Name2"))
            except Exception:
                pass
        return

    if not args.key or not args.out:
        sys.exit("[sw_export] 用法：sw_export.py <组件名关键字> <输出.stl>"
                 " 或 --list")
    out_path = os.path.abspath(args.out)

    hits = find_component(asm, args.key)
    if not hits:
        sys.exit("[sw_export] 找不到组件：%s" % args.key)
    if len(hits) > 1:
        print("[sw_export] 多个匹配：")
        for n, _ in hits:
            print("  " + n)
        sys.exit("[sw_export] 请用更长的名字区分（可带 '父/子' 路径）")

    name, comp = hits[0]
    print("[sw_export] 导出 %s → %s" % (name, out_path))
    e = export_component(swApp, comp, out_path)
    if e:
        sys.exit("[sw_export] %s" % e)
    print("[sw_export] 完成: %s (%d bytes)"
          % (out_path, os.path.getsize(out_path)))


if __name__ == "__main__":
    main()
