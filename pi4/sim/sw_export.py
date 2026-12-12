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

    # 本机 SW 类型库 dispatch 不暴露 Extension，用 ModelDoc2::SaveAs3
    err, warn = _variant_i4(), _variant_i4()
    ok = _get(doc, "SaveAs3", out_path, 0, OPT_SILENT_COPY, err, warn)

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
    asm = swApp.ActiveDoc
    if asm is None:
        sys.exit("[sw_export] SW 没有打开的文档")
    dtype = asm.GetType
    if callable(dtype):
        dtype = dtype()
    if dtype != 2:
        sys.exit("[sw_export] 活动文档不是装配体")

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
