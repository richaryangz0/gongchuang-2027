#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""sw_pose.py -- 读 sw_dump --cascade 导出的 SW 装配根系变换。

旧的入库 JSON 有重复级联和旋转方向错误，不能用于 1005 配准。请重新导出到本地路径。

sw_assembly_world.json（由 sw_dump.py 在打开的总装配上生成）：
    components[]: {name, path, depth, T(4x4 根系，mm，装配系 z 朝上)}
级联已在 sw_dump 内完成（相对父 → 相对根），这里只做查找与缓存。
"""
import json
import os

import numpy as np

_CACHE = {}


def load(path):
    """读 json 并缓存（按路径）。返回 {组件名: 4x4 ndarray}。"""
    path = os.path.abspath(path)
    if path not in _CACHE:
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        table = {}
        for c in data["components"]:
            table[c["name"]] = np.array(c["T"], float)
        _CACHE[path] = table
    return _CACHE[path]


def get(table, comp_name):
    """取组件根系 4x4；缺失抛 KeyError 带清晰提示。"""
    try:
        return table[comp_name]
    except KeyError:
        raise KeyError("sw_assembly_world.json 中没有组件 %r；"
                       "有 %d 个组件，相近的: %s"
                       % (comp_name, len(table),
                          [k for k in table if comp_name.split("/")[-1]
                           .rsplit("-", 1)[0] in k][:5]))
