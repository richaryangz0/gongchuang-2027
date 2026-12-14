#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""observations.py -- 视觉观测行解析（TCP 文本 → 结构化）

决策层不直接读像素，它消费视觉进程广播的"观测行"。本文件只负责把一行文本
解析成结构化数据 (kind, t, fields)，是决策层最前端的输入接缝。

行格式与 pi4/vision/detect/obs_client.py、C++ include/motion/obs.h 逐字节一致：

    disk     <t> <dx> <dy> <conf>
    block    <t> <color> <dx> <dy> <conf>          color: 1红 2黄 3蓝 4绿 5黑 6浅蓝
    ring     <t> <station> <idx> <dx> <dy> <conf>  station: c=粗加工 s=暂存
    landmark <t> <id> <dx> <dy> <conf>
    qr       <t> <text>
    lost     <t> <what>
    grasp    <t> <x_mm> <y_mm> <z_mm> <du_px> <dv_px> <conf>   # 相机系 mm
    turntable <t> <0|1> <cw|ccw|na> <conf>   # 与 PR #38 视觉侧格式一致（已冻结）
                                       # rot: 0=静止 1=转动；dir: na=从未判出方向
    grasp_ok <t> <0|1> <conf>              # 抓取校验（Issue #62）：抬升窗口内物块
                                           # 像素面积一致性判定结论。1=抓到 0=没抓到。
                                           # 流式发送（校验窗口内每帧发），决策层
                                           # 连续 W 帧一致才采信，单帧不可信。

纪律（与 obs_client 约定一致）：
    * t = 发送端单调秒（time.monotonic），t >= 0
    * 所有数必须有限；conf 在 0..1；字段数必须精确
    * 坏行不得进入控制环 → 解析失败返回 (None, None, None)，调用方丢弃

决策层要用到的观测（见 docs/决策层状态机.md §6）：
    qr / block / ring / grasp / landmark / lost 已支持；
    turntable（转盘 静止/转动 + 方向 cw/ccw）行格式由视觉侧补齐后接入，先预留。
"""
import math


# 各观测类型的字段名（解析后 fields 的 key 顺序，便于对照）
FIELDS = {
    "disk": ("dx", "dy", "conf"),
    "block": ("color", "dx", "dy", "conf"),
    "ring": ("station", "idx", "dx", "dy", "conf"),
    "landmark": ("id", "dx", "dy", "conf"),
    "qr": ("text",),
    "lost": ("what",),
    "grasp": ("x_mm", "y_mm", "z_mm", "du_px", "dv_px", "conf"),
    # turntable 格式已按视觉侧 PR #38 冻结：rot u8(0|1) + dir(cw/ccw/na) + conf。
    # rot=1 时 dir 不得为 na（转动却说不知道方向 = 自相矛盾，视觉侧按坏行处理）。
    "turntable": ("rot", "dir", "conf"),
    # grasp_ok：抓取校验结论（Issue #62）。ok 整数 0|1；流式发送，单帧不可信，
    # 决策层连续 W 帧一致才采信。
    "grasp_ok": ("ok", "conf"),
}


def _f(x):
    """字符串 → float；非法/非有限返回 None。"""
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def parse_obs_line(line):
    """解析一行观测 → (kind, t, fields)。

    返回：
        kind   : str，观测类型（"qr"/"block"/...）
        t      : float，发送端单调秒
        fields : dict，该类型的具体字段
    坏行（空、字段数错、数非法、conf 越界、t<0）返回 (None, None, None)。
    """
    if not line:
        return None, None, None
    parts = str(line).split()
    if len(parts) < 2:
        return None, None, None
    kind = parts[0]
    if kind not in FIELDS:
        return None, None, None
    t = _f(parts[1])
    if t is None or t < 0.0:
        return None, None, None

    names = FIELDS[kind]
    if len(parts) != 2 + len(names):
        return None, None, None

    fields = {}
    for name, raw in zip(names, parts[2:]):
        if name in ("text", "what", "station", "dir"):
            fields[name] = raw                       # 文本字段原样保留
        elif name in ("color", "idx", "id", "rot", "ok"):
            # 整数字段：必须是整数，且不能是 1.5 这种伪装整数
            try:
                iv = int(raw)
            except (TypeError, ValueError):
                return None, None, None
            if str(iv) != raw.lstrip("+") and str(iv) != raw:
                return None, None, None
            fields[name] = iv
        else:
            v = _f(raw)
            if v is None:
                return None, None, None
            fields[name] = v

    if "conf" in fields:
        if not (0.0 <= fields["conf"] <= 1.0):
            return None, None, None
    # turntable 语义约束（PR #38）：rot∈{0,1}；rot=1 时必须有方向，
    # 转动却说 na = 自相矛盾
    if kind == "turntable":
        if fields["rot"] not in (0, 1):
            return None, None, None
        if fields["rot"] == 1 and fields["dir"] == "na":
            return None, None, None
    if kind == "grasp_ok" and fields["ok"] not in (0, 1):
        return None, None, None
    return kind, t, fields


def parse_obs_lines(text):
    """解析多行观测（如一次 TCP 收到的 chunk），跳过坏行。

    返回 [(kind, t, fields), ...]。逐行 splitlines 处理，容忍空行与坏行。
    """
    out = []
    for line in str(text).splitlines():
        kind, t, fields = parse_obs_line(line)
        if kind is not None:
            out.append((kind, t, fields))
    return out
