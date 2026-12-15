#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""commands.py -- 决策层下发的指令结构（决策层 → 运动解算 / 屏幕）

决策层"总指挥"的产物就是指令。它只表达"去哪、干什么"，**不碰速度/角度数值**
——速度/角度由运动解算把这里的指令翻译成 v2 帧再发 407。

指令类型（kind）与字段（payload）——字段以 docs/决策层状态机.md §6 为准，
标「待对齐」的字段由运动解算侧认领后冻结，不要在这里悄悄写死单位：

    nav        导航到目标位姿        {x, y, theta}  世界系 m / rad
    align      视觉伺服对准          {du, dv, ...}  待对齐（像素偏差）
    pick       抓取动作              {target}       待对齐（目标物块描述）
    place      放置动作              {station, ring} 待对齐（工位/环号或码垛目标）
    show_stats 屏幕显示              {task_code, picked, placed}

屏幕指令由决策层直接发给屏幕(UART4)，不经过运动解算。
"""
from dataclasses import dataclass, field

# ---- kind 常量（避免字符串散落各处）----
KIND_NAV = "nav"
KIND_ALIGN = "align"
KIND_PICK = "pick"
KIND_PLACE = "place"
KIND_SHOW_STATS = "show_stats"


@dataclass
class Command:
    """一条下发指令。kind 是上面 KIND_* 之一，payload 是该 kind 的字段。"""
    kind: str
    payload: dict = field(default_factory=dict)

    def describe(self):
        """人读的一行描述（日志/遥测用）。"""
        return "%s %s" % (self.kind, self.payload)


def nav(x, y, theta):
    """导航到目标位姿。x/y 世界系 m，theta rad（接口契约坐标约定）。"""
    return Command(KIND_NAV, {"x": float(x), "y": float(y), "theta": float(theta)})


def align(du, dv):
    """视觉伺服对准目标。du/dv 为伺服目标像素 − 当前像素（px），符号由外环定。"""
    return Command(KIND_ALIGN, {"du": float(du), "dv": float(dv)})


def pick(target):
    """抓取动作。target 描述要抓的物块（待对齐：先用可读字符串占位）。"""
    return Command(KIND_PICK, {"target": target})


def pick_at(color, position, direction):
    """仅由声明 indexed_pick 能力的运动端接收，position 为近/右远/左远。"""
    return Command(KIND_PICK, dict(target=color, position=position, direction=direction))


def place(station, ring):
    """放置动作。station='rough'|'temp'，ring 为对准的环号/码垛目标（待对齐）。"""
    return Command(KIND_PLACE, {"station": station, "ring": ring})


def show_stats(task_code, picked, placed):
    """屏幕显示：任务码原文 + 抓取正确数 + 放置正确数。"""
    return Command(KIND_SHOW_STATS, {
        "task_code": task_code, "picked": int(picked), "placed": int(placed)})


# ---------------------------------------------------------------- 序列化
# 决策层 → 运动解算的指令行格式（TCP 文本行，唯一序列化实现）：
#     nav <t> <x> <y> <theta>        目标位姿，世界系 m / rad
#     align <t> <du> <dv>            视觉伺服对准，像素偏差 px
#     pick <t> <target>              抓取，target 为目标描述（颜色编号）
#     place <t> <station> <ring>     放置，station=rough|temp，ring 为环号/目标
#     show_stats <t> <task_code> <picked> <placed>   屏幕显示
# t = 决策层发送时刻（time.monotonic 秒）。C++ 侧解析以这里为准，冻结进接口契约前
# 标「暂定」。


def fmt_cmd(cmd, t):
    """Command → 一行文本（发往运动解算）。未知 kind 抛 ValueError。"""
    p = cmd.payload
    k = cmd.kind
    if k == KIND_NAV:
        return "nav %.3f %.3f %.3f %.3f" % (t, p["x"], p["y"], p["theta"])
    if k == KIND_ALIGN:
        return "align %.3f %.2f %.2f" % (t, p["du"], p["dv"])
    if k == KIND_PICK:
        if "position" in p:
            return "pick_at %.3f %d %d %d" % (t, p["target"], p["position"], p["direction"])
        return "pick %.3f %s" % (t, p["target"])
    if k == KIND_PLACE:
        return "place %.3f %s %s" % (t, p["station"], p["ring"])
    if k == KIND_SHOW_STATS:
        return "show_stats %.3f %s %d %d" % (
            t, p["task_code"], p["picked"], p["placed"])
    raise ValueError("未知指令类型 %r" % k)
