#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pick.py -- 抓取子状态机（PICK 顶层状态内部）

核心闭环（docs/决策层状态机.md §3，2026-12-07 定）：
    **按最近确认的位置找料，失败不改变排列。运动端可沿旋向换位复查。**

规则在决策层，实时情报（block/turntable/grasp）在视觉。本文件只做"该不该抓、
去哪找、找不到怎么追"的纯决策，不碰像素、不碰底盘速度。

两阶段：
    阶段一 DIR_UNKNOWN：在近点确认当前目标可先抓。依次看到两种目标色后，
        用任务码补全第三色，结合视觉的运动方向推算三个位置（120° 等距）。
    阶段二 DIR_KNOWN：方向 + 三色 + 三位置确定后，按剩余顺序逐个抓，
        统一走"默认不动、不在就追"。

高位确认、夹持前丢失避让与抬升验证由工位动作和视觉完成。
"""
from enum import Enum


class PickPhase(Enum):
    DIR_UNKNOWN = "dir_unknown"   # 方向未知：只观察近点第 1 个物块
    DIR_KNOWN = "dir_known"       # 方向已知：按剩余顺序"默认不动、不在就追"


def infer_third_color(target_colors, c1, c2):
    """已知本批要抓的 3 个颜色 target_colors，看到其中两个 c1/c2，推出第三个。

    返回 target_colors 中除 c1、c2 外的那个颜色编号；无法唯一推出（视觉误检、
    颜色重复）返回 None。假设（待与规则核对）：转盘三块颜色互异。
    """
    if c1 is None or c2 is None or c1 == c2:
        return None
    rest = [c for c in target_colors if c != c1 and c != c2]
    return rest[0] if len(rest) == 1 else None


class PickMachine:
    """抓取子状态机。只表达决策（抓哪个、去哪、追不追），动作由指令层下发。

    用法（引擎驱动）：
        pm = PickMachine(target_colors)          # target_colors = 本批 3 个要抓颜色
        pm.on_near_block(color)                  # 阶段一：报告近点物块颜色
        pm.on_turntable(direction)              # 视觉给出方向 → 进阶段二
        pm.on_predicted_result(found)            # 阶段二：去推算位置后回报是否抓到
    """

    def __init__(self, target_colors):
        self.target_colors = tuple(target_colors)   # 本批要抓的颜色顺序（3 个）
        self.remaining = list(target_colors)        # 剩余待抓的颜色队列
        self.phase = PickPhase.DIR_UNKNOWN
        self.direction = None                       # None / "cw" / "ccw"
        self.known_colors = None                    # 转盘上三色（方向已知后，顺序按转动方向）
        self.seen = []                              # 近点先后看到的颜色历史（阶段一用）
        self.grabbed = 0
        self.anchor = 0  # known_colors[anchor] 位于近点（被取走的槽也保留相位）
        self.misses = 0

    # ---- 阶段一：方向未知 ----

    def on_near_block(self, color):
        """视觉报告近点物块颜色。返回决策字符串（供引擎/日志判读）。

        DIR_UNKNOWN 阶段：
            抓到第 1 个之前，近点颜色 == 本批第 1 个要抓的 → "pick"（近点就是它）；
            抓到第 1 个之后，或颜色不匹配 → "wait"（等第 2 个转过近点定方向三色）。
        已在 DIR_KNOWN 阶段则忽略（不再看近点，改按推算位置抓）。

        记录规则（Issue #62 缺陷 1）：**颜色变化才追加** —— 同一物块在近点会停留
        十几帧，逐帧追加会让 seen 变成 [4,4,4,...]，on_turntable 取 seen[-2]/seen[-1]
        时 c1==c2 推断永远失败，阶段二死锁。颜色变化 = 新物块转入近点（转盘三块
        颜色互异），seen 因此是"先后经过近点的物块颜色序列"。
        """
        if self.phase != PickPhase.DIR_UNKNOWN:
            return "ignore"
        if not self.remaining:
            return "done"
        if color not in self.remaining:
            return "wait"
        if not self.seen or self.seen[-1] != color:
            self.seen.append(color)
            self.misses = 0
        if self.grabbed == 0 and color == self.target_colors[0]:
            return "pick"
        return "wait"

    # ---- 阶段一 → 阶段二：视觉给出方向，用 seen 里最近两色推断第三色 ----

    def on_turntable(self, direction):
        """视觉报告转盘方向，用 seen 里最近看到的两个颜色推断第三色，锁定阶段二。

        输入：
            direction: "cw"/"ccw"
        成功推断第三色并进入 DIR_KNOWN 返回 True；颜色重复或 seen 不足返回 False。
        """
        if self.phase != PickPhase.DIR_UNKNOWN:
            return False
        if direction not in ("cw", "ccw") or len(self.seen) < 2:
            return False
        c1, c2 = self.seen[-2], self.seen[-1]
        third = infer_third_color(self.target_colors, c1, c2)
        if third is None:
            return False
        self.direction = direction
        # 三色按转动方向排列：近点先后为 c1、c2，第三色为 third。
        # 120° 等距。以第二色为当前近点，locate 给出下一个目标的预测位置。
        self.known_colors = (c1, c2, third)
        self.anchor = 1
        self.phase = PickPhase.DIR_KNOWN
        return True

    @property
    def step(self):
        return {"cw": -1, "ccw": 1}.get(self.direction, 0)

    def locate(self, color):
        """0 近、1 右远、2 左远。颜色先后经过近点的顺序与盘上角序相反。"""
        if self.known_colors is None:
            return 0
        return ((self.anchor - self.known_colors.index(color)) * self.step) % 3

    def observe_position(self, color, position):
        if self.known_colors and color in self.remaining and position in (0, 1, 2):
            self.anchor = (self.known_colors.index(color)+position*self.step) % 3

    def confirm_pick(self):
        """阶段一：确认已抓到近点物块，出队（on_near_block 返回 "pick" 后调用）。"""
        if self.phase != PickPhase.DIR_UNKNOWN:
            return
        if self.remaining:
            self.misses = 0
            self.remaining.pop(0)
            self.grabbed += 1

    # ---- 阶段二：方向已知，统一"默认不动、不在就追" ----

    def on_predicted_result(self, found):
        """去推算位置找当前目标物块后的回报。

        found=True  → 物块在，抓到，出队，返回 "next"（还有下一个）或 "done"（满 3）。
        found=False → 保留队首和相位。抓空、时间不足都不能证明转盘已转动。
        """
        if self.phase != PickPhase.DIR_KNOWN:
            return "ignore"
        if not self.remaining:
            return "done"
        if found:
            self.misses = 0
            self.remaining.pop(0)
            self.grabbed += 1
            return "done" if not self.remaining else "next"
        self.misses += 1
        return "chase"

    # ---- 查询 ----

    def current_target(self):
        """当前要抓的颜色；队列空返回 None。"""
        return self.remaining[0] if self.remaining else None

    def full(self):
        """本批 3 个是否抓满。"""
        return self.grabbed >= len(self.target_colors)
