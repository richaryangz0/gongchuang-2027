#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""stop_detect.py -- 转盘静止判定（只用像素位移，不用角度）

为什么不用"角度导数 ≈ 0"：
    角度 = atan2(块心 - 盘心)。盘心检测噪声 5~10 px、块心 1 px，在 r≈150 px 时
    角误差可达 4°；再除以 1/30 s 的帧间隔，噪声被放大成 ~120°/s，与真实转速
    20~60°/s 同量级，任何阈值都分不开（2026-12-05 用比赛视频实测确认，见
    records/near-pick-2026-12-05.md）。

改用"块心相对盘心的像素位移"：
    静止 0.1~0.3 px/帧，转动 2~3.5 px/帧（6~10 s/圈、r=100 mm、30 fps），
    信噪比 10~30；且相机平移对"相对位移"影响很小（块与盘心一起动）。

用法：
    det = StopDetector(tol_px=2.0, window_s=0.25, min_frames=4)
    for t, u, v in stream:
        state = det.update(t, u, v)     # True=静止 / False=在动 / None=样本不足
        if state is True:
            ...  # 可以抓
    det.lost(t)                          # 这一帧没看到目标

输出口径：
    * 只对**同一个目标**（同一块物料）连续调用；换目标要 reset()
    * None 表示"还判断不了"，调用方不得把它当成 False 或 True 使用
"""
from collections import deque
import math

__all__ = ["StopDetector", "is_stopped"]


def is_stopped(points, tol_px=2.0):
    """一次性判断：points=[(u,v),...] 内**任意两点**距离都不超过 tol_px。

    用两点距离而不是"到均值的距离"：后者会把"每帧匀速移动 2 px"判成静止
    （各点到均值恰好 2 px），而实际已经在动了。点数 <2 返回 False。
    """
    pts = [(float(u), float(v)) for u, v in points]
    if len(pts) < 2:
        return False
    if tol_px <= 0:
        raise ValueError("tol_px 必须 > 0")
    tol = float(tol_px)
    for i in range(len(pts)):
        ui, vi = pts[i]
        for j in range(i + 1, len(pts)):
            uj, vj = pts[j]
            if math.hypot(ui - uj, vi - vj) > tol:
                return False
    return True


class StopDetector:
    """滑动窗口静止判定。

    参数：
        tol_px      窗口内各点到均值的最大距离上限（px）。默认 2.0，按实测抖动调
        window_s    观察窗口秒数。默认 0.25（30 fps 下约 8 帧）
        min_frames  窗口内至少要有几帧才给结论。默认 4
        gap_s       相邻两帧间隔超过它就清空历史（丢帧/换目标）。默认 0.4
    """

    def __init__(self, tol_px=2.0, window_s=0.25, min_frames=4, gap_s=0.4):
        if tol_px <= 0:
            raise ValueError("tol_px 必须 > 0")
        if window_s <= 0:
            raise ValueError("window_s 必须 > 0")
        if min_frames < 2:
            raise ValueError("min_frames 至少 2")
        if gap_s <= 0:
            raise ValueError("gap_s 必须 > 0")
        self.tol_px = float(tol_px)
        self.window_s = float(window_s)
        self.min_frames = int(min_frames)
        self.gap_s = float(gap_s)
        self._samples = deque()      # (t, u, v)

    def reset(self):
        self._samples.clear()

    def lost(self, t=None):
        """这一帧没有目标：清空历史，下一次 update 重新攒窗口。"""
        self._samples.clear()

    def update(self, t, u, v):
        """喂一帧目标位置；返回 True/False/None。"""
        t, u, v = float(t), float(u), float(v)
        if not (math.isfinite(t) and math.isfinite(u) and math.isfinite(v)):
            return None

        if self._samples and t <= self._samples[-1][0]:
            # 时间没有前进（重复帧/乱序）：不推进窗口，按已有样本给结论
            return self._verdict()

        self._samples.append((t, u, v))
        if len(self._samples) >= 2 and (t - self._samples[-2][0]) > self.gap_s:
            # 断流后恢复：旧样本不能和新样本混着用
            last = self._samples[-1]
            self._samples.clear()
            self._samples.append(last)

        while self._samples and (t - self._samples[0][0]) > self.window_s:
            self._samples.popleft()

        return self._verdict()

    def _verdict(self):
        if len(self._samples) < self.min_frames:
            return None
        return is_stopped([(s[1], s[2]) for s in self._samples], self.tol_px)

    @property
    def samples(self):
        return len(self._samples)
