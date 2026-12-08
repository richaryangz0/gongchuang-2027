#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_turntable.py -- 转盘"在转/停了 + 方向 cw/ccw"判定（像素相对位移，不用角度导数）

为什么不用角度求导：
    stop_detect.py 已用比赛视频实测过：盘心检测噪声 5~10 px、块心 1 px，r≈150 px
    时角误差可达 4°；再除以 1/30 s 帧间隔，噪声被放大成 ~120°/s，与真实转速
    20~60°/s 同量级，任何阈值都分不开。

改用"块心相对盘心"的像素位移，一次判两件事：
    * 幅值判在转/停了：静止 0.1~0.3 px/帧，转动 2~3.5 px/帧（6~10 s/圈、
      r≈100 mm、30 fps），信噪比 10~30；且相机平移/车体抖动对"相对位移"
      几乎无影响（块与盘心一起动）。
    * 符号判方向：cross = rx*dy - ry*dx（图像坐标 v 向下）
        cross > 0 -> 屏幕上顺时针，cross < 0 -> 屏幕上逆时针。
      俯视相机（自上而下看转盘）屏幕顺时针 = 俯视顺时针 = 契约里的 cw；
      相机装反/画面镜像时用 dir_sign=-1 翻转，不改协议。

输出口径（与 obs_client.fmt_turntable、C++ obs.h 逐字节一致）：
    rot   0/1        0=静止，1=转动
    dir   cw/ccw/na  na **只**表示"从未判出过方向"；静止时保留最近方向（dir_ttl_s 内）
    conf  0..1       本次结论的把握；样本不足时给 0，调用方按"不可用"处理

用法：
    tk = TurntableTracker()
    for t, disk, block in frames:          # disk=(uc,vc) 盘心，block=(u,v) 块心 或 None
        if disk is None or block is None:
            tk.lost(t)                     # 这一帧判不了：清窗口，保留方向记忆
            continue
        rot, direction, conf = tk.update(t, disk[0], disk[1], block[0], block[1])
        if conf > 0.0:
            send(fmt_turntable(t, rot, direction, conf))

纪律：
    * 只喂**同一个**物料目标；换块（颜色变 / 位置跳变超 jump_px / 断流）会自动清窗口，
      但**不清方向记忆**——决策层要的"方向已知"跨块有效。
    * 判不出时返回 conf=0，调用方不得把 conf=0 的 dir 当成结论。
"""
from collections import deque
import math

__all__ = ["TurntableTracker", "screen_turn_sign"]

CW = "cw"
CCW = "ccw"
NA = "na"

_DIRS = (CW, CCW, NA)


def screen_turn_sign(samples, move_px=2.0):
    """samples=[(rx, ry), ...]（块心相对盘心）-> (sign, steps, agree)。

    sign  = +1 屏幕顺时针 / -1 屏幕逆时针 / 0 判不出（没有足够位移）
    steps = 参与投票的位移段数（每段 |d| >= move_px 才计入，静止抖动进不来）
    agree = 占优符号的比例（0..1）；steps==0 时为 0.0
    """
    if move_px <= 0:
        raise ValueError("move_px 必须 > 0")
    pos = neg = 0
    for (r0x, r0y), (r1x, r1y) in zip(samples, samples[1:]):
        dx, dy = r1x - r0x, r1y - r0y
        if math.hypot(dx, dy) < move_px:
            continue
        cross = r0x * dy - r0y * dx
        if cross > 0.0:
            pos += 1
        elif cross < 0.0:
            neg += 1
    steps = pos + neg
    if steps == 0:
        return 0, 0, 0.0
    sign = 1 if pos >= neg else -1
    return sign, steps, max(pos, neg) / float(steps)


class TurntableTracker:
    """滑动窗口：判 转/停 + 方向，并保留"最近方向"给决策层做预判。

    参数：
        window_s    观察窗口秒数。默认 0.3（#34 的验收指标：0.3 s 内判出方向）
        min_frames  窗口内至少几帧才给结论。默认 4（30 fps 下约 0.13 s）
        move_px     单段位移达到多少 px 才算"在动"。默认 2.0（实测静止 0.1~0.3）
        jump_px     同一目标两帧位置跳变超过它 = 换块了，清窗口。默认 40
        gap_s       相邻两帧间隔超过它就清窗口（丢帧/断流）。默认 0.4
        dir_sign    +1：屏幕顺时针映射为 cw；-1：装反/镜像时翻转
        dir_ttl_s   方向记忆保留秒数。默认 8.0（约一圈），超时降级为 na
        agree_min   方向投票一致率下限，低于它判"方向不明"。默认 0.75
    """

    def __init__(self, window_s=0.3, min_frames=4, move_px=2.0, jump_px=40.0,
                 gap_s=0.4, dir_sign=1, dir_ttl_s=8.0, agree_min=0.75):
        if window_s <= 0:
            raise ValueError("window_s 必须 > 0")
        if min_frames < 2:
            raise ValueError("min_frames 至少 2")
        if move_px <= 0:
            raise ValueError("move_px 必须 > 0")
        if jump_px <= move_px:
            raise ValueError("jump_px 必须 > move_px")
        if gap_s <= 0:
            raise ValueError("gap_s 必须 > 0")
        if dir_sign not in (1, -1):
            raise ValueError("dir_sign 只能是 +1 或 -1")
        if dir_ttl_s <= 0:
            raise ValueError("dir_ttl_s 必须 > 0")
        if not (0.0 < agree_min <= 1.0):
            raise ValueError("agree_min 必须在 (0,1]")

        self.window_s = float(window_s)
        self.min_frames = int(min_frames)
        self.move_px = float(move_px)
        self.jump_px = float(jump_px)
        self.gap_s = float(gap_s)
        self.dir_sign = int(dir_sign)
        self.dir_ttl_s = float(dir_ttl_s)
        self.agree_min = float(agree_min)

        self._samples = deque()      # (t, rx, ry)
        self._last_uv = None         # (u, v) 上一帧块心
        self._last_color = None
        self._last_t = None
        self._last_dir = NA
        self._last_dir_t = None

    # ---------------------------------------------------------------- 状态

    def reset(self, clear_direction=False):
        """清窗口与目标记忆；默认保留方向记忆（换块不等于方向作废）。"""
        self._samples.clear()
        self._last_uv = None
        self._last_color = None
        self._last_t = None
        if clear_direction:
            self._last_dir = NA
            self._last_dir_t = None

    def lost(self, t=None):
        """这一帧没有可用目标（块或盘心丢了）：清窗口，方向记忆按 TTL 自然失效。"""
        self._samples.clear()
        self._last_uv = None
        self._last_color = None
        self._last_t = None

    def direction(self, now=None):
        """当前可用的方向记忆（超过 TTL 返回 na）。"""
        if self._last_dir == NA or self._last_dir_t is None:
            return NA
        if now is not None and (now - self._last_dir_t) > self.dir_ttl_s:
            return NA
        return self._last_dir

    @property
    def samples(self):
        return len(self._samples)

    # ---------------------------------------------------------------- 主入口

    def update(self, t, uc, vc, u, v, color=None, now=None):
        """喂一帧（盘心 + 同一目标块心）；返回 (rot, dir, conf)。

        rot/dir 是"本帧结论"，conf 是把握；样本不足时 conf=0（rot 取 0，dir 取方向记忆）。
        now 只给方向的 TTL 判断用，缺省用 t。
        """
        t, uc, vc, u, v = float(t), float(uc), float(vc), float(u), float(v)
        if not all(math.isfinite(x) for x in (t, uc, vc, u, v)):
            return 0, self.direction(now if now is not None else t), 0.0

        now = t if now is None else float(now)

        # 时间没前进（重复帧/乱序）：不推进窗口，按已有样本给结论
        if self._last_t is not None and t <= self._last_t:
            return self._verdict(now)

        # 换块 / 断流：清窗口，但要保留方向记忆
        if self._last_t is not None and (t - self._last_t) > self.gap_s:
            self._samples.clear()
        if self._last_uv is not None:
            if math.hypot(u - self._last_uv[0], v - self._last_uv[1]) > self.jump_px:
                self._samples.clear()
        if color is not None and self._last_color is not None and color != self._last_color:
            self._samples.clear()

        self._samples.append((t, u - uc, v - vc))
        self._last_uv = (u, v)
        self._last_color = color if color is not None else self._last_color
        self._last_t = t

        while self._samples and (t - self._samples[0][0]) > self.window_s:
            self._samples.popleft()

        return self._verdict(now)

    # ---------------------------------------------------------------- 内部

    def _verdict(self, now):
        if len(self._samples) < self.min_frames:
            return 0, self.direction(now), 0.0

        pairs = [(s[1], s[2]) for s in self._samples]
        max_step = 0.0
        for (r0x, r0y), (r1x, r1y) in zip(pairs, pairs[1:]):
            max_step = max(max_step, math.hypot(r1x - r0x, r1y - r0y))

        sign, steps, agree = screen_turn_sign(pairs, self.move_px)
        moving = steps >= 2 and max_step >= self.move_px

        if moving:
            if agree < self.agree_min:
                # 有位移但方向不统一：转动中的抖动/换块过渡，先不下方向结论
                return 1, self.direction(now), 0.0
            phys_cw = (sign * self.dir_sign) > 0
            direction = CW if phys_cw else CCW
            self._last_dir = direction
            self._last_dir_t = now
            return 1, direction, agree

        still_conf = 1.0 - 0.5 * min(1.0, max_step / self.move_px)
        return 0, self.direction(now), still_conf
