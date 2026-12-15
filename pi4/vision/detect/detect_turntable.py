#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_turntable.py -- 转盘"在转/停了 + 方向 cw/ccw"判定

两条判定路径，输出同一种 `turntable` 行：

A. 盘心可用（主路径 / 精度高）
    块心**相对盘心**的像素位移判转/停，有向叉积符号判方向。
    cross = rx*dy - ry*dx（图像坐标 v 向下）；cross > 0 = 屏幕顺时针。
    优势：块与盘心一起动，相机平移/车体抖动被差分抵消。
    前提：detect_disk 能给出可信盘心（视野里看得到一段盘沿）。

B. 盘心不可用（降级路径，2026-12-09 按审查意见加）
    直接用**块心的横向移动方向**判方向：近点处的切向运动在画面里近似横向，
    所以"块往 +u 还是 -u 移动"就是转盘转向，符号由 free_sign 标定。
    前提：判向那一刻**车必须停稳**（阶段一本来就在近点等待，天然满足）；
          车一动，底盘位移会混进块心位移，这条路径就不可信。
    用途：保证"看不见盘沿"时 turntable 行仍有数据，而不是静默变成 lost。

两条路径共用窗口/投票/方向记忆；切换路径会清空窗口（坐标系不同），但**不清方向记忆**。

为什么不用角度求导：
    stop_detect.py 已用比赛视频实测过：盘心噪声 5~10 px、块心 1 px，r≈150 px 时
    角误差可达 4°；再除以 1/30 s 帧间隔，噪声被放大成 ~120°/s，与真实转速
    20~60°/s 同量级，任何阈值都分不开。

输出口径（与 obs_client.fmt_turntable、C++ obs.h 逐字节一致）：
    rot   0/1        0=静止，1=转动
    dir   cw/ccw/na  na 表示方向未知或已过期；静止时保留最近方向（dir_ttl_s 内）
    conf  0..1       本次结论的把握；样本不足时给 0，调用方按"不可用"处理
                     —— 返回"记忆方向"时，conf 是**该方向锁存时**的一致性，不是本次窗口的
                     （本次窗口可能正被车体运动污染；用它的 agree 给旧方向背书会错配）

用法：
    tk = TurntableTracker()
    # A：盘心可用
    rot, direction, conf = tk.update(t, uc, vc, u, v, color=cid)
    # B：盘心不可用（或置信度低）
    rot, direction, conf = tk.update_no_center(t, u, v, color=cid)
    # 这一帧块都没看到
    tk.lost(t)
    if conf > 0.0:
        send(fmt_turntable(t, rot, direction, conf))

纪律：
    * 只喂**同一个**物料目标；换块（颜色变 / 位置跳变超 jump_px / 断流）会自动清窗口，
      但**不清方向记忆**——决策层要的"方向已知"跨块有效。
    * 判不出时返回 conf=0，调用方不得把 conf=0 的 dir 当成结论。
"""
from collections import deque
import math

__all__ = ["TurntableTracker", "screen_turn_sign", "free_turn_sign"]

CW = "cw"
CCW = "ccw"
NA = "na"

_DIRS = (CW, CCW, NA)

MODE_CENTER = "center"
MODE_FREE = "free"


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


def free_turn_sign(samples, move_px=2.0, min_ratio=0.5):
    """samples=[(u, v), ...]（块心绝对位置，无盘心）-> (sign, steps, agree)。

    sign  = +1 块心向 +u 移动 / -1 向 -u 移动 / 0 判不出
    steps = 参与投票的位移段数
    agree = 占优符号比例

    只统计"以横向为主"的位移段（|du| >= |dv| * min_ratio）：近点切向在画面里
    近似横向；纵向为主的位移多半是相机俯仰/换块，不参与方向投票。
    """
    if move_px <= 0:
        raise ValueError("move_px 必须 > 0")
    if not (0.0 < min_ratio <= 1.0):
        raise ValueError("min_ratio 必须在 (0,1]")
    pos = neg = 0
    for (u0, v0), (u1, v1) in zip(samples, samples[1:]):
        du, dv = u1 - u0, v1 - v0
        if math.hypot(du, dv) < move_px:
            continue
        if abs(du) < abs(dv) * min_ratio:
            continue          # 以纵向为主：不算方向证据
        if du > 0.0:
            pos += 1
        elif du < 0.0:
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
        dir_sign    A 路径符号：+1 屏幕顺时针映射为 cw；装反/镜像时改 -1
        free_sign   B 路径符号：+1 块心向 +u 移动映射为 cw；按实车标定改 -1
        dir_ttl_s   方向记忆保留秒数。默认 8.0（约一圈），超时降级为 na
        agree_min   方向投票一致率下限，低于它判"方向不明"。默认 0.75
    """

    def __init__(self, window_s=0.3, min_frames=4, move_px=2.0, jump_px=40.0,
                 gap_s=0.4, dir_sign=1, free_sign=1, dir_ttl_s=8.0, agree_min=0.75):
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
        if free_sign not in (1, -1):
            raise ValueError("free_sign 只能是 +1 或 -1")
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
        self.free_sign = int(free_sign)
        self.dir_ttl_s = float(dir_ttl_s)
        self.agree_min = float(agree_min)

        self._samples = deque()      # (t, x, y)：A 路径存相对盘心，B 路径存绝对像素
        self._mode = None            # MODE_CENTER / MODE_FREE
        self._last_uv = None
        self._last_color = None
        self._last_t = None
        self._last_dir = NA
        self._last_dir_t = None
        # 方向锁存那一刻的一致性；返回"记忆方向"时用它，不用本次窗口的 agree
        self._last_conf = 0.0

    # ---------------------------------------------------------------- 状态

    def reset(self, clear_direction=False):
        """清窗口与目标记忆；默认保留方向记忆（换块不等于方向作废）。"""
        self._samples.clear()
        self._mode = None
        self._last_uv = None
        self._last_color = None
        self._last_t = None
        if clear_direction:
            self._last_dir = NA
            self._last_dir_t = None
            self._last_conf = 0.0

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

    @property
    def mode(self):
        """最近一次判定走的路径（"center"/"free"/None），日志用。"""
        return self._mode

    # ---------------------------------------------------------------- 主入口

    def update(self, t, uc, vc, u, v, color=None, now=None):
        """A 路径：喂一帧（盘心 + 同一目标块心）；返回 (rot, dir, conf)。

        rot/dir 是"本帧结论"，conf 是把握；样本不足时 conf=0（rot 取 0，dir 取方向记忆）。
        now 只给方向的 TTL 判断用，缺省用 t。两条路径均丢弃重复或倒序帧（conf=0）。
        """
        t, uc, vc, u, v = float(t), float(uc), float(vc), float(u), float(v)
        if not all(math.isfinite(x) for x in (t, uc, vc, u, v)):
            return 0, self.direction(now if now is not None else t), 0.0
        return self._feed(t, u - uc, v - vc, (u, v), color, now, MODE_CENTER)

    def update_no_center(self, t, u, v, color=None, now=None):
        """B 路径（盘心不可用）：只用块心绝对位置判方向。

        前提：调用期间**车停稳**。车一动，块心位移会混进底盘运动，这条路径不可信。
        """
        t, u, v = float(t), float(u), float(v)
        if not all(math.isfinite(x) for x in (t, u, v)):
            return 0, self.direction(now if now is not None else t), 0.0
        return self._feed(t, u, v, (u, v), color, now, MODE_FREE)

    # ---------------------------------------------------------------- 内部

    def _feed(self, t, x, y, uv, color, now, mode):
        now = t if now is None else float(now)

        if not math.isfinite(now):
            return 0, NA, 0.0

        # 旧帧没有新证据。重算旧窗口会把锁存时间续到 now，甚至让过期方向重新生效。
        if self._last_t is not None and t <= self._last_t:
            return 0, self.direction(now), 0.0

        # 换路径 / 换块 / 断流：清窗口，但保留方向记忆
        if self._mode is not None and mode != self._mode:
            self._samples.clear()
        if self._last_t is not None and (t - self._last_t) > self.gap_s:
            self._samples.clear()
        if self._last_uv is not None:
            if math.hypot(uv[0] - self._last_uv[0], uv[1] - self._last_uv[1]) > self.jump_px:
                self._samples.clear()
        if color is not None and self._last_color is not None and color != self._last_color:
            self._samples.clear()

        self._mode = mode
        self._samples.append((t, x, y))
        self._last_uv = uv
        self._last_color = color if color is not None else self._last_color
        self._last_t = t

        while self._samples and (t - self._samples[0][0]) > self.window_s:
            self._samples.popleft()

        return self._verdict(now)

    def _verdict(self, now):
        if len(self._samples) < self.min_frames:
            return 0, self.direction(now), 0.0

        pairs = [(s[1], s[2]) for s in self._samples]
        max_step = 0.0
        for (x0, y0), (x1, y1) in zip(pairs, pairs[1:]):
            max_step = max(max_step, math.hypot(x1 - x0, y1 - y0))

        if self._mode == MODE_FREE:
            sign, steps, agree = free_turn_sign(pairs, self.move_px)
            phys_sign = sign * self.free_sign
        else:
            sign, steps, agree = screen_turn_sign(pairs, self.move_px)
            phys_sign = sign * self.dir_sign

        moving = steps >= 2 and max_step >= self.move_px

        if moving:
            if agree < self.agree_min:
                # 有位移但方向不统一：转动中的抖动/换块过渡，先不下方向结论
                return 1, self.direction(now), 0.0
            direction = CW if phys_sign > 0 else CCW
            if self._mode == MODE_FREE and self.direction(now) != NA:
                # B 路径（盘心不可用）靠块心绝对位移判向，车体一动就会被污染。
                # 因此只允许"从空记忆里锁存一次"，不覆盖已有方向——已有方向只能由
                # A 路径（相对盘心，免疫平移）或 TTL 过期后的新窗口改写。
                # 理由：车动产生的伪方向若覆盖已锁存的好方向，后续每帧都会重发这个错值，
                # 决策层再怎么投票也纠正不回来（2026-12-09 推演，见 issue #46）。
                # conf 用**锁存时**的一致性：本次窗口的一致度描述的是本次（可能被污染的）
                # 判向，拿它给旧方向背书会让下游按 conf 加权时拿到错配的置信度。
                return 1, self.direction(now), self._last_conf
            self._last_dir = direction
            self._last_dir_t = now
            self._last_conf = agree
            return 1, direction, agree

        still_conf = 1.0 - 0.5 * min(1.0, max_step / self.move_px)
        return 0, self.direction(now), still_conf
