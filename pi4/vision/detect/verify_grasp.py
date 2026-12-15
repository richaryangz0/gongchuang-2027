#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""verify_grasp.py -- 抓取校验：抬升窗口内物块像素面积一致性判定

对应 Issue #62「抓取校验门控」的**视觉侧**实现，产出一条新观测行：

    grasp_ok <t> <0|1> <conf>

- `1` = 判定抓到了；`0` = 判定没抓到
- 流式发送（每帧一条）；**单帧不可信**，决策层要连续 `verify_frames`（默认 3）帧
  一致才采信，超时未结论按保守 FAIL 处理
- **视觉侧不做迟滞**：每帧独立给结论，不在这里累计"连续 N 帧"。但为了不让单帧噪声
  翻结论，半径取最近 `recent_frames`（默认 3）帧的**中位数**，且连续丢帧不超过
  `miss_tol`（默认 2）帧时**不产出行**——这是平滑与容错，不是跨帧的结论保持
- `conf=0` 表示"本帧没有可判目标"，等价于不产出行（与 turntable 那条口径一致）

## 判据原理（没有抓稳传感器，只能看画面）

相机装在升降机构上，夹爪闭合后相机和物块一起抬升：

    * 抓到了   → 物块跟着相机走，距离不变 → **像素面积基本不变**
    * 没抓到   → 物块留在原地，相机远离   → **像素面积明显变小**（甚至出画）

所以判据是「当前像素半径 / 基线像素半径」的比值。**刻意不用 `area_mm2`**：
抬升本身改变工作距离，mm² 换算依赖单应标定的平面高度，高度一变数值就系统性
漂移；像素面积的比值不受标定误差影响。

## 基线从哪来

视觉侧没有"抓取开始"的下行信号（obs_client 只发不收），不能等外部触发。本模块
在**同一物块被连续跟踪的头 `base_frames` 帧**取中位数作基线，跟踪断开时重建。
所以 `grasp_ok` 在未建立基线的前几帧返回 `(None, 0.0)`，不发这一行。

## 局限（未真机验证，别当已验证能力）

1. **夹爪遮挡**：闭爪可能压住块顶，面积本来就会掉 → 误判 `ok=0`。预留
   `occlusion_tol` 参数，装车后按真实遮挡量回填。
2. **阈值待实测**：抬升量小于视野余量时，没抓到的块可能仍留在画面里只是略小，
   `shrink_ratio` 的初值 0.6 是拍的，不是测的。
3. **"消失 = 没抓到"是假设**：靠"抓到的块跟着相机走、不会出画"这个前提成立。

用法：

    tk = VerifyGraspTracker()
    ok, conf = tk.update(t, blocks_now, focus=(W / 2, H / 2))

`blocks_now` 只要元素带 `u`/`v`/`r_px`/`cid`/`conf` 即可（`detect_block.Block` 满足），
本模块不 import cv2，纯 stdlib，便于离线单测。
"""
from collections import deque
import math
import statistics

__all__ = ["VerifyGraspTracker"]


class VerifyGraspTracker:
    """跨帧跟踪同一个物块，比较其像素半径与基线，给出抓取校验结论。

    参数：
        base_frames   建立基线的帧数。默认 5（30fps 下约 0.17 s）
        shrink_ratio  判"没抓到"的半径比阈值：当前/基线 < 它 → ok=0。默认 0.6
        track_px      同一物块两帧间允许的位置跳变像素；超过视为换块/断轨。默认 40
        recent_frames 取当前半径中位数的帧数，压单帧噪声。默认 3
        miss_tol      连续丢帧容限：不超过它时本帧不产出行（防止单帧漏检就翻结论）
        occlusion_tol 留给"夹爪遮挡"的额外容差：比值在 [shrink_ratio, occlusion_tol)
                      区间时仍判抓到但压低 conf。默认 0.0（关闭，装车后回填）
    """

    def __init__(self, base_frames=5, shrink_ratio=0.6, track_px=40.0,
                 recent_frames=3, miss_tol=2, occlusion_tol=0.0):
        if base_frames < 2:
            raise ValueError("base_frames 至少 2")
        if not (0.0 < shrink_ratio < 1.0):
            raise ValueError("shrink_ratio 必须在 (0,1)")
        if track_px <= 0:
            raise ValueError("track_px 必须 > 0")
        if recent_frames < 1:
            raise ValueError("recent_frames 至少 1")
        if miss_tol < 0:
            raise ValueError("miss_tol 不能为负")
        if not (0.0 <= occlusion_tol <= 1.0):
            raise ValueError("occlusion_tol 必须在 [0,1]")
        if occlusion_tol and occlusion_tol < shrink_ratio:
            raise ValueError("occlusion_tol 不应小于 shrink_ratio")

        self.base_frames = int(base_frames)
        self.shrink_ratio = float(shrink_ratio)
        self.track_px = float(track_px)
        self.recent_frames = int(recent_frames)
        self.miss_tol = int(miss_tol)
        self.occlusion_tol = float(occlusion_tol)

        self._u = None
        self._v = None
        self._cid = None
        self._base = None          # 基线半径（px）
        self._base_buf = []
        self._recent = deque()
        self._miss = 0

    # ---------------------------------------------------------------- 状态

    def reset(self):
        """清跟踪与基线（新会话/换目标用）。"""
        self._u = self._v = None
        self._cid = None
        self._base = None
        self._base_buf = []
        self._recent.clear()
        self._miss = 0

    @property
    def baseline(self):
        """当前基线半径（px）；未建立时为 None。"""
        return self._base

    @property
    def ratio(self):
        """当前半径 / 基线；任一缺失时为 None。"""
        if self._base is None or not self._recent:
            return None
        return statistics.median(self._recent) / self._base

    # ---------------------------------------------------------------- 主入口

    def update(self, t, items, focus=None):
        """喂一帧检测结果，返回 (ok, conf)。

        ok   : 1/0；None 表示"本帧不产出行"（基线未建立，或丢帧在容限内）
        conf : 0..1；ok 为 None 时恒为 0.0

        focus: (u, v) 起始跟踪时优先选的像素位置，通常给画面中心（夹爪对准处）。
               只在还没有跟踪目标时用于挑第一块；None 时取 conf 最高的一块。
        """
        items = [b for b in (items or [])
                 if math.isfinite(getattr(b, "r_px", 0.0)) and b.r_px > 0.0]

        cur = self._pick(items, focus)
        if cur is None:
            return self._on_miss()

        self._miss = 0
        self._u, self._v, self._cid = cur.u, cur.v, getattr(cur, "cid", None)
        r = float(cur.r_px)

        self._recent.append(r)
        while len(self._recent) > self.recent_frames:
            self._recent.popleft()

        if self._base is None:
            self._base_buf.append(r)
            if len(self._base_buf) < self.base_frames:
                return None, 0.0
            self._base = statistics.median(self._base_buf)
            self._base_buf = []
            self._recent.clear()
            self._recent.append(r)
            return None, 0.0            # 基线刚建好，下一帧起才给结论

        ratio = self.ratio
        if ratio >= self.shrink_ratio:
            top = self.occlusion_tol if self.occlusion_tol > self.shrink_ratio else 1.0
            span = max(top - self.shrink_ratio, 1e-9)
            frac = min(1.0, (ratio - self.shrink_ratio) / span)
            return 1, 0.5 + 0.5 * frac
        frac = min(1.0, (self.shrink_ratio - ratio) / self.shrink_ratio)
        return 0, 0.5 + 0.5 * frac

    # ---------------------------------------------------------------- 内部

    def _pick(self, items, focus):
        """挑出本帧要跟的那块；断轨/换块返回 None。"""
        if not items:
            return None
        if self._u is None:
            if focus is not None:
                return min(items, key=lambda b: math.hypot(b.u - focus[0], b.v - focus[1]))
            return max(items, key=lambda b: getattr(b, "conf", 0.0))

        cid = self._cid
        near = []
        for b in items:
            if cid is not None and getattr(b, "cid", None) != cid:
                continue
            d = math.hypot(b.u - self._u, b.v - self._v)
            if d <= self.track_px:
                near.append((d, b))
        if not near:
            return None
        return min(near, key=lambda p: p[0])[1]

    def _on_miss(self):
        """本帧没有可跟目标：容限内不发声，超了判"没抓到"并清基线。"""
        self._miss += 1
        if self._miss <= self.miss_tol:
            return None, 0.0
        extra = min(self._miss - self.miss_tol, 4)
        conf = min(0.9, 0.5 + 0.1 * extra)
        # 目标已不在：清轨道与基线，下次出现重新建基线
        self._u = self._v = None
        self._cid = None
        self._base = None
        self._base_buf = []
        self._recent.clear()
        return 0, conf
