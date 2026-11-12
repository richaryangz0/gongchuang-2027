#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""capture.py -- 实时窗口的存图 / 连拍公共件（detect_* 与 tools/cam_view 共用）

为什么单独一个文件:
    原先每个 live 脚本各写一份"按 s 存图"，行为还不一致：
    detect_block 覆盖同名文件且不打印、detect_disk 只在检测到目标时才存、
    detect_ring 覆盖、detect_qr / detect_circle 根本没有存图键。
    这里统一成: 唯一文件名 + 终端打印路径 + 画面浮字确认 + b 键连拍。

用法:
    from capture import Capturer
    shots = Capturer("block")          # 前缀只影响文件名

    while True:
        ok, frame = cap.read()
        vis = draw_something(frame)

        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        elif k in (ord("s"), ord("S")):
            shots.snap(vis)                    # 单张（当前画面，含标注）
        elif k in (ord("b"), ord("B")):
            shots.burst(cap, args.burst)       # 连拍 N 张原图（不含标注）

        cv2.imshow("win", shots.overlay(vis))  # overlay 必须在 imshow 前调用

文件名（都在 out/captures/ 下，已在 .gitignore 里）:
    <prefix>_<YYYYmmdd_HHMMSS>_<seq>.png        单张，seq 从 01 递增，永不覆盖
    burst_<prefix>_<YYYYmmdd_HHMMSS>_<i>.png    连拍，i 从 00 递增

注意: 连拍是同步抓帧 + sleep(delay)，期间画面会卡住约 n*delay 秒，这是有意的
    （保证每张之间有真实时间间隔，而不是 10 张几乎一样的连帧）。
"""
import os
import time

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))


def save_png(path, img):
    """写 png，路径可以带中文（用 imencode + tofile 绕开 cv2.imwrite 的编码问题）。"""
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


class Capturer:
    """管理 out/captures/ 下的单张快照与连拍。"""

    def __init__(self, prefix, outdir=None, burst=10, delay=0.15,
                 toast_sec=1.2, pos=(10, 34)):
        self.prefix = prefix
        self.outdir = outdir or os.path.join(HERE, "out", "captures")
        self.burst_n = int(burst)
        self.delay = float(delay)
        self.toast_sec = float(toast_sec)
        self.pos = pos
        self.seq = 0
        self._toast = ""
        self._until = 0.0

    # ---- 内部 ----
    def _flash(self, text):
        self._toast = text
        self._until = time.time() + self.toast_sec
        return text

    def _path(self, kind, i=None):
        ts = time.strftime("%Y%m%d_%H%M%S")
        if i is None:
            name = "%s_%s_%02d.png" % (self.prefix, ts, self.seq % 100)
        else:
            name = "burst_%s_%s_%02d.png" % (self.prefix, ts, i)
        return os.path.join(self.outdir, name)

    # ---- 对外 ----
    def snap(self, img):
        """存一张当前画面（通常带检测标注），返回给 overlay 用的提示文本。"""
        self.seq += 1
        p = self._path("snap")
        if not save_png(p, img):
            print("save FAILED: %s" % p)
            return self._flash("save failed")
        print("saved %s" % p)
        return self._flash("saved #%d" % self.seq)

    def burst(self, cap, n=None):
        """连拍 n 张原图（不做检测/标注）。cap 为 None 时（静态图模式）直接跳过。"""
        n = int(n or self.burst_n)
        if cap is None:
            print("burst: 静态图模式，没有相机可连拍")
            return self._flash("burst: no camera")
        ts = time.strftime("%Y%m%d_%H%M%S")
        got = 0
        for i in range(n):
            ok, f = cap.read()
            if ok and f is not None:
                p = os.path.join(self.outdir,
                                 "burst_%s_%s_%02d.png" % (self.prefix, ts, i))
                if save_png(p, f):
                    got += 1
            time.sleep(self.delay)
        print("burst: %d/%d -> %s" % (got, n, self.outdir))
        return self._flash("burst %d/%d" % (got, n))

    def overlay(self, vis):
        """把最近一条提示画到画面上（绿色，1.2 秒后自动消失）。"""
        if self._toast and time.time() < self._until:
            cv2.putText(vis, self._toast, self.pos, cv2.FONT_HERSHEY_SIMPLEX,
                        0.9, (0, 255, 0), 2, cv2.LINE_AA)
        return vis
