#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_print_sheets.py -- 按比赛规则 1:1 生成可打印的测试板（矢量 PDF）

依据：2027 工创赛·智能+工程创新赛道《命题与运行》初赛
    · 环板 580×150，3 组，每组 6 个同心环，线宽 1.5 mm
    · 环外径：1环 φ+3、2环 φ1+5、3环 φ2+7、4环 φ3+10、5环 φ4+10、6环 φ5+10
      取物料最大直径 φ=50  ->  53 / 58 / 65 / 75 / 85 / 95 mm
    · 二维码 80×80 mm（含边框），板 A4 横放
    · 物料：圆台 顶 φ30 / 底 φ50 / 高 80（3D 打印件，这里只给俯视模板）
    · 黑障碍 φ50×100（俯视同为 φ50 —— 必须能和黑物料区分）

产出（print/）：
    ring_group_A4.pdf          单组 6 环（A4 竖放，1:1）
    ring_board_580x150_A4x2.pdf 整板 580×150，拆成 2 张 A4 横放，带对位标记
    qr_board_A4.pdf            A4 横放，80×80 二维码（矢量方块）
    calib_200x150_A4.pdf       单应标定纸：200×150 矩形 + 3 个 holdout 点
    block_templates_A4.pdf     φ50/φ30 俯视模板（物料 / 黑障碍）

用法（用带 cv2 的解释器跑）：
    "%LOCALAPPDATA%\\camenv\\Scripts\\python.exe" tools\\make_print_sheets.py
"""
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
OUT = os.path.join(ROOT, "print")

MM2PT = 72.0 / 25.4            # 1 mm = 2.8346 pt
K = 0.5522847498               # 圆的三次贝塞尔系数


# ---------------------------------------------------------------- 极简 PDF
class Pdf:
    def __init__(self):
        self.pages = []

    def page(self, w_mm, h_mm):
        self.pages.append([w_mm, h_mm, []])
        return self

    def _op(self, s):
        self.pages[-1][2].append(s)

    # 坐标：mm，原点在**左下角**（PDF 原生方向）
    def line(self, x1, y1, x2, y2, width=0.2, gray=0.0, dash=None):
        self._op("%.2f w %.2f G" % (width * MM2PT, gray))
        self._op("[%s] 0 d" % (" ".join("%g" % d for d in dash) if dash else ""))
        self._op("%.3f %.3f m %.3f %.3f l S" % (x1 * MM2PT, y1 * MM2PT,
                                                x2 * MM2PT, y2 * MM2PT))

    def circle(self, cx, cy, r, width=1.5, gray=0.0, dash=None):
        self._op("%.2f w %.2f G" % (width * MM2PT, gray))
        self._op("[%s] 0 d" % (" ".join("%g" % d for d in dash) if dash else ""))
        cx, cy, r = cx * MM2PT, cy * MM2PT, r * MM2PT
        k = K * r
        p = []
        p.append((cx + r, cy))
        p.append((cx + r, cy + k))     # 控制点
        # 用 4 段贝塞尔画整圆
        segs = [
            ((cx + r, cy), (cx + r, cy + k), (cx + k, cy + r), (cx, cy + r)),
            ((cx, cy + r), (cx - k, cy + r), (cx - r, cy + k), (cx - r, cy)),
            ((cx - r, cy), (cx - r, cy - k), (cx - k, cy - r), (cx, cy - r)),
            ((cx, cy - r), (cx + k, cy - r), (cx + r, cy - k), (cx + r, cy)),
        ]
        self._op("%.3f %.3f m" % (cx + r, cy))
        for a, c1, c2, b in segs:
            self._op("%.3f %.3f %.3f %.3f %.3f %.3f c" % (c1[0], c1[1], c2[0], c2[1], b[0], b[1]))
        self._op("S")

    def text(self, x, y, s, size=8, gray=0.0):
        self._op("%.2f g BT /F1 %.2f Tf %.3f %.3f Td (%s) Tj ET"
                 % (gray, size, x * MM2PT, y * MM2PT, s.replace("(", r"\(").replace(")", r"\)")))

    def rect(self, x, y, w, h, width=0.3, gray=0.0, fill_gray=None):
        if fill_gray is not None:
            self._op("%.3f g %.3f %.3f %.3f %.3f re f" % (fill_gray,
                                                           x * MM2PT, y * MM2PT, w * MM2PT, h * MM2PT))
        self._op("%.2f w %.2f G %.3f %.3f %.3f %.3f re S" % (width * MM2PT, gray,
                                                              x * MM2PT, y * MM2PT, w * MM2PT, h * MM2PT))

    def cross(self, cx, cy, size=5.0, width=0.3):
        self.line(cx - size, cy, cx + size, cy, width)
        self.line(cx, cy - size, cx, cy + size, width)

    def save(self, path):
        objs = []          # 1-based 对象内容

        def add(s):
            objs.append(s)
            return len(objs)

        font_id = None
        pages_id = None
        page_ids = []
        content_ids = []

        # 先占位：1=catalog, 2=pages, 3=font
        objs.append("")        # 1
        objs.append("")        # 2
        objs.append("<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>")   # 3
        font_id = 3

        for (w, h, ops) in self.pages:
            content = "q\n" + "\n".join(ops) + "\nQ\n"
            cid = add("<< /Length %d >>\nstream\n%s\nendstream" % (len(content), content))
            content_ids.append(cid)
            pid = add("<< /Type /Page /Parent 2 0 R /MediaBox [0 0 %.3f %.3f] "
                      "/Resources << /Font << /F1 %d 0 R >> >> /Contents %d 0 R >>"
                      % (w * MM2PT, h * MM2PT, font_id, cid))
            page_ids.append(pid)

        objs[0] = "<< /Type /Catalog /Pages 2 0 R >>"
        objs[1] = ("<< /Type /Pages /Count %d /Kids [%s] >>"
                   % (len(page_ids), " ".join("%d 0 R" % i for i in page_ids)))

        # 写文件 + xref
        out = bytearray(b"%PDF-1.4\n")
        offsets = [0]
        for i, body in enumerate(objs, start=1):
            offsets.append(len(out))
            out += ("%d 0 obj\n%s\nendobj\n" % (i, body)).encode("latin-1")
        xref_pos = len(out)
        n = len(objs) + 1
        out += ("xref\n0 %d\n" % n).encode()
        out += b"0000000000 65535 f \n"
        for off in offsets[1:]:
            out += ("%010d 00000 n \n" % off).encode()
        out += ("trailer\n<< /Size %d /Root 1 0 R >>\nstartxref\n%d\n%%%%EOF\n"
                % (n, xref_pos)).encode()
        with open(path, "wb") as f:
            f.write(out)
        return path


# ---------------------------------------------------------------- 图形
PHI = 50.0        # 物料最大直径（初赛圆台底面 φ50）；改这里可重算全套环径
RING_OD = [PHI + 3, PHI + 8, PHI + 15, PHI + 25, PHI + 35, PHI + 45]   # 表3 递推
RING_W = 1.5                                        # 线宽


def draw_ring_group(p, cx, cy, label=True, font=7.0):
    """画一组 6 环（外径按 RING_OD，线宽 1.5）。"""
    r_out = [d / 2.0 for d in RING_OD]
    for i, ro in enumerate(r_out):
        # 线宽以外沿计：中心线半径 = 外径/2 - 线宽/2
        p.circle(cx, cy, ro - RING_W / 2.0, width=RING_W)
        if label:
            r_in = r_out[i - 1] if i > 0 else 0.0
            gap = (ro - RING_W / 2.0) - (r_in + RING_W / 2.0) if i > 0 else 99.0
            if gap >= 8.0:          # 只有够宽才写字（1.5mm 线 + 2.5mm 间距放不下字）
                r_mid = (ro + r_in) / 2.0
                p.text(cx - 1.2, cy + r_mid - 1.0, str(i + 1), size=font)


def sheet_ring_group():
    p = Pdf()
    p.page(210, 297)
    cx, cy = 105, 180
    p.text(15, 280, "RING GROUP  6 rings  OD=53/58/65/75/85/95 mm  line=1.5 mm", size=7.5)
    p.text(15, 271, "PHI=50mm (block max dia). Print at 100%% - do NOT fit to page.", size=7.5)
    p.text(15, 262, "Measure ring 6 outer dia after printing: must be 95 +/- 1 mm", size=7.5)
    # 参考框 100×100
    p.rect(cx - 50, cy - 50, 100, 100, width=0.2)
    draw_ring_group(p, cx, cy, label=False)
    p.cross(cx, cy, 4, 0.2)
    p.text(cx - 50, cy - 58, "100 x 100 mm reference box (measure it)", size=6.5)
    p.text(cx - 50, cy - 66, "rings 1..6 (inner->outer) outer dia: 53 58 65 75 85 95 mm", size=6)
    # 标尺
    p.line(cx - 50, cy - 70, cx + 50, cy - 70, 0.3)
    for k in range(0, 101, 10):
        p.line(cx - 50 + k, cy - 70, cx - 50 + k, cy - 67, 0.2)
    p.text(cx - 50, cy - 78, "0                50                100 mm", size=6)
    return p.save(os.path.join(OUT, "ring_group_A4.pdf"))


def sheet_ring_board():
    """580×150 拆成 3 张 A4 横放，切在"环之间的空隙"里（不切到任何一组）。

    三组中心 140/290/440，外径 95 -> 各组占 [92.5,187.5] [242.5,337.5] [392.5,487.5]
    切点取 215 与 365（都在空隙内），三页宽度 215/150/215 都 <= 297(A4 横放)。
    """
    p = Pdf()
    cys = 75.0
    centers = [140.0, 290.0, 440.0]
    pages = [(0.0, 215.0), (215.0, 365.0), (365.0, 580.0)]
    for page_i, (x0, x1) in enumerate(pages):
        w = x1 - x0
        p.page(297, 210)
        off = (297.0 - w) / 2.0
        y_off = 30.0
        p.text(off, 195, "RING BOARD 580x150  page %d/3   x = %.0f..%.0f mm" % (page_i + 1, x0, x1), size=7)
        p.text(off, 187, "overlap edges: cut on the dashed line, align the crosses, tape", size=6.5)
        if page_i == 0:
            p.text(off, 170, "ring outer dia: 1:53 2:58 3:65 4:75 5:85 6:95 mm (line 1.5 mm)", size=6)

        # 组
        for cx in centers:
            if x0 - 1 <= cx <= x1 + 1:
                draw_ring_group(p, off + cx - x0, y_off + cys, label=False)

        # 板边界 + 切缝（切缝画在页边，两侧都有十字对位）
        p.line(off, y_off, off + w, y_off, 0.3)
        p.line(off, y_off + 150, off + w, y_off + 150, 0.3)
        for (sx, tag) in ((0.0, "L"), (w, "R")):
            if (sx == 0.0 and page_i == 0) or (sx == w and page_i == len(pages) - 1):
                continue
            p.line(off + sx, y_off - 14, off + sx, y_off + 164, 0.3, dash=(4, 2))
            p.text(off + sx - 4, y_off - 20, "CUT %s" % tag, size=6)
            for yy in (y_off + 5, y_off + 75, y_off + 145):
                p.cross(off + sx, yy, 4, 0.25)
        p.text(off, y_off - 26, "board bottom edge y=0 ; top edge y=150", size=6)
    return p.save(os.path.join(OUT, "ring_board_580x150_A4x3.pdf"))


def sheet_qr():
    """A4 横放，80×80 二维码（矢量方块，含 4 模块静区）。"""
    import cv2 as _cv
    enc = _cv.QRCodeEncoder.create()
    qr = enc.encode("452+321+254+312")
    qr = _cv.copyMakeBorder(qr, 4, 4, 4, 4, _cv.BORDER_CONSTANT, value=255)
    n = qr.shape[0]
    total_mm = 80.0
    mod = total_mm / n

    p = Pdf()
    p.page(297, 210)
    cx, cy = 148.5, 105.0
    x0 = cx - total_mm / 2.0
    y0 = cy - total_mm / 2.0
    p.text(20, 195, "QR BOARD  A4 landscape   code 80x80 mm incl. border   text: 452+321+254+312", size=7)
    p.text(20, 187, "white modules are paper; black modules printed. Print at 100%%.", size=6.5)
    for r in range(n):
        for c in range(n):
            if qr[r, c] < 128:
                # 图像行 r 从上往下，PDF y 向上：翻转
                p.rect(x0 + c * mod, y0 + (n - 1 - r) * mod, mod, mod,
                       width=0.05, fill_gray=0.0)
    p.rect(x0, y0, total_mm, total_mm, width=0.3)   # 80×80 外框（含边框）
    p.text(x0, y0 - 8, "80 x 80 mm (measure the outer frame)", size=6.5)
    return p.save(os.path.join(OUT, "qr_board_A4.pdf"))


def sheet_calib():
    """单应标定纸：200×150 矩形（左下角为原点）+ 3 个 holdout 十字。"""
    p = Pdf()
    p.page(210, 297)
    ox, oy = 5.0, 100.0          # 矩形左下角（纸内）
    W, H = 200.0, 150.0
    p.text(12, 285, "HOMOGRAPHY CALIB  rect 200x150 mm   origin = BL corner", size=7.5)
    p.text(12, 277, "print 100%; measure the rect with a ruler and type the real size", size=7)
    p.rect(ox, oy, W, H, width=0.5)
    # 四角十字 + 坐标
    for (cx, cy, name) in ((ox, oy, "0,0"), (ox + W, oy, "200,0"),
                           (ox + W, oy + H, "200,150"), (ox, oy + H, "0,150")):
        p.cross(cx, cy, 5, 0.4)
        p.text(cx - 8, cy - 9, name, size=6)
    # holdout 点（与执行单一致的三个位置）
    for (hx, hy) in ((60, 40), (120, 80), (160, 30)):
        p.cross(ox + hx, oy + hy, 3.5, 0.3)
        p.text(ox + hx + 4, oy + hy + 3, "%d,%d" % (hx, hy), size=5.5)
    p.text(ox, oy - 12, "holdout points: 60,40 / 120,80 / 160,30 (mm from BL corner)", size=6.5)
    p.text(ox, oy - 19, "no circles on this sheet - detect_circle would grab them", size=6.5)
    return p.save(os.path.join(OUT, "calib_200x150_A4.pdf"))


def sheet_templates():
    """物料/障碍俯视模板：φ50 三个 + φ50 虚线（黑障碍）+ φ30（顶面）。"""
    p = Pdf()
    p.page(210, 297)
    p.text(12, 285, "TOP-VIEW TEMPLATES  block base PHI50 / top PHI30 / obstacle PHI50", size=7)
    p.text(12, 277, "cut along the lines or lay parts on top to compare silhouette", size=6.5)
    # 三个 φ50 实线（物料底面）
    for i, cx in enumerate((40.0, 105.0, 170.0)):
        p.circle(cx, 240, 25.0, width=0.4)
        p.text(cx - 4, 232, "50", size=7)
        p.text(cx - 12, 222, "block base", size=5.5)
    # φ30（物料顶面）
    p.circle(60.0, 170, 15.0, width=0.4)
    p.text(52, 164, "30 top", size=6)
    # φ50 虚线（黑障碍俯视，和物料同样粗 —— 用来测能不能分开）
    p.circle(130.0, 170, 25.0, width=0.4, dash=(3, 2))
    p.text(112, 163, "obstacle PHI50", size=6)
    p.text(12, 130, "note: obstacle is 100 mm tall, block is 80 mm tall - top-face scale differs", size=6.5)
    return p.save(os.path.join(OUT, "block_templates_A4.pdf"))


def main():
    os.makedirs(OUT, exist_ok=True)
    paths = [sheet_ring_group(), sheet_ring_board(), sheet_qr(),
             sheet_calib(), sheet_templates()]
    for p in paths:
        print("%-46s %7.1f KB" % (os.path.basename(p), os.path.getsize(p) / 1024.0))
    print("\n输出目录: %s" % OUT)
    print("打印设置: 缩放=100%（实际大小）/ 不勾选“适合页面”")
    return 0


if __name__ == "__main__":
    sys.exit(main())
