#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""make_intr_board.py -- 生成可直接打印的内参标定板（A4，600 dpi 1-bit）

为什么要自己生成：聊天里转的截图不知道格边、行列数、字典，打印出来还得猜参数。
这张纸把"几行几列、格边多少、标尺多长"印在一起，打印后量一下标尺就能反推真实格边。

默认：A4 横向、棋盘格 9x6 内角点（10x7 个格）、格边 20.00 mm、右下 100 mm 标尺。
产物（都是同一张纸）：
    print/intr_chessboard_9x6_20mm_A4.pdf   页面尺寸精确 A4（841.9 x 595.3 pt）
    print/intr_chessboard_9x6_20mm_A4.png   600 dpi，给不支持 PDF 的打印流程兜底

打印：A4、实际大小 100%（不要"适应页面"）。量标尺 0~100 刻度：
    正好 100.0 mm  -> --square 20
    量到 98.5 mm    -> --square 19.7   (20 * 98.5 / 100)
等比缩放不改变内参（只是换了单位），所以打印缩放不用重做，量准了填进去就行；
怕的是横竖拉伸，所以别勾"拉伸以填满页面"。

依赖：Pillow（`pip install pillow`）。只在本机生成打印件用，树莓派不需要。

用法：
    python tools/make_intr_board.py
    python tools/make_intr_board.py --square 20 --inner 9x6
    python tools/make_intr_board.py --no-labels          # 干净板，只有格子
"""
import argparse
import os

from PIL import Image, ImageDraw, ImageFont

MM = 25.4
PAGE_W, PAGE_H = 297.0, 210.0     # A4 横向，毫米

FONT_CANDIDATES = [
    r"C:\Windows\Fonts\msyh.ttc",
    r"C:\Windows\Fonts\simhei.ttf",
    r"C:\Windows\Fonts\simsun.ttc",
    "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc",
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
]


def mm2px(v, dpi):
    return int(round(v * dpi / MM))


def pick_font(size_px):
    for p in FONT_CANDIDATES:
        if os.path.exists(p):
            try:
                return ImageFont.truetype(p, size_px, index=0)
            except Exception:
                try:
                    return ImageFont.truetype(p, size_px)
                except Exception:
                    continue
    return None


def build(args):
    dpi = args.dpi
    sq = args.square
    icols, irows = args.inner
    cols, rows = icols + 1, irows + 1          # 方格数 = 内角点 + 1
    bw, bh = cols * sq, rows * sq

    if bw > PAGE_W - 20:
        raise SystemExit("板宽 %.0f mm 超过 A4 横向可打印宽度，换小一点的 --square" % bw)
    x0 = (PAGE_W - bw) / 2.0
    y0 = 30.0                                   # 板子上沿（mm，从页面顶部算）

    # 底部要放两行说明 + 100 mm 标尺；放不下就报错，别印出一半
    need_bottom = y0 + bh + 6 + 6.5 + 12 + 14
    if not args.no_labels and need_bottom > PAGE_H:
        raise SystemExit(
            "A4 放不下：板高 %.0f mm + 底部说明/标尺，超出 %.1f mm。\n"
            "  -> 用 --square %.1f 或 --no-labels（干净板），或换 A3"
            % (bh, need_bottom - PAGE_H, (PAGE_H - y0 - 38) / rows))

    W, H = mm2px(PAGE_W, dpi), mm2px(PAGE_H, dpi)
    img = Image.new("L", (W, H), 255)
    d = ImageDraw.Draw(img)

    # ---- 棋盘格：格子 (i,j) 黑当 (i+j)%2==0 ----
    for i in range(rows):
        for j in range(cols):
            if (i + j) % 2:
                continue
            x1 = mm2px(x0 + j * sq, dpi)
            y1 = mm2px(y0 + i * sq, dpi)
            x2 = mm2px(x0 + (j + 1) * sq, dpi) - 1
            y2 = mm2px(y0 + (i + 1) * sq, dpi) - 1
            d.rectangle([x1, y1, x2, y2], fill=0)

    if args.no_labels:
        return img, (x0, y0, bw, bh)

    # ---- 说明文字 ----
    cap1 = "内参标定板 · 棋盘格 %dx%d 内角点（%dx%d 格）· 格边 %.2f mm" % (
        icols, irows, cols, rows, sq)
    f1 = pick_font(mm2px(4.0, dpi))
    if f1:
        d.text((mm2px(x0, dpi), mm2px(y0 + bh + 6, dpi)), cap1, font=f1, fill=0, anchor="la")

    cap2 = "打印：A4 / 实际大小 100%（不要“适应页面”）· 下方标尺应量到 100.0 mm"
    f2 = pick_font(mm2px(2.8, dpi))
    if f2:
        d.text((mm2px(x0, dpi), mm2px(y0 + bh + 12.5, dpi)), cap2, font=f2, fill=0, anchor="la")

    # ---- 100 mm 标尺 ----
    base_y = y0 + bh + 24.0
    tick = mm2px(0.45, dpi) or 1
    x_start = mm2px(x0, dpi)
    x_end = mm2px(x0 + 100.0, dpi)
    d.rectangle([x_start, mm2px(base_y, dpi), x_end, mm2px(base_y + 0.4, dpi)], fill=0)
    for k in range(0, 101, 10):
        major = (k % 50 == 0)
        length = 7.0 if major else 4.5
        xx = mm2px(x0 + k, dpi)
        d.rectangle([xx, mm2px(base_y - length, dpi), xx + tick - 1, mm2px(base_y, dpi)], fill=0)
    f3 = pick_font(mm2px(2.6, dpi))
    if f3:
        for k, lab in ((0, "0"), (50, "50"), (100, "100 mm")):
            d.text((mm2px(x0 + k, dpi), mm2px(base_y + 1.5, dpi)), lab,
                   font=f3, fill=0, anchor="ma")
    return img, (x0, y0, bw, bh)


def main():
    ap = argparse.ArgumentParser(description="生成可打印的内参标定板（A4）")
    ap.add_argument("--inner", default="9x6", help="内角点 列x行，默认 9x6")
    ap.add_argument("--square", type=float, default=20.0, help="格边长 mm，默认 20")
    ap.add_argument("--dpi", type=int, default=600, help="输出 dpi（默认 600，1-bit 无损）")
    ap.add_argument("--no-labels", action="store_true", help="只印格子，不印说明和标尺")
    ap.add_argument("--out-dir", default=None, help="输出目录（默认 vision/print）")
    ap.add_argument("--name", default=None, help="文件名主干")
    args = ap.parse_args()

    try:
        args.inner = tuple(int(t) for t in args.inner.lower().replace("*", "x").split("x"))
        assert len(args.inner) == 2
    except Exception:
        raise SystemExit("--inner 写成 9x6")

    here = os.path.dirname(os.path.abspath(__file__))
    out_dir = args.out_dir or os.path.join(os.path.dirname(here), "print")
    os.makedirs(out_dir, exist_ok=True)
    stem = args.name or "intr_chessboard_%dx%d_%gmm_A4" % (args.inner[0], args.inner[1], args.square)

    img, (x0, y0, bw, bh) = build(args)
    # 1-bit 无损（PDF 里是 CCITT G4，打印边缘不会糊）
    bilevel = img.convert("1", dither=Image.Dither.NONE)

    png = os.path.join(out_dir, stem + ".png")
    pdf = os.path.join(out_dir, stem + ".pdf")
    bilevel.save(png, dpi=(args.dpi, args.dpi))
    bilevel.save(pdf, "PDF", resolution=float(args.dpi))

    print("board      : %d x %d squares, %.2f mm each -> %.1f x %.1f mm"
          % (args.inner[0] + 1, args.inner[1] + 1, args.square, bw, bh))
    print("board at   : x=%.1f y=%.1f mm (from page top-left)" % (x0, y0))
    print("page       : A4 %.0f x %.0f mm @ %d dpi" % (PAGE_W, PAGE_H, args.dpi))
    print("saved      : %s" % png)
    print("saved      : %s" % pdf)
    print("")
    print("打印：A4 / 实际大小 100%%。量标尺 0~100：若实测 X mm，就 --square %.2f*X/100"
          % args.square)


if __name__ == "__main__":
    main()
