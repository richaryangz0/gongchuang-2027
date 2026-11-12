#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""field_review.py -- 场地实拍图批量体检：数量 / 环号 / 半径尺度 / 耗时 / 失败图

为什么单独一个（而不是逐张跑 detect_ring --image）:
    场地上一口气拍 20 张，真正的信息不在"某一张检出几个"，而在三件事：
      1) 该有的有没有（空场误检、单环漏检、6 环少几个）
      2) 环号对不对（串号 = 标称外径表和实物不符，或尺度过偏）
      3) 半径整体缩放 scale 是多少（scale 偏离 1 是 H 的高度/位姿错，
         不是阈值错 —— 阈值错只会少检/多检，不会让所有半径同比例偏）
    逐张跑 --image 看不到 2)/3)，也没有"改一个参数后哪几张翻转"的对比。

真值从文件名来（拍的时候就编好，省得事后标注）:
    ring3_01.png    -> 应恰好 1 个环，且 idx=3
    all6_01.png     -> 应 6 个环，idx=1..6（也认 six6_ / ring6all_ 前缀之外的 all6_）
    empty_01.png    -> 应一个环都没有
    blk_red_01.png  -> 应 1 个 red 物料（配合 --kind block / auto）
    其它名字        -> 只报数，不判 PASS/FAIL

用法:
    python tools\\field_review.py --dir data\\field\\20261112
    python tools\\field_review.py --dir data\\field\\20261112 --h config\\homography_field.yaml
    python tools\\field_review.py --dir data\\field\\20261112 --kind block --colors config\\colors.json
    python tools\\field_review.py --dir data\\field\\20261112 --thr-mode adaptive --circ 0.75
        ^ 调参对比：同一个目录重跑一次，看哪些文件从 FAIL 翻成 PASS、scale 有没有变

输出:
    <dir>/_annot/ 每张一张标注图；终端一张逐图表 + 一段汇总。
    退出码：有任何 FAIL 就是 1（方便连着 `if` 或 CI 用）。

口径:
    scale = median(检出半径 / 标称中心线半径)，标称 = 外径/2 - 1.5/2。
    scale 1.00~1.02 算正常（H 的 holdout 本身就有 1~2 mm）；
    |scale-1| > 3% 先怀疑 H 的高度，而不是环印小了 —— 用卡尺量一个环定案。
"""
import argparse
import os
import re
import sys
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import geo  # noqa: E402

IMG_EXT = (".png", ".jpg", ".jpeg", ".bmp")


# ---------------------------------------------------------------- 读图 / 真值


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def save_png(path, img):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


def parse_expect(name, kind):
    """从文件名推期望。返回 (expect_set, 说明)；expect_set 为 None 表示只报数。

    文件名允许带 `01_` 这种排序前缀（会被剥掉），所以 `03_ring1_center.png`
    和 `ring1_center.png` 等价。
    """
    base = os.path.splitext(os.path.basename(name))[0].lower()
    base = re.sub(r"^[0-9]+[_-]+", "", base)
    if kind == "block":
        # blk_red_01 / block_red_01
        for pre in ("blk_", "block_"):
            if base.startswith(pre):
                rest = base[len(pre):]
                return {rest.split("_")[0]}, "blk:1"
        if base.startswith("empty"):
            return set(), "empty"
        return None, "-"
    if base.startswith("ring"):
        digits = ""
        for ch in base[len("ring"):]:
            if ch.isdigit():
                digits += ch
            else:
                break
        if digits:
            return {int(digits)}, "ring1"
        if "all6" in base or "six" in base:
            return set(range(1, 7)), "ring6"
        return None, "-"
    if base.startswith("all6") or base.startswith("six"):
        return set(range(1, 7)), "ring6"
    if base.startswith("empty"):
        return set(), "empty"
    return None, "-"


# ---------------------------------------------------------------- 检测


def run_ring(img, meta, args):
    import detect_ring
    diam = None
    if args.diameters and args.diameters.lower() not in ("off", "none", ""):
        diam = tuple(float(x) for x in args.diameters.replace(" ", "").split(",") if x)
    t0 = time.perf_counter()
    rings = detect_ring.detect_rings(
        img, meta, min_dia_mm=args.min_dia_mm, max_dia_mm=args.max_dia_mm,
        min_circ=args.circ, thr=args.thr, closed=args.closed,
        thr_mode=args.thr_mode, diameters_mm=diam,
        diameter_tol_mm=args.diameters_tol, method=args.method)
    ms = (time.perf_counter() - t0) * 1000.0
    dets = [dict(key=r.idx, name="#%d" % r.idx, r_mm=r.r_mm, u=r.u, v=r.v,
                 x=r.cx_mm, y=r.cy_mm, conf=r.conf) for r in rings]
    return dets, detect_ring.annotate(img, rings), ms


def run_block(img, meta, args):
    import detect_block
    extra = None
    if args.colors:
        extra = detect_block.load_colors(args.colors)
    t0 = time.perf_counter()
    blocks = detect_block.detect_blocks(
        img, meta, min_solidity=args.min_solidity, min_purity=args.min_purity,
        min_circ=args.circ_block, shape=args.shape, extra_ranges=extra)
    ms = (time.perf_counter() - t0) * 1000.0
    dets = [dict(key=b.name, name=b.name, r_mm=0.0, u=b.u, v=b.v,
                 x=b.cx_mm, y=b.cy_mm, conf=b.conf) for b in blocks]
    return dets, detect_block.annotate(img, blocks), ms


def pct(v, q):
    return float(np.percentile(v, q)) if v else float("nan")


# ---------------------------------------------------------------- 主流程


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True, help="拍好的图片目录（递归）")
    ap.add_argument("--h", default=os.path.join(ROOT, "config", "homography.yaml"))
    ap.add_argument("--kind", choices=["auto", "ring", "block"], default="auto")
    ap.add_argument("--annot", default="_annot", help="标注图子目录（相对 --dir；空=不存）")
    ap.add_argument("--verbose", action="store_true", help="每张都打印检出明细")

    # ring 参数（和 detect_ring.py 同名，方便直接照抄）
    ap.add_argument("--min-dia-mm", type=float, default=15.0)
    ap.add_argument("--max-dia-mm", type=float, default=260.0)
    ap.add_argument("--circ", type=float, default=0.80)
    ap.add_argument("--thr", type=float, default=None)
    ap.add_argument("--thr-mode", choices=["otsu", "adaptive"], default="otsu")
    ap.add_argument("--method", choices=["contour", "radial"], default="contour",
                    help="ring 检测方法：contour=轮廓配对；radial=极坐标剖面（印刷同心环板）")
    ap.add_argument("--closed", type=int, default=3)
    ap.add_argument("--diameters", default="53,58,65,75,85,95")
    ap.add_argument("--diameters-tol", type=float, default=2.5)

    # block 参数
    ap.add_argument("--colors", default=None)
    ap.add_argument("--shape", choices=["round", "triangle", "any"], default="round")
    ap.add_argument("--min-solidity", type=float, default=0.85)
    ap.add_argument("--min-purity", type=float, default=0.55)
    ap.add_argument("--circ-block", type=float, default=0.85)
    args = ap.parse_args()

    if not os.path.isdir(args.dir):
        raise SystemExit("not a dir: %s" % args.dir)
    if not os.path.exists(args.h):
        raise SystemExit("no homography: %s（先跑 calib_h.py --out ...）" % args.h)
    meta = geo.load_homography(args.h)
    intr = geo.load_intrinsics()
    print("  " + geo.check_intrinsics(meta, intr)[1])

    files = []
    for dp, dns, fns in os.walk(args.dir):
        dns[:] = [d for d in dns if d != args.annot]
        for fn in sorted(fns):
            if fn.lower().endswith(IMG_EXT):
                files.append(os.path.join(dp, fn))
    files.sort()
    if not files:
        raise SystemExit("目录里没有图片: %s" % args.dir)

    print("dir      : %s" % os.path.abspath(args.dir))
    print("homography: %s" % os.path.abspath(args.h))
    print("  " + geo.describe(meta))
    print("files    : %d" % len(files))
    print("")

    head = "%-22s %-6s %3s %-14s %-18s %7s %6s  %s" % (
        "file", "kind", "n", "ids", "r_mm", "scale", "ms", "verdict")
    print(head)
    print("-" * len(head))

    rows, all_ratio, all_ms = [], [], []
    n_pass = n_fail = n_eval = 0
    n_idx0 = 0

    for f in files:
        name = os.path.basename(f)
        img = imread_any(f)
        if img is None:
            print("%-22s %-6s   读不到" % (name[:22], "-"))
            continue
        img, _ = geo.maybe_undistort(img, meta, intr)
        kind = args.kind
        if kind == "auto":
            base = name.lower()
            kind = "block" if (base.startswith("blk") or base.startswith("block")) else "ring"

        try:
            geo.require_resolution(meta, img.shape)     # 帧尺寸 != H 标定分辨率 -> 停
        except SystemExit as e:
            print("%-22s %-6s %3s %-14s %-18s %7s %6s  FAIL(res)" % (
                name[:22], kind, "-", "-", "-", "-", "-"))
            print("    %s" % str(e))
            n_fail += 1
            n_eval += 1
            rows.append(dict(file=name, kind=kind, ids="-", verdict="FAIL(res)", ms=0.0))
            continue

        try:
            if kind == "ring":
                dets, ann, ms = run_ring(img, meta, args)
            else:
                dets, ann, ms = run_block(img, meta, args)
        except Exception as e:                       # 单张崩了不该中断整批
            print("%-22s %-6s %3s %-14s %-18s %7s %6s  FAIL(err)" % (
                name[:22], kind, "-", "-", "-", "-", "-"))
            print("    %s: %s" % (type(e).__name__, e))
            n_fail += 1
            continue

        all_ms.append(ms)
        if args.annot:
            save_png(os.path.join(args.dir, args.annot, name), ann)

        ids = sorted(d["key"] for d in dets)
        n_idx0 += sum(1 for i in ids if i == 0)
        ids_s = ",".join(str(i) for i in ids) if ids else "-"
        rs = [d["r_mm"] for d in dets]
        r_s = ("%.1f..%.1f" % (min(rs), max(rs))) if rs else "-"

        # scale：检出半径 / 标称中心线半径
        scale = float("nan")
        if kind == "ring" and dets:
            import detect_ring
            targets = [detect_ring._center_radius_from_outer(d)
                       for d in detect_ring.RING_DIAMETERS_MM]
            rr = [d["r_mm"] / targets[d["key"] - 1] for d in dets
                  if 1 <= d["key"] <= len(targets)]
            if rr:
                scale = float(np.median(rr))
                all_ratio.extend(rr)

        exp, tag = parse_expect(name, kind)
        if exp is None:
            verdict = "-"
        else:
            n_eval += 1
            exp_s, det_s = set(exp), set(ids)
            if det_s == exp_s:
                verdict = "PASS"
                n_pass += 1
            else:
                miss = sorted(exp_s - det_s)
                extra = sorted(det_s - exp_s)
                bits = []
                if miss:
                    bits.append("miss=%s" % (",".join(map(str, miss)) or "-"))
                if extra:
                    bits.append("extra=%s" % (",".join(map(str, extra)) or "-"))
                verdict = "FAIL " + " ".join(bits)
                n_fail += 1

        print("%-22s %-6s %3d %-14s %-18s %7s %6.0f  %s" % (
            name[:22], kind, len(dets), ids_s[:14], r_s,
            ("%.3f" % scale) if scale == scale else "-", ms, verdict))

        if args.verbose and dets:
            for d in dets:
                print("      %-8s xy=(%7.1f,%7.1f) r=%6.1f conf=%.2f"
                      % (d["name"], d["x"], d["y"], d["r_mm"], d["conf"]))

        rows.append(dict(file=name, kind=kind, ids=ids_s, verdict=verdict, ms=ms))

    # ---------------- 汇总 ----------------
    print("")
    scale = float(np.median(all_ratio)) if all_ratio else float("nan")
    print("=== summary ===")
    print("files      : %d（判 PASS/FAIL 的 %d）" % (len(rows), n_eval))
    print("pass / fail: %d / %d" % (n_pass, n_fail))
    if all_ratio:
        print("scale      : median %.3f  min %.3f  max %.3f  （检出半径 / 标称中心线半径）"
              % (scale, min(all_ratio), max(all_ratio)))
        dev = (scale - 1.0) * 100.0
        if abs(dev) > 3.0:
            print("  [!] 整体尺度偏 %+.1f%%：先查 H 的高度（卷尺量镜头到台面），" % dev)
            print("      再用卡尺量一个环的外径 —— 环不是标称尺寸就改 --diameters。")
        elif abs(dev) > 1.0:
            print("  [ok] 尺度偏差 %+.1f%%，在 H 的 holdout 误差量级内。" % dev)
        else:
            print("  [ok] 尺度几乎为 1，像素->mm 这条链是通的。")
    if n_idx0:
        print("idx=0      : %d 个环没能对上标称外径表（> --diameters-tol %.1f mm）"
              % (n_idx0, args.diameters_tol))
        print("  [!] 两种可能：实物外径不是 %s，或标定高度不对把半径整体放缩了；" % args.diameters)
        print("      卡尺量一个环的外径，再对一下上面的 scale，就能定案。")
    if all_ms:
        print("耗时       : p50 %.0f ms  p95 %.0f ms  （30fps 预算 33 ms）"
              % (pct(all_ms, 50), pct(all_ms, 95)))
    if args.annot:
        print("标注图     : %s" % os.path.join(os.path.abspath(args.dir), args.annot))

    bad = [r for r in rows if r["verdict"].startswith("FAIL")]
    if bad:
        print("")
        print("要看的失败样本：")
        for r in bad:
            print("  %-22s %s" % (r["file"], r["verdict"]))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
