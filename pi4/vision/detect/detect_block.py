#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_block.py -- 六色物块检测（圆柱，俯视是圆），输出板系 mm + 颜色编号 + 置信度

用法:
    python3 detect_block.py --image out/blocks.png --h config/homography.yaml
    python3 detect_block.py --index 1 --live

    live 模式按键:
        s  存一张（画了框的标注图）-> out/captures/block_<时间>_<序号>.png
        b  连拍 N 张原图（默认 10，每张间隔 0.15s）-> out/captures/burst_<时间>_<序号>.png
        q / ESC  退出
    文件名带时间戳+序号，永远不会互相覆盖；保存时终端会打印完整路径，画面上也会浮出 "saved #n"。

形状闸门（2026-11-01 更正，依据见 records/block-shape-2026-11-01.md）:
    比赛物块是**圆柱形木块，俯视是圆**；"▽" 指的是三块在转盘上的摆放关系，不是物块形状。
    原始依据: technical-route.md:15 "圆形木块"、:66 "圆度 4πA/P² > 0.85（俯视圆柱=圆）"、
              important-notes.md:11 "俯视圆柱旋转对称，只要圆心不要朝向"。
    * 默认 shape="round": 圆度 >= 0.85 + 实心度 >= 0.85 + 长宽比 < 3（方键 0.785 会被拒）
    * shape="triangle": 留给"万一物料真是三角"，面积/最小外接三角形 >= 0.72 且顶点数 3~max_verts
    * shape="any": 两者都收
    注意：顶点数不是 round 模式的闸门 —— 圆的 approxPolyDP 常给 6~8 个点，按顶点数过滤会把圆全挡掉。

颜色编号（与任务码一致）: 1红 2黄 3蓝 4绿 5黑 6浅蓝
    HSV 范围来自 docs 的六色初值表；红色在 H 环两端，必须两段并。
    蓝(100~125, S>100) 与 浅蓝(90~105, S 30~120) 在 S∈[100,120] 会重叠，
    本模块用"区域内该色像素占比"裁决，占比不足则降置信度而不是硬选。

输出坐标是**标定板系 mm**（左下角原点、x 右、y 上）；板系 -> 车系由调用方做。
"""
import argparse
import math
import os
from collections import namedtuple

import cv2
import numpy as np

import capture
import geo

Block = namedtuple("Block", "cid name cx_mm cy_mm area_mm2 u v purity solidity verts conf r_px")

HERE = os.path.dirname(os.path.abspath(__file__))

# (h0,h1), (h0b,h1b)|None, (s0,s1), (v0,v1)   —— 与组织文档的六色初值表一致
# (h0,h1), (h0b,h1b)|None, (s0,s1), (v0,v1)
# 2026-11-03 按真实物料照片（tools/color_stats.py 实测）放宽了几处：
#   green  真实件 H~38（原 40-80 会漏）        -> 33-88
#   black  真实件 V 21~43（原 V<50 边界太紧）   -> V<60
#   lblue  真实件 H~104 S~90 V~176（原 S 上限 120 太紧） -> S 20-140
#   red    两侧都留宽（H 0-12 / 165-179）
# 注意：这些是"材料+光照"相关值，最终应以相机原图经 color_stats 导出的
#      config/colors.json 为准（--colors 可加载）。
# 2026-11-12 场地实测（现场那批 52 张原图，取物料中心 70% 区域的 HSV 5/50/95）：
#   blue   H 111/112/114  S 176/196/210  V 130/161/168
#   lblue  H 105/107/113  S  84/102/119  V 132/202/209   <- H 和 blue 几乎重合
#   两者只靠 S 分得开（102 vs 196），所以把 blue 的 S 下限抬到 152、lblue 上限压到 148。
#   之前 blue 的 S 下限是 85，浅蓝件两块 mask 都中，去重时 pure 更高的 blue 赢了，
#   于是 6 色里"浅蓝"永远出不来（52 张图里 lblue 一次都没出现过）。
COLORS = {
    1: ("red",    (0, 12),   (165, 179), (90, 255),  (70, 255)),
    2: ("yellow", (18, 32),  None,       (90, 255),  (100, 255)),
    3: ("blue",   (100, 130), None,      (152, 255), (60, 255)),
    4: ("green",  (33, 88),  None,       (55, 255),  (45, 255)),
    5: ("black",  (0, 179),  None,       (0, 255),   (0, 60)),
    6: ("lblue",  (85, 115), None,       (60, 148),  (135, 255)),
}


def load_colors(path):
    """读 color_stats.py --emit 生成的 colors.json，返回 {cid: dict(h0,h1,h0b,h1b,s0,s1,v0,v1)}"""
    import json
    with open(path, "r", encoding="utf-8") as f:
        d = json.load(f)
    by_name = {name: cid for cid, (name, *_rest) in COLORS.items()}
    out = {}
    for name, item in d.get("colors", {}).items():
        cid = by_name.get(name)
        if cid is None:
            continue
        s = item.get("suggest") or {}
        out[cid] = dict(h0=int(s.get("h0", 0)), h1=int(s.get("h1", 179)),
                        h0b=(int(s["h0b"]) if "h0b" in s else None),
                        h1b=(int(s["h1b"]) if "h1b" in s else None),
                        s0=int(s.get("s0", 0)), s1=int(s.get("s1", 255)),
                        v0=int(s.get("v0", 0)), v1=int(s.get("v1", 255)))
    return out


def build_masks(hsv, extra=None):
    """返回 {color_id: mask}。extra 覆盖阈值：{cid: dict(h0,h1,h0b,h1b,s0,s1,v0,v1)}"""
    masks = {}
    for cid, (name, h, hb, s, v) in COLORS.items():
        h0, h1 = h
        s0, s1 = s
        v0, v1 = v
        if extra and cid in extra:
            e = extra[cid]
            h0, h1 = e["h0"], e["h1"]
            s0, s1 = e["s0"], e["s1"]
            v0, v1 = e["v0"], e["v1"]
            hb = (e["h0b"], e["h1b"]) if e.get("h0b") is not None else None
        m = cv2.inRange(hsv, np.array([h0, s0, v0], np.uint8),
                        np.array([h1, s1, v1], np.uint8))
        if hb is not None:
            m2 = cv2.inRange(hsv, np.array([hb[0], s0, v0], np.uint8),
                             np.array([hb[1], s1, v1], np.uint8))
            m |= m2
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)      # 去噪点
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)     # 补缺口
        masks[cid] = m
    return masks


def _shape(cnt):
    """返回 (area, (u,v), solidity, verts, aspect, circ)。"""
    area = cv2.contourArea(cnt)
    m = cv2.moments(cnt)
    if m["m00"] > 1e-9:
        u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
    else:
        (u, v), _ = cv2.minEnclosingCircle(cnt)
    hull = cv2.convexHull(cnt)
    ha = max(cv2.contourArea(hull), 1e-9)
    solidity = area / ha
    peri = cv2.arcLength(hull, True)
    approx = cv2.approxPolyDP(hull, 0.04 * max(peri, 1.0), True)
    verts = len(approx)
    (_, _), (w, h), _ = cv2.minAreaRect(hull)
    aspect = max(w, h) / max(min(w, h), 1e-6)
    circ = 4.0 * math.pi * area / (peri * peri) if peri > 1e-9 else 0.0
    # 三角形专属判据：轮廓面积 / 最小外接三角形面积
    #   正三角 ≈ 1.00；正方形 ≈ 0.50；圆 ≈ 0.61 —— 这是"是不是三角形"最硬的指标
    # OpenCV 4.5.4 的 minEnclosingTriangle 要求 CV_32F 点集；int32 hull 会
    # 触发 create() 断言（Windows 的 cv2 5.x 不报，CI 的 4.5.4 会）。
    tri_area, _tri = cv2.minEnclosingTriangle(hull.astype(np.float32))
    tri_ratio = area / tri_area if tri_area > 1e-9 else 0.0
    return area, (u, v), solidity, verts, aspect, circ, tri_ratio


def detect_blocks(frame_bgr, meta, min_area_mm2=80.0, max_area_mm2=6000.0,
                  min_solidity=0.85, max_aspect=3.0, max_verts=5,
                  min_purity=0.55, min_circ=0.85, min_tri_ratio=0.72,
                  shape="round", extra_ranges=None, debug=False):
    """返回 Block 列表（按 conf 降序）。

    min_tri_ratio: 面积/最小外接三角形。三角形≈1.0、正方形≈0.5、圆≈0.61，
                   所以 0.72 能挡掉方形按键和圆形目标（真图误检的头号来源）。
    debug: 打印每种被拒原因的数量，用于真图调参。
    """
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    masks = build_masks(hsv, extra_ranges)

    if debug:
        for cid, mask in masks.items():
            n_px = int(cv2.countNonZero(mask))
            if n_px == 0:
                print("  mask %-7s px=0" % COLORS[cid][0])
                continue
            mm = hsv[mask > 0]
            print("  mask %-7s px=%6d  H=%3.0f S=%3.0f V=%3.0f (中位)"
                  % (COLORS[cid][0], n_px,
                     float(np.median(mm[:, 0])), float(np.median(mm[:, 1])), float(np.median(mm[:, 2]))))

    stats = {}

    def reject(why):
        stats[why] = stats.get(why, 0) + 1

    # 说明（2026-11-03）：试过"先分割物体再判颜色"的两段式，在真实截图上
    # 反而更差（背景/阴影被当成物体，轮廓 solidity/circ 全被拒），已回退。
    # 保留按颜色分别找轮廓 + 内部纯度；等有相机原图再评估是否要两段式。
    cand = []
    for cid, mask in masks.items():
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in cnts:
            area_px = cv2.contourArea(cnt)
            if area_px < 30:            # 像素级噪声先挡掉，mm² 在下面判
                reject("tiny_px")
                continue
            area, (u, v), solidity, verts, aspect, circ, tri_ratio = _shape(cnt)
            if area <= 0:
                reject("zero_area")
                continue
            if solidity < min_solidity:
                reject("solidity")
                continue
            if aspect > max_aspect:
                reject("aspect>%g" % max_aspect)
                continue
            # 形状闸门：比赛物块是**圆柱（俯视=圆）**，默认按圆度；triangle 留给三角物料
            if shape == "round":
                if circ < min_circ:
                    reject("circ=%.2f" % circ)
                    continue
            elif shape == "triangle":
                if not (3 <= verts <= max_verts) or tri_ratio < min_tri_ratio:
                    reject("tri=%.2f/v%d" % (tri_ratio, verts))
                    continue
            else:                      # any：圆或三角都收
                ok_round = circ >= min_circ
                ok_tri = tri_ratio >= min_tri_ratio and 3 <= verts <= max_verts
                if not (ok_round or ok_tri):
                    reject("circ=%.2f/tri=%.2f" % (circ, tri_ratio))
                    continue
            # 纯度：该色在自身轮廓内的占比（蓝/浅蓝重叠时靠它裁决）
            filled = np.zeros(mask.shape, np.uint8)
            cv2.drawContours(filled, [cnt], -1, 255, -1)
            n_all = int(cv2.countNonZero(filled))
            if n_all == 0:
                reject("empty_mask")
                continue
            n_this = int(cv2.countNonZero(cv2.bitwise_and(mask, filled)))
            purity = n_this / float(n_all)
            if purity < min_purity:
                reject("purity=%.2f" % purity)
                continue

            mmp = geo.local_mm_per_px(meta, u, v)
            area_mm2 = area * mmp * mmp
            if not (min_area_mm2 <= area_mm2 <= max_area_mm2):
                reject("area_mm2~%d" % int(area_mm2))
                continue

            bx, by = geo.px_to_board(meta["H"], u, v)
            c_shape = float(np.clip((solidity - 0.80) / 0.20, 0.0, 1.0))
            if shape == "triangle":
                c_vert = 1.0 if verts <= 4 else max(0.0, 1.0 - (verts - 4) * 0.25)
            else:
                c_vert = float(np.clip((circ - 0.80) / 0.15, 0.0, 1.0))
            c_size = float(np.clip((area_mm2 - min_area_mm2) / (min_area_mm2 * 2.0), 0.0, 1.0))
            conf = 0.45 * purity + 0.30 * c_shape + 0.15 * c_vert + 0.10 * c_size
            cand.append(dict(cid=cid, area_px=area, u=u, v=v, cx_mm=bx, cy_mm=by,
                             area_mm2=area_mm2, purity=purity, solidity=solidity,
                             verts=verts, tri_ratio=tri_ratio, conf=conf,
                             r_px=math.sqrt(max(area, 0.0) / math.pi)))

    # 去重：同一位置被两个颜色都报出（蓝/浅蓝重叠区）时，留纯度高/面积大的
    cand.sort(key=lambda d: (-d["purity"], -d["area_px"]))
    kept = []
    for d in cand:
        dup = False
        for k in kept:
            if math.hypot(d["u"] - k["u"], d["v"] - k["v"]) < max(12.0, 0.5 * math.sqrt(k["area_px"])):
                dup = True
                break
        if not dup:
            kept.append(d)

    if debug and stats:
        print("  被拒原因: " + ", ".join("%s×%d" % (k, v) for k, v in
                                         sorted(stats.items(), key=lambda kv: -kv[1])))

    kept.sort(key=lambda d: -d["conf"])
    return [Block(cid=d["cid"], name=COLORS[d["cid"]][0], cx_mm=d["cx_mm"], cy_mm=d["cy_mm"],
                  area_mm2=d["area_mm2"], u=d["u"], v=d["v"], purity=d["purity"],
                  solidity=d["solidity"], verts=d["verts"], conf=d["conf"],
                  r_px=d["r_px"]) for d in kept]


def annotate(img, blocks):
    """实时画面标注：用**圆**把物料框住（2026-11-12 按现场要求改）。

    物料是圆柱、俯视就是圆，所以画圆不画方框：一眼能看出框住了没、半径多大，
    而且和圆环板那套绿圈是同一个视觉语言（圆 = 已识别的目标）。
    圆用等效半径 r = sqrt(面积/π)，比外接矩形稳（不跟着噪点跳）。
    """
    vis = img.copy()
    h, w = vis.shape[:2]
    for b in blocks:
        u, v = int(round(b.u)), int(round(b.v))
        r = max(6, int(round(b.r_px)) + 2)          # +2：让圆"框住"物料，不是贴着边
        cv2.circle(vis, (u, v), r, (0, 220, 0), 2, cv2.LINE_AA)
        # 圆心十字画短一点，别把物料盖住
        cv2.drawMarker(vis, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 9, 1)
        r_mm = math.sqrt(max(b.area_mm2, 0.0) / math.pi)
        label = "%d:%s r=%.0fmm" % (b.cid, b.name, r_mm)
        tx = min(max(u - 30, 2), max(w - 150, 2))
        ty = max(v - r - 8, 16)
        cv2.putText(vis, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 0, 0), 4, cv2.LINE_AA)      # 先描黑边：白纸上也看得清
        cv2.putText(vis, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                    (0, 0, 255), 2, cv2.LINE_AA)
        ctxt = "c=%.2f" % b.conf
        cy2 = min(v + r + 16, h - 6)
        cv2.putText(vis, ctxt, (tx, cy2), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, ctxt, (tx, cy2), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                    (0, 150, 255), 1, cv2.LINE_AA)
    return vis


def print_table(blocks):
    if not blocks:
        print("no block found. 试试：--min-area-mm2 50 / --min-purity 0.45 / --min-solidity 0.80")
        return
    print("%3s %-7s %9s %9s %9s %6s %8s %5s %5s" %
          ("id", "color", "x_mm", "y_mm", "area_mm2", "purity", "solidity", "vtx", "conf"))
    for b in blocks:
        print("%3d %-7s %9.2f %9.2f %9.1f %6.2f %8.2f %5d %5.2f" %
              (b.cid, b.name, b.cx_mm, b.cy_mm, b.area_mm2, b.purity, b.solidity, b.verts, b.conf))


def save_png(path, img):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def open_cam(index):
    be = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2
    params = [cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
              cv2.CAP_PROP_FRAME_WIDTH, 1280, cv2.CAP_PROP_FRAME_HEIGHT, 720,
              cv2.CAP_PROP_FPS, 30]
    try:
        cap = cv2.VideoCapture(index, be, params)
    except TypeError:
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None)
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--h", default=os.path.join(HERE, "config", "homography.yaml"))
    ap.add_argument("--out", default=None)
    ap.add_argument("--min-area-mm2", type=float, default=80.0)
    ap.add_argument("--max-area-mm2", type=float, default=6000.0)
    ap.add_argument("--min-solidity", type=float, default=0.85)
    ap.add_argument("--min-purity", type=float, default=0.55)
    ap.add_argument("--colors", default=None, help="color_stats --emit 生成的 colors.json（覆盖默认阈值）")
    ap.add_argument("--shape", choices=["round", "triangle", "any"], default="round",
                    help="round=圆柱(默认,按圆度) / triangle=三角物料 / any=两者都收")
    ap.add_argument("--circ", type=float, default=0.85, help="round 模式的圆度门槛")
    ap.add_argument("--min-tri-ratio", type=float, default=0.72,
                    help="triangle 模式：面积/最小外接三角形，三角形≈1.0 正方形≈0.5 圆≈0.61")
    ap.add_argument("--max-verts", type=int, default=5)
    ap.add_argument("--debug", action="store_true", help="打印每种被拒原因")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--burst", type=int, default=10,
                    help="live 模式按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    args = ap.parse_args()

    if not os.path.exists(args.h):
        raise SystemExit("找不到标定文件: %s" % args.h)
    meta = geo.load_homography(args.h)
    print("homography: %s" % args.h)
    print("  " + geo.describe(meta))

    intr = geo.load_intrinsics()
    print("  " + geo.check_intrinsics(meta, intr)[1])

    def und(im):
        """H 若在去畸变图上标的，运行时必须先做同样的去畸变（否则 mm 整体偏且不报错）"""
        return im if im is None else geo.maybe_undistort(im, meta, intr)[0]

    extra = load_colors(args.colors) if args.colors else None
    if extra:
        print("colors profile: %s (%d 种颜色被覆盖)" % (args.colors, len(extra)))

    def run(img, title="out"):
        img = und(img)
        blocks = detect_blocks(img, meta, args.min_area_mm2, args.max_area_mm2,
                               args.min_solidity, max_verts=args.max_verts,
                               min_purity=args.min_purity, min_circ=args.circ,
                               min_tri_ratio=args.min_tri_ratio, shape=args.shape,
                               extra_ranges=extra, debug=args.debug)
        print("")
        print_table(blocks)
        out = args.out or os.path.join(HERE, "out", "block_%s.png" % title)
        if save_png(out, annotate(img, blocks)):
            print("saved %s  (%d blocks)" % (out, len(blocks)))
        return blocks

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
        run(img)
        return

    cap = open_cam(args.index)
    if not cap.isOpened():
        raise SystemExit("camera not opened；换个 --index 试试")
    if args.live:
        print("live: q 退出 | s 存一张(标注) | b 连拍 %d 张(原图) | 目录 out/captures/"
              % args.burst)
        import time
        last = 0.0
        frame_i = 0
        shots = capture.Capturer("block", burst=args.burst)

        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            frame = und(frame)
            frame_i += 1
            blocks = detect_blocks(frame, meta, args.min_area_mm2, args.max_area_mm2,
                                   args.min_solidity, max_verts=args.max_verts,
                                   min_purity=args.min_purity, min_circ=args.circ,
                                   min_tri_ratio=args.min_tri_ratio, shape=args.shape,
                                   extra_ranges=extra,
                                   debug=(args.debug and frame_i % 30 == 1))
            vis = annotate(frame, blocks)
            cv2.imshow("block", shots.overlay(vis))
            now = time.time()
            if now - last > 0.5:
                last = now
                print("blocks=%d  %s" % (len(blocks), " ".join(
                    "%d@(%.0f,%.0f)" % (b.cid, b.cx_mm, b.cy_mm) for b in blocks)))
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):        # q 或 ESC
                break
            if k in (ord("s"), ord("S")):  # 大小写都收（Caps Lock 也管用）
                shots.snap(vis)
            elif k in (ord("b"), ord("B")):
                shots.burst(cap, args.burst)
        cap.release()
        cv2.destroyAllWindows()
        return

    ok, img = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("read frame failed")
    run(img, title="cam")


if __name__ == "__main__":
    main()
