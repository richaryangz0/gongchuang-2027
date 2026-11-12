#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_ring.py -- 圆环板检测：外/内轮廓配对成"环带"，输出板系 mm + 环号 + 置信度

用法:
    python3 detect_ring.py --image out/smoke_rings.png --h config/homography.yaml
    python3 detect_ring.py --index 0 --live          # 实时预览（q 退出）
    python3 detect_ring.py --image x.png --max-dia-mm 400 --circ 0.8
    python3 detect_ring.py --index 1 --live --method radial   # 印刷的同心环板（细线/断线）

为什么单独写一个（不复用 detect_circle）:
    圆环是"空心"的。用 RETR_EXTERNAL 或不做层级配对，一个环会同时报出外轮廓和内孔
    两个圆 —— 合成板 6 个环会报成 12 个圆。正确做法是 RETR_CCOMP 取层级，
    把"外轮廓 + 它的内孔"配对成一个环带，圆心取两者平均，半径取 (r_out+r_in)/2。

约定（与 geo.py / 接口契约一致）:
    * 输出坐标是**标定板系 mm**（左下角原点、x 右、y 上）；板系 -> 车系由调用方做
    * 每个观测带 conf（0~1）与合理性校验；不合格的直接丢，不进输出
    * **环号（2026-11-05 改）**：默认按"标称外径表"绝对定号（赛题环 1..6 外径
      53/58/65/75/85/95 mm）。这样漏检一个环时，其余环号不会整体前移一位；
      查不上表的观测 idx=0（调用方据此丢弃）。传 diameters_mm=None 退回"按检出
      顺序排名"，只给合成测试/未知板用。
"""
import argparse
import math
import os
from collections import namedtuple

import cv2
import numpy as np

import capture
import geo

Ring = namedtuple("Ring", "idx cx_mm cy_mm r_mm u v r_px width_px circ conf")

HERE = os.path.dirname(os.path.abspath(__file__))

# 赛题环板：每组 6 个同心环，外径按 φ50 物料递推（学习指南 L35 / print/make_print_sheets.py）。
# 单位 mm。序 = 环号 1..6（内 -> 外）。
RING_DIAMETERS_MM = (53.0, 58.0, 65.0, 75.0, 85.0, 95.0)
RING_LINE_WIDTH_MM = 1.5


# ---------------------------------------------------------------- 几何工具


def _blob(cnt):
    """返回 (面积, 周长, 质心(u,v), 圆度)。质心用 moments，比 minEnclosingCircle 准。"""
    area = cv2.contourArea(cnt)
    per = cv2.arcLength(cnt, True)
    m = cv2.moments(cnt)
    if m["m00"] > 1e-9:
        cx, cy = m["m10"] / m["m00"], m["m01"] / m["m00"]
    else:
        (cx, cy), _ = cv2.minEnclosingCircle(cnt)
    circ = 4.0 * math.pi * area / (per * per) if per > 1e-9 else 0.0
    return area, per, (cx, cy), circ


def _radius_from_area(area):
    return math.sqrt(max(area, 0.0) / math.pi)


def _binarize(gray, thr, closed, mode="otsu"):
    if mode == "adaptive":                     # 细线/低对比更稳：局部均值 + 偏移
        bw = cv2.adaptiveThreshold(gray, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                   cv2.THRESH_BINARY_INV, 31, 7)
        if closed >= 3:
            k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (closed, closed))
            bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k)
        return bw
    if thr is None:
        _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    else:
        _, bw = cv2.threshold(gray, int(thr), 255, cv2.THRESH_BINARY_INV)
    if closed >= 3:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (closed, closed))
        bw = cv2.morphologyEx(bw, cv2.MORPH_CLOSE, k)   # 补断线，别让细环碎成弧
    return bw


# ---------------------------------------------------------------- 环号：绝对外径查表


def _center_radius_from_outer(od_mm):
    """标称给的是"外径"，检测量的是环带中心线半径：r_center = OD/2 - 线宽/2。"""
    return float(od_mm) / 2.0 - RING_LINE_WIDTH_MM / 2.0


def _match_diameters(cand, diameters_mm, tol_mm):
    """把检出环按半径匹配到标称外径表，返回 idx_list。

    贪心配对：所有 (误差, 检出下标, 环号下标) 三元组按误差排序、先到先得 ——
    两个检出抢同一个环号时半径更近的留下，另一个 idx=0；误差 > tol_mm 不配。
    """
    targets = [_center_radius_from_outer(od) for od in diameters_mm]
    pairs = []
    for i, d in enumerate(cand):
        for k, r in enumerate(targets):
            pairs.append((abs(d["r_mm"] - r), i, k))
    pairs.sort()
    idx = [0] * len(cand)
    used_i, used_k = set(), set()
    for e, i, k in pairs:
        if i in used_i or k in used_k or e > tol_mm:
            continue
        idx[i] = k + 1
        used_i.add(i)
        used_k.add(k)
    return idx


def _shape_matches(cand, targets, max_rel=0.12):
    """检出环的半径比例是否与标称表同形（对整体尺度误差免疫）。

    为什么需要：H 有 2mm 级 holdout 误差、环 1/2 只差 2.5mm，绝对半径分不开；
    但"整体缩放 k"不影响相邻半径的比例，所以 6 个都在时用顺序编号更稳。
    """
    obs = [d["r_mm"] for d in cand]
    if not targets or not targets[-1]:
        return False
    scale = obs[-1] / targets[-1]
    if scale <= 0:
        return False
    for o, t in zip(obs, targets):
        if abs(o / (t * scale) - 1.0) > max_rel:
            return False
    return True


def _assign_ring_idx(cand, diameters_mm, tol_mm):
    """定环号。返回 idx_list。

    两种模式：
      * 检出数 == 标称数 且形状一致 -> 按半径顺序 1..N（尺度误差免疫，最常用）
      * 有漏检 / 形状不一致       -> 绝对外径查表，漏检不串号，查不上 = 0
    """
    targets = [_center_radius_from_outer(od) for od in diameters_mm]
    if len(cand) == len(targets) and _shape_matches(cand, targets):
        return list(range(1, len(targets) + 1))
    return _match_diameters(cand, diameters_mm, tol_mm)


# ---------------------------------------------------------------- 极坐标法（同心环板）
#
# 为什么要有第二条路（2026-11-12 场地实拍）:
#     现场印刷/打印的环板，环线只有 2~3 px 宽，还被纸纹、打印机、反光断成一截一截的虚线。
#     轮廓法要求"闭合的外轮廓 + 它里面的一个孔"，断线凑不出闭合轮廓 —— 一块 6 环的板子，
#     阈值(Otsu/自适应)、闭运算(3~9)、阈值(90~170) 全扫过，最多只能凑出 2 个环（实测）。
#     但 6 个环是**同心**的：把环带上的墨点按"到圆心的距离"做直方图，6 个环就是 6 个尖峰。
#     断线只会让峰变矮，不会让峰跑位 —— 所以这一路对断线免疫，对光照也比 Otsu 稳。
#
# 环号（idx）也不再用"绝对外径查表"：6 个半径的**比值**是固定的，
#     整体尺度（相机高低、离得远近）在比值里消掉了。所以：
#       * 环号与 H 的精度无关（H 只决定 mm 数值）；
#       * 漏检一个环时，剩下的比值仍然能对号，不会整体串位。
#     标称比值取自 RING_DIAMETERS_MM（外径表），可用 --diameters 换成卡尺实测值。

_INK_MIN = 2          # 二值图里单个墨点面积下限（px）


def _ink_mask(gray, thr=None):
    """暗墨点 -> 255。用 Otsu 而不是固定阈值：环板墨色深浅随光照变。"""
    if thr is None:
        _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    else:
        _, bw = cv2.threshold(gray, int(thr), 255, cv2.THRESH_BINARY_INV)
    return bw


def _group_components(bw, min_ink=60, kernel_px=None):
    """把"一块环板上的所有墨"并成一个组，返回 [(xs, ys, ...)] 的坐标数组列表。

    为什么不用"虚线小段聚类"：印刷好的环板，6 个环常常是连成一片的（虚线在纸上
    挨上），findContours 只给一个轮廓，按"小段"聚类就把整块板当成 1 个点丢掉了。
    先按面积膨胀再取连通域，本质是"按空间距离分组"，对连片/断线都一视同仁。
    """
    h, w = bw.shape[:2]
    k = int(kernel_px or max(9, 0.05 * min(h, w)))
    ker = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    n, lab, stats, _cent = cv2.connectedComponentsWithStats(cv2.dilate(bw, ker), 8)
    groups = []
    for i in range(1, n):
        x, y, ww, hh, area = stats[i]
        if area < 3 * k * k:            # 膨胀后还这么小，不可能是环板
            continue
        sub = (lab[y:y + hh, x:x + ww] == i) & (bw[y:y + hh, x:x + ww] > 0)
        ys, xs = np.nonzero(sub)
        if len(xs) < min_ink:
            continue
        groups.append((xs + x, ys + y))
    return groups


def _coverage_curve(xs, ys, cx, cy, band=1, n_bins=24):
    """每个半径上的"角度覆盖率"曲线：这一圈里有多少个角度位置有墨。

    断线环也有 0.5~0.9（只是断了几段），而一个孤立的噪点只有 1/24 —— 
    所以这条曲线既能定圆心，也能用来找最外圈（比"最远的墨点"稳得多：
    最远墨点会被一个噪点带跑）。
    """
    if len(xs) == 0:
        return np.zeros(1)
    r = np.hypot(xs - cx, ys - cy)
    ang = np.arctan2(ys - cy, xs - cx)
    rmax = int(np.ceil(r.max())) + 1
    b = np.floor((ang + np.pi) / (2.0 * np.pi) * n_bins).astype(int) % n_bins
    occ = np.zeros((n_bins, rmax + 1), bool)
    occ[b, np.clip(np.round(r).astype(int), 0, rmax)] = True
    k = np.ones(2 * band + 1)
    hit = np.zeros(occ.shape, np.float64)
    for i in range(n_bins):
        hit[i] = np.convolve(occ[i].astype(np.float64), k, mode="same")
    return (hit > 0).sum(axis=0) / float(n_bins)


def _find_outer(cover, n_bins=24, min_cov=0.40):
    """从外往里找第一个"整圈有墨"的半径 = 最外圈。找不到返回 -1。"""
    n = len(cover) - 1
    if n < 8:
        return -1.0
    for r in range(n - 1, int(0.25 * n), -1):
        if (cover[r] >= min_cov and cover[r] >= cover[r - 1]
                and cover[r] >= cover[min(r + 1, n)]):
            return float(r)
    return -1.0


def _score_center(cover, ratios, s):
    """圆心好不好：环半径上"有墨"、环与环中间"没墨"。

    只加环上的覆盖率不够 —— 正圆板在真圆心附近一大片区域覆盖率都是 1.0，
    搜索会随便停在一个偏心的点上（合成图上就是这样偏了 >4 px）。
    减去环间中点的覆盖率，只有真圆心才两头都满足。
    """
    n = len(cover)
    tot = 0.0
    for t in ratios:
        i = int(round(t * s))
        if 0 <= i < n:
            tot += float(cover[i])
    for i in range(len(ratios) - 1):
        m = int(round((ratios[i] + ratios[i + 1]) * 0.5 * s))
        if 0 <= m < n:
            tot -= float(cover[m])
    return tot


def _refine_center_cov(xs, ys, cx, cy, s, ratios):
    """在粗质心附近微调圆心（覆盖率准则），返回 (cx, cy, cover)。"""
    step = max(2.0, 0.05 * s)
    bcx, bcy = cx, cy
    best_s = -1.0
    cover = None
    for _ in range(2):
        nxt = (bcx, bcy)
        for dx in (-step, 0.0, step):
            for dy in (-step, 0.0, step):
                c = _coverage_curve(xs, ys, bcx + dx, bcy + dy)
                sc = _score_center(c, ratios, s)
                if sc > best_s:
                    best_s, nxt, cover = sc, (bcx + dx, bcy + dy), c
        bcx, bcy = nxt
        step *= 0.5
    return bcx, bcy, cover


def detect_rings_radial(frame_bgr, meta, min_dia_mm=15.0, max_dia_mm=260.0,
                        thr=None, diameters_mm=None, diameter_tol_mm=2.5,
                        min_coverage=0.25, min_rings=3):
    """极坐标法：一块板上几个同心环 -> 几个 Ring。返回按半径升序。

    min_coverage : 单个环的角度覆盖率下限，低于它这个环不输出（被物料挡住 / 没印上），
                   但**不影响其它环的环号** —— 环号是"标称比值"直接给的，不是数出来的
    min_rings    : 一块板至少要有几个环有墨才认（物料压在中间时只剩 3~4 个外圈）
    """
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    gray = cv2.GaussianBlur(gray, (3, 3), 0)
    bw = _ink_mask(gray, thr)
    groups = _group_components(bw)
    if not groups:
        return []

    diam = tuple(diameters_mm) if diameters_mm else RING_DIAMETERS_MM
    centers = [_center_radius_from_outer(d) for d in diam]
    ratios = np.asarray(centers, np.float64) / max(centers)

    out = []
    for gx, gy in groups:
        xs = gx.astype(np.float64)
        ys = gy.astype(np.float64)
        cx, cy = float(np.mean(xs)), float(np.mean(ys))
        # 抽稀只用于搜圆心/尺度；测量半径、宽度还是用全量
        if len(xs) > 4000:
            pick = np.linspace(0, len(xs) - 1, 4000).astype(int)
            xs_s, ys_s = xs[pick], ys[pick]
        else:
            xs_s, ys_s = xs, ys

        # 1) 先按"整圈有墨"找出最外圈，定尺度；2) 用它精修圆心；3) 再定一次尺度
        s = _find_outer(_coverage_curve(xs_s, ys_s, cx, cy))
        if s <= 0:
            continue
        cx, cy, cover = _refine_center_cov(xs_s, ys_s, cx, cy, s, ratios)
        s2 = _find_outer(cover)
        if s2 > 0:
            s = s2
        if s < 18.0:
            continue
        # 最外圈必须整圈都在画面里：否则半径/圆心都被裁掉一截，量出来的 mm 不可信
        h_img, w_img = gray.shape[:2]
        if not (s < cx < w_img - s and s < cy < h_img - s):
            continue

        bx, by = geo.px_to_board(meta["H"], cx, cy)
        mmp = geo.local_mm_per_px(meta, cx, cy)
        band = max(1.5, 0.012 * s)
        rr = np.hypot(xs - cx, ys - cy)
        found = []
        for k, t in enumerate(ratios):
            # 在标称半径 ±2 px 内取实际峰：尺度 s 是外圈估的，内圈可能有 1~2 px 偏差，
            # 与其死守 t*s，不如吸附到实测峰上（半径也更准）
            i0 = int(round(t * s))
            lo, hi = max(1, i0 - 2), min(len(cover) - 1, i0 + 3)
            if lo >= hi:
                continue
            i = lo + int(np.argmax(cover[lo:hi]))
            cov = float(cover[i])
            found.append((k, i, cov))
        good = [f for f in found if f[2] >= min_coverage]
        if len(good) < min_rings:
            continue

        for k, i, cov in good:
            r_px = float(i)
            r_mm = r_px * mmp
            if not (min_dia_mm <= 2.0 * r_mm <= max_dia_mm):
                continue
            width_px = float(np.count_nonzero(np.abs(rr - r_px) <= band)) \
                / (2.0 * math.pi * max(r_px, 1.0))
            conf = min(1.0, cov / 0.85)
            out.append(Ring(idx=k + 1, cx_mm=bx, cy_mm=by, r_mm=r_mm,
                            u=cx, v=cy, r_px=r_px, width_px=width_px,
                            circ=1.0, conf=round(float(conf), 3)))

    # 同一块板被拆成两坨时去重：圆心和环号都撞的只留 conf 高的
    out.sort(key=lambda r: -r.conf)
    keep = []
    for r in out:
        if any(abs(r.u - q.u) < 8.0 and abs(r.v - q.v) < 8.0 and r.idx == q.idx
               for q in keep):
            continue
        keep.append(r)
    keep.sort(key=lambda r: (r.cx_mm, r.cy_mm, r.r_mm))
    return keep


# ---------------------------------------------------------------- 主检测


def detect_rings(frame_bgr, meta, min_dia_mm=15.0, max_dia_mm=260.0,
                 min_circ=0.80, thr=None, closed=3,
                 ratio_lo=0.30, ratio_hi=0.995, min_width_px=1.5, thr_mode="otsu",
                 diameters_mm=None, diameter_tol_mm=2.5, method="contour"):
    """返回按半径升序排列的 Ring 列表（idx 从 1 开始）。

    method:
        "contour"（默认）轮廓配对：实心/整圈闭合的环带（激光切割件、厚环），
                  要求外轮廓闭合且带内孔。
        "radial"  极坐标剖面：印刷/打印的同心薄环板（线细、断成虚线），
                  按到圆心的距离找峰，对断线免疫，环号按半径比值定。
    """
    if method == "radial":
        return detect_rings_radial(frame_bgr, meta, min_dia_mm=min_dia_mm,
                                   max_dia_mm=max_dia_mm, thr=thr,
                                   diameters_mm=diameters_mm,
                                   diameter_tol_mm=diameter_tol_mm)

    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    if gray.shape[1] != 0 and gray.shape[0] != 0:
        gray = cv2.GaussianBlur(gray, (3, 3), 0)
    bw = _binarize(gray, thr, closed, thr_mode)

    cnts, hier = cv2.findContours(bw, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    if hier is None or len(cnts) == 0:
        return []

    hier = hier[0]
    cand = []
    for i, cnt in enumerate(cnts):
        if hier[i][3] != -1:          # 只看外轮廓（parent == -1）
            continue
        child = hier[i][2]            # 第一个内孔
        if child == -1:
            continue                  # 实心圆：不是环带，跳过
        # 取面积最大的那个内孔（一个环偶尔会有噪点孔）
        best, best_a = -1, -1.0
        c = child
        while c != -1:
            a = cv2.contourArea(cnts[c])
            if a > best_a:
                best, best_a = c, a
            c = hier[c][0]            # 同级下一个
        if best < 0:
            continue

        a_out, p_out, c_out, circ_out = _blob(cnt)
        a_in, _p_in, c_in, _circ_in = _blob(cnts[best])
        if a_out <= 0 or a_in <= 0:
            continue

        r_out = _radius_from_area(a_out)
        r_in = _radius_from_area(a_in)
        if r_out <= 0 or r_in >= r_out:
            continue
        width = r_out - r_in
        if width < min_width_px:
            continue
        if not (ratio_lo <= r_in / r_out <= ratio_hi):
            continue
        if circ_out < min_circ:
            continue

        u = 0.5 * (c_out[0] + c_in[0])
        v = 0.5 * (c_out[1] + c_in[1])
        r_px = 0.5 * (r_out + r_in)

        bx, by = geo.px_to_board(meta["H"], u, v)
        mmp = geo.local_mm_per_px(meta, u, v)
        r_mm = r_px * mmp

        dia = 2.0 * r_mm
        if not (min_dia_mm <= dia <= max_dia_mm):
            continue

        cand.append(dict(u=u, v=v, r_px=r_px, width_px=width, circ=circ_out,
                         cx_mm=bx, cy_mm=by, r_mm=r_mm))

    if not cand:
        return []

    # 半径升序只决定**输出顺序**（内 -> 外）；编号怎么来见下面两个分支
    cand.sort(key=lambda d: d["r_px"])

    # 间距一致性：相邻半径差的中位数若明显偏离，逐个算偏差用于置信度
    diffs = [cand[i + 1]["r_mm"] - cand[i]["r_mm"] for i in range(len(cand) - 1)]
    med = float(np.median(diffs)) if diffs else 0.0

    # 编号策略（2026-11-05）：
    #   6 个都在且同形 -> 按顺序 1..6（对 H 的整体尺度误差免疫）
    #   有漏检        -> 绝对外径查表，漏检不串号，查不上表 = 0
    #   没给表        -> 按检出顺序 1..N（合成测试 / 未知板）
    if diameters_mm:
        idx_list = _assign_ring_idx(cand, diameters_mm, diameter_tol_mm)
    else:
        idx_list = [k + 1 for k in range(len(cand))]

    out = []
    for k, d in enumerate(cand):
        # 置信度：圆度(0.6) + 环宽比(0.2) + 半径梯度偏差(0.2)
        c_circ = float(np.clip((d["circ"] - 0.70) / 0.25, 0.0, 1.0))
        c_width = float(np.clip((d["width_px"] - 1.0) / 4.0, 0.0, 1.0))
        if med > 0 and len(cand) >= 3 and 0 < k < len(cand) - 1:
            dev = abs(diffs[k - 1] - med) / med if k - 1 < len(diffs) else 0.0
            c_ladder = float(np.clip(1.0 - dev * 2.0, 0.0, 1.0))
        else:
            c_ladder = 1.0
        conf = 0.6 * c_circ + 0.2 * c_width + 0.2 * c_ladder
        idx = idx_list[k]
        if diameters_mm and idx == 0:
            conf *= 0.5      # 半径对不上标称表：误检或打印/高度不对，降权后由调用方丢
        out.append(Ring(idx=idx, cx_mm=d["cx_mm"], cy_mm=d["cy_mm"], r_mm=d["r_mm"],
                        u=d["u"], v=d["v"], r_px=d["r_px"], width_px=d["width_px"],
                        circ=d["circ"], conf=conf))
    return out


# ---------------------------------------------------------------- 画图 / 输出


def annotate(img, rings):
    vis = img.copy()
    for r in rings:
        cv2.circle(vis, (int(round(r.u)), int(round(r.v))), int(round(r.r_px)),
                   (0, 200, 0), 2)
        cv2.drawMarker(vis, (int(round(r.u)), int(round(r.v))), (0, 0, 255),
                       cv2.MARKER_CROSS, 14, 2)
        # 标签贴在环带上（同心环的标签如果放圆心会互相重叠）
        lx = int(round(r.u + r.r_px * 0.71))
        ly = int(round(r.v - r.r_px * 0.71))
        cv2.putText(vis, "#%s" % (r.idx if r.idx > 0 else "?"), (lx - 8, ly + 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2, cv2.LINE_AA)
    return vis


def print_table(rings):
    if not rings:
        print("no ring found. 试试：--circ 0.75 / --max-dia-mm 400 / --thr <灰度值>")
        return
    print("%3s  %9s %9s %8s %8s %7s %6s %5s" %
          ("idx", "x_mm", "y_mm", "r_mm", "r_px", "width", "circ", "conf"))
    for r in rings:
        print("%3d  %9.2f %9.2f %8.2f %8.2f %7.2f %6.3f %5.2f" %
              (r.idx, r.cx_mm, r.cy_mm, r.r_mm, r.r_px, r.width_px, r.circ, r.conf))


def draw_rgb(vis):
    return vis


def save_png(path, img):
    os.makedirs(os.path.dirname(path), exist_ok=True) if os.path.dirname(path) else None
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def open_cam(index):
    be = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2
    params = [cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
              cv2.CAP_PROP_FRAME_WIDTH, 1280,
              cv2.CAP_PROP_FRAME_HEIGHT, 720,
              cv2.CAP_PROP_FPS, 30]
    try:
        cap = cv2.VideoCapture(index, be, params)
    except TypeError:
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


# ---------------------------------------------------------------- 命令行


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None, help="离线图片（不给则开相机）")
    ap.add_argument("--index", type=int, default=0, help="相机索引（Windows 本机常为 1）")
    ap.add_argument("--h", default=os.path.join(HERE, "config", "homography.yaml"))
    ap.add_argument("--out", default=None, help="标注图保存路径")
    ap.add_argument("--min-dia-mm", type=float, default=15.0)
    ap.add_argument("--max-dia-mm", type=float, default=260.0)
    ap.add_argument("--circ", type=float, default=0.80)
    ap.add_argument("--thr", type=float, default=None, help="二值阈值（默认 Otsu）")
    ap.add_argument("--thr-mode", choices=["otsu", "adaptive"], default="otsu",
                    help="adaptive=局部自适应，细线/低对比用")
    ap.add_argument("--closed", type=int, default=3, help="闭运算核（0=不闭）")
    ap.add_argument("--diameters", default="53,58,65,75,85,95",
                    help="标称环外径 mm（逗号分隔，序=环号 1..N）；off=按检出顺序排名")
    ap.add_argument("--diameters-tol", type=float, default=2.5,
                    help="检出半径与标称值的最大允许偏差 mm（超了 idx=0）")
    ap.add_argument("--method", choices=["contour", "radial"], default="contour",
                    help="contour=轮廓配对（默认，闭合的厚环）；"
                         "radial=极坐标剖面（印刷同心薄环板，断线/光照更稳）")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--burst", type=int, default=10,
                    help="live 模式按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    args = ap.parse_args()

    if not os.path.exists(args.h):
        raise SystemExit("找不到标定文件: %s（先跑 calib_h.py）" % args.h)
    meta = geo.load_homography(args.h)
    print("homography: %s" % args.h)
    print("  " + geo.describe(meta))

    intr = geo.load_intrinsics()
    print("  " + geo.check_intrinsics(meta, intr)[1])

    def und(im):
        """H 若在去畸变图上标的，运行时必须先做同样的去畸变（否则 mm 整体偏且不报错）"""
        return im if im is None else geo.maybe_undistort(im, meta, intr)[0]

    diam = None
    if args.diameters and args.diameters.lower() not in ("off", "none", ""):
        diam = tuple(float(x) for x in args.diameters.replace(" ", "").split(",") if x)
    print("环号: " + ("按标称外径表 %s mm 查表（漏检不串号）"
                      % "/".join("%g" % d for d in diam) if diam
                      else "按检出顺序排名（--diameters off）"))
    print("方法: " + ("轮廓配对（闭合外轮廓 + 内孔）" if args.method == "contour"
                      else "极坐标剖面（同心环板 / 断线）"))

    def run_one(img):
        geo.require_resolution(meta, img.shape)     # 帧尺寸 != H 标定分辨率 -> 直接停
        img = und(img)
        rings = detect_rings(img, meta, args.min_dia_mm, args.max_dia_mm,
                             args.circ, args.thr, args.closed, thr_mode=args.thr_mode,
                             diameters_mm=diam, diameter_tol_mm=args.diameters_tol,
                             method=args.method)
        print("")
        print_table(rings)
        vis = annotate(img, rings)
        out = args.out or os.path.join(HERE, "out", "ring.png")
        if save_png(out, vis):
            print("saved %s  (%d rings)" % (out, len(rings)))
        return rings

    if args.live:
        if args.image:
            img = imread_any(args.image)
            if img is None:
                raise SystemExit("cannot read image: %s" % args.image)
            run_one(img)
            return
        cap = open_cam(args.index)
        if not cap.isOpened():
            raise SystemExit("camera not opened；换个 --index 试试")
        print("live: q 退出 | s 存一张(标注) | b 连拍 %d 张(原图) | 目录 out/captures/"
              % args.burst)
        last = 0.0
        import time
        shots = capture.Capturer("ring", burst=args.burst)
        checked = [False]
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            if not checked[0]:
                geo.require_resolution(meta, frame.shape)
                checked[0] = True
            frame = und(frame)
            rings = detect_rings(frame, meta, args.min_dia_mm, args.max_dia_mm,
                                 args.circ, args.thr, args.closed,
                                 diameters_mm=diam, diameter_tol_mm=args.diameters_tol,
                                 method=args.method)
            vis = annotate(frame, rings)
            now = time.time()
            if now - last > 0.5:
                last = now
                print("rings=%d  %s" % (len(rings), " ".join(
                    "#%d(%.0f,%.0f)r%.0f" % (r.idx, r.cx_mm, r.cy_mm, r.r_mm) for r in rings)))
            k = cv2.waitKey(1) & 0xFF
            if k in (ord("q"), 27):
                break
            if k in (ord("s"), ord("S")):
                shots.snap(vis)
            elif k in (ord("b"), ord("B")):
                shots.burst(cap, args.burst)
            cv2.imshow("ring", shots.overlay(vis))
        cap.release()
        cv2.destroyAllWindows()
        return

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
        run_one(img)
        return

    cap = open_cam(args.index)
    if not cap.isOpened():
        raise SystemExit("camera not opened；换个 --index 试试")
    ok, img = cap.read()
    cap.release()
    if not ok:
        raise SystemExit("read frame failed")
    run_one(img)


if __name__ == "__main__":
    main()
