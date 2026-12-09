#!/usr/bin/env python3
# sweep_check.py —— 车廓扫掠合法性检查（离线工具，决策 #35/#36 配套）
#
# 用户规则（2026-09-21）：路径过程的合理性 = 车廓扫过面积不得与
#   ① 场地边界之外 ② 禁行区 ③ 黑色物块（暂未进 sim，留接口）重叠，且留裕量阈值。
#
# 方法：逐采样点从真值/规划轨迹重建车体外接方 0.28×0.28 四角
#   （位姿参考点=红点激光，车身中心在激光正后方 kLaserOffset=0.14，决策 #35），
#   对每个采样多边形检查：
#   - 边界：四角必须落在 [0,F]² 内（hard 侵界 = 角出界）；距边界 < margin 记 margin 警示
#     （贴边设计腿裕量恒为 0，属"贴线行驶"已知接受风险，单独归类 FLUSH）
#   - 禁行区：多边形与矩形相交测试（角在矩形内 / 矩形角在多边形内 / 边相交），
#     相交 = hard 违规；净距 < margin 记 margin 警示
#
# 用法：
#   python3 tools/sweep_check.py /tmp/z1.truth.csv config/map_field.yaml [--png build/sweep_z1.png]
# 输入 CSV：sim 真值 t_us,x,y,theta,...（--truth-file 产物），也可喂 EKF 遥测转换后的同格式。
# 退出码：有 hard 违规 = 1（可做 CI 门禁），仅 margin/FLUSH = 0。
import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from map_render import (COARSE_EXP, EXPAND_COLOR, FIELD, MARGIN, S, STORE_EXP,
                        TT_A, TT_B, TT_R, TT_SWEEP, capsule_user, parse_map, to_px)

from PIL import Image, ImageDraw, ImageFont

K_LASER = 0.14          # 车身中心在激光正后方（决策 #35；与 fusion_node.h 同步）
CAR = 0.28              # 车外接方边长（凹形廓按外接方保守处理）

# 黑色物块保持区（2026-09-21 用户指出第二趟暂存有物块，硬检查 + 20mm 裕量）：
# 环心即块心 —— 粗加工环 y=0.075（x=1.1/1.2/1.3）、暂存环 x=2.325（y=1.1/1.2/1.3），
# 足迹按 40×40 假设（官方未给块尺寸，现场核对）。
BLOCKS = [(x, 0.075) for x in (1.10, 1.20, 1.30)] + [(2.325, y) for y in (1.10, 1.20, 1.30)]
BLOCK_HALF = 0.02       # 40×40 块的一半边长
BLOCK_MARGIN = 0.02     # 物块裕量 20mm（硬）

# 加工/暂存板矩形（报告性检查，不进 hard）：工位"前缘压板内缘 10mm"是 65mm 释放几何的
# 设计必然（2026-09-20 用户确认），物块距车 ≥45mm 永不接触；>15mm 的压板才需要人工复核。
BOARDS = [("coarse", 0.91, 0.00, 1.49, 0.15), ("storage", 2.25, 0.91, 2.40, 1.49)]
BOARD_REVIEW = 0.015    # 压板深度超过此值 → 提示人工复核

# 转盘（原料区圆盘，唯一有高度 80~100mm 的真障碍——2026-09-21 用户指出避障必须知道它）：
# 名义盘心 (1.20, 2.47)、R=0.15 → 伸入场内至 y≈2.32；盘心左右浮动 ±10cm（用户口径）。
# 决策 #42（2026-09-21 用户拍板 5cm）：核查改跑道形 = 盘心带 (TT_A)-(TT_B) ⊕ 半径——
#   真盘 r=TT_R(0.15) hard（撞 = 真碰，raw_spin 转身位净 107mm 无豁免问题）；
#   外扩 r=TT_SWEEP(0.20) 报告性（raw 抓取停位前缘距盘 25mm，合法侵入外扩 ≤20mm）。
# 常量 TT_A/TT_B/TT_R/TT_SWEEP/COARSE_EXP/STORE_EXP 单一来源 = map_render.py（渲染同源）。


def load_truth(path):
    rows = []
    with open(path) as f:
        next(f)                       # 表头
        for line in f:
            p = line.split(",")
            if len(p) >= 4:
                rows.append((float(p[0]) * 1e-6, float(p[1]), float(p[2]), float(p[3])))
    return rows


def corners(x, y, th):
    """激光位姿 → 车外接方四角（用户系）。"""
    c, s = math.cos(th), math.sin(th)
    cx, cy = x - K_LASER * c, y - K_LASER * s
    return [(cx + (f * c - l * s), cy + (f * s + l * c))
            for f in (-CAR / 2, CAR / 2) for l in (-CAR / 2, CAR / 2)]


def overlap_pts(poly, r):
    """车廓多边形与矩形 [x0,y0,x1,y1] 的重叠多边形顶点集（边界接触点也计入）。
    = 车角入矩形 ∪ 矩形角入车 ∪ 边线真交点。
    空集 = 无重叠或纯贴线接触（零面积接触，按决策 #39 约定不算碰撞）。"""
    x0, y0, x1, y1 = r

    def in_rect(p):
        return x0 <= p[0] <= x1 and y0 <= p[1] <= y1

    def in_poly(p):                    # 射线法
        cnt = 0
        for a, b in zip(poly, poly[1:] + poly[:1]):
            if (a[1] > p[1]) != (b[1] > p[1]) and \
               p[0] < a[0] + (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]):
                cnt += 1
        return cnt % 2 == 1

    def seg_x(a, b, c, d):             # 线段真交点（平行/共线不产点，端点已由角测试覆盖）
        rx, ry = b[0] - a[0], b[1] - a[1]
        sx, sy = d[0] - c[0], d[1] - c[1]
        den = rx * sy - ry * sx
        if abs(den) < 1e-12:
            return None
        qx, qy = c[0] - a[0], c[1] - a[1]
        t = (qx * sy - qy * sx) / den
        u = (qx * ry - qy * rx) / den
        return (a[0] + t * rx, a[1] + t * ry) if 0 <= t <= 1 and 0 <= u <= 1 else None

    pts = [p for p in poly if in_rect(p)]
    rc = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    pts += [p for p in rc if in_poly(p)]
    for a, b in zip(poly, poly[1:] + poly[:1]):
        for c, d in zip(rc, rc[1:] + rc[:1]):
            p = seg_x(a, b, c, d)
            if p:
                pts.append(p)
    return pts


def overlap_depth(pts, r):
    """压板/重叠深度 = 重叠顶点到矩形边界的最大距离；空集 = 0（无重叠/纯贴线）。"""
    if not pts:
        return 0.0
    x0, y0, x1, y1 = r
    return max(min(x1 - p[0], p[0] - x0, y1 - p[1], p[1] - y0) for p in pts)


def seg_dist(p, a, b):
    """点到线段最短距离。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / L2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def seg_seg_dist(p1, p2, p3, p4):
    """两线段最短距离（真交 = 0；平行/共线由端点距离兜底）。"""
    d1x, d1y = p2[0] - p1[0], p2[1] - p1[1]
    d2x, d2y = p4[0] - p3[0], p4[1] - p3[1]
    den = d1x * d2y - d1y * d2x
    rx, ry = p3[0] - p1[0], p3[1] - p1[1]
    if abs(den) > 1e-12:
        t = (rx * d2y - ry * d2x) / den
        u = (rx * d1y - ry * d1x) / den
        if 0 <= t <= 1 and 0 <= u <= 1:
            return 0.0
    return min(seg_dist(p1, p3, p4), seg_dist(p2, p3, p4),
               seg_dist(p3, p1, p2), seg_dist(p4, p1, p2))


def poly_capsule(cs, a, b, r):
    """实心多边形 cs 与胶囊（线段 a-b ⊕ 半径 r）的关系 → (侵入深度, 净距)。
    侵入深度 = r − min_dist（min_dist = 车廓到轴线的最小距离；>0 = 压进圆周），
    净距 = min_dist − r。线段端点入多边形/与边真交 = 轴线穿车 = 深度按 r 记。"""
    def in_poly(p):
        cnt = 0
        for u, v in zip(cs, cs[1:] + cs[:1]):
            if (u[1] > p[1]) != (v[1] > p[1]) and \
               p[0] < u[0] + (v[0] - u[0]) * (p[1] - u[1]) / (v[1] - u[1]):
                cnt += 1
        return cnt % 2 == 1

    if in_poly(a) or in_poly(b):
        return r, -r
    best = min(seg_dist(p, a, b) for p in cs)
    for u, v in zip(cs, cs[1:] + cs[:1]):
        if best > 0.0:
            best = min(best, seg_seg_dist(u, v, a, b))
    return r - best, best - r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("truth")
    ap.add_argument("map")
    ap.add_argument("--margin", type=float, default=0.03, help="裕量阈值 m（禁区 hard 之外再查）")
    ap.add_argument("--block", action="append", default=[], metavar="X,Y",
                    help="注入黑块块心（40×40 足迹，可重复；与内置环块同法硬检查，M1.7 A* 联调用）")
    ap.add_argument("--plate-margin", type=float, default=0.05,
                    help="通过段对矩形地标净距阈值 m（决策 #42 用户拍板 5cm=外扩量；报告性）")
    ap.add_argument("--png", default="")
    args = ap.parse_args()

    blocks = list(BLOCKS)
    for s in args.block:
        try:
            bx, by = (float(v) for v in s.split(","))
        except ValueError:
            print(f"--block 需要 x,y 格式 -> {s}")
            return 2
        blocks.append((bx, by))
    n_inj = len(blocks) - len(BLOCKS)
    if n_inj:
        print(f"注入黑块 {n_inj} 个（合计 {len(blocks)}，含内置环块）")

    cfg = parse_map(Path(args.map).read_text())
    zones = [tuple(z) for z in cfg["forbidden"]]     # parse_map 产出 (x0,y0,x1,y1) 元组
    rows = load_truth(args.truth)
    if not rows:
        print("无样本")
        return 1

    hard, wobble, margin_hits = [], [], []   # hard=真侵界/重叠 >5mm；wobble=贴边抖动 ≤5mm
    worst_b = 1e9                      # 全程最小边界净距
    worst_z = 1e9                      # 全程最小禁区净距（角到矩形的距离，粗略）
    worst_blk = 1e9                    # 全程最小物块净距
    board_max = {}                     # 各板最大压板深度（报告性）
    board_clear = {}                   # 各板未压板时段最小净距（--plate-margin 核查）
    bexp_max = {}                      # 各板外扩禁区最大侵深（决策 #42，报告性）
    bexp_segs = {}                     # 各板外扩侵入连续段 [t0,t1,最深,最深位置]（d-T17 通过段证据）
    in_bseg = {}                       # 段状态：name -> 正在进行的段
    turn_max = {}                      # 转盘各口径最大侵入深度（真盘 hard / 外扩报告）
    turn_clear = {}                    # 转盘各口径最小净距
    for (t, x, y, th) in rows:
        cs = corners(x, y, th)
        # 边界
        b_clear = min(min(p[0], p[1], FIELD - p[0], FIELD - p[1]) for p in cs)
        worst_b = min(worst_b, b_clear)
        if b_clear < 0:
            rec = (t, x, y, f"侵界 {-b_clear*1000:.0f}mm", b_clear)
            (wobble if b_clear > -0.005 else hard).append(rec)
        elif b_clear < args.margin:
            margin_hits.append((t, x, y, f"边界净距 {b_clear*1000:.0f}mm", b_clear))
        # 禁行区：正面积重叠 = hard；贴线接触按 0 净距走 margin 警示（决策 #39 约定）
        for i, r in enumerate(zones):
            if overlap_depth(overlap_pts(cs, r), r) > 0:
                hard.append((t, x, y, f"禁区F{i+1}重叠", -1))
            else:
                # 净距 = 多边形角到矩形的最小距离（无重叠时才有意义，贴线 = 0）
                d = min(math.hypot(max(r[0] - p[0], 0, p[0] - r[2]),
                                   max(r[1] - p[1], 0, p[1] - r[3])) for p in cs)
                worst_z = min(worst_z, d)
                if d < args.margin:
                    margin_hits.append((t, x, y, f"禁区F{i+1}净距 {d*1000:.0f}mm", d))
        # 黑色物块（硬）：正面积重叠 = hard；贴线不算硬、0 净距记 margin；净距 < 20mm = margin
        for i, (bx, by) in enumerate(blocks):
            r = (bx - BLOCK_HALF, by - BLOCK_HALF, bx + BLOCK_HALF, by + BLOCK_HALF)
            if overlap_depth(overlap_pts(cs, r), r) > 0:
                hard.append((t, x, y, f"物块B{i+1}重叠", -1))
            else:
                d = min(math.hypot(max(r[0] - p[0], 0, p[0] - r[2]),
                                   max(r[1] - p[1], 0, p[1] - r[3])) for p in cs)
                worst_blk = min(worst_blk, d)
                if d < BLOCK_MARGIN:
                    margin_hits.append((t, x, y, f"物块B{i+1}净距 {d*1000:.0f}mm", d))
        # 板重叠（报告性）：压板深度 = 重叠顶点到板缘的最大距离；纯贴线接触 = 0
        for (name, x0, y0, x1, y1) in BOARDS:
            r = (x0, y0, x1, y1)
            depth = overlap_depth(overlap_pts(cs, r), r)
            board_max[name] = max(board_max.get(name, 0.0), depth)
            if depth == 0:              # 未压板时段统计净距（通过段 10cm 阈值核查用）
                d = min(math.hypot(max(x0 - p[0], 0, p[0] - x1),
                                   max(y0 - p[1], 0, p[1] - y1)) for p in cs)
                board_clear[name] = min(board_clear.get(name, 1e9), d)
        # 板外扩禁区侵深（决策 #42，报告性）：对准/抓取腿（rect_exempt）合法侵入是放置几何，
        #   通过段应保持 0 侵入。d-T17 起按连续段列出（用户质疑"外扩没生效"的证据口径）：
        #   合法段 = 工位对准/北退（位置在板心附近、时长短）；通过段出现 = 规划失守。
        for (name, r) in (("coarse外扩", COARSE_EXP), ("storage外扩", STORE_EXP)):
            depth = overlap_depth(overlap_pts(cs, r), r)
            bexp_max[name] = max(bexp_max.get(name, 0.0), depth)
            segs = bexp_segs.setdefault(name, [])
            cur = in_bseg.get(name)
            if depth > 0:
                if cur is None:
                    in_bseg[name] = cur = [t, t, depth, (x, y)]
                else:
                    cur[1] = t
                    if depth > cur[2]:
                        cur[2], cur[3] = depth, (x, y)
            elif cur is not None:
                segs.append(cur)
                in_bseg.pop(name)
        # 转盘跑道（决策 #42 双口径）：真盘 r0.15 hard（撞=真碰）；外扩 r0.20 报告性
        #   （raw 抓取停位前缘距盘 25mm，合法侵入外扩带 ≤20mm，rect_exempt 豁免思路同板）。
        for tag, rr, is_hard in (("真盘", TT_R, True), ("外扩", TT_SWEEP, False)):
            depth, clear = poly_capsule(cs, TT_A, TT_B, rr)
            turn_max[tag] = max(turn_max.get(tag, 0.0), depth)
            if clear > 0:
                turn_clear[tag] = min(turn_clear.get(tag, 1e9), clear)
            if is_hard and depth > 0.005:
                hard.append((t, x, y, f"转盘{tag}重叠", -depth))

    n = len(rows)
    for name in list(in_bseg):            # 收尾（循环外）：全程未出区的段
        bexp_segs[name].append(in_bseg.pop(name))
    print(f"样本 {n}  |  最小边界净距 {worst_b*1000:.0f}mm  最小禁区净距 "
          f"{worst_z*1000:.0f}mm  最小物块净距 {worst_blk*1000:.0f}mm"
          f"（禁区阈值 {args.margin*1000:.0f}mm / 物块 {BLOCK_MARGIN*1000:.0f}mm）")
    print(f"真侵界/重叠（>5mm）{len(hard)} 处  贴边抖动（≤5mm）{len(wobble)} 处  "
          f"margin 警示 {len(margin_hits)} 处")
    for h in sorted(hard, key=lambda r: -(-r[4]))[:12]:
        print(f"  [HARD] t={h[0]:7.2f}s ({h[1]:.3f},{h[2]:.3f}) {h[3]}")
    if len(hard) > 12:
        print(f"  … 其余 {len(hard)-12} 处略")
    if wobble:
        wb = max(-r[4] for r in wobble)
        print(f"  [FLUSH] 贴线行驶控制抖动 ≤5mm 共 {len(wobble)} 样本，最深 {wb*1000:.1f}mm"
              f"（贴边设计已知接受风险，决策 #35）")
    for name, depth in sorted(board_max.items()):
        if depth > BOARD_REVIEW:
            tag = "需人工复核"
        elif depth > 0:
            tag = "释放几何/贴边设计（已知接受）"
        else:
            tag = "纯贴线接触，无重叠"
        print(f"  [BOARD] {name} 板最大压板深度 {depth*1000:.1f}mm —— {tag}")
        clr = board_clear.get(name)
        if clr is not None:
            flag = "" if clr >= args.plate_margin else "  ← 低于通过段净距阈值"
            print(f"  [PLATE] {name} 未压板时段最小净距 {clr*1000:.0f}mm"
                  f"（阈值 {args.plate_margin*1000:.0f}mm）{flag}")
    for (name, depth) in sorted(bexp_max.items()):
        flag = "  ← 通过段不应侵入，需人工复核" if depth > 0.005 else ""
        print(f"  [EXPAND] {name} 最大侵深 {depth*1000:.1f}mm（对准/抓取腿豁免设计，报告性）{flag}")
        segs = bexp_segs.get(name, [])
        if segs:
            print(f"    [EXPAND-SEG] {name} 侵入 {len(segs)} 段（工位对准/北退段合法；"
                  f"出现通过段=规划失守）：")
            for s in segs:
                print(f"      t={s[0]:7.2f}~{s[1]:7.2f}s  最深 {s[2]*1000:5.1f}mm "
                      f"@({s[3][0]:.2f},{s[3][1]:.2f})")
    for tag in ("真盘", "外扩"):
        dep = turn_max.get(tag, 0.0)
        clr = turn_clear.get(tag)
        seg = f"最小净距 {clr*1000:.0f}mm" if clr is not None else "全程重叠"
        note = "hard" if tag == "真盘" else "报告性（raw 抓取位合法侵入）"
        print(f"  [TURNTABLE] {tag} 最大侵入 {dep*1000:.1f}mm  {seg}（{note}）")

    if args.png:
        W = H = int(FIELD * S) + 2 * MARGIN
        img = Image.new("RGB", (W, H), (255, 255, 255))
        dr = ImageDraw.Draw(img)
        try:
            font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 14)
        except OSError:
            font = ImageFont.load_default()
        dr.rectangle([*to_px(FIELD, FIELD), *to_px(0, 0)], outline=(0, 0, 0), width=3)
        for (x0, y0, x1, y1) in zones:
            dr.rectangle([*to_px(x1, y1), *to_px(x0, y0)],
                         fill=(250, 247, 200), outline=(200, 190, 90), width=2)
        for (_, x0, y0, x1, y1) in BOARDS:            # 加工/暂存板（白底黑框，与 map_render 同款）
            dr.rectangle([*to_px(x1, y1), *to_px(x0, y0)],
                         fill=(255, 255, 255), outline=(0, 0, 0), width=2)
        dr.ellipse([*to_px(1.20 + TT_R, 2.47 + TT_R), *to_px(1.20 - TT_R, 2.47 - TT_R)],
                   fill=(255, 255, 255), outline=(0, 0, 0), width=2)   # 转盘真形
        capsule_user(dr, TT_A, TT_B, TT_SWEEP, EXPAND_COLOR)           # 外扩禁区（决策 #42）
        dr.rectangle([*to_px(COARSE_EXP[2], COARSE_EXP[3]), *to_px(COARSE_EXP[0], COARSE_EXP[1])],
                     outline=EXPAND_COLOR, width=2)
        dr.rectangle([*to_px(STORE_EXP[2], STORE_EXP[3]), *to_px(STORE_EXP[0], STORE_EXP[1])],
                     outline=EXPAND_COLOR, width=2)
        hard_t = {round(h[0], 3) for h in hard}
        prev = None
        for (t, x, y, th) in rows:
            p = to_px(x, y)
            if prev:
                dr.line([prev, p], fill=(255, 0, 0) if round(t, 3) in hard_t else (120, 180, 255),
                        width=2)
            prev = p
        for (t, x, y, th) in rows:
            if round(t, 3) in hard_t:
                for c in corners(x, y, th):
                    px, py = to_px(*c)
                    dr.ellipse([px - 2, py - 2, px + 2, py + 2], fill=(255, 0, 0))
        dr.text((MARGIN, 12), f"sweep_check: hard={len(hard)} wobble={len(wobble)} "
                              f"worstB={worst_b*1000:.0f}mm worstZ={worst_z*1000:.0f}mm",
                fill=(0, 0, 0), font=font)
        Path(args.png).parent.mkdir(parents=True, exist_ok=True)
        tmp = args.png + ".tmp"
        img.save(tmp, format="PNG")
        import os
        os.replace(tmp, args.png)
        print(f"图: {args.png}")
    return 1 if hard else 0


if __name__ == "__main__":
    sys.exit(main())
