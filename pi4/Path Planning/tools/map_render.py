#!/usr/bin/env python3
# map_render.py —— 把全局地图 YAML 渲染成 PNG（零依赖：仅 stdlib + PIL，不需要 matplotlib）
#
# 用法：python3 tools/map_render.py
# 输出：build/map_field.png
#
# 画在"用户系"视角（原点=场地右下角、x+ 向左、y+ 向上），与官方地图截图同方向；
# YAML 坐标即用户系（决策 #34：单地图、无任何换算）——图上每个位置可直接和官方图/文件数字对。
# 同时画出两个出发区的任务骨架（绿=zone2、青=zone1）：
#   发车 → 扫码 → 取料 → 粗加工 → 暂存 → 回发车区（走合法走廊，不穿禁行区）。
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
S = 416.0          # 像素/米（2.4m ≈ 1000px）
MARGIN = 150       # 图边距（容纳入跨界的原料盘与场外标注）
FIELD = 2.4

# ---------- 决策 #42 外扩禁区（2026-09-21 用户拍板 5cm）----------
# 可视化（虚线）与 sweep_check 核查共用同一组常量；A* 用其外接矩形（vision_main setRects）。
TT_A = (1.10, 2.47)    # 转盘跑道端点 = 盘心左右浮动 ±10cm 的两个极限盘心
TT_B = (1.30, 2.47)
TT_R = 0.15            # 真盘半径（hard 核查口径）
TT_SWEEP = 0.20        # 外扩后扫掠半宽 = 0.15 + 0.05（报告/规划口径）
COARSE_EXP = (0.86, -0.05, 1.54, 0.20)   # 粗加工板 (0.91,0,1.49,0.15) 外扩 5cm
STORE_EXP = (2.20, 0.86, 2.45, 1.54)     # 暂存板 (2.25,0.91,2.40,1.49) 外扩 5cm
EXPAND_COLOR = (230, 90, 0)              # 外扩轮廓虚线颜色（橙）

# ---------- YAML 子集解析（与 src/map.cpp 同语法）----------

def _brace(s):
    body = s[s.index("{") + 1:s.index("}")]
    out = {}
    for item in body.split(","):
        if ":" in item:
            k, v = item.split(":", 1)
            out[k.strip()] = float(v.strip())
    return out

def parse_map(text):
    d = {"initial_pose": None, "start_zone1": None, "start_zone2": None,
         "forbidden": [], "stations": {}, "params": {}}
    section = None
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line.endswith(":") and " " not in line:
            section = line[:-1]
            continue
        if section is None and "{" in line and ":" in line:
            key = line.split(":", 1)[0].strip()
            if key in ("initial_pose", "start_zone1", "start_zone2"):
                d[key] = _brace(line)
            continue
        if section == "forbidden" and line.startswith("-"):
            kv = _brace(line)
            x0, y0, x1, y1 = kv["x0"], kv["y0"], kv["x1"], kv["y1"]
            d["forbidden"].append((min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)))
            continue
        if section == "stations":
            name, rest = line.split(":", 1)
            d["stations"][name.strip()] = _brace(rest)
            continue
        if section == "params" and "{" not in line:
            k, v = line.split(":", 1)
            d["params"][k.strip()] = float(v.strip())
            continue
    return d

# ---------- 绘制 ----------

def to_px(xu, yu):
    """用户系 → 像素。图面=面对场地：x+ 向左（x=0 在右缘）、y+ 向上。"""
    return (MARGIN + (FIELD - xu) * S, MARGIN + (FIELD - yu) * S)

def dashed_line(dr, p0, p1, color, dash=10, width=3):
    (x0, y0), (x1, y1) = p0, p1
    dist = math.hypot(x1 - x0, y1 - y0)
    if dist < 1:
        return
    n = int(dist // (2 * dash)) + 1
    for i in range(n):
        t0 = (2 * i) * dash / dist
        t1 = min((2 * i + 1) * dash / dist, 1.0)
        if t0 >= 1:
            break
        dr.line([x0 + (x1 - x0) * t0, y0 + (y1 - y0) * t0,
                 x0 + (x1 - x0) * t1, y0 + (y1 - y0) * t1], fill=color, width=width)

def dashed_arc(dr, cx, cy, r, a0, a1, color, dash=10, width=3, seg=12):
    """用户系圆弧虚线（角度 deg，逆时针 a0→a1），跑道形端半圆用。"""
    for i in range(seg):
        t0 = math.radians(a0 + (a1 - a0) * i / seg)
        t1 = math.radians(a0 + (a1 - a0) * (i + 1) / seg)
        dashed_line(dr, to_px(cx + r * math.cos(t0), cy + r * math.sin(t0)),
                    to_px(cx + r * math.cos(t1), cy + r * math.sin(t1)), color, dash, width)

def capsule_user(dr, a, b, w, color, dash=10, width=3):
    """线段 a-b ⊕ 半宽 w 的跑道形（胶囊）虚线轮廓，用户系。"""
    (ax, ay), (bx, by) = a, b
    L = math.hypot(bx - ax, by - ay)
    ux, uy = (bx - ax) / L, (by - ay) / L
    nx, ny = -uy, ux                               # 左法向
    ang = math.degrees(math.atan2(uy, ux))
    for s in (1.0, -1.0):                          # 两条平行线（沿法向各偏 ±w）
        dashed_line(dr, to_px(ax + s * w * nx, ay + s * w * ny),
                    to_px(bx + s * w * nx, by + s * w * ny), color, dash, width)
    dashed_arc(dr, ax, ay, w, ang + 90, ang + 270, color, dash, width)   # a 端半圆
    dashed_arc(dr, bx, by, w, ang - 90, ang + 90, color, dash, width)    # b 端半圆

def arrow(dr, pos, theta, length, color, width=4):
    dx, dy = math.cos(theta), math.sin(theta)
    x0, y0 = to_px(*pos)
    x1, y1 = to_px(pos[0] + length * dx, pos[1] + length * dy)
    dr.line([x0, y0, x1, y1], fill=color, width=width)
    r = 6
    dr.ellipse([x1 - r, y1 - r, x1 + r, y1 + r], fill=color)

def car_outline(dr, laser_xy, theta):
    """0.28×0.28 凹形车廓：激光=车头凹槽中心，车身中心在激光正后方 0.14。"""
    hx, hy = math.cos(theta), math.sin(theta)
    lx, ly = -hy, hx                       # 左向轴
    cx = laser_xy[0] - 0.14 * hx
    cy = laser_xy[1] - 0.14 * hy
    def P(f, l):                           # 车体坐标(前向f,横向l) → 用户系
        return (cx + f * hx + l * lx, cy + f * hy + l * ly)
    pts = [P(0.14, 0.14), P(0.14, 0.05), P(0.10, 0.05), P(0.10, -0.05),
           P(0.14, -0.05), P(0.14, -0.14), P(-0.14, -0.14), P(-0.14, 0.14)]
    dr.polygon([to_px(*p) for p in pts], outline=(230, 180, 0), width=5)
    x, y = to_px(*laser_xy)
    dr.ellipse([x - 7, y - 7, x + 7, y + 7], fill=(220, 0, 0))   # 红点激光

STATION_COLOR = {"qr": (0, 140, 0), "raw": (230, 120, 0), "raw_far": (230, 160, 40)}
def station_color(name):
    if name.startswith("coarse"):
        return (200, 30, 30)
    if name.startswith("store"):
        return (140, 30, 170)
    return STATION_COLOR.get(name, (60, 60, 60))

def render(cfg, out_path):
    W = H = int(FIELD * S) + 2 * MARGIN
    img = Image.new("RGB", (W, H), (255, 255, 255))
    dr = ImageDraw.Draw(img)
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 20)
        font_s = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    except OSError:
        font = ImageFont.load_default(size=20)
        font_s = ImageFont.load_default(size=16)

    def rect_user(x0, y0, x1, y1, **kw):
        # 用户系 x+ 向左 → 像素左上角是 (x1,y1)，右下角是 (x0,y0)
        dr.rectangle([*to_px(x1, y1), *to_px(x0, y0)], **kw)

    def circle_user(cx, cy, r, **kw):
        dr.ellipse([*to_px(cx + r, cy + r), *to_px(cx - r, cy - r)], **kw)

    def text_user(xu, yu, s, color=(0, 0, 0), f=None):
        dr.text(to_px(xu, yu), s, fill=color, font=f or font_s, anchor="mm")

    # 场地底色与边框
    rect_user(0, 0, FIELD, FIELD, fill=(232, 232, 232), outline=(0, 0, 0), width=3)

    # 启停区（蓝）
    rect_user(0.0, 2.10, 0.30, 2.40, fill=(40, 40, 210))
    rect_user(0.0, 0.00, 0.30, 0.30, fill=(40, 40, 210))
    text_user(0.15, 2.25, "S1", (255, 255, 255))
    text_user(0.15, 0.15, "S2", (255, 255, 255))

    # 禁行区（淡黄）
    for (x0, y0, x1, y1) in cfg["forbidden"]:
        rect_user(x0, y0, x1, y1, fill=(250, 247, 200), outline=(200, 190, 90))

    # 粗加工区板 + 三环（环号 1→2→3 沿 x+）
    rect_user(0.91, 0.0, 1.49, 0.15, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for i in range(3):
        c = (1.10 + 0.10 * i, 0.075)
        circle_user(c[0], c[1], 0.035, fill=(240, 240, 240), outline=(0, 0, 0), width=2)
        text_user(c[0], c[1] - 0.055, str(i + 1))
    text_user(0.78, 0.075, "coarse")

    # 暂存区板 + 三环（环号 1→2→3 沿 y+）
    rect_user(2.25, 0.91, 2.40, 1.49, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for i in range(3):
        c = (2.325, 1.10 + 0.10 * i)
        circle_user(c[0], c[1], 0.035, fill=(240, 240, 240), outline=(0, 0, 0), width=2)
        text_user(2.265, c[1] - 0.055, str(i + 1))
    text_user(2.32, 1.60, "storage")

    # 二维码板（贴右缘 y 1.1~1.3，厚黑段表示立板）
    dr.line([*to_px(0.0, 1.10), *to_px(0.0, 1.30)], fill=(0, 0, 0), width=10)
    text_user(-0.13, 1.42, "QR")

    # 原料区圆盘（跨界）+ 倒三角 ▽ 三块；双极限圆 = 盘心 ±10cm 浮动（决策 #42 可视化）
    dxc, dyc = 1.20, 2.47
    for xc in (TT_A[0], TT_B[0]):                  # 极限盘心 r0.15 虚线圆
        circle_user(xc, dyc, 0.15, outline=(150, 150, 150), width=2)
    circle_user(dxc, dyc, 0.15, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for (bx, by) in [(dxc, dyc - 0.10), (dxc - 0.0866, dyc + 0.05), (dxc + 0.0866, dyc + 0.05)]:
        circle_user(bx, by, 0.025, fill=(120, 120, 120))
    text_user(1.20, 2.70, "raw disc")

    # 外扩禁区虚线（决策 #42，橙）：转盘跑道（盘心带 ⊕ r0.20 = 真盘 r0.15 + 5cm）、两板外扩矩形
    capsule_user(dr, TT_A, TT_B, TT_SWEEP, EXPAND_COLOR)
    rect_user(*COARSE_EXP, outline=EXPAND_COLOR, width=2)
    rect_user(*STORE_EXP, outline=EXPAND_COLOR, width=2)

    # 任务骨架（M1.6 路线B 耦合平移，决策 #36 + 一步斜移 决策 #40；转身只在安全枢轴）：
    #   公共段: qr_pre(x+10cm) → qr → via_top → raw → raw_spin(南退转身，决策 #42) → coarse2 → pivot_se
    #           → [转身] → store2（一步斜移进出暂存）
    #   zone2(绿): S2 → … → store2 → pivot_s → [转身] → via_west(爬高避块带) → west_s → S2
    #   zone1(青): S1 → … → store2 → pivot_n → [转身] → S1
    # 走廊点/枢轴 = 地图 YAML stations（单一来源，单测 mission_sweep_legal 锁定扫掠合法性）
    def st(n):
        s = cfg["stations"][n]
        return (s["x"], s["y"])
    z1s, z2s = cfg["start_zone1"], cfg["start_zone2"]
    p1 = (z1s["x"], z1s["y"])
    p2 = (z2s["x"], z2s["y"])
    VIA_TOP, PIVOT_SE = st("via_top"), st("pivot_se")
    PIVOT_N, PIVOT_S, WEST_S = st("pivot_n"), st("pivot_s"), st("west_s")
    VIA_WEST = st("via_west")
    qx = st("qr")[0]
    QR_PRE1, QR_PRE2 = (qx, p1[1]), (qx, p2[1])   # 发车第一步（骨架合成，非工位）
    mid = [st("qr"), VIA_TOP, st("raw"), st("raw_spin"), st("coarse2"), PIVOT_SE, st("store2")]
    routes = [
        ((0, 170, 0), "Z2", [p2, QR_PRE2] + mid + [PIVOT_S, VIA_WEST, WEST_S, p2]),
        ((0, 150, 150), "Z1", [p1, QR_PRE1] + mid + [PIVOT_N, p1]),
    ]
    pivots = {VIA_TOP, PIVOT_SE, PIVOT_N, PIVOT_S, WEST_S, VIA_WEST}
    for color, tag, route in routes:
        for a, b in zip(route, route[1:]):
            dashed_line(dr, to_px(*a), to_px(*b), color)
        for v in route[1:-1]:                           # 拐点小空心圆
            if v in pivots:
                x, y = to_px(*v)
                dr.ellipse([x - 6, y - 6, x + 6, y + 6], outline=color, width=3)
        x, y = to_px(*route[0])
        dr.text((x + 10, y - 24), tag + " route", fill=color, font=font_s)

    # 工位标记 + 朝向箭头 + 名字（标签按工位类型偏移，避免相互压盖）
    LABEL_OFF = {"store1": (-0.26, 0.0), "store2": (-0.26, 0.0), "store3": (-0.26, 0.0),
                 "coarse1": (-0.06, -0.20), "coarse2": (0.0, -0.29), "coarse3": (0.06, -0.20),
                 "raw": (0.17, -0.07), "raw_spin": (0.10, -0.06), "raw_far": (0.21, 0.05),
                 "qr": (0.03, 0.12)}
    for sname, s in cfg["stations"].items():
        p = (s["x"], s["y"])
        c = station_color(sname)
        x, y = to_px(*p)
        dr.line([x - 9, y, x + 9, y], fill=c, width=3)
        dr.line([x, y - 9, x, y + 9], fill=c, width=3)
        if not sname.startswith("via"):          # via_* 走廊点无对准朝向，不画箭头
            arrow(dr, p, s.get("theta", 0.0), 0.12, c)
        off = LABEL_OFF.get(sname, (0.0, -0.10))
        text_user(p[0] + off[0], p[1] + off[1], sname, c)

    # 两个出发位姿的车廓（黄凹形 + 红点激光），文字标注区号
    for (tag, ip, ty) in (("Z1", z1s, 0.02), ("Z2", z2s, 0.02)):
        car_outline(dr, (ip["x"], ip["y"]), ip["theta"])
        text_user(ip["x"] + 0.30, ip["y"] + ty, tag + " start", (230, 180, 0))

    # 标题与边注
    dr.text((MARGIN, 12), "map_field (user frame)  |  origin = field bottom-right, x+ left, y+ up  |  "
                          "theta0 = +90 deg both zones  |  px/m = 416", fill=(0, 0, 0), font=font)
    dr.text((MARGIN, 40), "green=Z2 route, teal=Z1 route, yellow notch = car front, red dot = laser; "
                          "coords in file = coords on official drawing (no conversion)", fill=(90, 90, 90), font=font_s)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path)
    print(f"[OK] {out_path}")

def main():
    text = (ROOT / "config" / "map_field.yaml").read_text(encoding="utf-8")
    cfg = parse_map(text)
    render(cfg, ROOT / "build" / "map_field.png")
    print("  stations (user frame, x+ left / y+ up):")
    for sname, s in sorted(cfg["stations"].items()):
        print(f"    {sname:<8} ({s['x']:+.3f},{s['y']:+.3f})  theta={s.get('theta', 0.0):+.4f}")
    for z in ("start_zone1", "start_zone2"):
        s = cfg[z]
        print(f"    {z:<11} ({s['x']:+.3f},{s['y']:+.3f})  theta={s['theta']:+.4f}")

if __name__ == "__main__":
    main()
