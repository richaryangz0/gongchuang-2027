#!/usr/bin/env python3
# pc_viewer.py —— PC 上位机实时图（M1.5d/e，competition-map.md §6）
#
# 连接 vision_main 的 TCP NDJSON 遥测流（--tcp-port），实时渲染：
#   底图：场地/禁行区/启停区/粗加工板/暂存板/二维码板/工位标记（与 map_render.py 同视角同配色，直接复用其绘制函数与 YAML 解析）
#   动态：path 行=绿色规划路径虚线；pose 行=浅蓝轨迹+黄色凹形车廓+红点激光；
#         target 行=橙色目标十字 + 当前位姿→目标橙线；map 行=底图关键点小圈
# 显示方式（自动选择，可强制）：
#   GTK3 窗口（默认，有显示环境且 python3-gi 可用时）：双缓冲上屏零闪烁，~20fps —— M1.5e
#   PNG 覆盖写（--no-window 或无 gi/无 DISPLAY 时降级）：eog build/viewer.png & 自动重载
#     （eog 重载=清屏重画会闪，仅作无 GTK 环境的保底；PNG 仍按 --fps 节流落盘供截图/回看）
# 断线自动重连；重连后服务端补发 map/path/target 状态行，无需本地重置。
#
# 用法：python3 tools/pc_viewer.py [--host <Pi IP>] [--port 9000] [--no-window]
# 零第三方依赖：stdlib + PIL（+ 可选 python3-gi）
import argparse
import json
import os
import socket
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from map_render import (COARSE_EXP, EXPAND_COLOR, FIELD, MARGIN, S, STORE_EXP,
                        TT_A, TT_B, TT_R, TT_SWEEP, capsule_user, car_outline,
                        dashed_line, parse_map, to_px)

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent


def draw_base(dr, cfg, font_s):
    """底图：与 map_render.render 同内容（不含任务骨架——动态 path 行取代它）。"""
    def rect_user(x0, y0, x1, y1, **kw):
        dr.rectangle([*to_px(x1, y1), *to_px(x0, y0)], **kw)

    def circle_user(cx, cy, r, **kw):
        dr.ellipse([*to_px(cx + r, cy + r), *to_px(cx - r, cy - r)], **kw)

    def text_user(xu, yu, s, color=(0, 0, 0)):
        dr.text(to_px(xu, yu), s, fill=color, font=font_s, anchor="mm")

    rect_user(0, 0, FIELD, FIELD, fill=(232, 232, 232), outline=(0, 0, 0), width=3)
    rect_user(0.0, 2.10, 0.30, 2.40, fill=(40, 40, 210))       # 启停区
    rect_user(0.0, 0.00, 0.30, 0.30, fill=(40, 40, 210))
    text_user(0.15, 2.25, "S1", (255, 255, 255))
    text_user(0.15, 0.15, "S2", (255, 255, 255))
    for (x0, y0, x1, y1) in cfg["forbidden"]:                   # 禁行区
        rect_user(x0, y0, x1, y1, fill=(250, 247, 200), outline=(200, 190, 90))
    for (bx, by) in BLOCKS:                                     # 注入黑块（40×40，M1.7 A* 联调）
        rect_user(bx - 0.02, by - 0.02, bx + 0.02, by + 0.02,
                  fill=(35, 35, 35), outline=(0, 0, 0), width=2)
    rect_user(0.91, 0.0, 1.49, 0.15, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for i in range(3):                                          # 粗加工三环（沿 x+）
        c = (1.10 + 0.10 * i, 0.075)
        circle_user(c[0], c[1], 0.035, fill=(240, 240, 240), outline=(0, 0, 0), width=2)
    rect_user(2.25, 0.91, 2.40, 1.49, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for i in range(3):                                          # 暂存三环（沿 y+）
        circle_user(2.325, 1.10 + 0.10 * i, 0.035, fill=(240, 240, 240), outline=(0, 0, 0), width=2)
    dr.line([*to_px(0.0, 1.10), *to_px(0.0, 1.30)], fill=(0, 0, 0), width=10)  # 二维码板
    # 原料圆盘 + 双极限虚线圆 + 外扩禁区虚线（决策 #42，与 map_render 同层）
    for xc in (TT_A[0], TT_B[0]):
        circle_user(xc, 2.47, TT_R, outline=(150, 150, 150), width=2)
    circle_user(1.20, 2.47, TT_R, fill=(255, 255, 255), outline=(0, 0, 0), width=2)
    for (bx, by) in [(1.20, 2.37), (1.1134, 2.52), (1.2866, 2.52)]:
        circle_user(bx, by, 0.025, fill=(120, 120, 120))
    capsule_user(dr, TT_A, TT_B, TT_SWEEP, EXPAND_COLOR)
    rect_user(*COARSE_EXP, outline=EXPAND_COLOR, width=2)
    rect_user(*STORE_EXP, outline=EXPAND_COLOR, width=2)
    for sname, s in cfg["stations"].items():                    # 工位标记
        p = (s["x"], s["y"])
        x, y = to_px(*p)
        dr.line([x - 9, y, x + 9, y], fill=(60, 60, 60), width=2)
        dr.line([x, y - 9, x, y + 9], fill=(60, 60, 60), width=2)


class State:
    """TCP 流状态：保留最新底图/路径/目标 + 位姿轨迹。"""

    def __init__(self):
        self.map_pts = []        # [(x,y), ...] 底图关键点
        self.path_pts = []       # [(x,y), ...] 规划路径航点
        self.target = None       # (x, y, th)
        self.trail = []          # [(x,y), ...] 位姿轨迹（激光点轨迹）
        self.truth_trail = []    # [(x,y), ...] 真值轨迹（回放/仿真对照）
        self.events = []         # [(x,y,name), ...] 带位置的事件点
        self.last_event = None   # (name, t) 最近事件（无位置也显示）
        self.pose = None         # 最新 (x, y, th)
        self.lock = threading.Lock()

    def feed(self, j):
        t = j["type"]
        with self.lock:
            if t == "map":
                self.map_pts = [tuple(p) for p in j["points"]]
            elif t == "path":
                self.path_pts = [tuple(p) for p in j["pts"]]
            elif t == "target":
                self.target = (j["x"], j["y"], j["th"])
            elif t == "truth":
                self.truth_trail.append((j["x"], j["y"]))
                if len(self.truth_trail) > 4000:
                    self.truth_trail = self.truth_trail[-2000:]
            elif t == "event":
                self.last_event = (j.get("name", "event"), j.get("t", 0.0))
                if "x" in j and "y" in j:
                    self.events.append((j["x"], j["y"], j.get("name", "event")))
                    if len(self.events) > 500:
                        self.events = self.events[-300:]
            elif t == "pose":
                self.pose = (j["x"], j["y"], j["th"])
                self.trail.append((j["x"], j["y"]))
                if len(self.trail) > 4000:
                    self.trail = self.trail[-2000:]

    def render_img(self, font, font_s):
        """渲染一帧 PIL 图（GTK 上屏 / PNG 落盘共用）。"""
        with self.lock:
            map_pts, path_pts, target, trail, pose, truth_trail, events, last_event = (
                self.map_pts, self.path_pts, self.target, self.trail, self.pose,
                self.truth_trail, self.events, self.last_event)

        W = H = int(FIELD * S) + 2 * MARGIN
        img = Image.new("RGB", (W, H), (255, 255, 255))
        dr = ImageDraw.Draw(img)
        draw_base(dr, BASE_CFG, font_s)

        if map_pts:                                        # 底图关键点（小空心圈）
            for p in map_pts:
                x, y = to_px(*p)
                dr.ellipse([x - 5, y - 5, x + 5, y + 5], outline=(90, 90, 90), width=2)
        if len(path_pts) >= 2:                             # 规划路径：绿色虚线
            for a, b in zip(path_pts, path_pts[1:]):
                dashed_line(dr, to_px(*a), to_px(*b), (0, 170, 0), dash=8, width=3)
        if len(trail) >= 2:                                # 轨迹：浅蓝实线
            dr.line([to_px(*p) for p in trail], fill=(120, 180, 255), width=2)
        if len(truth_trail) >= 2:                          # 真值：灰色虚线（回放对照）
            for a, b in zip(truth_trail, truth_trail[1:]):
                dashed_line(dr, to_px(*a), to_px(*b), (150, 150, 150), dash=6, width=2)
        for (ex, ey, _name) in events:                     # 事件点：品红小圈
            x, y = to_px(ex, ey)
            dr.ellipse([x - 4, y - 4, x + 4, y + 4], fill=(210, 0, 160))
        if target:                                         # 目标：橙十字 + 位姿→目标橙线
            x, y = to_px(target[0], target[1])
            dr.line([x - 12, y, x + 12, y], fill=(255, 120, 0), width=4)
            dr.line([x, y - 12, x, y + 12], fill=(255, 120, 0), width=4)
            if pose:
                dr.line([to_px(*pose[:2]), (x, y)], fill=(255, 120, 0), width=2)
        if pose:                                           # 车廓（黄凹形）+ 红点激光
            car_outline(dr, pose[:2], pose[2])

        dr.text((MARGIN, 12), "pc_viewer  |  green dashes = path, blue = est trail, "
                              "gray dashes = truth, orange cross = target, "
                              "yellow notch + red dot = car, black squares = blocks, "
                              "magenta dots = events",
                fill=(0, 0, 0), font=font)
        if last_event:
            dr.text((MARGIN, 36), f"last event: {last_event[0]}  t={last_event[1]:.2f}s",
                    fill=(150, 0, 110), font=font_s)
        return img

    @staticmethod
    def save_png(img, out_path):
        # 临时文件 + 原子 rename：读到半张图的竞态（eog / 本脚本自检都是读者）
        tmp = str(out_path) + ".tmp"
        img.save(tmp, format="PNG")               # .tmp 扩展名 PIL 不识别，显式指定格式
        os.replace(tmp, out_path)


def recv_lines(sock, buf):
    """从 socket 读一块数据，吐出完整行（返回 (lines, buf)）。"""
    d = sock.recv(65536)
    if not d:
        raise ConnectionResetError
    buf += d
    lines = []
    while b"\n" in buf:
        raw, buf = buf.split(b"\n", 1)
        lines.append(raw.decode("utf-8", "replace"))
    return lines, buf


def stream_thread(st, args):
    """收流线程：解析行 feed State + 每秒一行控制台状态（GTK 模式下也照常跑）。"""
    n_lines = 0
    last_print = 0.0
    while True:
        try:
            sock = socket.create_connection((args.host, args.port), timeout=3)
            print(f"已连接 {args.host}:{args.port}（Ctrl+C 退出）")
        except OSError as e:
            print(f"连不上 {args.host}:{args.port}（{e}），2s 后重试…")
            time.sleep(2)
            continue
        buf = b""
        try:
            sock.settimeout(5)
            while True:
                lines, buf = recv_lines(sock, buf)
                for line in lines:
                    if not line.strip():
                        continue
                    try:
                        st.feed(json.loads(line))
                    except json.JSONDecodeError:
                        continue                   # 半行/脏行跳过，不中断
                    n_lines += 1
                now = time.time()
                if now - last_print >= 1.0 and st.pose:
                    last_print = now
                    tgt = f"({st.target[0]:.2f},{st.target[1]:.2f})" if st.target else "-"
                    sys.stdout.write(f"\rpose=({st.pose[0]:.3f},{st.pose[1]:.3f},"
                                     f"{st.pose[2]:+.2f}rad) 目标={tgt} 行数={n_lines} ")
                    sys.stdout.flush()
        except (OSError, ConnectionResetError) as e:
            print(f"\n连接断开（{e}），2s 后重连…")
            time.sleep(2)


def png_only_loop(st, args, fonts):
    """降级模式（--no-window / 无 GTK / 无 DISPLAY）：收流线程 + 主线程节流写 PNG。"""
    font, font_s = fonts
    threading.Thread(target=stream_thread, args=(st, args), daemon=True).start()
    last_draw = 0.0
    while True:
        now = time.time()
        if now - last_draw >= 1.0 / args.fps and st.pose:
            last_draw = now
            st.save_png(st.render_img(font, font_s), args.png)
        time.sleep(0.01)


def gtk_main(st, args, fonts):
    """GTK3 窗口模式：PIL 离屏渲染 → GdkPixbuf → Gtk.Image 直设（零闪烁）。
    不走 cairo draw 回调（VM 无 python3-gi-cairo，foreign struct converter 缺失）。"""
    import gi
    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")    # 系统装有 GTK4：不显式声明则 Gdk 默认载 4.0，
    from gi.repository import Gdk, GdkPixbuf, GLib, Gtk   # 与 Gtk3 依赖的 Gdk3 冲突崩溃（d-T13 附记）

    W = H = int(FIELD * S) + 2 * MARGIN
    win = Gtk.Window(title="pc_viewer —— vision 遥测实时图")
    scr = Gdk.Screen.get_default()              # 自适应屏幕：默认窗口不超出可视区
    sw = scr.get_width() if scr else 1280
    sh = scr.get_height() if scr else 800
    fit = max(480, min(960, sh - 110, sw - 80))
    win.set_default_size(fit, fit)
    win.connect("destroy", Gtk.main_quit)
    img_ctl = Gtk.Image()
    win.add(img_ctl)

    shared = {"full": None, "disp_w": fit, "disp_h": fit}

    def refresh():
        img = st.render_img(*fonts)
        shared["full"] = GdkPixbuf.Pixbuf.new_from_bytes(
            GLib.Bytes.new(img.tobytes()), GdkPixbuf.Colorspace.RGB, False, 8,
            img.width, img.height, img.width * 3)
        dw, dh = shared["disp_w"], shared["disp_h"]
        sc = min(dw / W, dh / H)                    # 等比缩放显示
        img_ctl.set_from_pixbuf(
            shared["full"].scale_simple(int(W * sc), int(H * sc),
                                        GdkPixbuf.InterpType.BILINEAR))
        now = time.time()                           # PNG 落盘按 --fps 节流（窗口帧率更高）
        if now - refresh.last_png >= 1.0 / args.fps:
            refresh.last_png = now
            st.save_png(img, args.png)
        return True                                  # GLib.timeout_add 继续调度
    refresh.last_png = 0.0

    def on_resize(_win, _ev):
        w, h = win.get_size()
        shared["disp_w"], shared["disp_h"] = w, h
        return False

    win.connect("configure-event", on_resize)
    win.show_all()
    GLib.timeout_add(int(1000 / args.wfps), refresh)  # 窗口刷新率（默认 20fps）
    threading.Thread(target=stream_thread, args=(st, args), daemon=True).start()
    Gtk.main()


def main():
    ap = argparse.ArgumentParser(description="M1.5d/e PC 实时图（TCP NDJSON -> GTK窗口/PNG）")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--map", default=str(ROOT / "config/map_field.yaml"))
    ap.add_argument("--png", default=str(ROOT / "build/viewer.png"))
    ap.add_argument("--fps", type=float, default=5.0, help="PNG 写盘节流（帧/秒）")
    ap.add_argument("--wfps", type=float, default=20.0, help="GTK 窗口刷新率（帧/秒）")
    ap.add_argument("--no-window", action="store_true", help="禁用 GTK 窗口，仅 PNG+eog")
    ap.add_argument("--block", action="append", default=[], metavar="X,Y",
                    help="注入黑块块心（40×40 足迹，可重复；与 vision_main 同参数，画进底图）")
    args = ap.parse_args()

    global BASE_CFG, BLOCKS
    BASE_CFG = parse_map(Path(args.map).read_text())
    BLOCKS = []
    for s in args.block:                     # "x,y" → (x,y)；坏参数直接报错退出
        try:
            bx, by = (float(v) for v in s.split(","))
        except ValueError:
            raise SystemExit(f"--block 需要 x,y 格式 -> {s}")
        BLOCKS.append((bx, by))
    try:
        font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 20)
        font_s = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 16)
    except OSError:
        font = ImageFont.load_default(size=20)
        font_s = ImageFont.load_default(size=16)
    fonts = (font, font_s)

    st = State()
    if args.no_window:
        png_only_loop(st, args, fonts)
        return
    try:
        import gi  # noqa: F401
        gi.require_version("Gtk", "3.0")
    except (ImportError, ValueError):
        print("python3-gi 不可用，降级为 PNG+eog 模式（--no-window 可显式指定）")
        png_only_loop(st, args, fonts)
        return
    if not os.environ.get("DISPLAY"):
        print("无 DISPLAY，降级为 PNG+eog 模式")
        png_only_loop(st, args, fonts)
        return
    gtk_main(st, args, fonts)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nviewer 退出")
