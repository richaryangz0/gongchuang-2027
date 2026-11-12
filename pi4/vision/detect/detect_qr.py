#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_qr.py -- 二维码检测：解码 → 失败升级 → 多帧投票

用法:
    python3 detect_qr.py --image out/qr_scene.png --h config/homography.yaml
    python3 detect_qr.py --index 1 --live --every 5        # 每 5 帧解一次（省算力）

实时模式（--live）:
    画面每帧都刷新；解码仍按 --every 低频跑。解出时画四角绿框 + 文本 + 耗时/投票，
    投票连续 k 帧一致后标签变 LOCKED；某次解码失败时保留上一次的框（黄框 HOLD，
    最多 hold 次），连续丢失才切回中央对准框和"靠近/避反光"提示。
    按键: q/ESC 退出 | s 存一张（唯一文件名）| b 连拍 N 张原图（--burst，默认 10），
    文件都在 out/captures/，终端打印路径、画面浮字确认。

三级策略（对应路线 §7.4）:
    1. 灰度直接 detectAndDecode            —— 大部分情况够
    2. Otsu 二值化再解                     —— 对抗光照不均
    3. detect() 定位 → 裁切留边 → 放大 3 倍再解 —— 对抗"码太小/太远"
    再不行就返回空，交给多帧投票与状态机（QR 只值 1 分，不值得为它拖慢主循环）

多帧投票:
    5 帧里 >=3 帧结果一致才认（QrVoter）。单帧误码不发给规划器。
    实测单帧解码 41 ms（1280x720，Windows），Pi 上预计 3~5 倍 —— 所以必须低频/ROI。

任务码:
    解出的字符串按 task_code.py 解析成 4 组数（附录 A：批1颜色/批1位置/批2颜色/批2位置），
    随 Qr.task 一起返回；格式不对只打 WARN，不影响二维码原文。

坐标: 四角点均值 → 板系 mm（`pts` 为原图像素坐标，便于画图）。
"""
import argparse
import os
import sys
import time
from collections import Counter, deque, namedtuple

import cv2
import numpy as np

import capture
import geo
import task_code

Qr = namedtuple("Qr", "text u v cx_mm cy_mm conf ms retry task")
Qr.__new__.__defaults__ = (None,)      # task 可选：解析后的 4 组数（格式不对时为 None）

HERE = os.path.dirname(os.path.abspath(__file__))
_DET = None


def _detector():
    global _DET
    if _DET is None:
        _DET = cv2.QRCodeDetector()
    return _DET


def _detect_points(det, gray):
    """兼容不同 OpenCV 版本的 detect() 返回形式。"""
    r = det.detect(gray)
    if isinstance(r, tuple):
        ok, pts = r[0], r[1]
        if not ok or pts is None:
            return None
        return np.asarray(pts, np.float32).reshape(-1, 2)
    if r is None:
        return None
    pts = np.asarray(r, np.float32)
    if pts.size == 0:
        return None
    return pts.reshape(-1, 2)


def decode_qr(frame_bgr, retry=True, margin=0.25, scale=3.0):
    """返回 (text, pts(Nx2 原图像素), ms, retry_level)。text=="" 表示没解出。"""
    t0 = time.perf_counter()
    det = _detector()
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY) if frame_bgr.ndim == 3 else frame_bgr

    def done(text, pts, lvl):
        return text, pts, (time.perf_counter() - t0) * 1000.0, lvl

    text, pts, _ = det.detectAndDecode(gray)
    if text:
        return done(text, None if pts is None else np.asarray(pts, np.float32).reshape(-1, 2), 0)

    if not retry:
        return done("", None, -1)

    # 2) Otsu
    _, bw = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    text, pts, _ = det.detectAndDecode(bw)
    if text:
        return done(text, None if pts is None else np.asarray(pts, np.float32).reshape(-1, 2), 1)

    # 3) 定位 → 裁切放大
    p = _detect_points(det, gray)
    if p is None:
        return done("", None, -1)

    x0, y0 = p[:, 0].min(), p[:, 1].min()
    x1, y1 = p[:, 0].max(), p[:, 1].max()
    w, h = x1 - x0, y1 - y0
    if w < 8 or h < 8:
        return done("", None, -1)
    mx, my = w * margin, h * margin
    gx0 = max(0, int(x0 - mx))
    gy0 = max(0, int(y0 - my))
    gx1 = min(gray.shape[1], int(x1 + mx) + 1)
    gy1 = min(gray.shape[0], int(y1 + my) + 1)
    crop = gray[gy0:gy1, gx0:gx1]
    if crop.size == 0:
        return done("", None, -1)
    big = cv2.resize(crop, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    text, pts2, _ = det.detectAndDecode(big)
    if text:
        if pts2 is not None:
            pts2 = np.asarray(pts2, np.float32).reshape(-1, 2) / scale
            pts2[:, 0] += gx0
            pts2[:, 1] += gy0
        else:
            pts2 = None
        return done(text, pts2, 2)

    return done("", None, -1)


class QrVoter:
    """n 帧里 >= k 帧一致才认。push() 返回认定结果或 None。"""

    def __init__(self, n=5, k=3):
        self.n = n
        self.k = k
        self.buf = deque(maxlen=n)

    def push(self, text):
        self.buf.append(text if text else None)
        cnt = Counter(t for t in self.buf if t)
        if not cnt:
            return None
        txt, c = cnt.most_common(1)[0]
        return txt if c >= self.k else None

    def votes(self):
        """当前票数最高的候选有几票（用于实时画面显示 3/5）。"""
        cnt = Counter(t for t in self.buf if t)
        return cnt.most_common(1)[0][1] if cnt else 0

    def reset(self):
        self.buf.clear()


def detect_qr(frame_bgr, meta, retry=True):
    """单帧检测 + 板系坐标。返回 Qr 或 None。"""
    text, pts, ms, lvl = decode_qr(frame_bgr, retry=retry)
    if not text:
        return None
    if pts is not None and len(pts) >= 4:
        u, v = float(np.mean(pts[:, 0])), float(np.mean(pts[:, 1]))
    else:
        u, v = frame_bgr.shape[1] / 2.0, frame_bgr.shape[0] / 2.0
    bx, by = geo.px_to_board(meta["H"], u, v)
    conf = 0.95 if lvl == 0 else (0.85 if lvl == 1 else 0.75)
    parsed, _err = task_code.try_parse_task_code(text)
    return Qr(text=text, u=u, v=v, cx_mm=bx, cy_mm=by, conf=conf, ms=ms, retry=lvl,
              task=parsed)


def annotate(img, qr):
    vis = img.copy()
    if qr is not None:
        u, v = int(qr.u), int(qr.v)
        cv2.drawMarker(vis, (u, v), (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
        cv2.putText(vis, qr.text[:20], (u - 60, v - 14), cv2.FONT_HERSHEY_SIMPLEX,
                    0.6, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.putText(vis, "%.0fms lvl%d" % (qr.ms, qr.retry), (u - 60, v + 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 120, 255), 1, cv2.LINE_AA)
    return vis


_FONT = cv2.FONT_HERSHEY_SIMPLEX
_C_OK = (0, 220, 0)      # 解出但还没投票锁定
_C_WARN = (0, 200, 255)  # 上一帧解出、这一帧丢了（旧结果保留显示）
_C_LOCK = (0, 255, 0)    # 投票已锁定


def _text_block(vis, x, y, lines, color, scale=0.6):
    """黑底多行文字，(x, y) 为文字块左上角；越界会往回收。返回块高。"""
    pad = 6
    sizes = [cv2.getTextSize(t, _FONT, scale, 2)[0] for t in lines]
    bw = max(s[0] for s in sizes) + 2 * pad
    bh = sum(s[1] for s in sizes) + (len(lines) - 1) * 8 + 2 * pad
    x = int(max(0, min(x, vis.shape[1] - bw - 1)))
    y = int(max(0, min(y, vis.shape[0] - bh - 1)))
    cv2.rectangle(vis, (x, y), (x + bw, y + bh), (0, 0, 0), -1)
    yy = y + pad
    for t, (tw, th) in zip(lines, sizes):
        yy += th
        cv2.putText(vis, t, (x + pad, yy), _FONT, scale, color, 2, cv2.LINE_AA)
        yy += 8
    return bh


def _aim_box(vis, color):
    """画面中央的对准框（四角加粗），返回框左上角。"""
    h, w = vis.shape[:2]
    side = int(min(h, w) * 0.45)
    x0, y0 = (w - side) // 2, (h - side) // 2
    x1, y1 = x0 + side, y0 + side
    cv2.rectangle(vis, (x0, y0), (x1, y1), color, 1, cv2.LINE_AA)
    L = side // 6
    for cx, cy, dx, dy in ((x0, y0, 1, 1), (x1, y0, -1, 1),
                           (x0, y1, 1, -1), (x1, y1, -1, -1)):
        cv2.line(vis, (cx, cy), (cx + dx * L, cy), color, 3, cv2.LINE_AA)
        cv2.line(vis, (cx, cy), (cx, cy + dy * L), color, 3, cv2.LINE_AA)
    return x0, y0


def annotate_live(img, st, hold=2):
    """实时画面：每帧都画，解码仍是低频的。

    st: 由 live 循环维护的 dict，字段 text/pts/ms/lvl/stable/miss/votes/n。
    hold: 连续多少次解码失败后，仍保留上一次成功的框（按"解码次数"计，
          所以 hold=2、每 5 帧解一次时，框最多多显示约 10 帧，避免闪烁）。
    """
    vis = img.copy()
    h, w = vis.shape[:2]
    text = st.get("text") or ""
    miss = int(st.get("miss", 0))
    pts = st.get("pts")
    alive = bool(text) and miss <= hold

    if not alive:
        # 还没解出：给一个对准框 + 两行提示，让人知道该往哪儿放
        x0, y0 = _aim_box(vis, _C_WARN)
        _text_block(vis, x0, y0 - 40, ["align QR inside the box"], _C_WARN, 0.55)
        _text_block(vis, 10, h - 62,
                    ["QR: not decoded  (lvl=%d)" % st.get("lvl", -1),
                     "move closer / avoid glare / hold steady"], _C_WARN, 0.55)
        return vis

    color = _C_LOCK if st.get("stable") else (_C_WARN if miss else _C_OK)
    tag = "LOCKED" if st.get("stable") else ("HOLD" if miss else "OK")

    if pts is not None and len(pts) >= 4:
        poly = np.asarray(pts, np.float32).reshape(-1, 2)
        cv2.polylines(vis, [poly.astype(np.int32).reshape(-1, 1, 2)],
                      True, color, 2, cv2.LINE_AA)
        for px, py in poly.astype(int):
            cv2.circle(vis, (int(px), int(py)), 5, (0, 0, 255), -1, cv2.LINE_AA)
        x0, y0 = int(poly[:, 0].min()), int(poly[:, 1].min())
        lines = ["%s  %s" % (tag, (st.get("stable") or text)[:28]),
                 "%.0fms lvl=%d vote %d/%d" % (st["ms"], st["lvl"],
                                               st.get("votes", 0), st.get("n", 0))]
        _text_block(vis, x0, y0 - 8 - 44, lines, color, 0.55)
    else:
        # 解出来了但没拿到四角（罕见）：只在左上角给文本
        lines = ["%s  %s" % (tag, (st.get("stable") or text)[:40]),
                 "%.0fms lvl=%d vote %d/%d" % (st["ms"], st["lvl"],
                                               st.get("votes", 0), st.get("n", 0))]
        _text_block(vis, 10, 10, lines, color, 0.55)

    return vis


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
    ap.add_argument("--no-retry", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--burst", type=int, default=10,
                    help="live 模式按 b 连拍多少张原图（默认 10，每张间隔 0.15s）")
    ap.add_argument("--every", type=int, default=5, help="live 模式每 N 帧解一次")
    ap.add_argument("--n", type=int, default=5)
    ap.add_argument("--k", type=int, default=3)
    args = ap.parse_args()

    meta = None
    if os.path.exists(args.h):
        meta = geo.load_homography(args.h)
        print("homography: %s" % args.h)
        print("  " + geo.describe(meta))
    else:
        print("WARN: 没有标定文件，只输出像素坐标")

    intr = geo.load_intrinsics() if meta is not None else None
    if meta is not None:
        print("  " + geo.check_intrinsics(meta, intr)[1])

    def und(im):
        if im is None or meta is None:
            return im
        return geo.maybe_undistort(im, meta, intr)[0]

    def show_task(text):
        """解析并打印 4 组任务码；格式不对给 WARN（不影响二维码原文输出）。"""
        parsed, err = task_code.try_parse_task_code(text)
        if parsed is None:
            print("  WARN: 任务码解析失败 -> %s" % err)
            return
        for line in task_code.describe(parsed).splitlines():
            print("  " + line)

    def once(img):
        img = und(img)
        qr = detect_qr(img, meta, retry=not args.no_retry) if meta else None
        if meta:
            if qr is None:
                print("no qr decoded")
                return None
            print("text=%r  px=(%.1f,%.1f)  board=(%.2f,%.2f)mm  conf=%.2f  %.1fms  retry=%d"
                  % (qr.text, qr.u, qr.v, qr.cx_mm, qr.cy_mm, qr.conf, qr.ms, qr.retry))
            show_task(qr.text)
            return qr
        text, pts, ms, lvl = decode_qr(img, retry=not args.no_retry)
        print("text=%r  %.1fms  retry=%d" % (text, ms, lvl))
        show_task(text)
        return None

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s  %dx%d" % (args.image, img.shape[1], img.shape[0]))
        qr = once(img)
        out = args.out or os.path.join(HERE, "out", "qr.png")
        if save_png(out, annotate(img, qr)):
            print("saved %s" % out)
        return

    cap = open_cam(args.index)
    if not cap.isOpened():
        raise SystemExit("camera not opened；换个 --index 试试")
    if not args.live:
        ok, img = cap.read()
        cap.release()
        if ok:
            once(img)
        return

    voter = QrVoter(args.n, args.k)
    every = max(args.every, 1)
    print("live: 每 %d 帧解一次, 投票 %d/%d, 画面每帧刷新 | q 退出 | s 存一张 | b 连拍 %d 张"
          % (every, args.k, args.n, args.burst))
    shots = capture.Capturer("qr", burst=args.burst)
    st = {"text": "", "pts": None, "ms": 0.0, "lvl": -1,
          "stable": None, "miss": 0, "votes": 0, "n": args.n}
    i = 0
    last_text = None
    while True:
        ok, frame = cap.read()
        if not ok:
            continue
        frame = und(frame)
        i += 1
        if i % every == 0:
            text, pts, ms, lvl = decode_qr(frame, retry=not args.no_retry)
            stable = voter.push(text)
            if text:
                st.update(text=text, pts=pts, ms=ms, lvl=lvl, stable=stable, miss=0)
                if text != last_text:          # 新码才打印解析结果，避免刷屏
                    last_text = text
                    show_task(text)
            else:
                st["miss"] += 1
                st["stable"] = None
            st["votes"] = voter.votes()
            st["lvl"] = lvl
            st["ms"] = ms
            print("frame=%d text=%r %.0fms lvl=%d -> %s"
                  % (i, text, ms, lvl, ("STABLE " + stable) if stable else "-"))
        vis = annotate_live(frame, st)
        cv2.imshow("qr", shots.overlay(vis))
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k in (ord("s"), ord("S")):
            shots.snap(vis)
        elif k in (ord("b"), ord("B")):
            shots.burst(cap, args.burst)
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main())
