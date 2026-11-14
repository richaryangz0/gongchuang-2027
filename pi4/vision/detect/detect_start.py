#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_start.py -- 黄白色起点地标：判定从 1 区还是 2 区出发（rear 相机）

规则：一键启动后要自己判断在启停区 1 还是 2（`docs/当前技术基线.md` §1）。
做法：看地上/场边的**黄白色标记**——黄与白必须**相邻**同时出现才算一个地标，
只看白色会把地胶、打印纸、反光全收进来。

本版是**零标定版**：判 1/2 区只需要知道"地标在画面左半边还是右半边"，
不需要像素→毫米，所以相机装上就能用，不依赖 H/内参。毫米只在给了 H 时作为调试信息打印。

要点：
  * 白不是"颜色"：用低饱和 + 高亮（S/V）抠，再和"黄的膨胀区"取交集，才认成白条；
  * 锁存：单帧结论会抖，用 n/k 投票（连续 k 帧一致才认），一键启动才不会来回切区；
  * zone 映射放配置（zone_left/zone_right）：地标在左=1 区还是 2 区是现场摆车才定的。

用法:
    python3 detect_start.py --image out/start.png
    python3 detect_start.py --camera rear --live
    python3 detect_start.py --image out/start.png --expect-zone 2

输出:
    start: zone=1 side=left  px=(120.5,240.0)  area=9600  yellow=5200 white=4400  conf=0.86
"""
import argparse
import os
import sys
from collections import deque, namedtuple

import cv2
import numpy as np

import geo

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config", "start_zone.yaml")

StartMark = namedtuple("StartMark", "zone side u v area_px yellow_px white_px conf")

DEFAULT = {
    "yellow": {"h0": 18, "h1": 35, "s0": 90, "s1": 255, "v0": 90, "v1": 255},
    "white": {"s_max": 60, "v_min": 160},
    "min_area_px": 800.0,
    "min_yellow_px": 200.0,
    "min_white_px": 200.0,
    "adj_px": 15,          # 黄色膨胀核，用来判"白是否贴着黄"
    "split_ratio": 0.5,    # 画面中线（比例），左/右判定用
    "zone_left": 1,
    "zone_right": 2,
    "vote_n": 7,
    "vote_k": 5,
}


def load_cfg(path=None):
    """读 config/start_zone.yaml，缺项用 DEFAULT 补（现场只改一项也能跑）。"""
    path = CONFIG_PATH if path is None else path
    cfg = {k: (dict(v) if isinstance(v, dict) else v) for k, v in DEFAULT.items()}
    if path and os.path.exists(path):
        raw = geo.read_config(path)
        for key, val in raw.items():
            if isinstance(val, dict) and isinstance(cfg.get(key), dict):
                cfg[key].update(val)
            elif not isinstance(val, dict):
                cfg[key] = val
    return cfg


def build_masks(frame_bgr, cfg):
    """返回 (yellow, white_all, white_adj)。

    white_adj 只保留"贴着黄"的白，用来判**是否成对**；
    white_all 是全部白，用来统计这块地标里到底有多少白（判面积/算置信度）。
    两者分开的原因：白条通常比"与黄接触的那几行"大得多，只数接触部分会把
    颜色占比算歪（合成测试里 4800 px 的白条只数到 296 px）。
    """
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    y = cfg["yellow"]
    yellow = cv2.inRange(hsv,
                         np.array([y["h0"], y["s0"], y["v0"]], np.uint8),
                         np.array([y["h1"], y["s1"], y["v1"]], np.uint8))
    w = cfg["white"]
    white_all = cv2.inRange(hsv,
                            np.array([0, 0, w["v_min"]], np.uint8),
                            np.array([179, w["s_max"], 255], np.uint8))

    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_OPEN, k)
    yellow = cv2.morphologyEx(yellow, cv2.MORPH_CLOSE, k)
    white_all = cv2.morphologyEx(white_all, cv2.MORPH_OPEN, k)
    white_all = cv2.morphologyEx(white_all, cv2.MORPH_CLOSE, k)

    adj_px = max(3, int(cfg["adj_px"]) | 1)          # 必须是奇数
    ka = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (adj_px, adj_px))
    near_yellow = cv2.dilate(yellow, ka)
    return yellow, white_all, cv2.bitwise_and(white_all, near_yellow)


def _grow_within(seed, mask, kernel, max_iter=200):
    """把 seed 在 mask 里"长满"（测地膨胀/重建），用来从"贴着黄的那条白"扩到整条白。

    为什么需要：白条宽度远大于"与黄接触的那几行"，只数接触部分会把颜色占比算歪。
    只在 mask（黄∪白）内生长，所以不会串到画面其它黄白物体上。
    """
    region = seed.copy()
    for _ in range(max_iter):
        grown = cv2.bitwise_and(cv2.dilate(region, kernel), mask)
        if cv2.countNonZero(cv2.bitwise_xor(grown, region)) == 0:
            return region
        region = grown
    return region


def detect_start(frame_bgr, cfg, with_conf=True):
    """返回 StartMark 或 None。zone 由 side + 配置映射得到。"""
    if frame_bgr is None:
        return None
    yellow, white_all, white_adj = build_masks(frame_bgr, cfg)
    adj_px = max(3, int(cfg["adj_px"]) | 1)
    ka = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (adj_px, adj_px))
    seed = cv2.bitwise_or(yellow, white_adj)
    # 黄和白之间常隔着 1~2 px 的地胶/打印边：膨胀只判"相邻"，不负责连通，
    # 所以在"黄∪白"里把种子长满，得到整块地标（含整条白）。
    merged = _grow_within(seed, cv2.bitwise_or(yellow, white_all), ka)
    # 长满后黄、白仍是两块（中间隔着那条窄缝），再闭一次把它们连成一个整体，
    # 否则取轮廓只拿到其中一块，颜色占比会算歪。
    merged = cv2.morphologyEx(merged, cv2.MORPH_CLOSE, ka)
    cnts, _ = cv2.findContours(merged, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return None
    cnt = max(cnts, key=cv2.contourArea)
    area = float(cv2.contourArea(cnt))
    if area < float(cfg["min_area_px"]):
        return None

    m = cv2.moments(cnt)
    if m["m00"] <= 1e-9:
        return None
    u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]

    # 颜色份量要按"轮廓内"统计，不能全图统计（同屏可以有多块黄/白）
    inside = np.zeros(merged.shape, np.uint8)
    cv2.drawContours(inside, [cnt], -1, 255, thickness=cv2.FILLED)
    yellow_px = float(cv2.countNonZero(cv2.bitwise_and(yellow, inside)))
    white_px = float(cv2.countNonZero(cv2.bitwise_and(white_all, inside)))
    if yellow_px < float(cfg["min_yellow_px"]) or white_px < float(cfg["min_white_px"]):
        return None          # 只有黄或只有白：不是地标

    h, w = merged.shape[:2]
    side = "left" if u < float(cfg["split_ratio"]) * w else "right"
    zone = int(cfg["zone_left"] if side == "left" else cfg["zone_right"])

    conf = 1.0
    if with_conf:
        size_term = min(1.0, area / max(float(cfg["min_area_px"]), 1.0) / 4.0)
        bal = min(yellow_px, white_px) / max(yellow_px, white_px, 1.0)
        conf = round(min(1.0, 0.5 * (0.5 + 0.5 * size_term) + 0.5 * bal), 3)

    return StartMark(zone=zone, side=side, u=u, v=v, area_px=area,
                     yellow_px=yellow_px, white_px=white_px, conf=conf)


class ZoneVoter:
    """n/k 投票锁存：最近 n 帧里同一侧出现 ≥k 次才认，之后保持上一次结论。

    为什么要锁存：单帧结论会抖，而"一键启动"只应该判一次；抖着判会来回切换区。
    """

    def __init__(self, n=7, k=5):
        self.n, self.k = max(1, int(n)), max(1, int(k))
        self.hist = deque(maxlen=self.n)
        self.current = None

    def push(self, side):
        if side in ("left", "right"):
            self.hist.append(side)
        for cand in ("left", "right"):
            if self.hist.count(cand) >= self.k and cand != self.current:
                self.current = cand
                break
        return self.current

    def reset(self):
        self.hist.clear()
        self.current = None


def annotate(img, mark, cfg):
    out = img.copy()
    if mark is None:
        cv2.putText(out, "no start mark", (10, 30), cv2.FONT_HERSHEY_SIMPLEX,
                    0.8, (0, 0, 255), 2)
        return out
    h, w = out.shape[:2]
    x_split = int(float(cfg["split_ratio"]) * w)
    cv2.line(out, (x_split, 0), (x_split, h), (200, 200, 200), 1)
    cv2.circle(out, (int(mark.u), int(mark.v)), 6, (0, 255, 0), -1)
    cv2.putText(out, "zone=%d side=%s conf=%.2f" % (mark.zone, mark.side, mark.conf),
                (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return out


def save_png(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        buf.tofile(str(path))
    return ok


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def run_live(args, cfg):
    cap = _open(args)
    voter = ZoneVoter(cfg["vote_n"], cfg["vote_k"])
    last = None
    print("live: q/ESC 退出，s 存一张标注图")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            mark = detect_start(frame, cfg)
            side = voter.push(mark.side if mark else None)
            if mark is not None and side != last:
                last = side
                print("start: zone=%d side=%s px=(%.1f,%.1f) area=%.0f conf=%.2f"
                      % (mark.zone, mark.side, mark.u, mark.v, mark.area_px, mark.conf))
            cv2.imshow("detect_start", annotate(frame, mark, cfg))
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("s"):
                out = args.out or os.path.join(HERE, "out", "start_live.png")
                if save_png(out, annotate(frame, mark, cfg)):
                    print("saved %s" % out)
    finally:
        cap.release()
        cv2.destroyAllWindows()


def _open(args):
    import camera
    spec, meta = camera.resolve(role=args.camera, device=args.device, index=args.index)
    return camera.open_cap(spec, meta.get("width", camera.WANT_W),
                           meta.get("height", camera.WANT_H),
                           meta.get("fps", camera.WANT_FPS),
                           probe=args.index is not None and not args.camera)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None)
    ap.add_argument("--camera", default="rear", help="角色（默认 rear：车后转盘相机）")
    ap.add_argument("--device", default=None)
    ap.add_argument("--index", type=int, default=None)
    ap.add_argument("--config", default=CONFIG_PATH)
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--out", default=None, help="标注图输出路径")
    ap.add_argument("--expect-zone", type=int, default=None, help="给了就判 PASS/FAIL")
    args = ap.parse_args()

    cfg = load_cfg(args.config)

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("读不到图片: %s" % args.image)
        mark = detect_start(img, cfg)
        if mark is None:
            print("start: 没找到黄白地标（只有黄/只有白/面积太小）")
        else:
            print("start: zone=%d side=%s px=(%.1f,%.1f) area=%.0f yellow=%.0f white=%.0f conf=%.2f"
                  % (mark.zone, mark.side, mark.u, mark.v, mark.area_px,
                     mark.yellow_px, mark.white_px, mark.conf))
        out = args.out or os.path.join(HERE, "out", "start.png")
        if save_png(out, annotate(img, mark, cfg)):
            print("saved %s" % out)
        if args.expect_zone is not None:
            ok = mark is not None and mark.zone == args.expect_zone
            print("[%s] expect zone=%d" % ("PASS" if ok else "FAIL", args.expect_zone))
            return 0 if ok else 1
        return 0 if mark is not None else 1

    if args.live:
        run_live(args, cfg)
        return 0

    raise SystemExit("要么 --image，要么 --live")


if __name__ == "__main__":
    sys.exit(main())
