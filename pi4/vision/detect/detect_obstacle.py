#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""detect_obstacle.py -- 黑色障碍柱检测（rear 转盘相机）

口径来自 docs/接口契约.md「障碍物观测几何（转盘单目相机 + 左侧雷达）」：
  * 现场是浅色地胶 + 黑色柱（柱高 100 mm、柱径 50 mm，待实测）；
  * **检测锚点取"柱底与地面的接触线"**，据此估计柱底中心落点；
    不是柱顶、也不是外接框中心；
  * 不能只依赖颜色分割：必须叠加轮廓/几何形状与地面接触约束，
    避免反光、阴影、地胶接缝误检；
  * 输出是**板系 mm**（和 detect_disk/detect_block 同口径），
    板系 -> 车系由 scan_turntable 按当时的转盘角度做（动态外参）。

为什么锚点必须是柱底：相机低、俯视，柱顶不可见；柱底落在地面平面上，
只有它满足"像素 + 地面平面"的单应假设。用外接框中心会整体偏高，
距离越近偏得越多。

用法:
    python3 detect_obstacle.py --image out/rear_000.png --h config/homography_rear_floor.yaml
    python3 detect_obstacle.py --camera rear --live

输出:
    obstacle: board=(812.4, 355.0)mm  range=690.2mm  px=(640.0,514.0)  w=18px h=41px
              aspect=2.28 conf=0.81
"""
import argparse
import math
import os
import sys
from collections import namedtuple

import cv2
import numpy as np

import geo

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config", "obstacle.yaml")

Obstacle = namedtuple("Obstacle", "cx_mm cy_mm range_mm u v w_px h_px area_px aspect conf")

DEFAULT = {
    "v_max": 70,             # 暗区亮度上限（HSV 的 V）
    "use_adaptive": True,    # 自适应阈值补一刀，抗不均匀光照
    "adaptive_block": 31,
    "adaptive_c": 12,
    "min_area_px": 120,
    "max_area_px": 20000,
    "min_aspect": 0.35,      # w/h：低视角看柱子是竖条；阴影/接缝通常很扁或很宽
    "max_aspect": 2.2,
    "border_margin_px": 2,   # 贴边目标不可信（被画面截断）
    "width_tol": [0.45, 2.2],  # 柱底宽度相对"50 mm 在该距离下应有宽度"的允许倍数
    # 远端可信上限。参考点 = **光轴落点**（homography.yaml 的 optical_axis），
    # 不是相机垂足：光轴落点在垂足前方 h/tan(28°)=299 mm，两者差一个常数。
    # 10 mm 柱在 1.35 m（垂足）处约 6 px；换算到光轴参考 = 1353-299 ≈ 1054 mm。
    "max_range_mm": 1050.0,
    "diameter_mm": 50.0,     # 柱径（用于柱底宽度约束）
    "height_mm": 100.0,      # 柱高（只进置信度，不做硬闸门）
    "ttl_s": 0.5,            # 单帧观测有效期，由上层写进观测行
}


def load_cfg(path=None):
    """读 config/obstacle.yaml，缺项用 DEFAULT 补。"""
    path = CONFIG_PATH if path is None else path
    cfg = {k: (list(v) if isinstance(v, list) else v) for k, v in DEFAULT.items()}
    if path and os.path.exists(path):
        raw = geo.read_config(path)
        for key, val in raw.items():
            if isinstance(val, dict):
                continue          # 本文件不用二级 section
            cfg[key] = val
    return cfg


def _dark_mask(frame_bgr, cfg):
    """暗区掩膜：固定 V 上限 + （可选）自适应阈值，两者取或。"""
    hsv = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2HSV)
    v = hsv[:, :, 2]
    _, fixed = cv2.threshold(v, int(cfg["v_max"]), 255, cv2.THRESH_BINARY_INV)
    if cfg.get("use_adaptive"):
        block = max(3, int(cfg["adaptive_block"]) | 1)
        adap = cv2.adaptiveThreshold(v, 255, cv2.ADAPTIVE_THRESH_MEAN_C,
                                     cv2.THRESH_BINARY_INV, block, int(cfg["adaptive_c"]))
        fixed = cv2.bitwise_or(fixed, adap)
    k3 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    fixed = cv2.morphologyEx(fixed, cv2.MORPH_OPEN, k3)     # 去噪点
    fixed = cv2.morphologyEx(fixed, cv2.MORPH_CLOSE, k5)    # 补柱面上的高光缺口
    return fixed


def _bottom_anchor(cnt, shape):
    """柱底接触点：轮廓最下沿的中位 x + 该行的 y；同时给出柱底宽度。"""
    ys = cnt[:, 0, 1].astype(np.int32)
    xs = cnt[:, 0, 0].astype(np.float64)
    y_max = int(ys.max())
    band = max(2, int(round(0.02 * shape[0])))      # 最下沿附近一条窄带
    near = xs[ys >= y_max - band]
    if near.size == 0:
        return float(xs.mean()), float(y_max), 0.0
    u = float(np.median(near))
    w_bottom = float(near.max() - near.min() + 1)
    return u, float(y_max), w_bottom


def _touches_border(cnt, shape, pad=2):
    x, y, w, h = cv2.boundingRect(cnt)
    return x <= pad or y <= pad or (x + w) >= shape[1] - pad or (y + h) >= shape[0] - pad


def _conf(area_px, aspect, contrast, want_aspect=0.75):
    """置信度：对比度 + 形状 + 面积，三项各自归一再平均。不追求可解释精度。"""
    c = max(0.0, min(1.0, (contrast - 20.0) / 120.0))
    a = max(0.0, min(1.0, 1.0 - abs(aspect - want_aspect) / 2.0))
    s = max(0.0, min(1.0, area_px / 800.0))
    return round((c + a + s) / 3.0, 3)


def detect_obstacles(frame_bgr, meta, cfg=None):
    """返回 [Obstacle]（板系 mm）。meta 需含 H 与 optical_axis（homography.yaml）。

    近端不做距离过滤：地面盲区在画面下缘之外，检测不到；`range_mm` 是"到光轴落点
    的地面距离"，供上层判近远与算不确定度，不作为丢目标的依据。
    远端超过 max_range_mm 的丢弃（分辨率不够，位置不可信）。
    """
    cfg = load_cfg() if cfg is None else cfg
    if frame_bgr is None or meta is None:
        return []
    H = meta["H"]
    ax, ay = (meta.get("optical_axis") or [0.0, 0.0])[:2]

    mask = _dark_mask(frame_bgr, cfg)
    gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
    floor_mean = float(np.mean(gray[mask == 0])) if np.any(mask == 0) else 200.0

    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for cnt in cnts:
        area = float(cv2.contourArea(cnt))
        if area < float(cfg["min_area_px"]) or area > float(cfg["max_area_px"]):
            continue
        x, y, w, h = cv2.boundingRect(cnt)
        if h <= 1:
            continue
        aspect = w / float(h)
        if aspect < float(cfg["min_aspect"]) or aspect > float(cfg["max_aspect"]):
            continue
        if _touches_border(cnt, mask.shape, int(cfg["border_margin_px"])):
            continue

        u, v, w_bottom = _bottom_anchor(cnt, mask.shape)
        try:
            bx, by = geo.px_to_board(H, u, v)       # 柱底接触点 -> 板系 mm
        except ZeroDivisionError:
            continue
        rng = math.hypot(bx - ax, by - ay)          # 到**光轴落点**的地面距离

        # 近端不过滤：地面盲区（垂足前 137 mm）本来就在画面下缘之外，检测不到；
        # 用"到光轴落点的距离"设下限会形成一个以光轴为心的环状空洞，
        # 把 137~436 mm 这段**可见**地面静默丢掉（2026-11-15 审查指出）。
        # 所以只保留远端上限，近端交给画面边界与几何闸门。
        if rng > float(cfg["max_range_mm"]):
            continue

        # 地面接触约束：柱底宽度应接近"50 mm 在该距离下应有的像素宽"
        mm_per_px = geo.local_mm_per_px(meta, u, v)
        want_w = float(cfg["diameter_mm"]) / max(mm_per_px, 1e-9)
        lo, hi = cfg["width_tol"]
        if want_w > 0 and not (lo * want_w <= w_bottom <= hi * want_w):
            continue

        # 对比度：柱面比地面暗多少（0~255）
        inner = np.zeros(mask.shape, np.uint8)
        cv2.drawContours(inner, [cnt], -1, 255, thickness=cv2.FILLED)
        obj_mean = float(np.mean(gray[inner > 0])) if np.any(inner > 0) else 0.0
        contrast = floor_mean - obj_mean

        out.append(Obstacle(cx_mm=bx, cy_mm=by, range_mm=rng, u=u, v=v,
                            w_px=float(w_bottom), h_px=float(h), area_px=area,
                            aspect=aspect, conf=_conf(area, aspect, contrast)))
    out.sort(key=lambda o: o.range_mm)
    return out


def annotate(img, obstacles, cfg=None, meta=None):
    out = img.copy()
    for i, o in enumerate(obstacles):
        cv2.circle(out, (int(o.u), int(o.v)), 5, (0, 0, 255), -1)
        cv2.putText(out, "#%d %.0fmm c=%.2f" % (i, o.range_mm, o.conf),
                    (int(o.u) + 8, int(o.v) - 6), cv2.FONT_HERSHEY_SIMPLEX,
                    0.5, (0, 0, 255), 1)
    cv2.putText(out, "obstacles=%d" % len(obstacles), (10, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    return out


def save_png(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        buf.tofile(str(path))
    return ok


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def _open(args):
    import camera
    spec, meta = camera.resolve(role=args.camera, device=args.device, index=args.index)
    cap = camera.open_cap(spec, meta.get("width", camera.WANT_W),
                          meta.get("height", camera.WANT_H),
                          meta.get("fps", camera.WANT_FPS),
                          probe=args.index is not None and not args.camera)
    return cap


def run_live(args, cfg, meta):
    cap = _open(args)
    print("live: q/ESC 退出，s 存一张标注图")
    try:
        while True:
            ok, frame = cap.read()
            if not ok:
                continue
            frame, _ = geo.maybe_undistort(frame, meta, geo.load_intrinsics())
            obs = detect_obstacles(frame, meta, cfg)
            for o in obs:
                print("obstacle: board=(%.1f,%.1f)mm range=%.1fmm conf=%.2f"
                      % (o.cx_mm, o.cy_mm, o.range_mm, o.conf))
            cv2.imshow("detect_obstacle", annotate(frame, obs, cfg, meta))
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
            if key == ord("s"):
                out = args.out or os.path.join(HERE, "out", "obstacle_live.png")
                if save_png(out, annotate(frame, obs, cfg, meta)):
                    print("saved %s" % out)
    finally:
        cap.release()
        cv2.destroyAllWindows()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", default=None)
    ap.add_argument("--camera", default="rear")
    ap.add_argument("--device", default=None)
    ap.add_argument("--index", type=int, default=None)
    ap.add_argument("--h", default=None,
                    help="rear 相机的**地面** H（必须显式给，例如 "
                         "config/homography_rear_floor.yaml；rear 要单独标一份）")
    ap.add_argument("--config", default=CONFIG_PATH)
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    cfg = load_cfg(args.config)
    if not args.h:
        raise SystemExit(
            "rear 检测器必须显式给 --h：这台相机的**地面**单应还没标过。\n"
            "  1) 用 calib_h.py 在 rear 机位标一份（建议存 config/homography_rear_floor.yaml）；\n"
            "  2) python3 detect_obstacle.py --image out/rear_000.png "
            "--h config/homography_rear_floor.yaml\n"
            "不带 --h 直接跑会静默用错几何（默认的 homography.yaml 是原机位的）。")
    if not os.path.exists(args.h):
        raise SystemExit("找不到地面 H：%s（rear 相机要单独标一份）" % args.h)
    meta = geo.load_homography(args.h)
    print("homography: %s" % args.h)
    print("  " + geo.describe(meta))

    if args.image:
        img = imread_any(args.image)
        if img is None:
            raise SystemExit("读不到图片: %s" % args.image)
        geo.require_resolution(meta, img.shape)
        img, _ = geo.maybe_undistort(img, meta, geo.load_intrinsics())
        obs = detect_obstacles(img, meta, cfg)
        for o in obs:
            print("obstacle: board=(%.1f,%.1f)mm range=%.1fmm px=(%.1f,%.1f) "
                  "w=%.0fpx h=%.0fpx aspect=%.2f conf=%.2f"
                  % (o.cx_mm, o.cy_mm, o.range_mm, o.u, o.v, o.w_px, o.h_px,
                     o.aspect, o.conf))
        if not obs:
            print("obstacle: 没检出（阈值/柱底宽度约束/远端上限都可能，见 config/obstacle.yaml）")
        out = args.out or os.path.join(HERE, "out", "obstacle.png")
        if save_png(out, annotate(img, obs, cfg, meta)):
            print("saved %s" % out)
        return 0

    if args.live:
        run_live(args, cfg, meta)
        return 0

    raise SystemExit("要么 --image，要么 --live")


if __name__ == "__main__":
    sys.exit(main())
