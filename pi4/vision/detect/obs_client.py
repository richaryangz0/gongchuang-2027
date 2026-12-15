#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""obs_client.py -- 视觉观测客户端（Python 视觉进程 -> C++ 规划进程）

角色：C++ 侧 listen 127.0.0.1:<port>，本脚本 connect 上去，按行发观测。

用法:
    # 1) 假数据自检链路（不需要相机/图片）
    python3 obs_client.py --demo --seconds 10
    python3 obs_client.py --demo --dry-run            # 只打印不发送

    # 2) 单张图片跑真检测器（验证"检测 -> 观测行"）
    python3 obs_client.py --image out/disk.png --source disk --h config/homography.yaml

    # 3) 相机实时（真正上场时的形态）：按角色选设备与端口
    python3 obs_client.py --camera top                       # 6000: disk/ring/block
    python3 obs_client.py --camera rear                      # 6001: qr
    python3 obs_client.py --index 1 --source all --h config/homography.yaml   # Windows 单相机调试

    # 4) 录像回放（离线调参/回归）
    python3 obs_client.py --video data/real/w1.avi --source ring --h config/homography.yaml

行格式（与 C++ include/motion/obs.h 逐字节一致）:
    disk     <t> <dx> <dy> <conf>
    block    <t> <color> <dx> <dy> <conf>
    ring     <t> <station> <idx> <dx> <dy> <conf>      station: c=粗加工 s=暂存
    landmark <t> <id> <dx> <dy> <conf>
    qr       <t> <text>
    lost     <t> <what>
    grasp    <t> <x_mm> <y_mm> <z_mm> <du_px> <dv_px> <conf>   # V2 抓取，相机系
    turntable <t> <0|1> <cw|ccw|na> <conf>                     # 转盘转/停 + 方向

纪律:
    * t = time.monotonic()（发送端单调时钟，C++ 用它和位姿对齐）
    * 坐标 = 激光点车体系 mm。板系 -> 车系走 config/extrinsics.yaml（phi/t/h）；
      **measured: false 时拒绝发车系坐标**，--allow-placeholder-extrinsic 只做链路调试。
      --phi/--tx/--ty 可临时覆盖（给了数就视为已实测）
    * 帧尺寸必须 = homography 的 resolution，否则立刻退出（不带病算 mm）
    * 环号按标称外径表（53/58/65/75/85/95 mm）定号；idx=0（对不上表）不发；
      --max-ring-idx 默认 6（协议 2026-11-05 起放宽到 1..6，见 tests/fixtures/obs_lines.txt）
    * 只发观测，不发位姿、不发控制量
    * 断线 1 s 重连；对端没起来也不崩
"""
import argparse
import math
import os
import socket
import sys
import time

import cv2

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import camera  # noqa: E402

# 六色编号（与任务码一致）
COLOR_NAMES = {1: "red", 2: "yellow", 3: "blue", 4: "green", 5: "black", 6: "lblue"}

# 角色默认检测器（2026-11-13 用户确认的分工；--source 显式给值时以命令行为准）
#    top   6000：转盘/盘心、物料、圆环、抓取校验
#    rear  6001：二维码；障碍物扫描与起点判定随后接入（见 records/pi5-dual-camera-*.md）
ROLE_SOURCES = {
    "top": ("disk", "ring", "block", "turntable", "grasp_ok"),
    "rear": ("qr",),
}


# ---------------------------------------------------------------- 行格式


def fmt_disk(t, dx, dy, conf):
    return "disk %.3f %.2f %.2f %.3f" % (t, dx, dy, conf)


def fmt_block(t, color, dx, dy, conf):
    return "block %.3f %d %.2f %.2f %.3f" % (t, color, dx, dy, conf)


def fmt_ring(t, station, idx, dx, dy, conf):
    st = "s" if str(station).lower() in ("s", "1") else "c"
    return "ring %.3f %s %d %.2f %.2f %.3f" % (t, st, idx, dx, dy, conf)


def fmt_landmark(t, lid, dx, dy, conf):
    return "landmark %.3f %d %.2f %.2f %.3f" % (t, lid, dx, dy, conf)


def fmt_qr(t, text):
    return "qr %.3f %s" % (t, text)


def fmt_lost(t, what):
    return "lost %.3f %s" % (t, what)


def fmt_grasp(t, x_mm, y_mm, z_mm, du_px, dv_px, conf):
    """V2 抓取行：相机系 XYZ + 像素伺服误差；与 C++ obs.h 逐字节一致。"""
    return "grasp %.3f %.2f %.2f %.2f %.2f %.2f %.3f" % (
        t, x_mm, y_mm, z_mm, du_px, dv_px, conf)


def fmt_turntable(t, rot, direction, conf):
    """转盘观测行：rot 0=静止 1=转动，dir cw/ccw/na，conf 0..1。

    语义（见 docs/接口契约.md）：
        * na **只**表示"从未判出过方向"；静止时保留最近方向
        * rot=1 时必须有方向，不许 na
    与 C++ obs.h 的 formatTurntableLine 逐字节一致；非法组合直接抛 ValueError，
    让造坏数据的代码当场炸，而不是把坏行发进控制环。
    """
    t = float(t)
    if not math.isfinite(t) or t < 0.0:
        raise ValueError("t 必须是非负有限数")
    r = int(rot)
    if r not in (0, 1):
        raise ValueError("rot 只能是 0 或 1")
    d = str(direction).lower()
    if d not in ("cw", "ccw", "na"):
        raise ValueError("direction 只能是 cw/ccw/na")
    if r == 1 and d == "na":
        raise ValueError("rot=1 时必须给出方向，不能 na")
    c = float(conf)
    if not math.isfinite(c) or not (0.0 <= c <= 1.0):
        raise ValueError("conf 必须在 [0,1]")
    return "turntable %.3f %d %s %.3f" % (t, r, d, c)


def fmt_grasp_ok(t, ok, conf):
    """抓取校验行：ok 1=抓到 0=没抓到，conf 0..1（Issue #62）。

    语义（见 docs/接口契约.md）：
        * **流式发送**：校验窗口内每帧一条；单帧不可信，决策层要连续
          verify_frames 帧一致才采信
        * conf=0 等价于"本帧不产出行"（调用方已按 conf>0 过滤，与 turntable 一致）
        * 只在 Python 侧实现（决策层消费）；C++ obs_node 不解析本行，
          故不进跨语言 fixture

    非法组合直接抛 ValueError，别把坏行发进控制环。
    """
    t = float(t)
    if not math.isfinite(t) or t < 0.0:
        raise ValueError("t 必须是非负有限数")
    if ok not in (0, 1, True, False):
        raise ValueError("ok 只能是 0 或 1")
    c = float(conf)
    if not math.isfinite(c) or not (0.0 <= c <= 1.0):
        raise ValueError("conf 必须在 [0,1]")
    return "grasp_ok %.3f %d %.3f" % (t, int(bool(ok)), c)


# ---------------------------------------------------------------- 连接


def connect(host, port, timeout=1.0):
    s = socket.create_connection((host, port), timeout=timeout)
    s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return s


class Sender:
    """带自动重连的行发送器；dry_run 只打印。"""

    def __init__(self, host, port, dry_run=False, verbose=True):
        self.host, self.port = host, port
        self.dry_run = dry_run
        self.sock = None
        self.sent = 0
        self.verbose = verbose
        self.last_conn_try = 0.0

    def _try_connect(self):
        now = time.monotonic()
        if now - self.last_conn_try < 1.0:      # 1 s 重连间隔
            return False
        self.last_conn_try = now
        try:
            self.sock = connect(self.host, self.port)
            if self.verbose:
                print("connected %s:%d" % (self.host, self.port), file=sys.stderr)
            return True
        except OSError as e:
            if self.verbose:
                print("connect 失败(%s)，1 s 后重试" % e, file=sys.stderr)
            self.sock = None
            return False

    def send(self, line):
        if self.dry_run:
            print(line)
            self.sent += 1
            return True
        if self.sock is None and not self._try_connect():
            return False
        try:
            self.sock.sendall((line + "\n").encode("utf-8"))
            self.sent += 1
            return True
        except OSError as e:
            if self.verbose:
                print("send 失败(%s)，重连" % e, file=sys.stderr)
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            return False

    def close(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None


# ---------------------------------------------------------------- 假数据


def demo_lines(t0):
    """按时间生成一串假观测：盘心圆周运动 + 三色物块 + 两工位圆环 + 偶发 lost/坏行。"""
    out = []
    n = int((time.monotonic() - t0) * 1000)
    t = time.monotonic()

    ang = (t - t0) * math.pi
    out.append(fmt_disk(t, 120.0 * math.cos(ang), 120.0 * math.sin(ang), 0.95))

    if n % 300 < 33:
        c = (n // 300) % 6 + 1
        out.append(fmt_block(t, c, 210.0 - 5.0 * (n % 7), -15.5, 0.88))
    if n % 500 < 33:
        st = "s" if (n // 500) % 2 else "c"
        out.append(fmt_ring(t, st, (n // 500) % 3 + 1, 100.0, 20.0, 0.80))
    if n % 700 < 33:
        out.append(fmt_landmark(t, 3, 0.0, 0.0, 0.99))
    if n % 400 < 33:
        out.append(fmt_turntable(t, 1, "cw" if (n // 400) % 2 else "ccw", 0.85))
    # 抓取校验：每 400 帧给一段"抓到"、下一段给"没抓到"（链路自检用，非真实检测）
    if n % 800 < 200:
        out.append(fmt_grasp_ok(t, 1, 0.90))
    elif n % 800 < 233:
        out.append(fmt_grasp_ok(t, 0, 0.75))
    if 2000 <= n < 2100:
        out.append(fmt_qr(t, "452+321+254+312"))
    if n % 1000 < 33:
        out.append(fmt_lost(t, "ring"))
    if 3000 <= n < 3033:
        out.append("disk 1.0 2.0")
    return out


# ---------------------------------------------------------------- 真检测器


def _to_car(meta, geo_mod, bx, by, phi, tx, ty):
    """板系 -> 激光点车系（2D 刚体）。装车前 φ/t=0 只是占位。"""
    x, y = geo_mod.board_to_car((bx, by), phi, (tx, ty))
    return x, y


def open_source(args):
    """返回 (next_frame, close_fn, source_name)。next_frame() -> (ok, frame)"""
    if args.video:
        cap = cv2.VideoCapture(args.video)
        if not cap.isOpened():
            raise SystemExit("打不开录像: %s" % args.video)
        return (lambda: cap.read()), cap.release, "video:%s" % args.video

    if args.image:
        img = cv2.imdecode(np_fromfile(args.image), cv2.IMREAD_COLOR)
        if img is None:
            raise SystemExit("读不到图片: %s" % args.image)
        state = {"done": False}

        def one():
            if state["done"]:
                return False, None
            state["done"] = True
            return True, img
        return one, (lambda: None), "image:%s" % args.image

    # 相机：统一走 camera.py（Pi 上按角色→by-id，Windows 上按编号）
    spec = getattr(args, "_cam_spec", None)
    meta = getattr(args, "_cam_meta", None) or {}
    if spec is None:
        spec, meta = camera.resolve(role=args.camera, device=args.device, index=args.index)
        args._cam_spec, args._cam_meta = spec, meta
    cap = camera.open_cap(spec,
                          meta.get("width", camera.WANT_W),
                          meta.get("height", camera.WANT_H),
                          meta.get("fps", camera.WANT_FPS),
                          # 只在"没指定角色/设备、纯靠编号"时保留 Windows 自动试探
                          probe=not args.camera and not args.device)
    print("camera: %s  <- %r" % (camera.describe(cap), spec), file=sys.stderr)
    return (lambda: cap.read()), cap.release, "camera:%s" % (spec,)


def np_fromfile(path):
    import numpy as np
    return np.fromfile(path, dtype=np.uint8)


def live_loop(args, sender):
    import geo
    import detect_disk
    import detect_ring
    import detect_block
    import detect_qr
    import detect_turntable
    import grasp_geom
    import verify_grasp

    meta = geo.load_homography(args.h)
    print("homography: %s" % args.h, file=sys.stderr)
    print("  " + geo.describe(meta), file=sys.stderr)

    # 内参：H 若在去畸变图上标的，这里必须先做同样的去畸变，否则 mm 整体偏且不报错
    intr = geo.load_intrinsics()
    args._grasp_K = intr["K"] if intr else None
    print("  " + geo.check_intrinsics(meta, intr)[1], file=sys.stderr)

    # ---- 外参闸门：板系 -> 激光点车系（2026-11-05）----
    # 没有它，发出去的是"板系"却顶着"车系"的名字，下游看不出来。
    ext = None
    if args.extrinsics and os.path.exists(args.extrinsics):
        ext = geo.load_extrinsics(args.extrinsics)
    elif args.extrinsics:
        print("WARN: 外参文件不存在 %s" % args.extrinsics, file=sys.stderr)
    if any(v is not None for v in (args.phi, args.tx, args.ty)):
        ext = dict(ext or {"h_mm": None, "h_calib_mm": None, "path": "命令行"},
                   phi_rad=0.0 if args.phi is None else args.phi,
                   tx_mm=0.0 if args.tx is None else args.tx,
                   ty_mm=0.0 if args.ty is None else args.ty,
                   measured=True)
    allow_ph = args.allow_placeholder_extrinsic or args.dry_run
    ok, msg = geo.require_extrinsics(ext, allow_placeholder=allow_ph)
    print("外参: " + msg + ("  [dry-run]" if args.dry_run else ""), file=sys.stderr)
    if not ok:
        raise SystemExit("[外参闸门] " + msg)
    phi = ext.get("phi_rad", 0.0) if ext else 0.0
    tx = ext.get("tx_mm", 0.0) if ext else 0.0
    ty = ext.get("ty_mm", 0.0) if ext else 0.0

    # 检测器：显式 --source 优先；否则按角色默认（top=disk/ring/block，rear=qr）
    role_sources = getattr(args, "_role_sources", None)
    if role_sources:
        sources = tuple(role_sources)
    else:
        sources = {"all": ("disk", "ring", "block", "qr")}.get(args.source, (args.source,))
    next_frame, close_fn, name = open_source(args)
    print("source: %s   role: %s   detectors: %s  hz<=%.0f"
          % (name, args.camera or "-", ",".join(sources), args.hz), file=sys.stderr)

    if "grasp" in sources:
        if args._grasp_K is None:
            raise SystemExit("--source grasp 需要内参 config/camera_intrinsics.yaml（V2 用 f/cx/cy）")
        K = args._grasp_K
        args._grasp_fx = float(K[0, 0])
        args._grasp_cx = float(K[0, 2])
        args._grasp_cy = float(K[1, 2])
        if abs(float(K[0, 0]) - float(K[1, 1])) > 1e-3:
            print("WARN: fx != fy (%.3f vs %.3f)，grasp_geom 目前按 fx 计算"
                  % (float(K[0, 0]), float(K[1, 1])), file=sys.stderr)
        print("grasp: f=%.2f cx=%.2f cy=%.2f b=(%.1f,%.1f)mm D=%.1fmm"
              % (args._grasp_fx, args._grasp_cx, args._grasp_cy,
                 args.grasp_bx, args.grasp_by, args.grasp_face_mm), file=sys.stderr)

    # 单张图只有一帧，没有"多帧投票"可言：直接采用
    voter = detect_qr.QrVoter(1, 1) if args.image else detect_qr.QrVoter(args.qr_n, args.qr_k)
    qr_every = 1 if args.image else max(args.qr_every, 1)
    # 转盘转/停 + 方向：跨帧状态机，静止时保留最近方向（见 detect_turntable.py）
    tracker = detect_turntable.TurntableTracker(
        dir_sign=args.turntable_dir_sign, free_sign=args.turntable_free_sign)
    # 抓取校验：抬升窗口内物块像素面积一致性（见 verify_grasp.py，Issue #62）
    # 五个门限全部走 CLI：真机回填（阈值/遮挡量）只改参数，不用改代码
    verifier = verify_grasp.VerifyGraspTracker(
        base_frames=args.verify_base_frames, shrink_ratio=args.verify_shrink,
        track_px=args.verify_track_px, miss_tol=args.verify_miss_tol,
        recent_frames=args.verify_recent_frames,
        occlusion_tol=args.verify_occlusion_tol)
    last_seen = {k: 0.0 for k in ("disk", "block", "ring", "qr", "grasp", "turntable")}
    lost_emitted = {k: 0.0 for k in last_seen}
    t0 = time.monotonic()
    frames = 0
    sampled_frames = 0
    period = 1.0 / max(args.hz, 1.0)
    next_t = t0

    try:
        while True:
            ok, frame = next_frame()
            if not ok:
                break
            frames += 1
            now = time.monotonic()
            if args.seconds > 0 and now - t0 >= args.seconds:
                break
            if frame is None:
                continue

            # 帧尺寸守卫：只在第一帧做一次（相机协商成别的分辨率 = mm 全错且不报错）
            if not args._res_checked:
                print("[分辨率] " + geo.require_resolution(meta, frame.shape), file=sys.stderr)
                args._res_checked = True
            frame, _ = geo.maybe_undistort(frame, meta, intr)

            # 相机/录像按 hz 采样；单张图只跑一次
            if args.image or now >= next_t:
                # 60 fps 限到 30 Hz 时可能只放行奇数帧，按原始帧号每 10 帧抽一次会全部漏掉。
                sampled_frames += 1
                next_t = max(next_t + period, now)
                t = time.monotonic()

                disk_now = None
                blocks_now = None

                if "disk" in sources or "turntable" in sources:
                    disk_now = detect_disk.detect_disk(frame, meta, polarity=args.disk_polarity)

                if "disk" in sources and disk_now is not None and disk_now.conf >= args.conf_min:
                    x, y = _to_car(meta, geo, disk_now.cx_mm, disk_now.cy_mm, phi, tx, ty)
                    sender.send(fmt_disk(t, x, y, disk_now.conf))
                    last_seen["disk"] = t

                if any(k in sources for k in ("block", "grasp", "turntable", "grasp_ok")):
                    blocks_now = [b for b in detect_block.detect_blocks(frame, meta)
                                  if b.conf >= args.conf_min]

                if "block" in sources:
                    for b in (blocks_now or []):
                        x, y = _to_car(meta, geo, b.cx_mm, b.cy_mm, phi, tx, ty)
                        sender.send(fmt_block(t, b.cid, x, y, b.conf))
                        last_seen["block"] = t

                if "grasp" in sources:
                    for b in (blocks_now or []):
                        g = grasp_geom.grasp_from_block(
                            b, args._grasp_fx, args._grasp_cx, args._grasp_cy,
                            face_diameter_mm=args.grasp_face_mm,
                            bx_mm=args.grasp_bx, by_mm=args.grasp_by)
                        sender.send(fmt_grasp(t, g.x_mm, g.y_mm, g.z_mm,
                                              g.du_px, g.dv_px, b.conf))
                        last_seen["grasp"] = t

                if "turntable" in sources:
                    # 视场通常只覆盖近点一块；多块时取置信度最高的那块
                    blk = max(blocks_now, key=lambda b: b.conf) if blocks_now else None
                    if blk is None:
                        tracker.lost(t)
                    else:
                        if disk_now is not None and disk_now.conf >= args.conf_min:
                            # A 路径：块心相对盘心（块与盘心一起动，免疫车体平移）
                            rot, tdir, tconf = tracker.update(
                                t, disk_now.u, disk_now.v, blk.u, blk.v, color=blk.cid)
                        else:
                            # B 路径（降级）：盘心不可用，只用块心横向移动判向。
                            # 前提是判向期间车停稳——阶段一本来就在近点等待。
                            rot, tdir, tconf = tracker.update_no_center(
                                t, blk.u, blk.v, color=blk.cid)
                        if tconf > 0.0:
                            sender.send(fmt_turntable(t, rot, tdir, tconf))
                            last_seen["turntable"] = t

                if "grasp_ok" in sources:
                    # 抓取校验：抬升窗口内物块像素面积一致性（Issue #62）。
                    # 跟踪中的每一帧都产出行、不做迟滞（"连续帧"判断留给决策层）；
                    # 半径取近 recent_frames 帧中位数压噪声，连续丢帧 <= miss_tol 时不产出行。
                    # 不进 last_seen：这是"校验结论"不是被跟踪的对象，不发 lost。
                    res_w = meta["resolution"][0] if meta.get("resolution") else 1280
                    res_h = meta["resolution"][1] if meta.get("resolution") else 720
                    gok, gconf = verifier.update(
                        t, blocks_now or [], focus=(res_w / 2.0, res_h / 2.0))
                    if gconf > 0.0:
                        sender.send(fmt_grasp_ok(t, gok, gconf))

                if "ring" in sources:
                    # 环号按标称外径表定号（漏检不串号）；idx=0 = 对不上表 -> 不发
                    for r in detect_ring.detect_rings(frame, meta,
                                                      diameters_mm=args._ring_diam,
                                                      diameter_tol_mm=args.diameters_tol):
                        if r.conf < args.conf_min:
                            continue
                        if r.idx == 0:
                            if not args._ring_warned:
                                args._ring_warned = True
                                print("WARN: 检出环半径对不上标称外径表 %s mm，已丢弃"
                                      "（查 H 尺度 / 相机高度 / 打印尺寸）"
                                      % (args.ring_diameters,), file=sys.stderr)
                            continue
                        if r.idx > args.max_ring_idx:
                            if not args._ring_warned2:
                                args._ring_warned2 = True
                                print("WARN: 环号 %d > --max-ring-idx %d，已丢弃"
                                      % (r.idx, args.max_ring_idx), file=sys.stderr)
                            continue
                        x, y = _to_car(meta, geo, r.cx_mm, r.cy_mm, phi, tx, ty)
                        sender.send(fmt_ring(t, args.station, r.idx, x, y, r.conf))
                        last_seen["ring"] = t

                if "qr" in sources and sampled_frames % qr_every == 0:
                    q = detect_qr.detect_qr(frame, meta)
                    stable = voter.push(q.text if q else "")
                    if stable:
                        sender.send(fmt_qr(t, stable))
                        last_seen["qr"] = t
                        if stable != getattr(args, "_qr_last", None):
                            args._qr_last = stable
                            # 只报原文；任务码解析属决策层（pi4/decision/task_code.py）
                            print("qr: %s" % stable, file=sys.stderr)

                # 心跳：某类超过 lost-timeout 没新观测 -> 发一条 lost
                for k, seen in last_seen.items():
                    if k not in sources:
                        continue
                    if seen == 0.0 and now - t0 < args.lost_timeout:
                        continue
                    if now - max(seen, t0) >= args.lost_timeout and \
                       now - lost_emitted[k] >= args.lost_timeout:
                        lost_emitted[k] = now
                        sender.send(fmt_lost(t, k))

            if args.image:
                break
            time.sleep(0.002)
    finally:
        close_fn()
        sender.close()

    print("done: frames=%d 发出 %d 行" % (frames, sender.sent), file=sys.stderr)
    return 0


# ---------------------------------------------------------------- 主入口


def build_parser():
    """命令行定义（单独成函数，测试可直接验证默认值/开关，不改协议）。"""
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=None,
                    help="观测端口；不给则取 config/cameras.yaml 里该角色的 port，再缺省 6000")
    ap.add_argument("--camera", default=None,
                    help="相机角色（config/cameras.yaml 里的 top/rear）；给了就按角色选设备+端口+检测器")
    ap.add_argument("--device", default=None,
                    help="直接指定设备路径（/dev/v4l/by-id/...），优先于 --camera")
    ap.add_argument("--seconds", type=float, default=10.0, help="0=不限")
    ap.add_argument("--hz", type=float, default=30.0, help="检测频率上限")
    ap.add_argument("--dry-run", action="store_true", help="只打印，不连服务器")

    ap.add_argument("--demo", action="store_true", help="发假数据（自检链路）")

    ap.add_argument("--source", default=None,
                    choices=["disk", "ring", "block", "qr", "grasp", "turntable",
                             "grasp_ok", "all"],
                    help="跑哪个检测器；不给则用角色的默认组合"
                         "（top: disk/ring/block/turntable/grasp_ok，rear: qr）")
    ap.add_argument("--image", default=None, help="单张图片（跑一次就退出）")
    ap.add_argument("--video", default=None, help="录像文件")
    ap.add_argument("--index", type=int, default=1, help="相机索引（Windows 本机常为 1）")
    ap.add_argument("--h", default=os.path.join(HERE, "config", "homography.yaml"))
    ap.add_argument("--extrinsics", default=os.path.join(HERE, "config", "extrinsics.yaml"),
                    help="板系->激光点车系外参（phi/t/h）；缺文件或无实测则拒绝发车系")

    # 临时覆盖外参：给了数就视为已实测。平时请改 config/extrinsics.yaml（有注释和实测步骤）
    ap.add_argument("--phi", type=float, default=None, help="覆盖 phi (rad)")
    ap.add_argument("--tx", type=float, default=None, help="覆盖 tx (mm)")
    ap.add_argument("--ty", type=float, default=None, help="覆盖 ty (mm)")
    ap.add_argument("--allow-placeholder-extrinsic", action="store_true",
                    help="外参未实测也照发（板系冒充车系，只允许链路调试）")

    ap.add_argument("--station", default="c", help="ring 的工位：c=粗加工 s=暂存")
    ap.add_argument("--conf-min", type=float, default=0.35, help="低于该置信度不发")
    ap.add_argument("--grasp-bx", type=float, default=0.0,
                    help="V2 grasp：夹爪相对相机横向偏移 bx mm（默认 0 只是占位）")
    ap.add_argument("--grasp-by", type=float, default=0.0,
                    help="V2 grasp：夹爪相对相机纵向偏移 by mm")
    ap.add_argument("--grasp-face-mm", type=float, default=30.0,
                    help="V2 grasp：物块顶面真实直径 mm（初赛 Φ30）")
    ap.add_argument("--lost-timeout", type=float, default=1.0, help="多久没观测就发 lost")
    ap.add_argument("--qr-every", type=int, default=10, help="每 N 个通过 --hz 限频的有效帧解一次 QR")
    ap.add_argument("--qr-n", type=int, default=5)
    ap.add_argument("--qr-k", type=int, default=3)
    ap.add_argument("--disk-polarity", default="dark", choices=["dark", "bright"])
    ap.add_argument("--turntable-dir-sign", type=int, default=1, choices=[1, -1],
                    help="转盘方向符号：+1=屏幕顺时针即 cw（俯视相机）；"
                         "相机装反/画面镜像时改 -1（不改协议）")
    ap.add_argument("--turntable-free-sign", type=int, default=1, choices=[1, -1],
                    help="盘心不可用时的降级方向符号：+1=块心向 +u 移动即 cw；"
                         "按实车标定（前提：判向期间车停稳）")
    ap.add_argument("--verify-base-frames", type=int, default=5,
                    help="grasp_ok：建立面积基线的帧数（默认 5，约 0.17s）")
    ap.add_argument("--verify-shrink", type=float, default=0.6,
                    help="grasp_ok：当前/基线 半径比低于它就判没抓到（默认 0.6，待实测）")
    ap.add_argument("--verify-track-px", type=float, default=40.0,
                    help="grasp_ok：同一物块两帧间允许的位置跳变像素（超了算换块）")
    ap.add_argument("--verify-miss-tol", type=int, default=2,
                    help="grasp_ok：连续丢帧容限，容限内不产出行（防单帧漏检翻结论）")
    ap.add_argument("--verify-recent-frames", type=int, default=3,
                    help="grasp_ok：当前半径取多少帧中位数（压单帧噪声，默认 3）")
    ap.add_argument("--verify-occlusion-tol", type=float, default=0.0,
                    help="grasp_ok：夹爪遮挡容差，半径比落在 [shrink, tol) 仍判抓到但 conf 只给 0.5~1.0；"
                         "0=关闭（装车后按实测遮挡量回填）")
    ap.add_argument("--ring-diameters", default="53,58,65,75,85,95",
                    help="标称环外径 mm（逗号分隔，序=环号 1..N）；off=按检出顺序排名")
    ap.add_argument("--diameters-tol", type=float, default=2.5,
                    help="检出半径与标称值的最大允许偏差 mm")
    ap.add_argument("--max-ring-idx", type=int, default=6,
                    help="协议允许的最大环号（2026-11-05 起 1..6，见 tests/fixtures/obs_lines.txt）")
    return ap


def main():
    args = build_parser().parse_args()
    args._ring_warned = False
    args._ring_warned2 = False
    args._res_checked = False
    args._ring_diam = None
    if args.ring_diameters and args.ring_diameters.lower() not in ("off", "none", ""):
        args._ring_diam = tuple(float(x) for x in args.ring_diameters.replace(" ", "").split(",")
                                if x)

    # 角色 -> 设备 + 端口 + 默认检测器（2026-11-13 双相机；端口即角色）
    args._cam_spec, args._cam_meta = None, {}
    args._role_sources = None
    conf = camera.load_cameras()
    if args.camera or args.device:
        spec, meta = camera.resolve(role=args.camera, device=args.device, index=None, conf=conf)
        args._cam_spec, args._cam_meta = spec, meta
        if args.port is None:
            args.port = meta.get("port")
        if args.source is None and args.camera in ROLE_SOURCES:
            args._role_sources = ROLE_SOURCES[args.camera]
    if args.port is None:
        args.port = 6000
    if args.source is None and args._role_sources is None:
        args.source = "disk"        # 老行为：单相机调试默认只看盘心

    if args.demo:
        sender = Sender(args.host, args.port, args.dry_run)
        print("obs_client: demo %s:%d  %.1f s  %.0f Hz  dry_run=%s"
              % (args.host, args.port, args.seconds, args.hz, args.dry_run), file=sys.stderr)
        t0 = time.monotonic()
        period = 1.0 / max(args.hz, 1.0)
        next_t = t0
        while True:
            now = time.monotonic()
            if args.seconds > 0 and now - t0 >= args.seconds:
                break
            if now < next_t:
                time.sleep(min(next_t - now, 0.005))
                continue
            next_t += period
            for line in demo_lines(t0):
                sender.send(line)
        sender.close()
        print("done: 发出 %d 行" % sender.sent, file=sys.stderr)
        return 0

    sender = Sender(args.host, args.port, args.dry_run)
    return live_loop(args, sender)


if __name__ == "__main__":
    sys.exit(main())
