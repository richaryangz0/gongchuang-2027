#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""camera.py -- 统一取图入口（Pi 5 双相机 / Windows 调试 + 相机自检）

为什么要有这个模块（2026-11-13 平台由 Pi 4B 升级为 Pi 5，车上两台相机）：
  * Linux 下每台 UVC 相机通常占 1~2 个 /dev/videoN，插拔/枚举顺序一变编号就跳；
  * 两台相机（top 升降下视 / rear 车后转盘），**开错一台不会报错**——只会把另一路
    画面当本路用，解出来的毫米全错且看不出来；
  * 所以车上按 /dev/v4l/by-id/... 固定路径选设备（config/cameras.yaml 配一次），
    --index 只留给 Windows 调试；Linux 上给编号会打印警告。

纪律：
  * 只在这里改"怎么开相机"，各检测脚本不要再各写一套（之前有 8 份副本）；
  * 开流时一并请求 MJPG + 分辨率 + 帧率（Windows/DSHOW 上 open 后再 set 不生效；
    YUV 720p 在 USB2 上必然掉帧，见视觉技术路线 §4）；
  * 协商到的分辨率与标定分辨率不一致时**明确警告**：H 是按标定分辨率算的；
  * 打不开直接抛 SystemExit，并给出可执行的下一步（--list / ls by-id）。

用法：
    python3 camera.py --list                    # 列设备 + 配置里的角色
    python3 camera.py --check --camera rear     # 自检能否按配置打开（退出码 0/1）
    python3 camera.py --camera top --seconds 5 --snap out/top.png
    python3 camera.py --index 1 --seconds 5     # Windows 本机调试
    python3 camera.py --device /dev/v4l/by-id/usb-xxx-video-index0 --seconds 2
"""
import argparse
import glob
import os
import sys
import time
from pathlib import Path

import cv2

import geo

HERE = os.path.dirname(os.path.abspath(__file__))
CONFIG_PATH = os.path.join(HERE, "config", "cameras.yaml")

WANT_W, WANT_H, WANT_FPS = 1280, 720, 30.0
FOURCC = "MJPG"


# ---------------------------------------------------------------- 平台 / 后端


def platform_name():
    return "windows" if os.name == "nt" else "linux"


def default_backend():
    """本平台首选后端：Windows=DShow（MSMF 慢且 open 后 set 无效），Linux=V4L2。"""
    return cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_V4L2


def backend_candidates():
    """首选后端 → CAP_ANY 兜底（老 OpenCV / 特殊驱动）。"""
    first = default_backend()
    return (first,) if first == cv2.CAP_ANY else (first, cv2.CAP_ANY)


# ---------------------------------------------------------------- 设备解析


def parse_device(text):
    """"0" -> 0（编号）；"/dev/v4l/by-id/..." -> 原样字符串；空 -> None。"""
    s = ("" if text is None else str(text)).strip()
    if not s:
        return None
    return int(s) if s.isdigit() else s


def is_device_path(spec):
    if not isinstance(spec, str):
        return False
    s = spec.strip()
    return bool(s) and not s.isdigit() and ("/" in s or "\\" in s)


def load_cameras(path=None):
    """读 config/cameras.yaml：role -> {device,index_win,port,width,height,fps,...}。

    文件不存在返回 {}（Windows 上用 --index 时不强制要有它）。
    """
    path = CONFIG_PATH if path is None else path
    if not path or not os.path.exists(path):
        return {}
    raw = geo.read_config(path)
    conf = {}
    for role, fields in raw.items():
        if not isinstance(fields, dict):
            continue          # 顶层标量不是角色
        item = dict(fields)
        if isinstance(item.get("port"), str) and item["port"].isdigit():
            item["port"] = int(item["port"])
        conf[str(role)] = item
    return conf


def _role_spec(role, item, verbose=True):
    """按角色取设备：Linux 用 device（不存在就硬停），Windows 优先 index_win。"""
    dev = item.get("device")
    idx = item.get("index_win") if platform_name() == "windows" else item.get("index")

    if platform_name() == "windows":
        if idx is not None:
            return int(idx)
        if dev:
            return str(dev)
    else:
        if dev:
            if not os.path.exists(str(dev)):
                raise SystemExit(
                    "[相机] 角色 %r 的设备不存在：%s\n"
                    "  查一下： ls -l /dev/v4l/by-id/   （或 python3 camera.py --list）\n"
                    "  再改 %s 里的 device。" % (role, dev, CONFIG_PATH))
            return str(dev)
        if idx is not None:
            if verbose:
                print("[相机] 警告：角色 %r 只配了编号 %s。Linux 上编号不保证指向同一台"
                      "相机（插拔/枚举会跳），正式跑请配 device=/dev/v4l/by-id/..."
                      % (role, idx), file=sys.stderr)
            return int(idx)
    raise SystemExit("[相机] 角色 %r 既没有可用的 device 也没有 index（%s）。"
                     % (role, CONFIG_PATH))


def resolve(role=None, device=None, index=None, conf=None, verbose=True):
    """把 --device / --camera / --index 解析成 (spec, meta)。优先级：device > role > index。

    meta 带该角色的端口和安装参数（port/height_mm/tilt_deg/...），供上层使用。
    """
    conf = load_cameras() if conf is None else conf

    if device:
        spec = parse_device(device)
        if is_device_path(spec) and platform_name() != "windows" and not os.path.exists(str(spec)):
            raise SystemExit("[相机] --device 指向的设备不存在：%s\n"
                             "  ls -l /dev/v4l/by-id/  看实际名字" % (spec,))
        return spec, {"from": "device"}

    if role:
        item = conf.get(role)
        if not item:
            raise SystemExit(
                "[相机] 配置里没有角色 %r。现有角色：%s\n"
                "  改 %s，或先用 python3 camera.py --list 看设备。"
                % (role, ", ".join(sorted(conf)) or "（空）", CONFIG_PATH))
        meta = dict(item)
        meta["role"] = role
        return _role_spec(role, item, verbose=verbose), meta

    if index is None:
        raise SystemExit("[相机] 没给 --camera / --device / --index 之一")
    if platform_name() != "windows" and verbose:
        print("[相机] 警告：Linux 上用编号 %d 不保证指向同一台相机（插拔/枚举会跳）。"
              "正式跑请用 --camera <角色> 或 /dev/v4l/by-id/..." % index, file=sys.stderr)
    return int(index), {"from": "index"}


# ---------------------------------------------------------------- 打开 / 读帧


def _open_once(spec, width, height, fps):
    """单次尝试：先带参数打开，老 OpenCV 没有 params 形参时退回 set()。"""
    fourcc = cv2.VideoWriter_fourcc(*FOURCC)
    # 注意：params 列表里 FPS 给整数（OpenCV 5.x 对浮点会直接 Bad argument；
    # 4.5.x 也一直是按 int 用的），宽度高度同理。
    fps_val = int(fps) if float(fps).is_integer() else fps
    params = [cv2.CAP_PROP_FOURCC, fourcc,
              cv2.CAP_PROP_FRAME_WIDTH, int(width),
              cv2.CAP_PROP_FRAME_HEIGHT, int(height),
              cv2.CAP_PROP_FPS, fps_val]
    for be in backend_candidates():
        cap = None
        try:
            cap = cv2.VideoCapture(spec, be, params)
        except (TypeError, cv2.error):    # 老 OpenCV 没有 params 形参 / 参数类型不认
            cap = cv2.VideoCapture(spec, be)
            cap.set(cv2.CAP_PROP_FOURCC, fourcc)
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
            cap.set(cv2.CAP_PROP_FPS, fps)
        if cap is not None and cap.isOpened():
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)   # 只留最新帧，防延迟堆积
            aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            if (aw, ah) != (int(width), int(height)):
                print("[相机] 警告：没拿到 %dx%d（实际 %dx%d）。H/内参按标定分辨率算，"
                      "分辨率不一致时毫米会整体错。" % (width, height, aw, ah),
                      file=sys.stderr)
            return cap
        if cap is not None:
            cap.release()
    return None


def _candidates(spec, probe):
    """probe=True 且是编号时，按 0~3 再试——**只在 Windows 调试时允许**。

    Linux 上绝不猜：静默换编号 = 静默换相机，比打不开危险得多。
    """
    if probe and isinstance(spec, int) and platform_name() == "windows":
        return [spec] + [i for i in range(4) if i != spec]
    return [spec]


def try_open(spec, width=WANT_W, height=WANT_H, fps=WANT_FPS, probe=False):
    """打不开返回 None（cam_probe 这类要枚举多个设备的工具用它）。"""
    for cand in _candidates(spec, probe):
        cap = _open_once(cand, width, height, fps)
        if cap is not None:
            if cand != spec:
                print("[相机] 指定的 %r 打不开，退到了 %r（仅 Windows 调试允许）"
                      % (spec, cand), file=sys.stderr)
            return cap
    return None


def open_failed_message(spec, width=WANT_W, height=WANT_H):
    lines = ["[相机] 打不开 %r（请求 %dx%d %s@%.0f）" % (spec, width, height, FOURCC, WANT_FPS)]
    if platform_name() == "windows":
        lines.append("  换个 --index 试试；python3 camera.py --list 看配置里的 index_win")
    else:
        lines.append("  python3 camera.py --list          # 看 /dev/video* 和 /dev/v4l/by-id/")
        lines.append("  v4l2-ctl --list-devices           # 看设备能力")
        lines.append("  lsusb / dmesg | tail              # 看 uvcvideo 有没有枚举出来")
        lines.append("  相机是不是还被别的进程占着？")
    return "\n".join(lines)


def open_cap(spec, width=WANT_W, height=WANT_H, fps=WANT_FPS, probe=False):
    """打开相机并返回 VideoCapture；打不开直接 SystemExit（带下一步提示）。"""
    cap = try_open(spec, width, height, fps, probe=probe)
    if cap is None:
        raise SystemExit(open_failed_message(spec, width, height))
    return cap


def grab_first(cap, warmup=15):
    """丢掉前 warmup 帧（UVC 首帧常是黑/绿屏，自动曝光要几百毫秒），返回一帧或 None。"""
    for _ in range(max(int(warmup), 0)):
        cap.read()
    ok, frame = cap.read()
    return frame if (ok and frame is not None) else None


def describe(cap):
    """一行描述实际协商结果：1280x720 MJPG @30fps。"""
    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    fc = int(cap.get(cv2.CAP_PROP_FOURCC))
    code = "".join(chr((fc >> (8 * i)) & 0xFF) for i in range(4)) if fc else "?"
    return "%dx%d %s @%.0ffps" % (w, h, code, fps or 0.0)


# ---------------------------------------------------------------- 自检 / 枚举


def list_devices(conf=None):
    """人看的设备清单：/dev/video* + /dev/v4l/by-id/* + 配置里的角色。"""
    conf = load_cameras() if conf is None else conf
    lines = []
    if platform_name() == "windows":
        lines.append("Windows：设备枚举依赖驱动，编号不保证稳定；")
        lines.append("         用 python3 tools/cam_probe.py --scan 看相机在哪个 index。")
    else:
        vids = sorted(glob.glob("/dev/video*"))
        lines.append("video 节点（%d）：" % len(vids))
        lines += ["  %s" % p for p in vids] or ["  （无）"]
        lines.append("by-id（跟着 USB 序列号走，推荐配这个）：")
        byid = sorted(glob.glob("/dev/v4l/by-id/*"))
        if byid:
            for p in byid:
                try:
                    target = os.path.realpath(p)
                except OSError:
                    target = "?"
                lines.append("  %s -> %s" % (p, target))
        else:
            lines.append("  （无；相机没插或 uvcvideo 没加载）")
    lines.append("配置 %s：" % CONFIG_PATH)
    if conf:
        for role, item in sorted(conf.items()):
            lines.append("  %-8s device=%s index_win=%s port=%s h=%s tilt=%s"
                         % (role, item.get("device"), item.get("index_win"),
                            item.get("port"), item.get("height_mm"), item.get("tilt_deg")))
    else:
        lines.append("  （没有配置；按角色跑之前先建这个文件）")
    return "\n".join(lines)


def check(role=None, device=None, index=None, conf=None, warmup=10):
    """打开→取一帧→关掉。返回 (ok, msg)。不抛异常，给 preflight 用。"""
    try:
        spec, meta = resolve(role=role, device=device, index=index, conf=conf)
        cap = open_cap(spec, meta.get("width", WANT_W), meta.get("height", WANT_H),
                       meta.get("fps", WANT_FPS))
    except SystemExit as exc:
        return False, str(exc)
    try:
        frame = grab_first(cap, warmup=warmup)
        if frame is None:
            return False, "打开成功但读不到帧（%r）：换根线/换个 USB 口再试" % (spec,)
        return True, "%s  帧 %dx%d" % (describe(cap), frame.shape[1], frame.shape[0])
    finally:
        cap.release()


# ---------------------------------------------------------------- 取图 CLI


def save_png(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        buf.tofile(str(path))
    return ok


def main():
    ap = argparse.ArgumentParser(description="统一取图入口（按角色/设备路径/编号）")
    ap.add_argument("--camera", default=None, help="角色名（config/cameras.yaml 里的 top/rear）")
    ap.add_argument("--device", default=None,
                    help="设备路径，如 /dev/v4l/by-id/usb-...-video-index0")
    ap.add_argument("--index", type=int, default=None,
                    help="相机编号（Windows 调试用；Pi 上不稳定）")
    ap.add_argument("--config", default=CONFIG_PATH, help="相机配置文件")
    ap.add_argument("--list", action="store_true", help="只列出设备和配置里的角色")
    ap.add_argument("--check", action="store_true", help="自检：能否打开并读到一帧（0=通过）")

    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--record", default=None)
    ap.add_argument("--writer-fps", type=float, default=30.0)
    ap.add_argument("--snap", default=None)
    ap.add_argument("--warmup", type=int, default=15,
                    help="先丢弃 N 帧让自动曝光稳定（UVC 首帧常是黑的）")
    args = ap.parse_args()

    conf = load_cameras(args.config)

    if args.list:
        print(list_devices(conf))
        return 0

    if args.check:
        ok, msg = check(role=args.camera, device=args.device, index=args.index, conf=conf)
        print(("[通过] " if ok else "[失败] ") + msg)
        return 0 if ok else 1

    spec, meta = resolve(role=args.camera, device=args.device, index=args.index, conf=conf)
    if meta:
        print("camera: %r  %s" % (spec, ", ".join("%s=%s" % kv for kv in sorted(meta.items()))),
              file=sys.stderr)
    cap = open_cap(spec, meta.get("width", WANT_W), meta.get("height", WANT_H),
                   meta.get("fps", WANT_FPS), probe=args.index is not None)
    try:
        print("actual: %s" % describe(cap))

        writer = None
        if args.record:
            rec = args.record
            if not os.path.splitext(rec)[1]:
                rec += ".avi"           # 没写扩展名 -> 自动补（踩过的坑）
                print("NOTE: --record 没写扩展名，按 %s 处理" % rec)
            if not os.path.isdir(os.path.dirname(os.path.abspath(rec))):
                print("WARN: 目录不存在 %s（先 mkdir 再录）" % os.path.dirname(os.path.abspath(rec)))
                return 2
            writer = cv2.VideoWriter(rec, cv2.VideoWriter_fourcc(*FOURCC),
                                     args.writer_fps,
                                     (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)),
                                      int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))))
            if not writer.isOpened():
                print("WARN: VideoWriter failed（中文路径？换 ASCII 路径试试）")
            print("recording -> %s @ %.0f fps" % (rec, args.writer_fps))

        # 预热：UVC 首帧常是黑屏/绿屏，自动曝光要几百毫秒才爬上来（踩过的坑）
        for _ in range(max(args.warmup, 0)):
            cap.read()
        if args.warmup > 0:
            print("warmup: 丢弃 %d 帧" % args.warmup)

        n, t0, last = 0, time.perf_counter(), None
        while time.perf_counter() - t0 < args.seconds:
            ok, frame = cap.read()
            if not ok:
                continue
            n += 1
            last = frame
            if writer is not None:
                writer.write(frame)
        dt = time.perf_counter() - t0
        print("frames=%d  measured=%.1f fps" % (n, n / dt))
        if args.snap and last is not None:
            if save_png(args.snap, last):
                print("saved %s" % args.snap)
            else:
                print("ERROR: save failed %s" % args.snap)
        if writer is not None:
            writer.release()
    finally:
        cap.release()
    return 0


if __name__ == "__main__":
    sys.exit(main())
