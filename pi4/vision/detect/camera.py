"""W1 取图脚本：相机 / 视频 / 图片序列 -> 帧

用法（Windows 本机 DECXIN 是 index 1，树莓派上是 0）：
    python camera.py --index 1 --seconds 5
    python camera.py --index 1 --seconds 30 --record C:\\camdata\\w1_30s.avi --writer-fps 60
    python camera.py --index 1 --seconds 2 --snap vision\\out\\frame.png

注意：
- 先把 MJPG / 分辨率在 open 时传进去，Windows/DSHOW 上 open 后再 set 不生效；
- VideoWriter 写中文路径会失败，录像先写到 ASCII 路径（如 C:\\camdata），再拷回项目；
- 图片保存用 imencode + tofile，支持中文路径。
"""
import argparse
import os
import platform
import time
from pathlib import Path

import cv2


def open_cam(index):
    be = cv2.CAP_DSHOW if platform.system() == "Windows" else cv2.CAP_V4L2
    params = [
        cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"),
        cv2.CAP_PROP_FRAME_WIDTH, 1280,
        cv2.CAP_PROP_FRAME_HEIGHT, 720,
        cv2.CAP_PROP_FPS, 30,
    ]
    try:
        cap = cv2.VideoCapture(index, be, params)
    except TypeError:               # 老版本 OpenCV 没有 params 参数
        cap = cv2.VideoCapture(index, be)
    if not cap.isOpened():
        cap.release()
        cap = cv2.VideoCapture(index, be)
    if cap.isOpened():
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


def save_png(path, img):
    ok, buf = cv2.imencode(".png", img)
    if ok:
        Path(path).parent.mkdir(parents=True, exist_ok=True)
        buf.tofile(str(path))
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=0)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--record", default=None)
    ap.add_argument("--writer-fps", type=float, default=30.0)
    ap.add_argument("--snap", default=None)
    ap.add_argument("--warmup", type=int, default=15,
                    help="先丢弃 N 帧让自动曝光稳定（UVC 首帧常是黑的）")
    args = ap.parse_args()

    cap = open_cam(args.index)
    if not cap.isOpened():
        raise SystemExit("camera not opened: index %d" % args.index)

    w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
    code = "".join(chr((fourcc >> (8 * i)) & 0xFF) for i in range(4))
    print("actual: %dx%d  fourcc=%s" % (w, h, code))

    writer = None
    if args.record:
        if not os.path.splitext(args.record)[1]:      # 没写扩展名 -> 自动补 .avi（粘丢过的坑）
            args.record += ".avi"
            print("NOTE: --record 没写扩展名，按 %s 处理" % args.record)
        if not os.path.isdir(os.path.dirname(os.path.abspath(args.record))):
            print("WARN: 目录不存在 %s（先 mkdir 再录）" % os.path.dirname(os.path.abspath(args.record)))
            return 2
        writer = cv2.VideoWriter(args.record, cv2.VideoWriter_fourcc(*"MJPG"),
                                 args.writer_fps, (w, h))
        if not writer.isOpened():
            print("WARN: VideoWriter failed (中文路径?), 换个 ASCII 路径试试")
        print("recording -> %s @ %.0f fps" % (args.record, args.writer_fps))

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
        last = frame                     # 存最后一帧（预热后、曝光稳定）
        if writer is not None:
            writer.write(frame)

    dt = time.perf_counter() - t0
    print("frames=%d  measured=%.1f fps" % (n, n / dt))
    if args.snap and last is not None:
        if save_png(args.snap, last):
            print("saved", args.snap)
        else:
            print("ERROR: save failed", args.snap)
    if writer is not None:
        writer.release()
    cap.release()


if __name__ == "__main__":
    main()
