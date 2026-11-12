#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""calib_h.py -- 直接单应标定（方案 B）：像素 -> 毫米，带 holdout 误差验收

为什么用它：mm/px 只算了"尺度"，假设镜头完全垂直；真实相机必然装歪几度。
单应矩阵 H 把"倾斜 + 尺度 + 平移"一次性吸收，是路线默认方案（决策 #52）。

准备（5 分钟）：
    1. 一张白纸，用尺子画一个长方形，比如 200 x 150 mm，四个角画十字；
    2. 把纸平放在桌面上，相机固定在上方（垂直朝下，高度记下来）；
    3. 再准备 2~3 个"验证点"：硬币/瓶盖都行，用尺子量出它们的中心坐标
       （以长方形左下角为原点，x 向右、y 向上，单位 mm），记在纸上。

用法：
    python calib_h.py --index 1
    python calib_h.py --image D:\\VISION\\out\\frame_1280x720.png

流程：
    1) 命令行先问：长方形宽/高、相机高度（都在窗口出现前问完，不会卡）
    2) 空格冻结画面
    3) 按顺序点长方形四个角：左下 -> 右下 -> 右上 -> 左上（自动求解 H）
    4) 点验证点，同时在命令行输入它的真实坐标 "x,y" 回车 -> 立即显示误差 mm
    5) 按 q 结束 -> 保存 config/homography.yaml + 标注图

键盘：SPACE=冻结  ESC=退出  u=撤销上一个点  q=结束并保存
"""
import argparse
import datetime
import math
import os
import queue
import sys
import threading

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import geo

WANT_W, WANT_H = 1280, 720
clicks = []            # [(u,v)] 角点
hold_pts = []          # [(u,v,err_mm or None,real or None)]
in_q = queue.Queue()


def start_stdin_reader():
    def _run():
        while True:
            try:
                line = input()
            except (EOFError, KeyboardInterrupt):
                return
            in_q.put(line)
    t = threading.Thread(target=_run, daemon=True)
    t.start()


def on_mouse(event, x, y, flags, param):
    if event != cv2.EVENT_LBUTTONDOWN:
        return
    state = param.get("state")
    if state == "corners" and len(clicks) < 4:
        clicks.append((x, y))
    elif state == "holdout":
        hold_pts.append([x, y, None, None])


def open_cam(index, w=WANT_W, h=WANT_H, fps=30):
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    for i in [index] + [k for k in range(4) if k != index]:
        for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
            try:
                cap = cv2.VideoCapture(i, backend,
                                       [cv2.CAP_PROP_FOURCC, fourcc,
                                        cv2.CAP_PROP_FRAME_WIDTH, w,
                                        cv2.CAP_PROP_FRAME_HEIGHT, h,
                                        cv2.CAP_PROP_FPS, fps])
            except TypeError:
                cap = cv2.VideoCapture(i, backend)
                cap.set(cv2.CAP_PROP_FOURCC, fourcc)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
            if not cap.isOpened():
                cap.release()
                continue
            for _ in range(15):
                cap.read()
            ok, frame = cap.read()
            if ok and frame is not None:
                aw = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
                ah = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
                print("camera opened: index=%d %dx%d" % (i, aw, ah))
                if (aw, ah) != (w, h):
                    print("[!] camera refused %dx%d" % (w, h))
                return cap, frame
            cap.release()
    return None, None


def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


# ------------------------- 数学部分（可单独测试） -------------------------
def solve_h(img_pts, world_pts):
    """像素点 -> 世界点(mm) 的单应矩阵；返回 (H, 重投影误差数组)。"""
    H, _ = cv2.findHomography(np.array(img_pts, np.float64),
                              np.array(world_pts, np.float64))
    if H is None:
        return None, None
    err = reproj_err(H, img_pts, world_pts)
    return H, err


def reproj_err(H, img_pts, world_pts):
    P = np.hstack([np.array(img_pts, np.float64), np.ones((len(img_pts), 1))]) @ H.T
    P = P[:, :2] / P[:, 2:3]
    return np.linalg.norm(P - np.array(world_pts, np.float64), axis=1)


def px_to_mm(H, uv):
    p = H @ np.array([float(uv[0]), float(uv[1]), 1.0])
    return p[0] / p[2], p[1] / p[2]


def rect_corners(w, h):
    """按点击顺序 左下 -> 右下 -> 右上 -> 左上 给出真实坐标(mm)"""
    return [[0.0, 0.0], [float(w), 0.0], [float(w), float(h)], [0.0, float(h)]]


# ------------------------------- 主流程 -------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--index", type=int, default=1)
    ap.add_argument("--image", default=None)
    ap.add_argument("--rect-w", type=float, default=200.0)
    ap.add_argument("--rect-h", type=float, default=150.0)
    ap.add_argument("--height-mm", type=float, default=300.0)
    ap.add_argument("--out", default=None)
    ap.add_argument("--save-png", default=None)
    ap.add_argument("--intr", default=None,
                    help="内参 yaml（默认自动用 config/camera_intrinsics.yaml，存在就启用）")
    ap.add_argument("--no-intr", action="store_true",
                    help="强制不去畸变（排查用；标完内参后不要用这个）")
    args = ap.parse_args()

    # ---- 内参：有就去畸变，且写进 yaml，让运行时知道要同样处理 ----
    intr = None
    if not args.no_intr:
        intr = geo.load_intrinsics(args.intr)
        if intr is None:
            print("[i] 没有内参文件（%s），按原始图标定"
                  % (args.intr or geo.INTRINSICS_PATH))
        else:
            ok, msg = geo.check_intrinsics({"resolution": [WANT_W, WANT_H],
                                            "undistort": True}, intr)
            print("[intr] %s" % msg)
            if not ok:
                raise SystemExit("[内参校验失败] " + msg)

    # ---- 窗口出现前把参数问完 ----
    print("你画的参考长方形（用尺子量的实际尺寸）：")
    txt = input("  宽 mm [回车=%.0f] : " % args.rect_w).strip()
    rect_w = float(txt) if txt else args.rect_w
    txt = input("  高 mm [回车=%.0f] : " % args.rect_h).strip()
    rect_h = float(txt) if txt else args.rect_h
    txt = input("相机高度 mm [回车=%.0f] : " % args.height_mm).strip()
    height_mm = float(txt) if txt else args.height_mm
    print("")
    print("参考板 %0.1f x %0.1f mm，高度 %0.0f mm。" % (rect_w, rect_h, height_mm))
    print("接下来：空格冻结 -> 依次点 左下、右下、右上、左上 四个角")

    # ---- 取帧 ----
    if args.image:
        snap = imread_any(args.image)
        if snap is None:
            raise SystemExit("cannot read image: %s" % args.image)
        print("image: %s" % args.image)
    else:
        cap, frame = open_cam(args.index)
        if cap is None:
            raise SystemExit("camera not opened; close other camera apps")
        while True:
            ok, frame = cap.read()
            if not ok or frame is None:
                continue
            disp = frame.copy()
            cv2.putText(disp, "SPACE=freeze  ESC=quit", (12, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            cv2.imshow("calib - live", disp)
            k = cv2.waitKey(1) & 0xFF
            if k == 32:
                snap = frame.copy()
                break
            if k == 27:
                cap.release()
                cv2.destroyAllWindows()
                return
        cap.release()
        cv2.destroyWindow("calib - live")

    if intr is not None:
        # 关键：角点必须在"去畸变后"的图上点，H 才能和运行时的帧对上
        snap, _ = geo.maybe_undistort(snap, {"undistort": True}, intr)
        print("[intr] 已去畸变，接下来的点选都在去畸变图上进行")

    cv2.namedWindow("calib", cv2.WINDOW_NORMAL)
    param = {"state": "corners"}
    cv2.setMouseCallback("calib", on_mouse, param)
    start_stdin_reader()

    H = None
    world_pts = rect_corners(rect_w, rect_h)
    err = None

    while True:
        disp = snap.copy()
        # 角点
        for i, p in enumerate(clicks):
            cv2.circle(disp, p, 6, (0, 0, 255), -1)
            cv2.putText(disp, "%d" % (i + 1), (p[0] + 10, p[1] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        if len(clicks) >= 3:
            for i in range(len(clicks) - 1):
                cv2.line(disp, clicks[i], clicks[i + 1], (0, 200, 255), 2)
        if len(clicks) == 4:
            cv2.line(disp, clicks[3], clicks[0], (0, 200, 255), 2)
        # holdout 点
        for (u, v, e, real) in hold_pts:
            color = (0, 255, 0) if (e is not None and e < 5.0) else (0, 140, 255)
            cv2.circle(disp, (u, v), 6, color, -1)
            label = "?" if e is None else "%.1fmm" % e
            cv2.putText(disp, label, (u + 10, v - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        # 顶部提示
        if param["state"] == "corners":
            cv2.putText(disp, "click 4 corners: BL -> BR -> TR -> TL   (%d/4)" % len(clicks),
                        (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
            cv2.putText(disp, "u=undo  ESC=quit", (12, 64),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 1)
        else:
            cv2.putText(disp, "holdout: click a point, then type its real x,y + Enter",
                        (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.62, (0, 255, 0), 2)
            cv2.putText(disp, "q=finish and save   ESC=quit", (12, 64),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 1)
        cv2.imshow("calib", disp)

        # 处理命令行输入（线程里读，主线程继续刷窗口 -> 不会"未响应"）
        finished = False
        while not in_q.empty():
            line = in_q.get().strip()
            if not line:
                continue
            if line.lower() in ("q", "quit", "exit"):
                finished = True
                break
            pending = [p for p in hold_pts if p[2] is None]
            if not pending:
                print("  收到 '%s'，但还没有未配对的点击点，已忽略" % line)
                continue
            try:
                gx, gy = [float(t) for t in line.replace(",", " ").split()[:2]]
            except ValueError:
                print("  格式不对，应为 'x,y' 例如 '60,40'")
                continue
            pt = pending[0]
            mx, my = px_to_mm(H, (pt[0], pt[1]))
            e = math.hypot(mx - gx, my - gy)
            pt[2], pt[3] = e, (gx, gy)
            print("  holdout %s -> 解算 (%.1f, %.1f) 实测 (%.1f, %.1f) 误差 %.2f mm  %s"
                  % ((pt[0], pt[1]), mx, my, gx, gy, e, "PASS" if e < 5 else "FAIL"))
            if abs(mx - gx) < 3.0 and abs(my - gy) > 5.0:
                print("    [提示] 只有 y 方向差 %.1f mm，x 却准 -> 多半是输入的 y 量错了，"
                      "或点到的不是这个点" % abs(my - gy))
            if abs(my - gy) < 3.0 and abs(mx - gx) > 5.0:
                print("    [提示] 只有 x 方向差 %.1f mm，y 却准 -> 多半是输入的 x 量错了，"
                      "或点到的不是这个点" % abs(mx - gx))

        k = cv2.waitKey(15) & 0xFF
        if k == 27:
            cv2.destroyAllWindows()
            return
        if k == ord("u") and clicks:
            clicks.pop()
            H = None
            param["state"] = "corners"
        if k == ord("q") or finished:
            break
        # 四角齐全 -> 求解，进入 holdout
        if len(clicks) == 4 and H is None:
            H, err = solve_h(clicks, world_pts)
            if H is None:
                print("ERROR: findHomography failed (点是否共线？)")
                clicks.clear()
                continue
            print("")
            print("H solved. 标定点重投影误差: mean %.2f mm, max %.2f mm"
                  % (err.mean(), err.max()))
            print("现在进入验证：点一个已知点，然后在命令行输入它的真实坐标 x,y 回车")
            print("（点数随意，至少 2 个；按 q 结束并保存）")
            param["state"] = "holdout"

    cv2.destroyAllWindows()

    if H is None:
        print("no H, nothing saved")
        return

    # ---- 统计 & 保存 ----
    errs = [p[2] for p in hold_pts if p[2] is not None]
    ox, oy = px_to_mm(H, (WANT_W / 2.0, WANT_H / 2.0))
    print("")
    print("=== summary ===")
    print("calib points  : 4 (rect %.1f x %.1f mm)  reproj mean %.2f mm"
          % (rect_w, rect_h, float(err.mean())))
    print("optical axis  : (%.1f, %.1f) mm in board frame" % (ox, oy))
    if errs:
        print("holdout       : n=%d  mean %.2f mm  max %.2f mm  %s"
              % (len(errs), sum(errs) / len(errs), max(errs),
                 "PASS(<5mm)" if max(errs) < 5.0 else "FAIL(>=5mm)"))
    else:
        print("holdout       : none (no verification done!)")
    if intr is None:
        print("undistort     : off（原始图标定；有内参时建议重标）")
    else:
        print("undistort     : on（内参 RMS %.3f px, %s）"
              % (float(intr.get("rms_px") or 0.0), intr.get("date")))

    out = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "config", "homography.yaml")
    d = os.path.dirname(out)
    if d:
        os.makedirs(d, exist_ok=True)
    lines = ["# homography calib (scheme B, decision #52)  generated by calib_h.py",
             "# pixel(px) -> board frame(mm). board: BL corner = (0,0), x right, y up",
             "# [!] bound to resolution + camera pose + height; redo if any changes",
             "resolution: [%d, %d]" % (WANT_W, WANT_H),
             "h_calib_mm: %.1f" % height_mm,
             'date: "%s"' % datetime.date.today().isoformat(),
             "undistort: %s" % ("true" if intr is not None else "false"),
             "intr_rms_px: %s" % ("%.4f" % float(intr["rms_px"])
                                  if intr and intr.get("rms_px") else "null"),
             'intr_date: "%s"' % (intr.get("date") if intr else ""),
             "board_size_mm: [%.1f, %.1f]" % (rect_w, rect_h),
             "optical_axis: [%.2f, %.2f]" % (ox, oy),
             "reproj_mean_mm: %.3f" % float(err.mean()),
             "reproj_max_mm: %.3f" % float(err.max()),
             "holdout_n: %d" % len(errs),
             "holdout_mean_mm: %s" % ("%.3f" % (sum(errs) / len(errs)) if errs else "null"),
             "holdout_max_mm: %s" % ("%.3f" % max(errs) if errs else "null"),
             "H:"]
    for r in H.tolist():
        lines.append("  - [%.10f, %.10f, %.10f]" % tuple(r))
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("saved yaml    : %s" % out)

    png = args.save_png or os.path.splitext(out)[0] + "_overlay.png"
    vis = snap.copy()
    for i, p in enumerate(clicks):
        cv2.circle(vis, p, 6, (0, 0, 255), -1)
    for i in range(len(clicks)):
        cv2.line(vis, clicks[i], clicks[(i + 1) % len(clicks)], (0, 200, 255), 2)
    for (u, v, e, real) in hold_pts:
        txt = "?" if e is None else "%.1fmm" % e
        cv2.putText(vis, txt, (u + 10, v - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
    ok, buf = cv2.imencode(".png", vis)
    if ok:
        buf.tofile(png)
        print("saved overlay : %s" % png)


if __name__ == "__main__":
    main()
