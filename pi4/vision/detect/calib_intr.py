#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""calib_intr.py -- 相机内参标定（棋盘格 / 非对称圆点 / ChArUco），带实拍采集与检出预览

为什么现在做内参：2026-11-11 组长定的是"先标内参，外参后面再改"。内参只跟相机+焦距+
分辨率绑定，跟装车位姿、高度无关，所以可以现在就在桌上标；标完把 K/D 用到单应之前
（先 undistort，再拿旧 H 解算会差，见 docs：内参标定后必须重做单应）。

板型（--board，冒号前是类型，后面是点数；点数是"内角点/圆心"数，不是方格数）：
    chessboard:9x6      黑白格 10x7，内角点 9x6；--square = 格边长 mm
    circles:11x4        非对称圆点（隔行错半格），11 列 x 4 行；--square = 同排相邻圆心距
    circles_sym:7x6     对称圆点；--square = 相邻圆心距
    charuco:5x7         5x7 个方格；--square = 格边长, --marker = 码边长, --dict 字典名

三个用法：
    # 1) 实拍（窗口里会实时显示有没有检到板，按 s 存图，q 退出）
    python calib_intr.py --capture out/intr_imgs --index 1 --board chessboard:9x6

    # 2) 先预览：逐张检出打勾，确认板型/尺寸没填错（这一步能省掉 90% 的"标出来是垃圾"）
    python calib_intr.py --dir out/intr_imgs --board chessboard:9x6 --square 25 --preview

    # 3) 标定（>=10 张，建议 20~30 张；自动剔掉误差 > 2x 均值的糊张重标一次）
    python calib_intr.py --dir out/intr_imgs --board chessboard:9x6 --square 25

产物 config/camera_intrinsics.yaml：resolution / K / D / rms_px / n_views / board / date。
判据：RMS < 1.0 px（< 0.5 好）。同时打印 FOV 与"距 h mm 能拍多大范围"（含 100 mm）。

注意：
    * 打印必须**等比**（"实际大小"/100%，不要"适应页面"）。等比缩放不影响内参（板子整体
      变大变小只是等价于换了单位），**拉伸**（横竖比例被改）才会把 fx/fy 带偏。
    * --square 用卡尺量出来的实际值，不要照抄标称值。
    * 标定分辨率 = 比赛分辨率（1280x720）；换分辨率必须重标。
    * 内参标完：先 undistort 再重做单应（calib_h.py 目前还没有 --intr，见下一步）。
"""
import argparse
import datetime
import glob
import math
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
IMG_EXT = ("*.png", "*.jpg", "*.jpeg", "*.bmp")
WANT_W, WANT_H = 1280, 720


# ---------------------------------------------------------------- 板型与物点

def parse_board(spec):
    """'chessboard:9x6' -> {kind:'chessboard', cols:9, rows:6}"""
    if ":" not in spec:
        raise SystemExit("--board 要写成 类型:列x行，例如 chessboard:9x6 / circles:11x4 / "
                         "charuco:5x7")
    kind, dims = spec.split(":", 1)
    kind = kind.strip().lower()
    if kind not in ("chessboard", "circles", "circles_sym", "charuco"):
        raise SystemExit("不认识的板型 %r（可选 chessboard / circles / circles_sym / charuco）"
                         % kind)
    try:
        cols, rows = [int(t) for t in dims.lower().replace("*", "x").split("x")]
    except ValueError:
        raise SystemExit("板尺寸写成 列x行，例如 9x6，收到 %r" % dims)
    if cols < 2 or rows < 2:
        raise SystemExit("板尺寸太小: %dx%d" % (cols, rows))
    return {"kind": kind, "cols": cols, "rows": rows}


def object_points(cfg, square, marker=None, row_pitch=None):
    """按板型生成物点（mm）。棋盘格/圆点所有图共用一份；charuco 按检出的 id 取对应子集。"""
    cols, rows = cfg["cols"], cfg["rows"]
    kind = cfg["kind"]
    if kind == "chessboard":
        obj = np.zeros((cols * rows, 3), np.float32)
        obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
        return obj
    if kind == "circles_sym":
        obj = np.zeros((cols * rows, 3), np.float32)
        obj[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
        return obj
    if kind == "circles":
        # 非对称圆点：同排相邻圆心距 = square；隔行错开半格；行距默认 = square/2
        # （OpenCV findCirclesGrid 的非对称网格就是这个几何，实测行距=半间距才稳；
        #   如果你的板行距不是半间距，用 --row-pitch 覆盖，但检出可能失败）
        rp = float(row_pitch) if row_pitch else square / 2.0
        obj = np.zeros((cols * rows, 3), np.float32)
        k = 0
        for i in range(rows):
            for j in range(cols):
                obj[k] = (j * square + (i % 2) * square / 2.0, i * rp, 0.0)
                k += 1
        return obj
    return None  # charuco 在检出时生成


def _aruco_dict(name):
    try:
        import cv2.aruco as aruco
    except Exception:
        raise SystemExit("这个 OpenCV 没带 aruco 模块，charuco 用不了；改用 chessboard")
    if not hasattr(aruco, name):
        raise SystemExit("没有字典 %s；常用 DICT_4X4_50 / DICT_5X5_100 / DICT_6X6_250" % name)
    return aruco, aruco.getPredefinedDictionary(getattr(aruco, name))


def build_charuco(cfg, square, marker):
    aruco, d = _aruco_dict(cfg.get("dict", "DICT_4X4_50"))
    mk = marker if marker else square / 2.0
    cols, rows = cfg["cols"], cfg["rows"]
    # OpenCV 4.6 起是构造函数 CharucoBoard(...)；4.5.x 只有 CharucoBoard_create(...)
    if hasattr(aruco, "CharucoBoard"):
        board = aruco.CharucoBoard((cols, rows), square / 1000.0, mk / 1000.0, d)
    else:
        board = aruco.CharucoBoard_create(cols, rows, square / 1000.0, mk / 1000.0, d)
    return aruco, d, board


# ---------------------------------------------------------------- 单张检出

def detect(gray, cfg, square, marker=None, row_pitch=None):
    """返回 (objp Nx3 mm, imgp Nx1x2 px) 或 None。"""
    kind = cfg["kind"]
    cols, rows = cfg["cols"], cfg["rows"]

    if kind == "chessboard":
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCorners(gray, (cols, rows), flags=flags)
        if not ok or corners is None:
            return None
        corners = cv2.cornerSubPix(
            gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        return object_points(cfg, square), corners.astype(np.float32)

    if kind in ("circles", "circles_sym"):
        flags = (cv2.CALIB_CB_ASYMMETRIC_GRID if kind == "circles"
                 else cv2.CALIB_CB_SYMMETRIC_GRID)
        p = cv2.SimpleBlobDetector_Params()
        p.filterByColor = True
        p.blobColor = 0                      # 黑点
        p.filterByArea = True
        p.minArea = 30
        p.maxArea = 20000
        p.filterByCircularity = True
        p.minCircularity = 0.6
        p.filterByConvexity = True
        p.minConvexity = 0.8
        det = cv2.SimpleBlobDetector_create(p)
        ok, centers = cv2.findCirclesGrid(gray, (cols, rows), flags=flags, blobDetector=det)
        if not ok or centers is None:
            return None
        return object_points(cfg, square, marker, row_pitch), centers.astype(np.float32)

    aruco, d, board = build_charuco(cfg, square, marker)
    if hasattr(aruco, "CharucoDetector"):
        det = aruco.CharucoDetector(board)
        cc, ci, mc, mi = det.detectBoard(gray)
    else:                                     # OpenCV < 4.7 无 CharucoDetector（4.6.0 / 4.5.x 都走这里）
        mc, mi, _ = aruco.detectMarkers(gray, d)
        if mi is None or len(mi) < 2:
            return None
        n, cc, ci = aruco.interpolateCornersCharuco(mc, mi, gray, board)
        if n is None or n < 6:
            return None
    if cc is None or ci is None or len(ci) < 6:
        return None
    ids = ci.flatten().astype(np.int32)
    # 4.5/4.6 上是属性 chessboardCorners（米）；老写法 getChessboardCorners() 两版都没有，
    # 这里保留兼容分支以防将来绑定改名。
    cb = getattr(board, "chessboardCorners", None)
    if cb is None:
        cb = board.getChessboardCorners()
    objp = cb[ids].astype(np.float32) * 1000.0   # 米 -> 毫米
    return objp, cc.reshape(-1, 1, 2).astype(np.float32)


# ---------------------------------------------------------------- 读写

def imread_any(path):
    return cv2.imdecode(np.fromfile(path, dtype=np.uint8), cv2.IMREAD_COLOR)


def save_png(path, img):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    ok, buf = cv2.imencode(".png", img)
    if ok:
        buf.tofile(str(path))
    return ok


def list_images(d):
    paths = []
    for e in IMG_EXT:
        paths += glob.glob(os.path.join(d, e))
        paths += glob.glob(os.path.join(d, e.upper()))
    return sorted(set(paths))


# ---------------------------------------------------------------- 标定

def per_view_rms(objp, imgp, rvec, tvec, K, D):
    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
    d = proj.reshape(-1, 2).astype(np.float64) - np.asarray(imgp, np.float64).reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum(d * d, axis=1))))


def calibrate(objpoints, imgpoints, size, drop_outliers=True):
    """最小二乘标定；可选剔掉单张 RMS > 2x 均值的糊张后重标一次。返回 dict。

    初始化重试（2026-12-09 加）：很扁的板（如非对称圆点 11x4 = 210x30 mm）用
    OpenCV 默认初始化会落进坏的局部解——典型表现是 RMS 2~3 px、fx 偏 3 倍，
    但每帧对应关系其实是准的。策略：
        1. RMS > 1 px 时先用"典型焦距 + 主点居中"重试（覆盖常见 hfov）；
        2. 再用上一次的解当初值迭代（很扁的板要连续爬几步才出得去）。
    只接受 RMS 严格更小的解，正常数据（RMS <0.5）不会触发。
    """
    rms, K, D, rvecs, tvecs = cv2.calibrateCamera(objpoints, imgpoints, size, None, None)
    retries = 0

    def _retry(guess_k, guess_d):
        try:
            return cv2.calibrateCamera(
                objpoints, imgpoints, size, guess_k, guess_d,
                flags=cv2.CALIB_USE_INTRINSIC_GUESS)
        except cv2.error:
            return None

    if rms > 1.0:
        w, h = size
        for f in (0.7 * max(w, h), 1.2 * max(w, h)):
            Kg = np.array([[f, 0.0, w / 2.0],
                           [0.0, f, h / 2.0],
                           [0.0, 0.0, 1.0]], np.float64)
            got = _retry(Kg, np.zeros(5))
            retries += 1
            if got is not None and got[0] < rms:
                rms, K, D, rvecs, tvecs = got

        # 迭代：用当前解当初值，直到不再明显变好（最多 6 步）
        for _ in range(6):
            if rms <= 1e-3:
                break
            got = _retry(K.copy(), D.copy())
            retries += 1
            if got is None or got[0] >= rms * 0.999:
                break
            rms, K, D, rvecs, tvecs = got

    errs = [per_view_rms(objpoints[i], imgpoints[i], rvecs[i], tvecs[i], K, D)
            for i in range(len(objpoints))]
    dropped = []
    if drop_outliers and len(objpoints) >= 8:
        # 2x 均值 只适合"有几张明显糊"的场景；整组都很干净时（<0.75px）不该再剔，
        # 否则会把正常图当异常扔掉。
        thr = max(2.0 * float(np.mean(errs)), 0.75)
        keep = [i for i, e in enumerate(errs) if e <= thr]
        if 6 <= len(keep) < len(objpoints):
            dropped = [i for i in range(len(objpoints)) if i not in keep]
            o2 = [objpoints[i] for i in keep]
            i2 = [imgpoints[i] for i in keep]
            rms, K, D, rvecs, tvecs = cv2.calibrateCamera(o2, i2, size, None, None)
            errs = [per_view_rms(o2[i], i2[i], rvecs[i], tvecs[i], K, D)
                    for i in range(len(o2))]
    return {"rms": float(rms), "K": K, "D": D, "per_view": errs,
            "n": len(errs), "dropped": dropped, "retries": retries}


def report(res, size, board_desc):
    K, D = res["K"], res["D"]
    w, h = size
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    hfov = 2.0 * math.degrees(math.atan(w / (2.0 * fx)))
    vfov = 2.0 * math.degrees(math.atan(h / (2.0 * fy)))
    print("")
    print("board      : %s" % board_desc)
    print("views      : %d (dropped %d)" % (res["n"], len(res["dropped"])))
    if res.get("retries"):
        print("init       : 初值重试 %d 次（默认初始化 RMS 偏高，已换初值重算）" % res["retries"])
    print("RMS        : %.4f px   %s"
          % (res["rms"], "PASS(<1.0)" if res["rms"] < 1.0 else "FAIL(>=1.0, 重拍/换光)"))
    print("fx fy      : %.2f  %.2f" % (fx, fy))
    print("cx cy      : %.2f  %.2f" % (cx, cy))
    print("K          :")
    for r in K.tolist():
        print("   [%12.4f %12.4f %12.4f]" % tuple(r))
    print("D (k1 k2 p1 p2 k3): %s" % ", ".join("%+.6f" % v for v in D.flatten()[:5]))
    print("FOV        : %.1f deg x %.1f deg  (diag %.1f)"
          % (hfov, vfov, 2.0 * math.degrees(math.atan(
              math.hypot(w, h) / (2.0 * (fx + fy) / 2.0)))))
    print("")
    print("距平面 h 的覆盖范围（垂直拍摄、以 fx/fy 估）：")
    for hh in (100, 150, 200, 250, 300, 400):
        print("   h=%3d mm -> %.0f x %.0f mm   尺度 %.4f mm/px"
              % (hh, w * hh / fx, h * hh / fy, hh / fx))
    if res["per_view"]:
        arr = np.array(res["per_view"])
        print("per-view RMS: mean %.3f  max %.3f px" % (arr.mean(), arr.max()))


def save_yaml(path, res, cfg, size, board_desc, square, marker):
    K, D = res["K"], res["D"]
    lines = [
        "# camera intrinsics  generated by calib_intr.py",
        "# pinhole + Brown-Conrady: x' = x(1+k1r^2+k2r^4+k3r^6)+2p1xy+p2(r^2+2x^2) ...",
        "# [!] 分辨率绑定: 改分辨率必须重标; 标完必须 undistort 后重做单应",
        "resolution: [%d, %d]" % (size[0], size[1]),
        "board: \"%s\"" % board_desc,
        "square_mm: %.4f" % square,
        "rms_px: %.6f" % res["rms"],
        "n_views: %d" % res["n"],
        'date: "%s"' % datetime.date.today().isoformat(),
        "K:",
    ]
    for r in K.tolist():
        lines.append("  - [%.10f, %.10f, %.10f]" % tuple(r))
    lines.append("D: [%s]" % ", ".join("%.10f" % v for v in D.flatten()[:5]))
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def undistort_sample(path, K, D, out):
    img = imread_any(path)
    if img is None:
        return None
    und = cv2.undistort(img, K, D)
    vis = np.hstack([img, und])
    cv2.putText(vis, "raw", (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    cv2.putText(vis, "undistorted", (img.shape[1] + 12, 34),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
    save_png(out, vis)
    return out


# ---------------------------------------------------------------- 采集 / 预览

def open_cam(index, w=WANT_W, h=WANT_H):
    """和 calib_h.py 一样的开相机方式（MJPG + 显式分辨率 + 预热 15 帧）。"""
    fourcc = cv2.VideoWriter_fourcc(*"MJPG")
    for i in [index] + [k for k in range(4) if k != index]:
        for backend in (cv2.CAP_DSHOW, cv2.CAP_ANY):
            try:
                cap = cv2.VideoCapture(i, backend,
                                       [cv2.CAP_PROP_FOURCC, fourcc,
                                        cv2.CAP_PROP_FRAME_WIDTH, w,
                                        cv2.CAP_PROP_FRAME_HEIGHT, h,
                                        cv2.CAP_PROP_FPS, 30])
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
                print("camera: index=%d  %dx%d" % (i, aw, ah))
                if (aw, ah) != (w, h):
                    print("[!] 相机没接受 %dx%d，实际 %dx%d：分辨率不一致，标了也不能用"
                          % (w, h, aw, ah))
                return cap, frame
            cap.release()
    return None, None


def draw_corners(img, corners, pattern):
    vis = img.copy()
    cv2.drawChessboardCorners(vis, pattern, corners, True)
    return vis


def capture(args, cfg, square, marker):
    outdir = args.capture
    os.makedirs(outdir, exist_ok=True)
    cap, frame = open_cam(args.index)
    if cap is None:
        raise SystemExit("相机打不开（换个 --index，关掉占用它的程序）")
    print("按 s 存图，q 退出。目标 20~30 张：板占画面 1/3~2/3，倾斜 +/-30 度，覆盖四角+中心。")
    print("存到：%s" % os.path.abspath(outdir))
    n = 0
    while True:
        ok, frame = cap.read()
        if not ok or frame is None:
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        res = detect(gray, cfg, square, marker, args.row_pitch)
        vis = frame.copy()
        if res is not None:
            vis = draw_corners(vis, res[1], (cfg["cols"], cfg["rows"]))
            cv2.putText(vis, "BOARD OK  saved=%d   s=save  q=quit" % n, (12, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
        else:
            cv2.putText(vis, "no board  saved=%d   s=save  q=quit" % n, (12, 34),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        cv2.imshow("calib_intr capture", vis)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k == ord("s"):
            p = os.path.join(outdir, "intr_%03d.png" % n)
            save_png(p, frame)
            n += 1
            print("saved %s" % p)
    cap.release()
    cv2.destroyAllWindows()
    print("共存 %d 张到 %s" % (n, outdir))


def preview(paths, cfg, square, marker, row_pitch, outdir):
    os.makedirs(outdir, exist_ok=True)
    good, bad = 0, []
    for p in paths:
        img = imread_any(p)
        if img is None:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        res = detect(gray, cfg, square, marker, row_pitch)
        name = os.path.splitext(os.path.basename(p))[0]
        if res is None:
            bad.append(os.path.basename(p))
            print("MISS  %s" % os.path.basename(p))
            save_png(os.path.join(outdir, name + "_MISS.png"), img)
            continue
        good += 1
        print("OK    %-28s %d corners" % (os.path.basename(p), len(res[1])))
        save_png(os.path.join(outdir, name + "_det.png"),
                 draw_corners(img, res[1], (cfg["cols"], cfg["rows"])))
    print("")
    print("检出 %d/%d；标注图在 %s" % (good, len(paths), os.path.abspath(outdir)))
    if good == 0:
        print("[!] 一张都没检到：板型/行列数写反了？--square 不对？还是图太糊/反光？")
    elif bad:
        print("[!] 没检到的先别删，看看是不是太偏/太糊/被裁边：" + ", ".join(bad[:6]))
    return good


# ---------------------------------------------------------------- 主流程

def main():
    ap = argparse.ArgumentParser(description="相机内参标定（棋盘格/圆点/ChArUco）")
    ap.add_argument("--board", default="chessboard:9x6",
                    help="板型:列x行，默认 chessboard:9x6")
    ap.add_argument("--square", type=float, default=25.0,
                    help="格边长（棋盘/charuco）或同排圆点间距（circles）mm，卡尺实测")
    ap.add_argument("--marker", type=float, default=None, help="charuco 码边长 mm（默认 0.5*square）")
    ap.add_argument("--dict", default="DICT_4X4_50", help="charuco 字典名")
    ap.add_argument("--row-pitch", type=float, default=None,
                    help="circles 行距 mm（默认 square/2，OpenCV 非对称网格就是这个几何）")
    ap.add_argument("--dir", default=None, help="图片目录")
    ap.add_argument("--capture", default=None, help="实拍存图目录（给了就进采集模式）")
    ap.add_argument("--index", type=int, default=1, help="相机编号（默认 1）")
    ap.add_argument("--preview", action="store_true", help="只检出打勾，不标定")
    ap.add_argument("--preview-dir", default=None, help="预览标注图目录（默认 out/intr_preview）")
    ap.add_argument("--out", default=os.path.join(HERE, "config", "camera_intrinsics.yaml"))
    ap.add_argument("--undistort", action="store_true",
                    help="存一张 raw|undistorted 对比图（取第一张有效图），拿直边看弯不弯")
    ap.add_argument("--min-views", type=int, default=10)
    args = ap.parse_args()

    cfg = parse_board(args.board)
    cfg["dict"] = args.dict
    square = float(args.square)
    marker = args.marker
    if cfg["kind"] == "charuco" and marker is None:
        marker = square / 2.0
    board_desc = "%s %dx%d, square %.2f mm%s" % (
        cfg["kind"], cfg["cols"], cfg["rows"], square,
        ", marker %.2f mm, %s" % (marker, args.dict) if cfg["kind"] == "charuco" else "")

    if args.capture:
        capture(args, cfg, square, marker)
        return

    if not args.dir:
        raise SystemExit("要么 --capture 实拍，要么 --dir 指向已拍好的图")
    paths = list_images(args.dir)
    if not paths:
        raise SystemExit("目录里没有图片: %s" % args.dir)
    print("images: %d    board: %s" % (len(paths), board_desc))

    if args.preview:
        pdir = args.preview_dir or os.path.join(HERE, "out", "intr_preview")
        preview(paths, cfg, square, marker, args.row_pitch, pdir)
        return

    objpoints, imgpoints, used, size = [], [], [], None
    for p in paths:
        img = imread_any(p)
        if img is None:
            print("skip (read fail): %s" % p)
            continue
        h, w = img.shape[:2]
        if size is None:
            size = (w, h)
        elif (w, h) != size:
            print("skip (size %dx%d != %dx%d): %s" % (w, h, size[0], size[1], p))
            continue
        res = detect(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), cfg, square, marker, args.row_pitch)
        if res is None:
            print("MISS  %s" % os.path.basename(p))
            continue
        objpoints.append(res[0])
        imgpoints.append(res[1])
        used.append(p)

    print("detected: %d/%d" % (len(objpoints), len(paths)))
    if len(objpoints) < args.min_views:
        raise SystemExit("有效图 %d 张 < %d 张：先 --preview 看哪张没检到，补拍"
                         % (len(objpoints), args.min_views))

    res = calibrate(objpoints, imgpoints, size)
    if res["dropped"]:
        print("dropped %d outlier view(s): %s"
              % (len(res["dropped"]), ", ".join(os.path.basename(used[i])
                                                for i in res["dropped"])))
    report(res, size, board_desc)
    if res["rms"] >= 1.0:
        print("[!] RMS >= 1.0 px：别急着用。先看 --preview 的角点是否贴合，再查板平不平、"
              "运动模糊、点太靠边。")

    save_yaml(args.out, res, cfg, size, board_desc, square, marker)
    print("saved      : %s" % os.path.abspath(args.out))

    if args.undistort:
        first = used[0]
        out = os.path.splitext(args.out)[0] + "_check.png"
        p = undistort_sample(first, res["K"], res["D"], out)
        if p:
            print("undistort  : %s（左原图 / 右去畸变，拿直边看弯不弯）" % os.path.abspath(p))

    print("")
    print("下一步：")
    print("  1) 用 K/D 做 undistort 后重做单应（calib_h.py 还没有 --intr，得先加）")
    print("  2) 单应 holdout 仍 >=5 mm 或边缘超差 -> 内参没标对/标定板不够平")
    print("  3) 外参（板系->车系 phi/t）等装车再测，extrinsics.yaml 的 measured 改 true")


if __name__ == "__main__":
    main()
