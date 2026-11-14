#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""geo.py -- 坐标换算的最小模块（像素 -> 板系 mm -> 车系 mm）

这是整条视觉链的地基模块。只做五件事，每件都能单独测试：
    1. load_homography(path)      读标定文件（H + 分辨率 + 高度）
    2. px_to_board(H, u, v)       像素 -> 标定板系 mm
    3. board_to_car(pt, phi, t)   板系 mm -> 激光点车系 mm（2D 刚体，装车后才有数）
    4. load_extrinsics(path)      读外参（phi/t/h），带 measured 闸门
    5. check_resolution(...)      帧尺寸必须等于 H 标定的分辨率

注意：板系不是车系。p_B = R(phi) * p_G + t，phi/t 必须实测（docs/接口契约.md §3）。
2026-11-05 补：外参从命令行挪到 config/extrinsics.yaml，未实测时默认**拒绝**发车系
（占位 0/0 只会让下游把板系当车系用，而且看不出来）；分辨率不一致直接拒跑。
"""
import ast
import math
import os

import numpy as np

# 约定的内参文件位置（calib_intr.py 的默认 -out 就是这里）
INTRINSICS_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                               "config", "camera_intrinsics.yaml")


def _parse_scalar(text):
    """把 YAML 里的一行值转成 Python 值。不依赖 PyYAML（Pi 上省一个依赖）。

    支持: 整数/浮点/列表/true/false/null/裸字符串。"false" 必须变成 False，
    不能留成字符串 'false' —— 那会让 `if ext["measured"]:` 永远为真。
    """
    s = text.strip()
    if not s:
        return None
    low = s.lower()
    if low in ("true", "yes", "on"):
        return True
    if low in ("false", "no", "off"):
        return False
    if low in ("null", "none", "~"):
        return None
    try:
        return ast.literal_eval(s)
    except (ValueError, SyntaxError):
        return s


# 旧名字保留（calib 相关代码/测试可能按这个 import）
_parse_list = _parse_scalar


def _read_minimal_yaml(path):
    """读"顶层 key: value + 列表行"这种子集的 yaml。返回 dict（值为 _parse_scalar 结果）。"""
    meta = {}
    rows = []
    with open(path, "r", encoding="utf-8") as f:
        for raw in f:
            s = raw.strip()
            if not s or s.startswith("#") or s == "H:":
                continue
            if s.startswith("- ["):
                rows.append(ast.literal_eval(s[2:]))
                continue
            if ":" in s:
                k, v = s.split(":", 1)
                meta[k.strip()] = _parse_scalar(v)
    if rows:
        meta["_rows"] = rows
    return meta


def read_config(path):
    """读"一级嵌套 + 标量"的 YAML 子集：给 config/cameras.yaml 这类小配置用。

    支持两种写法（可混用，缩进用空格）：
        section:
          key: value
        key: value
    不支持多级嵌套、锚点、多行字符串——这里不需要，缺了也能一眼看出来。

    为什么不直接用 PyYAML：Pi 上少一个依赖，且现有标定文件都是这个子集
    （同 _read_minimal_yaml 的取舍；那个是扁平的，这个多一层 section）。
    """
    out, section = {}, None
    with open(path, "r", encoding="utf-8") as f:
        for raw in f:
            line = raw.rstrip("\r\n")
            s = line.strip()
            if not s or s.startswith("#"):
                continue
            indented = line[:1].isspace()
            if not indented and s.endswith(":"):
                section = s[:-1].strip()
                out.setdefault(section, {})
                continue
            if ":" not in s:
                continue
            key, val = s.split(":", 1)
            value = _parse_scalar(val)
            if indented and section is not None:
                out[section][key.strip()] = value
            else:
                section = None
                out[key.strip()] = value
    return out


def load_homography(path):
    """读 calib_h.py 生成的 homography.yaml（不依赖 PyYAML）。"""
    meta = _read_minimal_yaml(path)
    rows = meta.pop("_rows", [])
    if len(rows) != 3:
        raise ValueError("H 矩阵不完整（需要 3 行），文件: %s" % path)
    meta["H"] = np.array(rows, np.float64)
    return meta


def load_intrinsics(path=None):
    """读 calib_intr.py 生成的 camera_intrinsics.yaml（不依赖 PyYAML）。

    返回 dict：K 3x3 / D 5 个 / resolution / rms_px / date / path；文件不存在返回 None
    （调用方决定是"没有内参也能跑"还是"必须硬停"）。
    """
    path = path or INTRINSICS_PATH
    if not os.path.exists(path):
        return None
    raw = _read_minimal_yaml(path)
    rows = raw.pop("_rows", [])
    if len(rows) != 3:
        raise ValueError("内参 K 不完整（需要 3 行），文件: %s" % path)
    D = raw.get("D")
    if D is None:
        raise ValueError("内参文件缺 D（畸变系数），文件: %s" % path)
    return {
        "K": np.array(rows, np.float64),
        "D": np.array(D, np.float64).reshape(-1, 1),
        "resolution": raw.get("resolution"),
        "rms_px": raw.get("rms_px"),
        "date": raw.get("date"),
        "board": raw.get("board"),
        "path": path,
    }


def undistort_frame(frame, intr):
    """按内参去畸变。intr 为 None 时原样返回（保持"没有内参也能跑"）。"""
    if intr is None:
        return frame
    import cv2  # 只有真要算的时候才依赖 cv2，纯几何测试不需要
    return cv2.undistort(frame, intr["K"], intr["D"])


def check_intrinsics(meta, intr, frame_shape=None):
    """H 与内参是否配套。返回 (ok, msg)。

    为什么要校验：H 若是在"去畸变后的图"上标的，而运行时拿原始帧去乘 H，
    mm 会整体偏，而且**不报错**——这是最难查的一类 bug（同 check_resolution 的动机）。
    """
    wants = bool(meta.get("undistort"))
    if not wants:
        return True, "H 是在原始图上标的（不做去畸变）"
    if intr is None:
        return False, ("H 记录 undistort: true，但找不到内参文件 %s："
                       "运行时不能跳过去畸变" % INTRINSICS_PATH)
    hres = meta.get("resolution")
    ires = intr.get("resolution")
    if hres and ires and [int(v) for v in hres] != [int(v) for v in ires]:
        return False, ("H 分辨率 %s ≠ 内参分辨率 %s：换分辨率后两者都要重标"
                       % (hres, ires))
    if frame_shape is not None and ires:
        fh, fw = int(frame_shape[0]), int(frame_shape[1])
        if (fw, fh) != (int(ires[0]), int(ires[1])):
            return False, ("帧 %dx%d ≠ 内参分辨率 %s" % (fw, fh, ires))
    return True, ("去畸变已启用（内参 RMS %.3f px, %s）"
                  % (float(intr.get("rms_px") or 0.0), intr.get("date")))


def require_intrinsics(meta, intr, frame_shape=None):
    """check_intrinsics 的抛异常版本。"""
    ok, msg = check_intrinsics(meta, intr, frame_shape)
    if not ok:
        raise SystemExit("[内参校验失败] " + msg)
    return msg


def maybe_undistort(frame, meta, intr):
    """按 H 的记录决定要不要去畸变。返回 (frame, applied)。"""
    if not meta.get("undistort"):
        return frame, False
    if intr is None:
        raise SystemExit("[内参校验失败] H 记录 undistort: true，但没读到内参文件。"
                         "用 --intr 指定，或重标一个不做去畸变的 H。")
    return undistort_frame(frame, intr), True


def load_extrinsics(path):
    """读 config/extrinsics.yaml —— 板系 -> 激光点车系 的 2D 刚体 + 相机高度。

    返回 dict：
        measured  bool   是否实测过（false = 车系坐标不可信）
        phi_rad   float  板系 -> 车系 旋转
        tx_mm     float  平移 x
        ty_mm     float  平移 y
        h_mm      float  相机到标定平面的高度（运行时/升降当前值）
        h_calib_mm float 标 H 时的高度
    文件不存在时抛 FileNotFoundError（调用方决定是占位还是拒绝）。
    """
    raw = _read_minimal_yaml(path)
    ext = {
        "measured": bool(raw.get("measured", False)),
        "phi_rad": float(raw.get("phi_rad", 0.0) or 0.0),
        "tx_mm": float(raw.get("tx_mm", 0.0) or 0.0),
        "ty_mm": float(raw.get("ty_mm", 0.0) or 0.0),
        "h_mm": raw.get("h_mm"),
        "h_calib_mm": raw.get("h_calib_mm"),
        "path": path,
    }
    ext["h_mm"] = float(ext["h_mm"]) if ext["h_mm"] is not None else None
    ext["h_calib_mm"] = float(ext["h_calib_mm"]) if ext["h_calib_mm"] is not None else None
    return ext


def require_extrinsics(ext, allow_placeholder=False):
    """外参闸门。返回 (ok, msg)；ok=False 时调用方必须停。

    为什么要有这个闸门：占位 phi=0/t=0 发出去的坐标是"板系"，但协议里写的是
    "激光点车系 mm"，下游（位置环/机械臂）会当真值用，而且**看不出来**。
    """
    if ext is None:
        if allow_placeholder:
            return True, "无外参文件，按占位 phi=0 t=(0,0) 发（只允许调试）"
        return False, ("没有外参文件：发出去的是板系，不是激光点车系。"
                       "先写 config/extrinsics.yaml（可先留空），"
                       "或加 --allow-placeholder-extrinsic 只做链路调试。")
    if ext.get("measured"):
        return True, ("外参已实测 phi=%+.4f rad  t=(%+.1f, %+.1f) mm  h=%s mm"
                      % (ext["phi_rad"], ext["tx_mm"], ext["ty_mm"],
                         "?" if ext["h_mm"] is None else "%.0f" % ext["h_mm"]))
    if allow_placeholder:
        return True, ("外参未实测（measured: false），按占位 phi=0 t=(0,0) 发 —— "
                      "坐标是板系，只允许调试")
    return False, ("外参未实测（%s 里 measured: false）：发出去的是板系，不是激光点车系，"
                   "差一个安装角和杆臂。实测后把 measured 改成 true，"
                   "或加 --allow-placeholder-extrinsic 只做链路调试。" % ext.get("path"))


def check_resolution(meta, frame_shape):
    """帧尺寸必须 = homography.yaml 的 resolution。返回 (ok, msg)。

    为什么单列一个函数：相机协商成 640×480（measure_fov v2 就踩过）时，H 照算，
    mm 整体错但**不报错**，是最难查的一类 bug。
    """
    res = meta.get("resolution")
    if not res:
        return True, "H 里没写 resolution，跳过尺寸校验（建议重标补上）"
    try:
        rw, rh = int(res[0]), int(res[1])
    except (TypeError, ValueError, IndexError):
        return True, "H 的 resolution 格式不对（%r），跳过尺寸校验" % (res,)
    h, w = int(frame_shape[0]), int(frame_shape[1])
    if (w, h) == (rw, rh):
        return True, "帧 %dx%d 与 H 标定分辨率一致" % (w, h)
    return False, ("帧 %dx%d ≠ H 标定分辨率 %dx%d：像素→mm 会整体错。"
                   "把相机分辨率调回，或按当前分辨率重标 config/homography.yaml"
                   % (w, h, rw, rh))


def require_resolution(meta, frame_shape):
    """check_resolution 的抛异常版本：不一致直接 SystemExit，绝不带病往下跑。"""
    ok, msg = check_resolution(meta, frame_shape)
    if not ok:
        raise SystemExit("[分辨率校验失败] " + msg)
    return msg


def px_to_board(H, u, v):
    """像素 (u,v) -> 标定板系 mm (x,y)。"""
    p = H @ np.array([float(u), float(v), 1.0])
    if abs(p[2]) < 1e-12:
        raise ZeroDivisionError("pixel maps to infinity")
    return float(p[0] / p[2]), float(p[1] / p[2])


def board_to_car(pt, phi_rad=0.0, t_mm=(0.0, 0.0)):
    """板系 mm -> 激光点车系 mm：p_B = R(phi)·p_G + t。"""
    c, s = math.cos(float(phi_rad)), math.sin(float(phi_rad))
    x, y = float(pt[0]), float(pt[1])
    return (c * x - s * y + float(t_mm[0]),
            s * x + c * y + float(t_mm[1]))


def local_mm_per_px(meta, u, v, step=10.0):
    """某像素位置附近的局部尺度（mm/px），用于把像素半径换成毫米。"""
    H = meta["H"]
    x0, y0 = px_to_board(H, u, v)
    x1, y1 = px_to_board(H, u + step, v)
    return math.hypot(x1 - x0, y1 - y0) / step


def describe(meta):
    """一行摘要，方便打印。"""
    res = meta.get("resolution")
    return ("res=%s  h_calib=%s mm  board=%s  optical_axis=%s  holdout_max=%s mm"
            % (res, meta.get("h_calib_mm"), meta.get("board_size_mm"),
               meta.get("optical_axis"), meta.get("holdout_max_mm")))
