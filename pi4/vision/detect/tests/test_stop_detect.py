#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_stop_detect.py -- 静止判定自检

覆盖：
    * is_stopped：静止 / 匀速移动 / 抖动在阈值内 / 点数不足
    * StopDetector：样本不足返回 None、静止判定、移动判定
    * 断流清空历史、时间不前进不推进窗口
    * 非法参数拒绝

用法: python3 tests/test_stop_detect.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

import stop_detect as sd  # noqa: E402


def check(name, cond, detail=""):
    print("[%s] %-32s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def expect_value_error(fn):
    try:
        fn()
    except ValueError:
        return True
    return False


def main():
    ok = True

    # is_stopped 基础
    ok &= check("static_points", sd.is_stopped([(100, 100), (100.5, 99.8), (99.7, 100.2)]))
    ok &= check("moving_points", not sd.is_stopped([(100, 100), (103, 100), (106, 100)]))
    ok &= check("jitter_within_tol", sd.is_stopped([(100, 100), (100.8, 100.8)], tol_px=2.0))
    ok &= check("jitter_over_tol", not sd.is_stopped([(100, 100), (104, 100)], tol_px=2.0))
    ok &= check("single_point_false", not sd.is_stopped([(100, 100)]))
    ok &= check("bad_tol", expect_value_error(lambda: sd.is_stopped([(0, 0), (1, 1)], 0)))

    # StopDetector：样本不足
    det = sd.StopDetector(tol_px=2.0, window_s=0.25, min_frames=4)
    states = [det.update(i * 0.033, 100, 100) for i in range(3)]
    ok &= check("insufficient_samples", all(s is None for s in states), str(states))
    s = det.update(3 * 0.033, 100, 100)
    ok &= check("stopped_after_min_frames", s is True, str(s))

    # 移动
    det = sd.StopDetector(tol_px=2.0, window_s=0.25, min_frames=4)
    last = None
    for i in range(6):
        last = det.update(i * 0.033, 100 + i * 3.0, 100)
    ok &= check("moving_is_false", last is False, str(last))

    # 抖动（在阈值内）应判静止（只看 u 方向 ±1 px：直径 2 px）
    det = sd.StopDetector(tol_px=2.0, window_s=0.25, min_frames=4)
    last = None
    for i, du in enumerate([0, 1.0, -1.0, 0.5, -0.5, 0.8]):
        last = det.update(i * 0.033, 100 + du, 100)
    ok &= check("jitter_is_stopped", last is True, str(last))

    # 断流：间隔超过 gap_s 后清空历史，重新攒样本
    det = sd.StopDetector(tol_px=2.0, window_s=0.5, min_frames=4, gap_s=0.4)
    for i in range(4):
        det.update(i * 0.033, 100, 100)
    s1 = det.update(1.0, 100, 100)        # 断流后第一帧
    ok &= check("gap_resets", s1 is None, str(s1))

    # lost：清空后可重新判定
    det = sd.StopDetector(tol_px=2.0, window_s=0.5, min_frames=3)
    for i in range(3):
        det.update(i * 0.033, 100, 100)
    det.lost()
    ok &= check("lost_clears", det.samples == 0, str(det.samples))

    # 时间不前进：不推进窗口
    det = sd.StopDetector(tol_px=2.0, window_s=0.5, min_frames=3)
    for i in range(3):
        det.update(i * 0.033, 100, 100)
    n_before = det.samples
    det.update(0.0, 100, 100)             # 时间倒退
    ok &= check("time_not_advancing", det.samples == n_before, str(det.samples))

    # 非法参数
    ok &= check("reject_bad_tol", expect_value_error(lambda: sd.StopDetector(tol_px=0)))
    ok &= check("reject_bad_window", expect_value_error(lambda: sd.StopDetector(window_s=0)))
    ok &= check("reject_bad_min_frames", expect_value_error(lambda: sd.StopDetector(min_frames=1)))

    print("\n%s" % ("全部通过" if ok else "有失败项"))
    return ok


if __name__ == "__main__":
    sys.exit(0 if main() else 1)
