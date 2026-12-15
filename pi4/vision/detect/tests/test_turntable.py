#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_turntable.py -- 转盘方向判定的离线回归（纯合成序列，不需要相机/图片）

覆盖：
    1. 静止 + 抖动            -> rot=0，不误报方向
    2. cw，6/8/10 s 每圈      -> 方向正确，0.3 s 内出结论
    3. ccw                    -> 方向正确
    4. 整块平移（车在动）      -> 共同分量抵消，不误判
    5. 盘心慢漂移 ±8 px        -> 不误判（盘心噪声是慢变的，见模块说明）
    6. 换块（颜色变/位置跳变） -> 不产生伪方向
    7. 断流 0.5 s             -> 窗口清空，重新攒样本
    8. dir_sign=-1            -> 方向整体翻转（相机装反的标定口）
    9. 停转后                 -> rot=0，但方向记忆保留；超 TTL 降级 na
   10. 样本不足               -> conf=0
   11. 参数校验               -> 非法构造参数抛 ValueError
   12. B 路径（无盘心降级）    -> 块心横向移动判向、free_sign 翻转、
                                 纵向位移不算证据、静止不误报、切路径保方向记忆
   13. B 锁存保护              -> 车动不覆盖，TTL 到期可重锁
   14. 时间异常                -> 重复帧、乱序帧和无效时钟不续期，正常新帧可恢复

用法：python3 tests/test_turntable.py   （PASS/FAIL 逐项打印，全过返回 0）
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import detect_turntable as dt  # noqa: E402

FPS = 30.0
R_PX = 150.0
CENTER = (640.0, 360.0)
T0 = 1000.0


def stream(omega_deg_s, seconds, dir_sign=1, jitter_px=0.2, offset=(0.0, 0.0),
           drift_px=0.0, drift_hz=0.2, pull=None, color=1, t0=T0, fps=FPS):
    """生成 (t, uc, vc, u, v, color) 序列。

    omega_deg_s > 0 表示屏幕上顺时针（图像 v 向下时 theta 增大）；
    dir_sign 由调用方传给 tracker，这里只负责几何。
    """
    n = int(round(seconds * fps))
    omega = math.radians(omega_deg_s)
    for k in range(n):
        t = t0 + k / fps
        theta = omega * (t - t0)
        # 盘心：慢漂移（正弦，幅度 drift_px，相位跟 t0 走，和 theta 同基准）+ 整块平移 offset
        dx = drift_px * math.sin(2 * math.pi * drift_hz * (t - t0))
        uc = CENTER[0] + offset[0] + dx
        vc = CENTER[1] + offset[1]
        u = uc + R_PX * math.cos(theta)
        v = vc + R_PX * math.sin(theta)
        # 抖动：每帧独立小噪声（对应实测 0.1~0.3 px/帧）
        jx = jitter_px * math.sin(12.9898 * k)
        jy = jitter_px * math.cos(78.233 * k)
        u += jx
        v += jy
        c = color if pull is None else pull(k)
        yield t, uc, vc, u, v, c


def run(tracker, frames):
    """把序列喂进 tracker，返回 [(t, rot, dir, conf), ...]。"""
    out = []
    for t, uc, vc, u, v, c in frames:
        rot, d, conf = tracker.update(t, uc, vc, u, v, color=c)
        out.append((t, rot, d, conf))
    return out


def first_decision(out):
    """第一个 conf>0 且 rot=1 的时刻。"""
    for t, rot, d, conf in out:
        if rot == 1 and conf > 0:
            return t
    return None


def free_stream(du_per_frame, seconds, dv_per_frame=0.0, jitter_px=0.2,
                color=1, t0=T0, fps=FPS):
    """B 路径用：只给块心绝对位置，没有盘心。du>0 = 块心向 +u 移动。"""
    n = int(round(seconds * fps))
    u, v = CENTER[0], CENTER[1]
    for k in range(n):
        t = t0 + k / fps
        u += du_per_frame
        v += dv_per_frame
        jx = jitter_px * math.sin(12.9898 * k)
        jy = jitter_px * math.cos(78.233 * k)
        yield t, u + jx, v + jy, color


def run_free(tracker, frames):
    """喂 B 路径（无盘心），返回 [(t, rot, dir, conf), ...]。"""
    out = []
    for t, u, v, c in frames:
        rot, d, conf = tracker.update_no_center(t, u, v, color=c)
        out.append((t, rot, d, conf))
    return out


def check(name, cond, detail=""):
    print("[%s] %-30s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def main():
    ok = True

    # ---------------------------------------------------------------- 1 静止
    tk = dt.TurntableTracker()
    out = run(tk, stream(0.0, 1.0))
    seen_dirs = {d for _, rot, d, conf in out if rot == 1}
    ok &= check("still_no_false_direction", not seen_dirs,
                "误报方向: %s" % sorted(seen_dirs) if seen_dirs else "无")
    ok &= check("still_conf_high", out[-1][3] >= 0.5, "conf=%.2f" % out[-1][3])
    ok &= check("still_dir_na", out[-1][2] == dt.NA, "dir=%s" % out[-1][2])

    # ---------------------------------------------------------------- 2 cw
    for period_s in (6.0, 8.0, 10.0):
        om = 360.0 / period_s
        tk = dt.TurntableTracker()
        out = run(tk, stream(om, 1.0))
        t_first = first_decision(out)
        latency = None if t_first is None else (t_first - T0)
        dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
        ok &= check("cw_%.0fs_per_rev_direction" % period_s,
                    dirs == {dt.CW}, "dirs=%s" % sorted(dirs))
        ok &= check("cw_%.0fs_per_rev_latency" % period_s,
                    latency is not None and latency <= 0.3,
                    "首个结论 %.3f s" % (latency if latency is not None else -1))

    # ---------------------------------------------------------------- 3 ccw
    tk = dt.TurntableTracker()
    out = run(tk, stream(-360.0 / 8.0, 1.0))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("ccw_direction", dirs == {dt.CCW}, "dirs=%s" % sorted(dirs))

    # ---------------------------------------------------------------- 4 整块平移
    # 车在动：盘心与块心同向平移，相对向量不变 -> 不能判成转动
    frames = []
    for k, (t, uc, vc, u, v, c) in enumerate(stream(0.0, 0.6)):
        frames.append((t, uc + 20.0 * k, vc, u + 20.0 * k, v, c))
    tk = dt.TurntableTracker()
    out = run(tk, frames)
    bad = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("common_mode_translation", not bad, "误报: %s" % sorted(bad) if bad else "无")

    # ---------------------------------------------------------------- 5 盘心慢漂移
    tk = dt.TurntableTracker()
    out = run(tk, stream(0.0, 2.0, drift_px=8.0))
    bad = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("disk_center_slow_drift", not bad, "误报: %s" % sorted(bad) if bad else "无")

    # ---------------------------------------------------------------- 6 换块
    # 前 0.5 s 静止，然后颜色换成另一个、位置跳到另一边（下一块进画）
    def pull(k):
        return 1 if k < 15 else 2
    tk = dt.TurntableTracker()
    frames = list(stream(0.0, 0.5, color=1))
    frames += [(t, uc, vc, CENTER[0] + R_PX * math.cos(math.pi), CENTER[1],
                2) for t, uc, vc, u, v, c in stream(0.0, 0.5)]
    out = run(tk, frames)
    bad = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("block_swap_no_fake_direction", not bad,
                "误报: %s" % sorted(bad) if bad else "无")

    # ---------------------------------------------------------------- 7 断流
    tk = dt.TurntableTracker()
    frames = list(stream(0.0, 0.4))
    gap = 0.5
    frames += [(t + gap, uc, vc, u, v, c) for t, uc, vc, u, v, c in stream(0.0, 0.4, dir_sign=1)]
    out = run(tk, frames)
    # 断流后的第一帧不许继承断流前的历史
    ok &= check("gap_clears_window", out[12][3] == 0.0 or out[12][2] == dt.NA,
                "rot=%d dir=%s conf=%.2f" % (out[12][1], out[12][2], out[12][3]))

    # ---------------------------------------------------------------- 8 dir_sign
    tk = dt.TurntableTracker(dir_sign=-1)
    out = run(tk, stream(360.0 / 8.0, 1.0))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("dir_sign_flips", dirs == {dt.CCW}, "dirs=%s" % sorted(dirs))

    # ---------------------------------------------------------------- 9 停转后保留方向
    tk = dt.TurntableTracker()
    frames = list(stream(360.0 / 6.0, 0.6))
    last_t = frames[-1][0]
    t_end, uc, vc, u, v, c = frames[-1]
    frames += [(t_end + k / FPS, uc, vc, u, v, c) for k in range(1, 19)]
    out = run(tk, frames)
    ok &= check("direction_retained_after_stop",
                out[-1][1] == 0 and out[-1][2] == dt.CW,
                "rot=%d dir=%s" % (out[-1][1], out[-1][2]))
    ok &= check("direction_ttl_expires",
                tk.direction(now=last_t + 3600.0) == dt.NA,
                "dir=%s" % tk.direction(now=last_t + 3600.0))

    # ---------------------------------------------------------------- 10 样本不足
    tk = dt.TurntableTracker()
    rot, d, conf = tk.update(T0, CENTER[0], CENTER[1], CENTER[0] + R_PX, CENTER[1])
    ok &= check("insufficient_samples_conf0", conf == 0.0 and d == dt.NA,
                "rot=%d dir=%s conf=%.2f" % (rot, d, conf))

    # ---------------------------------------------------------------- 11 参数校验
    bad_params = 0
    for kwargs in ({"window_s": 0}, {"min_frames": 1}, {"move_px": 0},
                   {"jump_px": 1.0, "move_px": 2.0}, {"dir_sign": 0},
                   {"free_sign": 0}, {"dir_ttl_s": 0}, {"agree_min": 0.0}):
        try:
            dt.TurntableTracker(**kwargs)
        except ValueError:
            bad_params += 1
    ok &= check("invalid_params_raise", bad_params == 8, "%d/8" % bad_params)

    # ---------------------------------------------------------------- 12 B 路径
    # 盘心不可用时的降级：只看块心横向移动（前提：车停稳）
    tk = dt.TurntableTracker()
    out = run_free(tk, free_stream(+6.0, 1.0))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    t_first = first_decision(out)
    ok &= check("free_cw_direction", dirs == {dt.CW}, "dirs=%s" % sorted(dirs))
    ok &= check("free_cw_latency", t_first is not None and (t_first - T0) <= 0.3,
                "首个结论 %.3f s" % ((t_first - T0) if t_first else -1))
    ok &= check("free_mode_reported", tk.mode == dt.MODE_FREE, "mode=%s" % tk.mode)

    tk = dt.TurntableTracker()
    out = run_free(tk, free_stream(-6.0, 1.0))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_ccw_direction", dirs == {dt.CCW}, "dirs=%s" % sorted(dirs))

    tk = dt.TurntableTracker(free_sign=-1)
    out = run_free(tk, free_stream(+6.0, 1.0))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_sign_flips", dirs == {dt.CCW}, "dirs=%s" % sorted(dirs))

    # 纵向为主的位移不算方向证据（相机俯仰/换块，不是转盘切向）
    tk = dt.TurntableTracker()
    out = run_free(tk, free_stream(0.0, 1.0, dv_per_frame=+6.0))
    bad = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_vertical_not_direction", not bad, "误报: %s" % sorted(bad) if bad else "无")

    # 静止 + 抖动：不误报
    tk = dt.TurntableTracker()
    out = run_free(tk, free_stream(0.0, 1.0))
    bad = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_still_no_direction", not bad, "误报: %s" % sorted(bad) if bad else "无")

    # 切路径清窗口但保方向记忆
    tk = dt.TurntableTracker()
    run(tk, stream(360.0 / 6.0, 0.6))            # 先走 A 路径判出 cw
    ok &= check("switch_keeps_direction_before", tk.direction() == dt.CW,
                "dir=%s" % tk.direction())
    run_free(tk, free_stream(0.0, 0.2, t0=T0 + 1.0))   # 切到 B 路径（静止，时间接续）
    ok &= check("switch_clears_window", tk.samples <= 8, "samples=%d" % tk.samples)
    ok &= check("switch_keeps_direction_after", tk.direction() == dt.CW,
                "dir=%s" % tk.direction())

    # ---------------------------------------------------------------- 13 B 锁存一次不覆盖
    # 车体移动会污染块心绝对位移（B 路径）；锁存过一次之后不许被反向伪方向覆盖
    tk = dt.TurntableTracker()
    run_free(tk, free_stream(+6.0, 0.5))
    ok &= check("free_latch_first", tk.direction() == dt.CW, "dir=%s" % tk.direction())

    out = run_free(tk, free_stream(-6.0, 0.6, t0=T0 + 1.5))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_no_overwrite", dirs == {dt.CW},
                "dirs=%s（车动伪方向不应覆盖已锁存方向）" % sorted(dirs))

    # A 路径（相对盘心）免疫平移，允许改写
    tk = dt.TurntableTracker()
    run(tk, stream(360.0 / 6.0, 0.5))
    ok &= check("center_latch_first", tk.direction() == dt.CW, "dir=%s" % tk.direction())
    run(tk, stream(-360.0 / 6.0, 0.6, t0=T0 + 1.5))
    ok &= check("center_may_overwrite", tk.direction() == dt.CCW,
                "dir=%s（A 路径应能改写）" % tk.direction())

    # TTL 过期后 B 允许重新锁存（记忆视为空）
    tk = dt.TurntableTracker(dir_ttl_s=1.0)
    run_free(tk, free_stream(+6.0, 0.5))
    out = []
    for t, u, v, c in free_stream(-6.0, 0.6, t0=T0 + 1.5):
        rot, d, conf = tk.update_no_center(t, u, v, color=c, now=t + 2.0)  # now 已超 TTL
        out.append((t, rot, d, conf))
    dirs = {d for _, rot, d, conf in out if rot == 1 and conf > 0}
    ok &= check("free_relatch_after_ttl", dirs == {dt.CCW}, "dirs=%s" % sorted(dirs))

    # conf 语义：锁存后返回"记忆方向"时，conf 取锁存时的值，不是本次窗口的 agree
    # （本次窗口可能正被车体运动污染，拿它的 agree 给旧方向背书会错配）
    tk = dt.TurntableTracker(agree_min=0.5)
    run_free(tk, free_stream(+6.0, 0.5))
    c_latch = tk._last_conf
    mixed = []
    for k, (t, u, v, c) in enumerate(free_stream(+6.0, 0.3, t0=T0 + 1.5)):
        mixed.append((t, u + (0.0 if k % 2 == 0 else 12.0), v, c))   # 交替跳变 → 方向混合
    out = run_free(tk, mixed)
    confs = {round(conf, 9) for _, rot, d, conf in out if rot == 1 and d == dt.CW}
    ok &= check("free_conf_is_latched",
                bool(confs) and all(abs(x - round(c_latch, 9)) < 1e-9 for x in confs),
                "latch=%.3f 返回=%s" % (c_latch, sorted(confs)))

    # 14 采样时刻 t 与判断 TTL 的 now 分开。旧样本不能在到达时重新投票。
    for mode in (dt.MODE_CENTER, dt.MODE_FREE):
        for label, offset in (("duplicate", 0.), ("reordered", -0.01)):
            tk = dt.TurntableTracker()
            if mode == dt.MODE_CENTER:
                feed = tk.update
                frames = list(stream(60., 4 / FPS))
                fresh = stream(-60., 4 / FPS, t0=T0 + 9.)
            else:
                feed = tk.update_no_center
                frames = list(free_stream(6., 4 / FPS))
                fresh = free_stream(-6., 4 / FPS, t0=T0 + 9.)
            for frame in frames:
                locked = feed(*frame)
            last, *coords = frames[-1]
            name = f"{mode}_{label}"
            within = feed(last + offset, *coords, now=last + 1.)
            expired = last + tk.dir_ttl_s + .01
            ok &= check(name + "_no_refresh",
                        locked == (1, dt.CW, 1.) and within == (0, dt.CW, 0.)
                        and tk.direction(expired) == dt.NA, str((locked, within)))
            late = feed(last + offset, *coords, now=expired)
            ok &= check(name + "_no_relatch",
                        late == (0, dt.NA, 0.) and tk.direction(expired) == dt.NA
                        and tk.samples == len(frames), str(late))
            recovery = [feed(*frame) for frame in fresh]
            ok &= check(name + "_fresh_window",
                        recovery[:-1] == [(0, dt.NA, 0.)] * 3
                        and recovery[-1] == (1, dt.CCW, 1.), str(recovery))

    tk = dt.TurntableTracker()
    run_free(tk, free_stream(6., 3 / FPS))
    for bad_now in (math.nan, math.inf, -math.inf):
        result = tk.update_no_center(T0 + .1, 664., 360., now=bad_now)
        ok &= check(f"invalid_now_{bad_now}", result == (0, dt.NA, 0.) and tk.samples == 3)
    ok &= check("valid_after_invalid_now",
                tk.update_no_center(T0 + .1, 664., 360.) == (1, dt.CW, 1.))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
