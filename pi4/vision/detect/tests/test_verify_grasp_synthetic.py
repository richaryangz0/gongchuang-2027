#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_verify_grasp_synthetic.py -- 抓取校验（grasp_ok）的无相机自检

覆盖:
    1. 基线未建立        -> 前 base_frames 帧不产出行（conf=0）
    2. 抓到了            -> 面积稳定，持续 ok=1，conf 接近 1
    3. 没抓到            -> 面积缩到 55%，翻成 ok=0
    4. 出画              -> 连续丢帧超容限后判 ok=0
    5. 单帧漏检          -> 容限内不发声，恢复后不丢基线
    6. 噪声              -> 半径 ±10% 抖动不误判
    7. 双块              -> 只跟 focus 指定的那块，另一块远走不影响
    8. 阈值边界          -> 比值卡在 shrink_ratio 之上仍判 1
    9. 参数校验          -> 非法构造参数抛 ValueError
    10. 遮挡容差         -> 开启 occlusion_tol 后带内仍判 1，但 conf 不满

不需要相机/图片，也不 import cv2：本模块只吃带 u/v/r_px/cid/conf 的对象。

用法: python3 tests/test_verify_grasp_synthetic.py
"""
from collections import namedtuple
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

import verify_grasp as vg  # noqa: E402

Fake = namedtuple("Fake", "cid u v r_px conf")

BASE_R = 40.0
FOCUS = (640.0, 360.0)


def blk(r_px=BASE_R, u=640.0, v=360.0, cid=1, conf=0.9):
    return Fake(cid=cid, u=u, v=v, r_px=r_px, conf=conf)


def check(name, cond, detail=""):
    print("[%s] %-28s %s" % ("PASS" if cond else "FAIL", name, detail))
    return cond


def feed(tk, radii, t0=1000.0, fps=30.0, focus=FOCUS):
    out = []
    for k, r in enumerate(radii):
        out.append(tk.update(t0 + k / fps, [blk(r)] if r is not None else [], focus=focus))
    return out


def main():
    ok = True

    # ---------------------------------------------------------------- 1 基线未建立
    tk = vg.VerifyGraspTracker(base_frames=5)
    out = feed(tk, [BASE_R] * 7)
    early = out[:5]
    ok &= check("baseline_not_ready",
                all(o == (None, 0.0) for o in early) and out[6][0] == 1,
                "前5帧=%s 第7帧=%s" % (early[0], out[6]))

    # ---------------------------------------------------------------- 2 抓到了
    tk = vg.VerifyGraspTracker(base_frames=5)
    out = feed(tk, [BASE_R] * 6 + [BASE_R] * 20)
    verdicts = [o for o in out[6:]]
    ok &= check("grabbed_stable",
                verdicts and all(o[0] == 1 for o in verdicts)
                and min(o[1] for o in verdicts) > 0.95,
                "ok=%s conf_min=%.2f" % (sorted({o[0] for o in verdicts}),
                                         min(o[1] for o in verdicts)))

    # ---------------------------------------------------------------- 3 没抓到：面积缩到 55%
    tk = vg.VerifyGraspTracker(base_frames=5)
    out = feed(tk, [BASE_R] * 6 + [BASE_R * 0.55] * 10)
    after = [o for o in out[6:] if o[0] is not None]
    first_fail = next((i for i, o in enumerate(after) if o[0] == 0), None)
    # 中位数滤波有 recent_frames 帧的滞后，允许 <=3 帧延迟，之后必须稳定判 0
    ok &= check("not_grabbed_shrink",
                first_fail is not None and first_fail <= 3
                and all(o[0] == 0 for o in after[first_fail:]),
                "翻判延迟=%s 帧 conf_max=%.2f" % (first_fail,
                                                  max(o[1] for o in after[first_fail:] or [(0, 0)])))

    # ---------------------------------------------------------------- 4 出画
    tk = vg.VerifyGraspTracker(base_frames=5, miss_tol=2)
    out = feed(tk, [BASE_R] * 6 + [None] * 6)
    miss = out[6:]
    ok &= check("lost_after_tol",
                [o[0] for o in miss[:2]] == [None, None] and miss[-1][0] == 0,
                "前2帧=%s 末帧=%s" % ([o[0] for o in miss[:2]], miss[-1]))

    # ---------------------------------------------------------------- 5 单帧漏检不丢基线
    tk = vg.VerifyGraspTracker(base_frames=5, miss_tol=2)
    out = feed(tk, [BASE_R] * 6 + [None] + [BASE_R] * 6)
    gap = out[6]
    after = [o for o in out[7:] if o[0] is not None]
    ok &= check("single_miss_tolerated",
                gap[0] is None and after and all(o[0] == 1 for o in after)
                and tk.baseline == BASE_R,
                "漏检帧=%s 恢复后=%s 基线=%.1f" % (gap, sorted({o[0] for o in after}),
                                                tk.baseline or -1))

    # ---------------------------------------------------------------- 6 噪声
    tk = vg.VerifyGraspTracker(base_frames=5)
    noisy = [BASE_R, BASE_R * 0.9, BASE_R * 1.1, BASE_R * 0.95, BASE_R * 1.05,
             BASE_R * 0.92, BASE_R * 1.08] * 3
    out = feed(tk, noisy)
    after = [o for o in out[6:] if o[0] is not None]
    ok &= check("noise_no_false_fail",
                after and all(o[0] == 1 for o in after),
                "ok=%s" % sorted({o[0] for o in after}))

    # ---------------------------------------------------------------- 7 双块
    tk = vg.VerifyGraspTracker(base_frames=5)
    ok = ok and True
    seq = []
    for k in range(20):
        u_main = 640.0 + 0.3 * k            # 中心块轻微漂移
        u_side = 200.0 + 6.0 * k            # 另一块快速走开且变小
        r_side = max(5.0, BASE_R - 2.0 * k)
        seq.append(tk.update(1000 + k / 30.0, [blk(BASE_R, u_main), blk(r_side, u_side, cid=2)],
                             focus=FOCUS))
    after = [o for o in seq[6:] if o[0] is not None]
    ok &= check("two_blocks_track_focus",
                after and all(o[0] == 1 for o in after),
                "ok=%s（远走的侧块不应把结论带成 0）" % sorted({o[0] for o in after}))

    # ---------------------------------------------------------------- 8 阈值边界
    tk = vg.VerifyGraspTracker(base_frames=5, shrink_ratio=0.6)
    out = feed(tk, [BASE_R] * 6 + [BASE_R * 0.62] * 6)
    after = [o for o in out[6:] if o[0] is not None]
    ok &= check("ratio_at_threshold_is_pass",
                after and all(o[0] == 1 for o in after),
                "比值0.62/阈值0.60 -> ok=%s" % sorted({o[0] for o in after}))

    # ---------------------------------------------------------------- 9 参数校验
    bad = [dict(base_frames=1), dict(shrink_ratio=0.0), dict(shrink_ratio=1.0),
           dict(track_px=0), dict(recent_frames=0), dict(miss_tol=-1),
           dict(occlusion_tol=1.5)]
    raised = 0
    for kw in bad:
        try:
            vg.VerifyGraspTracker(**kw)
        except ValueError:
            raised += 1
    ok &= check("invalid_params_raise", raised == len(bad), "%d/%d" % (raised, len(bad)))

    # ---------------------------------------------------------------- 10 遮挡容差
    # occlusion_tol 把 [shrink, tol) 从"没抓到"改判"抓到但把握有限"：
    # 带内仍判 1，conf 随比值从 0.5 升到 1.0；到 tol 之上才给满。
    tk = vg.VerifyGraspTracker(base_frames=5, occlusion_tol=0.9)
    out = feed(tk, [BASE_R] * 6 + [BASE_R * 0.85] * 6)
    band = [o for o in out[6:] if o[0] is not None]
    tk_full = vg.VerifyGraspTracker(base_frames=5, occlusion_tol=0.9)
    full = [o for o in feed(tk_full, [BASE_R] * 12)[6:] if o[0] is not None]
    ok &= check("occlusion_tol_band",
                bool(band) and all(o[0] == 1 for o in band)
                and 0.5 < band[-1][1] < 1.0
                and bool(full) and full[-1][1] == 1.0,
                "带内比值0.85=%s 满比值=%s" % (band[-1] if band else None,
                                               full[-1] if full else None))

    print("\n=== %s ===" % ("全部通过" if ok else "有失败项"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
