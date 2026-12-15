#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_pick.py -- 抓取子状态机单测（纯逻辑，不依赖相机/硬件）

跑法: python3 tests/test_pick.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import pick as pk

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def test_infer_third_color():
    check("推出第三色", pk.infer_third_color([4, 5, 2], 4, 5) == 2)
    check("顺序无关", pk.infer_third_color([4, 5, 2], 5, 4) == 2)
    check("c1==c2 无法推出", pk.infer_third_color([4, 5, 2], 4, 4) is None)
    check("误检颜色无法唯一推出", pk.infer_third_color([4, 5, 2], 4, 1) is None)
    check("None 返回 None", pk.infer_third_color([4, 5, 2], None, 4) is None)


def test_phase_one():
    pm = pk.PickMachine([4, 5, 2])
    check("初始方向未知", pm.phase == pk.PickPhase.DIR_UNKNOWN)
    check("近点==要抓第一个 -> pick", pm.on_near_block(4) == "pick")
    pm.confirm_pick()
    check("抓到后出队", pm.current_target() == 5 and pm.grabbed == 1)
    check("近点!=要抓 -> wait", pm.on_near_block(1) == "wait")


def test_same_block_multi_frame_no_dup():
    """Issue #62 缺陷 1 回归：同一物块停留多帧只记一次颜色。

    场景：物块 4 停在近点 15 帧（真实节奏），期间视觉报方向；
    seen 必须是 [4]（不逐帧膨胀），随后物块 5 转入 → seen=[4,5]，
    方向一到立刻推断成功进阶段二 —— 修复前 seen=[4×15,5]，
    seen[-2]==seen[-1]==4 → c1==c2 → 推断永远失败。
    """
    pm = pk.PickMachine([4, 5, 2])
    for _ in range(15):
        check_a = pm.on_near_block(4)      # 同一物块停 15 帧
        if pm.grabbed == 0:
            pm.confirm_pick()              # 第一帧 pick，确认后 remaining=[5,2]
    check("同物块多帧 seen 不膨胀", pm.seen == [4], "seen=%s" % pm.seen)
    for _ in range(10):
        pm.on_near_block(5)                # 物块 5 转入近点，停留 10 帧
    check("新物块记一次", pm.seen == [4, 5], "seen=%s" % pm.seen)
    check("方向到达即推断成功", pm.on_turntable("cw") is True)
    check("三色锁定", pm.known_colors == (4, 5, 2))


def test_realistic_turntable_pace():
    """真实节奏端到端：块4停15帧→块5停12帧→块2停12帧，中途收到方向。
    修复前：方向到达时 seen[-2:]=[5,5] 或 [2,2]，推断失败卡死阶段一。
    """
    pm = pk.PickMachine([4, 5, 2])
    stream = [4] * 15 + [5] * 12 + [2] * 12
    entered_phase2_at = None
    for i, color in enumerate(stream):
        d = pm.on_near_block(color)
        if pm.grabbed == 0 and d == "pick":
            pm.confirm_pick()
        if i == 20:                        # 方向在第 21 帧（块5停留中）到达
            if pm.on_turntable("ccw"):
                entered_phase2_at = i
    check("阶段二在方向+两色后进入", entered_phase2_at is not None,
          "entered_at=%s seen=%s" % (entered_phase2_at, pm.seen))
    check("三色完整", sorted(pm.known_colors or []) == [2, 4, 5])


def test_phase_two():
    pm = pk.PickMachine([4, 5, 2])
    # 阶段一：看到 4（要抓第 1 个）-> 抓；再看到 5 转过来
    pm.on_near_block(4)
    pm.confirm_pick()              # grabbed=1, remaining=[5,2]
    pm.on_near_block(5)            # seen=[4,5]
    # 视觉给方向 -> 进阶段二，用 seen[-2:]=[4,5] 推第三色=2
    check("给出方向进阶段二", pm.on_turntable("cw") is True)
    check("三色锁定", pm.known_colors == (4, 5, 2))
    check("方向已记录", pm.direction == "cw")
    # 阶段二：去推算位置找当前目标
    check("当前目标=5", pm.current_target() == 5)
    check("找到5 -> next", pm.on_predicted_result(True) == "next")
    check("剩余=2", pm.current_target() == 2 and pm.grabbed == 2)
    check("位置空 -> chase", pm.on_predicted_result(False) == "chase")
    check("chase 不出队", pm.current_target() == 2)
    check("找到2 -> done", pm.on_predicted_result(True) == "done")
    check("抓满3", pm.full())


def test_all_disk_phases():
    from itertools import permutations
    cases = 0
    for order in permutations((4, 5, 2)):  # 近、右远、左远
        for direction, sign in (("cw", -1), ("ccw", 1)):
            for first in range(3):
                pm = pk.PickMachine([4, 5, 2])
                pm.on_near_block(order[first])
                assert not pm.on_turntable(direction)
                pm.on_near_block(order[(first-sign) % 3])
                assert not pm.on_turntable(None)
                assert pm.on_turntable(direction)
                expected = [(k-first+sign) % 3 for k in range(3)]
                assert [pm.locate(c) for c in order] == expected
                assert pm.on_predicted_result(False) == "chase"
                assert pm.current_target() == 4 and pm.grabbed == 0
                assert [pm.locate(c) for c in order] == [(x+sign) % 3 for x in expected]
                pm.observe_position(order[2], 1)
                assert [pm.locate(c) for c in order] == [2, 0, 1]
                cases += 1
    check("六种摆盘 × 两种旋向 × 三个初相位", cases == 36)


def main():
    test_all_disk_phases()
    test_infer_third_color()
    test_phase_one()
    test_same_block_multi_frame_no_dup()
    test_realistic_turntable_pace()
    test_phase_two()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
