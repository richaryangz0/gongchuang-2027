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


def main():
    test_infer_third_color()
    test_phase_one()
    test_phase_two()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
