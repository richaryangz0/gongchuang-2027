#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_engine.py -- 决策层主状态机流转单测（纯逻辑，注入假快照驱动）

跑法: python3 tests/test_engine.py
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import task_code
from engine import DecisionEngine, Snapshot
from match_params import MatchParams
from states import State

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def snap(**kw):
    s = Snapshot()
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def new_engine():
    """构造一个带任务码的引擎（默认参数，锚点 0 占位）。"""
    return DecisionEngine(params=MatchParams(), task=None)


def test_init_to_nav_read():
    eng = new_engine()
    check("初始 INIT", eng.state == State.INIT)
    eng.tick(snap(start_signal=True, f407_state="DISARMED"))
    check("407 未就绪不转", eng.state == State.INIT)
    eng.tick(snap(start_signal=True, f407_state="READY"))
    check("启动+就绪 -> NAV_READ", eng.state == State.NAV_READ)


def test_nav_read_parses_task():
    eng = new_engine()
    eng.state = State.NAV_READ
    eng.tick(snap(qr_text="452+321+254+312", pose_arrived=True))
    check("读码+到达 -> PICK", eng.state == State.PICK)
    check("任务码解析正确", eng.task["batch1_colors"] == [4, 5, 2]
          and eng.task["batch2_colors"] == [2, 5, 4])


def _drive_pick(eng):
    """驱动 PICK 抓满当前批 3 块（阶段一抓第 1 个，阶段二抓第 2、3 个）。"""
    colors = eng._batch_colors()
    eng.tick(snap(near_block_color=colors[0]))   # 阶段一：抓到第 1 个
    eng.tick(snap(near_block_color=colors[1]))   # 看到第 2 个转过近点
    eng.tick(snap(turntable_direction="cw"))      # 视觉给方向 → 进阶段二
    eng.tick(snap(grasp_found=True))              # 抓第 2 个
    eng.tick(snap(grasp_found=True))              # 抓第 3 个 → 满


def _drive_place(eng, n=3):
    """驱动放置工位放下 n 块（ring_idx + pose_arrived 每 tick 放 1 块）。"""
    for _ in range(n):
        eng.tick(snap(ring_idx=2, pose_arrived=True))


def _drive_pick_back(eng, n=3):
    """驱动粗加工区抓回 n 块。"""
    for _ in range(n):
        eng.tick(snap(grasp_found=True))


def test_full_two_batch_flow():
    """完整两批：INIT → ... → batch1 PLACE_TEMP → 回 PICK(batch2) → ... → SHOW_STATS。"""
    eng = new_engine()

    # 启动 + 读码
    eng.tick(snap(start_signal=True, f407_state="READY"))            # -> NAV_READ
    eng.tick(snap(qr_text="452+321+254+312", pose_arrived=True))     # -> PICK(batch1)
    check("batch1 进 PICK", eng.state == State.PICK and eng.batch == 1)

    # batch1：抓 -> 粗加工放 -> 抓回 -> 暂存放
    _drive_pick(eng)
    check("抓满 -> NAV_ROUGH", eng.state == State.NAV_ROUGH)
    eng.tick(snap(pose_arrived=True))
    check("到粗加工 -> PLACE_ROUGH", eng.state == State.PLACE_ROUGH)
    _drive_place(eng)
    check("放满 -> PICK_ROUGH", eng.state == State.PICK_ROUGH)
    _drive_pick_back(eng)
    check("抓回 -> NAV_TEMP", eng.state == State.NAV_TEMP)
    eng.tick(snap(pose_arrived=True))
    check("到暂存 -> PLACE_TEMP", eng.state == State.PLACE_TEMP)
    _drive_place(eng)
    check("batch1 放满 -> 回 PICK(batch2)", eng.state == State.PICK and eng.batch == 2)

    # batch2：再走一遍，直到 RETURN_HOME → SHOW_STATS
    _drive_pick(eng)
    eng.tick(snap(pose_arrived=True))                                # -> PLACE_ROUGH
    _drive_place(eng)                                                # -> PICK_ROUGH
    _drive_pick_back(eng)                                            # -> NAV_TEMP
    eng.tick(snap(pose_arrived=True))                                # -> PLACE_TEMP
    _drive_place(eng)
    check("batch2 放满 -> RETURN_HOME", eng.state == State.RETURN_HOME)
    eng.tick(snap(pose_arrived=True))
    check("回启停区 -> SHOW_STATS", eng.state == State.SHOW_STATS)


def main():
    test_init_to_nav_read()
    test_nav_read_parses_task()
    test_full_two_batch_flow()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
