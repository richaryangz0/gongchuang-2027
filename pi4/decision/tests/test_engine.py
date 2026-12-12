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


def _drive_pick(eng, clock):
    """驱动 PICK 抓满当前批 3 块（阶段一抓第 1 个，阶段二抓第 2、3 个）。"""
    colors = eng._batch_colors()
    eng.tick(snap(now=clock[0], near_block_color=colors[0]))   # 阶段一：抓到第 1 个
    eng.tick(snap(now=clock[0], near_block_color=colors[1]))   # 看到第 2 个转过近点
    eng.tick(snap(now=clock[0], turntable_direction="cw"))     # 视觉给方向 → 进阶段二
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], grasp_found=True))             # 抓第 2 个
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], grasp_found=True))             # 抓第 3 个 → 满


def _drive_place(eng, clock, n=3):
    """驱动放置工位放下 n 块（每块间隔必须 ≥ place_s，时钟不动会卡住）。

    返回推进后的时钟。place_s 默认 2.0s，这里步进 2.5s 留余量。
    """
    for _ in range(n):
        eng.tick(snap(now=clock[0], ring_idx=2, pose_arrived=True))
        clock[0] += 2.5


def _drive_pick_back(eng, clock, n=3):
    """驱动粗加工区抓回 n 块（每块间隔 ≥ pick_s）。"""
    for _ in range(n):
        eng.tick(snap(now=clock[0], grasp_found=True))
        clock[0] += 2.5


def test_full_two_batch_flow():
    """完整两批：INIT → ... → batch1 PLACE_TEMP → 回 PICK(batch2) → ... → SHOW_STATS。"""
    eng = new_engine()
    clock = [0.0]   # 可变时钟（引擎的 pacer 靠 Snapshot.now 推进）

    # 启动 + 读码
    eng.tick(snap(now=clock[0], start_signal=True, f407_state="READY"))       # -> NAV_READ
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], qr_text="452+321+254+312", pose_arrived=True))  # -> PICK(batch1)
    check("batch1 进 PICK", eng.state == State.PICK and eng.batch == 1)

    # batch1：抓 -> 粗加工放 -> 抓回 -> 暂存放
    _drive_pick(eng, clock)
    check("抓满 -> NAV_ROUGH", eng.state == State.NAV_ROUGH)
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))
    check("到粗加工 -> PLACE_ROUGH", eng.state == State.PLACE_ROUGH)
    _drive_place(eng, clock)
    check("放满 -> PICK_ROUGH", eng.state == State.PICK_ROUGH)
    _drive_pick_back(eng, clock)
    check("抓回 -> NAV_TEMP", eng.state == State.NAV_TEMP)
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))
    check("到暂存 -> PLACE_TEMP", eng.state == State.PLACE_TEMP)
    _drive_place(eng, clock)
    check("batch1 放满 -> 回 PICK(batch2)", eng.state == State.PICK and eng.batch == 2)

    # batch2：再走一遍，直到 RETURN_HOME → SHOW_STATS
    _drive_pick(eng, clock)
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))                # -> PLACE_ROUGH
    _drive_place(eng, clock)                                       # -> PICK_ROUGH
    _drive_pick_back(eng, clock)                                   # -> NAV_TEMP
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))                # -> PLACE_TEMP
    _drive_place(eng, clock)
    check("batch2 放满 -> RETURN_HOME", eng.state == State.RETURN_HOME)
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))
    check("回启停区 -> SHOW_STATS", eng.state == State.SHOW_STATS)


def test_place_pacing_blocks_without_time():
    """Issue #62 缺陷 2 回归：时钟不推进时，同一状态最多只发一次 place。

    修复前：ring_idx+pose_arrived 持续成立 → 每 tick 白拿一块，5 tick 放 5 块。
    修复后：pacer.busy 期间 handler 直接返回，placed 停在 1。
    """
    eng = new_engine()
    eng.state = State.PLACE_ROUGH
    eng.placed = 0
    for _ in range(5):
        cmds = eng.tick(snap(now=0.0, ring_idx=2, pose_arrived=True))   # now 恒 0
    check("时钟不动不连发", eng.placed == 1, "placed=%d" % eng.placed)
    check("时钟不动无新指令", len(cmds) == 0, "cmds=%d" % len(cmds))

    # 时钟推进 ≥ place_s 后才放第二块
    eng.tick(snap(now=2.5, ring_idx=2, pose_arrived=True))
    check("推进后放第二块", eng.placed == 2, "placed=%d" % eng.placed)


def test_place_pacing_three_places():
    """3 块放置需要 3 个时长窗口（place_s=2.0，1s 步进 → 每 2 tick 一块）。

    修复前：3 个 tick 就放完 3 块（每 tick 一块）。修复后：t=0/2/4 各放一块，
    第 5 个 tick 转 PICK_ROUGH，总耗时 4s ≥ 3 块 × 2s 窗口的真实节奏。
    """
    eng = new_engine()
    eng.state = State.PLACE_ROUGH
    t = 0.0
    place_ticks = []
    for i in range(8):
        cmds = eng.tick(snap(now=t, ring_idx=2, pose_arrived=True))
        if cmds:
            place_ticks.append(i)
        t += 1.0
        if eng.state == State.PICK_ROUGH:
            break
    check("3 块各占一个时长窗口", place_ticks == [0, 2, 4],
          "place_ticks=%s" % place_ticks)
    check("放满转 PICK_ROUGH", eng.state == State.PICK_ROUGH)
    # 总耗时口径：最后一块发出即转状态（不等自身窗口收尾），3 块耗时 = 2×place_s
    # （修复前 3 tick ≈ 0.3s 全放完，节奏完全失真）
    check("3 块耗时 ≥ 2×place_s", (t - 1.0) >= 2 * 2.0,
          "last_place_at=%.1f" % (t - 1.0))


def main():
    test_init_to_nav_read()
    test_nav_read_parses_task()
    test_full_two_batch_flow()
    test_place_pacing_blocks_without_time()
    test_place_pacing_three_places()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
