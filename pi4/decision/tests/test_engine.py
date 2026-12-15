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
    if kw.get("grasp_ok") is not None:
        kw.setdefault("grasp_stamp", kw["now"])
        kw.setdefault("grasp_received", kw["now"])
    s = Snapshot()
    for k, v in kw.items():
        setattr(s, k, v)
    return s


def new_engine():
    """构造一个带任务码的引擎（默认参数，锚点 0 占位）。"""
    return DecisionEngine(params=MatchParams(), task=None)


def _drive_grasp_window(eng, clock, found=True, ok=True):
    """驱动一次抓取动作的门控窗口：ALIGN(1.0s) → EXEC 发 pick(2.5s) → VERIFY(3帧)。

    clock 为 [当前时间]（可变）。返回后动作已出结论并消费。
    """
    eng.tick(snap(now=clock[0], grasp_found=found))       # 发起抓取：发 align
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], grasp_found=found))       # ALIGN→EXEC：发 pick
    clock[0] += 2.5
    eng.tick(snap(now=clock[0], grasp_found=found))       # EXEC→VERIFY（count=0）
    for _ in range(3):
        clock[0] += 0.2
        eng.tick(snap(now=clock[0], grasp_found=found, grasp_ok=ok))


def _drive_pick(eng, clock):
    """驱动 PICK 抓满当前批 3 块（每次抓取走完整门控窗口）。"""
    colors = eng._batch_colors()
    # 阶段一：近点 == 第 1 个要抓的 → 发起抓取动作（confirm 延后到 VERIFY PASS）
    eng.tick(snap(now=clock[0], near_block_color=colors[0]))
    clock[0] += 1.0
    eng.tick(snap(now=clock[0]))                          # ALIGN→EXEC：发 pick
    clock[0] += 2.5
    eng.tick(snap(now=clock[0]))                          # EXEC→VERIFY
    for _ in range(3):
        clock[0] += 0.2
        eng.tick(snap(now=clock[0], grasp_ok=True))
    # PASS → confirm；第 2 块转入近点 + 方向 → 进阶段二
    eng.tick(snap(now=clock[0], near_block_color=colors[1], turntable_direction="cw"))
    eng.tick(snap(now=clock[0], turntable_direction="cw"))
    # 阶段二：第 2、3 块各走一遍门控窗口
    for _ in range(2):
        _drive_grasp_window(eng, clock, found=True, ok=True)


def test_init_to_nav_read():
    eng = new_engine()
    check("初始 INIT", eng.state == State.INIT)
    eng.tick(snap(now=0.0, start_signal=True, f407_state="DISARMED"))
    check("407 未就绪不转", eng.state == State.INIT)
    eng.tick(snap(now=1.0, start_signal=True, f407_state="READY"))
    check("启动+就绪 -> NAV_READ", eng.state == State.NAV_READ)


def test_nav_read_parses_task():
    eng = new_engine()
    eng.state = State.NAV_READ
    eng.tick(snap(now=0.0, qr_text="452+321+254+312", pose_arrived=True))
    check("读码+到达 -> PICK", eng.state == State.PICK)
    check("任务码解析正确", eng.task["batch1_colors"] == [4, 5, 2]
          and eng.task["batch2_colors"] == [2, 5, 4])


def test_grasp_gate_phase1_confirm_after_pass():
    """阶段一：pick 决策后 confirm 延后到 VERIFY PASS（修复前立即 confirm）。"""
    eng = new_engine()
    eng.state = State.NAV_READ
    eng.tick(snap(now=0.0, qr_text="452+321+254+312", pose_arrived=True))
    clock = [1.0]
    eng.tick(snap(now=clock[0], near_block_color=4))       # "pick" → align + 建动作
    check("发起抓取动作", eng.grasp_action is not None)
    check("动作未出结论前不出队", eng.pick.grabbed == 0)
    clock[0] += 1.0
    cmds = eng.tick(snap(now=clock[0]))                    # ALIGN→EXEC
    check("EXEC 发 pick 指令", any(c.kind == "pick" for c in cmds)
          or any(getattr(c, "kind", "") == "pick" for c in cmds)
          or any("pick" in str(c) for c in cmds))
    clock[0] += 2.5
    eng.tick(snap(now=clock[0]))                           # EXEC→VERIFY
    eng.tick(snap(now=clock[0] + 0.2, grasp_ok=True))      # 1 帧
    eng.tick(snap(now=clock[0] + 0.4, grasp_ok=True))      # 2 帧
    check("不足 3 帧不出结论", eng.grasp_action is not None)
    eng.tick(snap(now=clock[0] + 0.6, grasp_ok=True))      # 3 帧 → PASS
    check("PASS 后 confirm 出队", eng.pick.grabbed == 1
          and eng.pick.current_target() == 5)
    check("动作清空", eng.grasp_action is None)


def test_grasp_gate_fail_regrasp():
    """阶段二 FAIL → chase 语义；冷却后重新发起抓取（重抓）。"""
    eng = new_engine()
    eng.state = State.NAV_READ
    eng.tick(snap(now=0.0, qr_text="452+321+254+312", pose_arrived=True))
    clock = [1.0]
    eng.tick(snap(now=clock[0], near_block_color=4))       # 阶段一抓第 1 个
    clock[0] += 1.0
    eng.tick(snap(now=clock[0]))
    clock[0] += 2.5
    eng.tick(snap(now=clock[0]))
    for _ in range(3):
        clock[0] += 0.2
        eng.tick(snap(now=clock[0], grasp_ok=True))
    eng.tick(snap(now=clock[0], near_block_color=5, turntable_direction="cw"))
    eng.tick(snap(now=clock[0], turntable_direction="cw"))
    check("进阶段二", eng.pick.phase == __import__("pick").PickPhase.DIR_KNOWN)

    # 阶段二第一次抓：失败（grasp_ok=0 连续 3 帧）→ chase
    _drive_grasp_window(eng, clock, found=True, ok=False)
    check("FAIL 不出队", eng.pick.grabbed == 1 and eng.pick.current_target() == 5)
    check("冷却中不重发", eng.grasp_action is None)
    cmds = eng.tick(snap(now=clock[0], grasp_found=True))  # 冷却中
    check("冷却期无抓取指令", not any(str(c).startswith("pick") or
                                      getattr(c, "kind", "") == "pick" for c in cmds))
    clock[0] += 2.5                                        # 冷却结束
    eng.tick(snap(now=clock[0], grasp_found=True))         # 重新发起抓取
    check("冷却后重抓", eng.grasp_action is not None)
    # 第二次抓成功
    _drive_grasp_window(eng, clock, found=True, ok=True)
    check("重抓成功出队", eng.pick.grabbed == 2)


def test_place_pacing_blocks_without_time():
    """Issue #62 缺陷 2 回归：时钟不推进时，同一状态最多只发一次 place。"""
    eng = new_engine()
    eng.state = State.PLACE_ROUGH
    eng.placed = 0
    cmds = []
    for _ in range(5):
        cmds = eng.tick(snap(now=0.0, ring_idx=2, pose_arrived=True))   # now 恒 0
    check("时钟不动不连发", eng.placed == 1, "placed=%d" % eng.placed)
    check("时钟不动无新指令", len(cmds) == 0, "cmds=%d" % len(cmds))

    # 时钟推进 ≥ place_s 后才放第二块
    eng.tick(snap(now=2.5, ring_idx=2, pose_arrived=True))
    check("推进后放第二块", eng.placed == 2, "placed=%d" % eng.placed)


def test_place_pacing_three_places():
    """3 块放置需要 3 个时长窗口（place_s=2.0，1s 步进 → 每 2 tick 一块）。"""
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
    check("等最后一块完成后再抓回", (t - 1.0) >= 3 * 2.0,
          "finish_at=%.1f" % (t - 1.0))


def _drive_place(eng, clock, n=3):
    """驱动放置工位放下 n 块（每块间隔必须 ≥ place_s，时钟不动会卡住）。"""
    for _ in range(n):
        eng.tick(snap(now=clock[0], ring_idx=2, pose_arrived=True))
        clock[0] += 2.5
    eng.tick(snap(now=clock[0]))


def _drive_pick_back(eng, clock, n=3):
    """驱动粗加工区抓回 n 块（每块间隔 ≥ pick_s）。"""
    for _ in range(n):
        eng.tick(snap(now=clock[0], grasp_found=True))
        clock[0] += 2.5
    eng.tick(snap(now=clock[0]))


def test_full_two_batch_flow():
    """完整两批：INIT → ... → batch1 PLACE_TEMP → 回 PICK(batch2) → ... → SHOW_STATS。"""
    eng = new_engine()
    clock = [0.0]

    eng.tick(snap(now=clock[0], start_signal=True, f407_state="READY"))       # -> NAV_READ
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], qr_text="452+321+254+312", pose_arrived=True))  # -> PICK(batch1)
    check("batch1 进 PICK", eng.state == State.PICK and eng.batch == 1)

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
    check("batch1 放满 -> 返回原料区", eng.state == State.NAV_READ and eng.batch == 2)
    clock[0] += 1.0
    eng.tick(snap(now=clock[0], pose_arrived=True))
    check("回到原料区 -> PICK(batch2)", eng.state == State.PICK)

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
    check("两批正确数 6/6", eng.stats == {"picked_correct": 6, "placed_correct": 6})


def test_cached_grasp_observation_is_not_recounted():
    eng = new_engine()
    eng.state = State.NAV_READ
    eng.tick(snap(now=0.0, qr_text="452+321+254+312", pose_arrived=True))
    eng.tick(snap(now=1.0, near_block_color=4))
    eng.tick(snap(now=2.0))
    eng.tick(snap(now=4.5))
    for now in (4.6, 4.7, 4.8, 4.9):
        eng.tick(snap(now=now, grasp_ok=True, grasp_stamp=42.0, grasp_received=4.4))
    check("窗口前帧不计数", eng.grasp_action.count == 0)
    for now in (5.0, 5.1, 5.2, 5.3):
        eng.tick(snap(now=now, grasp_ok=True, grasp_stamp=43.0, grasp_received=4.95))
    check("同一视觉帧只计一次", eng.grasp_action.count == 1 and eng.pick.grabbed == 0)


def main():
    test_init_to_nav_read()
    test_nav_read_parses_task()
    test_grasp_gate_phase1_confirm_after_pass()
    test_grasp_gate_fail_regrasp()
    test_place_pacing_blocks_without_time()
    test_place_pacing_three_places()
    test_full_two_batch_flow()
    test_cached_grasp_observation_is_not_recounted()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
