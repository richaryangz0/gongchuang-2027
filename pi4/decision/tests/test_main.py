#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_main.py -- 决策层薄壳（main.py）单测 + 全链路 E2E 回环测试

跑法: python3 tests/test_main.py
E2E：假运动解算（回发状态行）+ 真 socket + 假视觉脚本 → 决策层走完两批流程，
最终断言收到 show_stats、状态机到 SHOW_STATS。纯 localhost，无硬件无相机。
"""
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import commands as C
import main as M
from engine import DecisionEngine, Snapshot
from match_params import MatchParams
from states import State

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def test_fmt_cmd():
    t = 1.0
    check("fmt nav", C.fmt_cmd(C.nav(1.5, 2.5, 0.7), t)
          == "nav 1.000 1.500 2.500 0.700")
    check("fmt align", C.fmt_cmd(C.align(-3.0, 4.0), t)
          == "align 1.000 -3.00 4.00")
    check("fmt pick", C.fmt_cmd(C.pick(4), t) == "pick 1.000 4")
    check("fmt place", C.fmt_cmd(C.place("rough", 2), t)
          == "place 1.000 rough 2")
    check("fmt show_stats", C.fmt_cmd(C.show_stats("452+321+254+312", 5, 4), t)
          == "show_stats 1.000 452+321+254+312 5 4")
    try:
        C.fmt_cmd(C.Command("bogus", {}), t)
        check("fmt 未知 kind 抛错", False)
    except ValueError:
        check("fmt 未知 kind 抛错", True)


def test_snapshot_mapping():
    dm = M.DecisionMain(params=MatchParams(), obs_port=0,
                        cmd_host="127.0.0.1", cmd_port=1)
    dm.handle_obs_line("qr 1.0 452+321+254+312")
    dm.handle_obs_line("block 2.0 4 1 1 0.9")
    dm.handle_obs_line("ring 3.0 c 2 1 1 0.9")
    dm.handle_obs_line("turntable 4.0 1 cw 0.9")
    dm.handle_status_line("f407 READY")
    dm.handle_status_line("start")
    dm.handle_status_line("arrived 1")
    dm.handle_status_line("grasp_found 1")
    snap = dm.build_snapshot(9.9)
    check("qr 映射", snap.qr_text == "452+321+254+312")
    check("block 颜色映射", snap.near_block_color == 4)
    check("ring 环号映射", snap.ring_idx == 2)
    check("turntable 方向映射", snap.turntable_direction == "cw")
    check("状态行映射", snap.pose_arrived and snap.start_signal
          and snap.f407_state == "READY" and snap.grasp_found is True)
    check("now 映射", snap.now == 9.9)

    # 坏状态行不进控制环
    dm.handle_status_line("bogus x y")
    dm.handle_status_line("arrived")
    check("未知状态行忽略", dm.status["arrived"] is True)
    # 坏观测行静默丢弃
    dm.handle_obs_line("block 1.0 4 1 1")
    check("坏观测行丢弃", dm.latest["block"][1]["color"] == 4)
    dm.close()


def test_nav_resets_arrived():
    """发出 nav 后薄壳自动清 arrived（新目标 = 旧到达作废）。"""
    dm = M.DecisionMain(params=MatchParams(), obs_port=0,
                        cmd_host="127.0.0.1", cmd_port=1)
    dm.status["start"] = True
    dm.status["f407"] = "READY"
    dm.status["arrived"] = True
    dm.tick_and_send(1.0)
    check("INIT→NAV_READ 发 nav", dm.engine.state == State.NAV_READ)
    check("nav 后 arrived 清零", dm.status["arrived"] is False)
    check("grasp_found 消费后清空", dm.status["grasp_found"] is None)
    dm.close()


def test_motion_feedback():
    dm = M.DecisionMain(params=MatchParams(), obs_port=0, cmd_host="127.0.0.1", cmd_port=1)
    dm.handle_status_line("motion_feedback 1")
    dm.engine.state = State.PICK_ROUGH
    dm.handle_status_line("grasp_found 1")
    first = dm.tick_and_send(1.0)
    check("抓回进入等待", first == ["pick 1.000 0"] and dm.build_snapshot(1.).motion_busy)
    dm.handle_status_line("action_done 0.500")
    dm.handle_status_line("grasp_found 1")
    check("旧回执和定时不能跳过动作", not dm.tick_and_send(10.))
    dm.handle_status_line("action_done 1.000")
    dm.handle_status_line("grasp_found 1")
    check("对应回执后继续", dm.tick_and_send(10.1) == ["pick 10.100 1"])
    dm.close()


def test_grasp_frames_from_socket_parser():
    from unittest.mock import patch
    from engine import GraspAction

    params = MatchParams()
    dm = M.DecisionMain(params=params, obs_port=0, cmd_port=1)

    def ingest(frame, received, ok=1, conf=0.9):
        with patch.object(M.time, "monotonic", return_value=received):
            dm.handle_obs_line(f"grasp_ok {frame} {ok} {conf}")

    def verify(grasp, now):
        return grasp.drive(now, dm.build_snapshot(now), params)[:2]

    def enter_verify():
        grasp = GraspAction(0., params, 1)
        verify(grasp, 1.)
        verify(grasp, 3.5)
        return grasp

    grasp = enter_verify()
    ingest(100., 3.49)
    verify(grasp, 3.55)
    check("窗口前的缓存不能计数", grasp.count == 0)
    ingest(101., 3.6)
    verify(grasp, 3.6)
    ingest(101., 3.65)
    ingest(99., 3.66)
    ingest(102., 3.67, conf=0)
    for now in (3.7, 3.75, 3.8):
        verify(grasp, now)
    check("重复、倒序及零置信度不计数", grasp.count == 1
          and dm.build_snapshot(3.8).grasp_received == 3.6)
    check("单帧成功后断流会超时失败", verify(grasp, 6.0) == (True, False))

    grasp = enter_verify()
    for t, age in ((103., 3.6), (104., 3.7), (105., 4.1), (106., 4.2)):
        ingest(t, age)
        verify(grasp, age)
    check("断流前的观测不计入恢复后的连续帧", grasp.count == 2)
    ingest(107., 4.3)
    check("三帧新观测通过", verify(grasp, 4.3) == (True, True))
    dm.close()


def test_e2e_demo():
    """全链路 E2E：假运动解算 + 假视觉 + 真 socket，走完两批到 SHOW_STATS。

    用快节奏动作时长（参数即接口的体现：仿真/测试与实机共用参数结构，只改数值）。
    """
    fast = MatchParams(action_durations={
        "align_s": 0.2, "grasp_close_s": 0.3, "lift_s": 0.2,
        "place_s": 0.5, "pick_s": 0.5,
        "verify_frames": 2, "verify_timeout_s": 1.0,
        "retry_cooldown_s": 0.5,
    })
    mot = M.FakeMotion()
    mot.start()
    check("假运动解算就绪", mot.ready_evt.wait(2.0))

    dm = M.DecisionMain(params=fast, obs_port=0,
                        cmd_host="127.0.0.1", cmd_port=mot.port, hz=20)
    # batch2 的颜色观测改由循环供给（时长驱动后 batch2 PICK 起点在数秒后，
    # 一次性脚本早已耗尽）；grasp_ok 是视觉观测行，同走循环（VERIFY 消费）。
    # 循环顺序把 grasp_ok 放首位，保证 VERIFY 窗口 1s 内能拿到 2 帧一致结论。
    vis = M.FakeVision(dm.obs_port_actual,
                       loop_lines=["grasp_ok 20.0 1 0.95",
                                   "block 20.5 2 1 1 0.9",
                                   "block 21.0 5 1 1 0.9"])
    vis.start()

    t0 = time.monotonic()
    dm.run(seconds=60.0)   # 到 SHOW_STATS 自动提前退出
    elapsed = time.monotonic() - t0
    mot.stop()
    mot.join(timeout=1.0)  # 等假运动解算线程把最后几行指令记录完再断言

    with mot.lock:
        cmds = list(mot.received)
    kinds = [ln.split()[0] for ln in cmds if ln.split()]

    check("终态 SHOW_STATS", dm.engine.state == State.SHOW_STATS)
    # 两批 4 次放置 × place_s(2s) + 2 次抓回 × pick_s(2s) ≈ 24s 节拍 + 导航/抓取开销
    check("及时收敛(<60s)", elapsed < 60.0, "%.1fs" % elapsed)
    check("收到 nav", "nav" in kinds)
    check("收到 align", "align" in kinds)
    check("收到 pick", "pick" in kinds)
    check("收到 place", "place" in kinds)
    check("收到 show_stats", "show_stats" in kinds)
    displays = [ln.split()[2:] for ln in cmds if ln.startswith("show_stats ")]
    check("读码立即显示，回场显示计数",
          displays == [["452+321+254+312", "0", "0"], ["452+321+254+312", "6", "6"]])
    check("两批 nav 总数正确（7 次）", kinds.count("nav") == 7,
          "nav=%d" % kinds.count("nav"))
    if FAIL:
        print("  指令序列: %s" % cmds[:40])


def test_aligned_handoff():
    for previous, direction in ((5, "cw"), (5, "ccw"), (0, "na")):
        dm = M.DecisionMain(params=MatchParams(), obs_port=0, cmd_port=1)
        try:
            for line in ("motion_feedback 1", "indexed_pick 1", "start", "f407 ARMED"):
                dm.handle_status_line(line)
            assert dm.tick_and_send(1.)[0].startswith("nav 1.000 ")
            dm.handle_obs_line("qr 1.1 452+321+254+312")
            for bad in ("0.999 5 2 cw", "1.000 5 5 ccw", "1.000 0 2 cw",
                        "1.000 5 2 na", "1.000 7 2 cw"):
                dm.handle_status_line("near_lock "+bad)
                assert dm.near_lock is None
            dm.handle_status_line(f"near_lock 1.000 {previous} 2 {direction}")
            dm.handle_status_line("near_lock 1.000 4 2 cw")
            dm.tick_and_send(1.5)
            assert dm.engine.state == State.NAV_READ
            dm.handle_status_line("arrived 1")
            dm.tick_and_send(2.)
            pm = dm.engine.pick
            assert dm.near_lock is None and pm.remaining == [4, 5, 2] and pm.grabbed == 0
            assert pm.seen == ([5, 2] if previous else [2])
            assert pm.direction == (direction if previous else None)
            if not previous:
                assert not dm.tick_and_send(2.1)
            else:
                assert dm.tick_and_send(2.1)[0].startswith("align ")
                assert dm.tick_and_send(3.2)[0].endswith("4 1 -1" if direction == "cw" else "4 2 1")
        finally:
            dm.close()
    check("对中交接按 nav 时间绑定，单色不猜旋向，旧帧和重复回执不触发抓取", True)


def test_indexed_pick_feedback():
    from unittest.mock import patch
    for direction, sign, position in (("cw", -1, 1), ("ccw", 1, 2)):
        dm = M.DecisionMain(params=MatchParams(), obs_port=0, cmd_port=1)
        dm.handle_status_line("motion_feedback 1")
        dm.handle_status_line("indexed_pick 1")
        dm.engine.state = State.NAV_READ
        dm.handle_status_line("arrived 1")
        dm.handle_obs_line("qr 0.0 452+321+254+312")
        dm.tick_and_send(0.)
        dm.handle_obs_line("block 0.1 5 0 0 0.9")
        dm.handle_status_line("grasp_found 1")
        assert not dm.tick_and_send(.1)
        dm.handle_obs_line("block 0.2 2 0 0 0.9")
        dm.handle_status_line("grasp_found 1")
        dm.handle_obs_line(f"turntable 0.2 1 {direction} 0.9")
        assert dm.tick_and_send(.2)[0].startswith("align ")
        assert dm.tick_and_send(1.3) == [f"pick_at 1.300 4 {position} {sign}"]
        dm.tick_and_send(4.)
        for line in ("action_done 1.300", "verify_ready 1.000", "pick_done 1.300 1 1"):
            dm.handle_status_line(line)
        dm.handle_obs_line("grasp_ok 4.0 1 1.0")
        assert dm.pending_action and dm.build_snapshot(4.).grasp_ok is None
        dm.handle_status_line("verify_ready 1.300")
        dm.handle_status_line("pick_done 1.300 0 1")
        assert not dm.tick_and_send(4.1)
        assert dm.engine.pick.remaining == [4, 5, 2]
        assert dm.tick_and_send(6.2)[0].startswith("align ")
        # 失败回执中的位置是最后搜索点，不能当成物块移动的证据。
        assert dm.tick_and_send(7.3) == [f"pick_at 7.300 4 {position} {sign}"]
        dm.tick_and_send(10.)
        dm.handle_status_line("verify_ready 7.300")
        for t in (10.1, 10.2, 10.3):
            with patch.object(M.time, "monotonic", return_value=t):
                dm.handle_obs_line(f"grasp_ok {t} 1 1.0")
            dm.tick_and_send(t)
        assert dm.engine.pick.grabbed == 0
        dm.handle_status_line("pick_done 1.300 1 0")
        assert dm.pending_action
        dm.handle_status_line("pick_done 7.300 1 2")
        dm.tick_and_send(10.4)
        assert dm.engine.pick.remaining == [5, 2]
        assert dm.engine.stats["picked_correct"] == 1
        dm.close()
    check("双向追盘和抬升门控，旧动作、提前成功和空抓不出队", True)


def test_wait_for_evidence_after_unconfirmed_near_pick():
    dm = M.DecisionMain(params=MatchParams(), obs_port=0, cmd_port=1)
    try:
        dm.handle_status_line("motion_feedback 1")
        dm.handle_status_line("indexed_pick 1")
        dm.engine.state = State.NAV_READ
        dm.handle_status_line("arrived 1")
        dm.handle_obs_line("qr 0.0 452+321+254+312")
        dm.tick_and_send(0.)
        dm.handle_obs_line("block 0.1 4 0 0 0.9")
        dm.handle_status_line("grasp_found 1")
        assert dm.tick_and_send(.1)[0].startswith("align ")
        assert dm.tick_and_send(1.2) == ["pick_at 1.200 4 0 0"]
        dm.tick_and_send(1.3)
        dm.handle_status_line("pick_done 1.200 0 0")
        assert not dm.tick_and_send(2.)
        for t in (4.5, 4.6, 4.7):
            dm.handle_obs_line(f"block {t} 4 0 0 0.9")
            dm.handle_status_line("grasp_found 1")
            assert not dm.tick_and_send(t)
        dm.handle_obs_line("block 5.0 5 0 0 0.9")
        dm.handle_obs_line("turntable 5.0 0 cw 0.9")
        dm.handle_status_line("grasp_found 1")
        assert dm.tick_and_send(5.)[0].startswith("align ")
        assert dm.tick_and_send(6.1) == ["pick_at 6.100 4 2 -1"]
    finally:
        dm.close()


def test_lost_handoff_does_not_cause_second_pick():
    from engine import GraspAction
    params = MatchParams()
    action = GraspAction(0., params, 5, (1, -1))
    action.drive(1.1, Snapshot(now=1.1), params)
    action.drive(1.2, Snapshot(now=1.2, motion_busy=True), params)
    try:
        action.drive(40., Snapshot(now=40., motion_busy=True), params)
    except RuntimeError as exc:
        check("缺少交接回执时中止而不重复抓取", "回执超时" in str(exc))
    else:
        check("缺少交接回执时中止而不重复抓取", False)


def main():
    test_aligned_handoff()
    test_indexed_pick_feedback()
    test_wait_for_evidence_after_unconfirmed_near_pick()
    test_lost_handoff_does_not_cause_second_pick()
    test_fmt_cmd()
    test_snapshot_mapping()
    test_nav_resets_arrived()
    test_motion_feedback()
    test_grasp_frames_from_socket_parser()
    test_e2e_demo()
    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
