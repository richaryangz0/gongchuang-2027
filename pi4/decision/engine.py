#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""engine.py -- 决策层主状态机（DecisionEngine）

决策层 = 整个比赛的状态机。它串起「启动 → 读码 → 两批搬运 → 码垛 → 回启停区
→ 计数显示」，只下发目标位姿/动作，不做运动学、不做像素级伺服。

这是整个软件栈的"总指挥"唯一实现，docs/决策层状态机.md 降级为解释性说明，
冲突以本文件 + states.py + pick.py 为准。

各模块往哪填：
    * 视觉 AI    → 把观测行接到 Snapshot（本文件顶部 dataclass），引擎只读 Snapshot；
    * 运动解算 AI → 消费本文件 tick() 返回的 Command，把目标位姿/动作翻译成速度/角度；
    * 407 AI     → 实现 Snapshot.f407_state 的接入（握手/使能/故障位）。

骨架现状：状态流转 + 抓取子状态机接入 + 指令下发占位（nav/align/pick/place
用占位值）。导航到位、伺服收敛、真实抓取结果尚未接，标「占位」处待对齐。
"""
from dataclasses import dataclass, field

import commands as C
import match_params
import task_code
from pick import PickMachine, PickPhase
from states import State


@dataclass
class Snapshot:
    """引擎一轮 tick 的输入快照：最近一次各来源的状态，按来源分块。

    引擎不直接碰 socket/相机/串口，只消费这个结构体；谁接哪块在字段注释里写明。
    测试时直接构造 Snapshot 就能驱动状态机，无需真实硬件。
    """
    now: float = 0.0                      # 当前单调秒（活动检测用，骨架暂不判负）

    # ---- 视觉观测（对应 observations.py 解析出的各类型，取"最近一次"）----
    qr_text: str = None                   # qr 行：任务码原文
    near_block_color: int = None          # block 行：近点物块颜色（1~6）
    turntable_direction: str = None       # turntable 行：None/"cw"/"ccw"（视觉待补齐）
    grasp_found: bool = None              # 去推算位置后视觉是否确认目标物块在（占位）
    grasp_ok: bool = None                 # grasp_ok 行：抓取校验结论（True=抓到；
                                          # None=窗口内未报告；连续 W 帧才采信）
    grasp_stamp: float = None             # 发送端单调秒，只用于同源去重和排序
    grasp_received: float = None          # 决策进程收包单调秒，用于本地时间窗口
    ring_idx: int = None                  # ring 行：当前对准环号（放置用，占位）

    # ---- 运动解算 ----
    pose_arrived: bool = False            # 是否已到达当前导航目标位姿
    motion_feedback: bool = False         # 运动层已声明支持动作完成消息
    motion_busy: bool = False
    indexed_pick: bool = False
    near_lock: tuple = None               # 本次 nav 对中观察，上一色或 0、当前色、旋向
    pick_result: bool = None
    pick_position: int = None

    # ---- 407 ----
    f407_state: str = "DISARMED"          # DISARMED/READY/ARMED/FAULT

    # ---- 控制信号 ----
    start_signal: bool = False            # 一键启动


class ActionPacer:
    """动作节拍器（Issue #62 缺陷 2 修复）：时长驱动，替代"状态触发"。

    用法：发动作指令后 start(now)；busy(now) 为 True 期间动作视为执行中，
    handler 不再触发下一动作。时长来自 match_params.action_durations（待实测），
    仿真器使用同一套参数 —— 实机调参只改 yaml。

    注意：now 来自 Snapshot.now（单调秒），驱动方必须让它推进；不推进则动作
    永远 busy —— 这是刻意设计（时钟不走的测试就是假测试）。
    """

    def __init__(self, duration_s):
        self.duration_s = float(duration_s)
        self.until = None

    def start(self, now):
        self.until = now + self.duration_s

    def busy(self, now):
        return self.until is not None and now < self.until

    def reset(self):
        self.until = None


class GraspAction:
    """一次抓取尝试的门控子状态机（Issue #62 缺口 3：时长节拍 + 视觉校验）。

    设计（2026-12-13 与用户定稿）：
        ALIGN  发 align 占位指令，等 T_align（视觉伺服收敛信号接入前用时长近似）
        EXEC   发 pick 指令（下压/闭合/抬升整段由运动层执行），等 T_close + T_lift
               ——抬升期间底盘不动，为视觉校验窗口
        VERIFY 消费 grasp_ok 观测：连续 W 帧同值才采信（单帧不可信，用户强调
               "判断可能错，要持续判断"）；超时未结论 → FAIL 保守处理
    结论映射（调用方执行）：
        阶段一 PASS → pm.confirm_pick()；阶段二 PASS → pm.on_predicted_result(True)
        FAIL → 阶段一回到等待（物块转走则 seen 逻辑自然接续）；
               阶段二 → pm.on_predicted_result(False) → chase（物块还在就重抓，
               转走了就追）—— 复用既有追及逻辑，不套新状态机。
    """

    ALIGN, EXEC, VERIFY = "align", "exec", "verify"

    def __init__(self, now, params, target, planned=None):
        self.planned = planned
        self.target = target                   # C.pick 指令用的颜色编号
        self.phase = self.ALIGN
        self.until = now + params.duration("align_s", 1.0)
        self.exec_s = (params.duration("grasp_close_s", 1.5)
                       + params.duration("lift_s", 1.0))
        self.verify_frames = int(params.duration("verify_frames", 3))
        self.last = None                       # 窗口内最近一次 grasp_ok
        self.count = 0                         # 连续一致帧数
        self.deadline = None                   # VERIFY 超时（秒，Snapshot.now 口径）
        self.verify_start = None
        self.last_stamp = None
        self.last_received = None

    def drive(self, now, snap, params):
        """推进一格。返回 (done, passed, cmd)；done=False 时 cmd 为 None。

        phase 转换时通过 cmd 让调用方发对应指令（ALIGN→EXEC 时发 pick）。
        """
        if self.phase == self.ALIGN:
            if now < self.until:
                return False, None, None
            self.phase = self.EXEC
            self.until = now + (0. if self.planned is not None else self.exec_s)
            cmd = C.pick(self.target) if self.planned is None else C.pick_at(self.target, *self.planned)
            return False, None, cmd
        if self.phase == self.EXEC:
            if now < self.until:
                return False, None, None
            self.phase = self.VERIFY
            self.verify_start = now
            self.deadline = now + params.duration("verify_timeout_s", 2.5)
            self.last = None
            self.count = 0
            return False, None, None
        # 具备原料回执的端点只有抬升后才报告。定位失败可以无视觉票直接否决。
        if self.planned is not None:
            if snap.pick_result is False and not snap.motion_busy:
                return True, False, None
            if snap.pick_result is True and self.count >= self.verify_frames and not self.last:
                raise RuntimeError("视觉判空与交接回执冲突")
            if snap.pick_result is True and self.count >= self.verify_frames:
                return not snap.motion_busy, True, None
            if now >= self.deadline:
                # 回执缺失时，不能假定空抓并重复派发可能已完成的交接。
                if snap.pick_result is None:
                    raise RuntimeError("原料抓取回执超时")
                raise RuntimeError("后盘已交接但决策层缺少抬升确认")
        else:
            if self.count >= self.verify_frames:
                return not snap.motion_busy, bool(self.last), None
            if now >= self.deadline:
                return not snap.motion_busy, False, None
        v = snap.grasp_ok
        stamp, received = snap.grasp_stamp, snap.grasp_received
        fresh_s = params.duration("verify_stale_s", 0.3)
        if (v is not None and stamp is not None and received is not None
                and self.verify_start <= received <= now
                and now - received <= fresh_s
                and (self.last_stamp is None or stamp > self.last_stamp)):
            # 两端单调时钟的零点可以不同。只用决策进程收包时钟检查连续性。
            if self.last_received is not None and received - self.last_received > fresh_s:
                self.last, self.count = None, 0
            self.last_stamp, self.last_received = stamp, received
            if v == self.last:
                self.count += 1
            else:
                self.last, self.count = v, 1
            if self.count >= self.verify_frames:
                if self.planned is not None:
                    return False, None, None
                return not snap.motion_busy, bool(v), None
        return False, None, None


class DecisionEngine:
    """决策层主状态机。用法：

        eng = DecisionEngine(params)               # params 缺省从 match_params.yaml 加载
        cmds = eng.tick(snapshot)                  # 每轮喂一次快照，拿回要下发的指令

    状态流转、两批循环、抓取子状态机接入都在这里；超时判负(15s/23s)的框架已留
    now 字段，具体活动证据与判负逻辑待真机联调时补。
    """

    def __init__(self, params=None, task=None):
        self.params = params or match_params.load()
        self.task = task                       # task_code 解析结果 dict，或 None（等读码）
        self.state = State.INIT
        self.batch = 1                         # 1 或 2
        self.pick = None                       # 当前批的抓取子状态机
        self.placed = 0                        # 当前工位已放数量（PLACE_ROUGH/PLACE_TEMP）
        self.picked_back = 0                   # PICK_ROUGH 已抓回数量
        self.stats = {"picked_correct": 0, "placed_correct": 0}
        # 动作节拍器（Issue #62 缺陷 2）：放置/抓回每块间隔 = 固定时长（待实测）
        self._place_pacer = ActionPacer(self.params.duration("place_s", 2.0))
        self._pick_pacer = ActionPacer(self.params.duration("pick_s", 2.0))
        # 抓取门控（Issue #62 缺口 3）：None = 空闲；非 None = 抓取动作进行中
        self.grasp_action = None
        self.grasp_cooldown_until = -1.0       # FAIL 后的重抓冷却（Snapshot.now 口径）

    # ---------------------------------------------------------------- 主循环

    def tick(self, snap):
        """喂一次快照，返回本轮要下发的 Command 列表（可能为空）。"""
        if snap.motion_busy and self.grasp_action is None:
            return []
        handler = getattr(self, "_on_" + self.state.value)
        return handler(snap) or []

    # ---------------------------------------------------------------- 各状态

    def _on_init(self, snap):
        """INIT 上电自检：等一键启动 + 407 握手就绪，然后去原料区读码。"""
        cmds = []
        if snap.start_signal and snap.f407_state in ("READY", "ARMED"):
            self.state = State.NAV_READ
            a = self.params.anchor("raw")
            cmds.append(C.nav(a.x, a.y, a.theta))
        return cmds

    def _on_nav_read(self, snap):
        """NAV_READ：去原料区锚点 + 远程读码。到达锚点且任务码解析完成 → PICK。"""
        cmds = []
        # 远程读码：解析 qr 原文（同一时刻只解析一次）
        if snap.qr_text and self.task is None:
            parsed, _ = task_code.try_parse_task_code(snap.qr_text)
            if (parsed and len(set(parsed["batch1_colors"])) == 3
                    and set(parsed["batch1_colors"]) == set(parsed["batch2_colors"])
                    and all(set(parsed[f"batch{batch}_pos"]) == {1, 2, 3}
                            for batch in (1, 2))):
                self.task = parsed
                cmds.append(C.show_stats(parsed["raw"], 0, 0))
        if snap.pose_arrived and self.task is not None:
            self.state = State.PICK
            self.pick = PickMachine(self._batch_colors())
            if snap.indexed_pick and snap.near_lock:
                previous, current, direction = snap.near_lock
                if current in self.pick.remaining:
                    if previous in self.pick.remaining and previous != current:
                        self.pick.on_near_block(previous)
                    self.pick.on_near_block(current)
                    self.pick.on_turntable(direction)
        return cmds

    def _on_pick(self, snap):
        """PICK：驱动抓取子状态机 + 抓取门控（Issue #62），载物区抓满 3 → 去粗加工区。"""
        cmds = []
        pm = self.pick
        now = snap.now

        # ---- 进行中的抓取动作：推进门控子状态机 ----
        if self.grasp_action is not None:
            done, passed, cmd = self.grasp_action.drive(now, snap, self.params)
            if cmd is not None:
                cmds.append(cmd)
            if not done:
                return cmds
            self.grasp_action = None
            if passed:
                pm.observe_position(pm.current_target(), snap.pick_position)
                self.stats["picked_correct"] += 1
                if pm.phase == PickPhase.DIR_UNKNOWN:
                    pm.confirm_pick()                    # 阶段一：出队
                else:
                    pm.on_predicted_result(True)         # 阶段二：出队 → next/done
            else:
                # FAIL：冷却（保持夹爪位置持续判定已由视觉做，这里冷却后重试）
                self.grasp_cooldown_until = now + self.params.duration(
                    "retry_cooldown_s", 2.0)
                if pm.phase == PickPhase.DIR_KNOWN:
                    pm.on_predicted_result(False)        # 等新观测纠偏，失败不推算转角
                elif snap.indexed_pick:
                    pm.misses += 1

        # ---- 空闲：满载转场 / 冷却 / 发起新抓取 ----
        if self.grasp_action is None:
            if pm.full():
                a = self.params.anchor("rough")
                cmds.append(C.nav(a.x, a.y, a.theta))
                self.state = State.NAV_ROUGH
                self._place_pacer.reset()
                return cmds
            if now < self.grasp_cooldown_until:
                return cmds                              # 重抓冷却中
            if snap.indexed_pick:
                # 同一拍先纳入近点实测，再尝试判向。两个颜色本身不能区分旋向。
                observed = snap.near_block_color if snap.grasp_found else None
                if observed in pm.remaining:
                    if pm.phase == PickPhase.DIR_UNKNOWN:
                        pm.on_near_block(observed)
                    else:
                        pm.observe_position(observed, 0)
                pm.on_turntable(snap.turntable_direction)
                target = pm.current_target()
                # 到站时盘可能早已停稳。一次未能下探后，持续看近点，避免
                # 同一颜色反复触发动作、重置视觉跟踪，错过换色与判向。
                retry_near = not pm.misses or snap.turntable_direction is not None
                if pm.phase == PickPhase.DIR_KNOWN or (observed == target and retry_near):
                    cmds.append(C.align(0., 0.))
                    self.grasp_action = GraspAction(now, self.params, target,
                                                    (pm.locate(target), pm.step))
                return cmds
            if pm.phase == PickPhase.DIR_UNKNOWN:
                # 阶段一：先处理方向（进阶段二优先），再按近点颜色决定抓/等
                if snap.turntable_direction:
                    pm.on_turntable(snap.turntable_direction)
                if pm.phase == PickPhase.DIR_UNKNOWN and snap.near_block_color is not None:
                    d = pm.on_near_block(snap.near_block_color)
                    # 方向未锁定时，新帧确认近点已经是目标，也可直接抓取。
                    near_confirmed = (snap.motion_feedback and snap.grasp_found
                                      and snap.near_block_color == pm.current_target())
                    if (d == "pick" and not snap.motion_feedback) or near_confirmed:
                        # 抓到确认延后到 VERIFY PASS（修复前此处直接 confirm）
                        cmds.append(C.align(0.0, 0.0))   # 占位：伺服对准近点
                        self.grasp_action = GraspAction(now, self.params,
                                                        pm.current_target())
            else:
                # 阶段二：推算位置上有目标（grasp_found）→ 抓；没有 → 追（占位）
                if snap.grasp_found is True and (not snap.motion_feedback or
                                                 snap.near_block_color == pm.current_target()):
                    cmds.append(C.align(0.0, 0.0))       # 占位：对准推算位置
                    self.grasp_action = GraspAction(now, self.params,
                                                    pm.current_target())
                elif snap.grasp_found is False and not snap.motion_feedback:
                    cmds.append(C.align(0.0, 0.0))       # 占位：按方向追下一位置
        return cmds

    def _on_nav_rough(self, snap):
        """NAV_ROUGH：去粗加工区，到达 → 平面放置。"""
        if snap.pose_arrived:
            self.state = State.PLACE_ROUGH
            self.placed = 0
        return []

    def _on_place_rough(self, snap):
        """PLACE_ROUGH：按任务码第 2/4 组位置平面放 3 块。放完 → 抓回。

        节拍（Issue #62 缺陷 2）：每块间隔 place_s 秒（时长驱动，官方规则放置后
        不可再碰 → 无需完成校验）；期间 ring_idx/pose_arrived 持续成立也不会
        连发 —— 修复前每 tick 白拿一块、300ms 放完 3 块。
        """
        cmds = []
        if self._place_pacer.busy(snap.now):
            return cmds
        if self.placed >= 3:
            self.state = State.PICK_ROUGH
            self.picked_back = 0
            self._place_pacer.reset()
        elif snap.ring_idx is not None and snap.pose_arrived:
            cmds.append(C.place("rough", self._rough_positions()[self.placed]))
            self.placed += 1
            self._place_pacer.start(snap.now)
        return cmds

    def _on_pick_rough(self, snap):
        """PICK_ROUGH：粗加工区按顺序抓回 3 块。装回 → 去暂存区。

        节拍（Issue #62 缺陷 2）：同放置，每块间隔 pick_s 秒（修复前每 tick
        grasp_found=True 就白拿一块）。
        """
        cmds = []
        if self._pick_pacer.busy(snap.now):
            return cmds
        if self.picked_back < 3 and snap.grasp_found:
            cmds.append(C.pick(self.picked_back))   # 占位：抓第 picked_back 块
            self.picked_back += 1
            self._pick_pacer.start(snap.now)
        elif self.picked_back >= 3:
            self.state = State.NAV_TEMP
            a = self.params.anchor("temp")
            cmds.append(C.nav(a.x, a.y, a.theta))
            self._pick_pacer.reset()
        return cmds

    def _on_nav_temp(self, snap):
        """NAV_TEMP：去暂存区，到达 → 暂存区放置。"""
        if snap.pose_arrived:
            self.state = State.PLACE_TEMP
            self.placed = 0
        return []

    def _on_place_temp(self, snap):
        """PLACE_TEMP：batch=1 平面放 / batch=2 码垛。放满 3 → 分支。

        节拍（Issue #62 缺陷 2）：同 _on_place_rough，每块间隔 place_s 秒。
        """
        cmds = []
        if self._place_pacer.busy(snap.now):
            return cmds
        if self.placed >= 3:
            self.stats["placed_correct"] += self.placed
            self._place_pacer.reset()
            if self.batch == 1:
                self.batch = 2
                self.state = State.NAV_READ
                a = self.params.anchor("raw")
                cmds.append(C.nav(a.x, a.y, a.theta))
            else:
                self.state = State.RETURN_HOME
                a = self.params.anchor("home")
                cmds.append(C.nav(a.x, a.y, a.theta))
        elif snap.pose_arrived and (snap.ring_idx is not None or
                                    (self.batch == 2 and snap.near_block_color is not None)):
            cmds.append(C.place("temp", self._storage_position(self.placed)))
            self.placed += 1
            self._place_pacer.start(snap.now)
        return cmds

    def _on_return_home(self, snap):
        """RETURN_HOME：导航回启停区，进入 → 显示统计。"""
        if snap.pose_arrived:
            self.state = State.SHOW_STATS
        return []

    def _on_show_stats(self, snap):
        """SHOW_STATS：屏幕显示任务码 + 计数，比赛结束（终态）。"""
        cmds = []
        cmds.append(C.show_stats(
            (self.task or {}).get("raw", ""),
            self.stats["picked_correct"],
            self.stats["placed_correct"]))
        return cmds

    # ---------------------------------------------------------------- 辅助

    def _batch_colors(self):
        """当前批次要抓的颜色顺序（task_code 解析结果的 batch1/batch2_colors）。

        任务码未解析时返回空列表（正常流程不会走到，防御性兜底）。
        """
        if not self.task:
            return []
        key = "batch%d_colors" % self.batch
        return list(self.task.get(key, []))

    def _rough_positions(self):
        return (self.task or {}).get("batch%d_pos" % self.batch, (1, 2, 3))

    def _storage_position(self, slot):
        task = self.task or {}
        first = task.get("batch1_pos", (1, 2, 3))
        if self.batch == 1 or not task:
            return first[slot]
        color = task["batch2_colors"][slot]
        return first[task["batch1_colors"].index(color)]
