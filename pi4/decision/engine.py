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
    ring_idx: int = None                  # ring 行：当前对准环号（放置用，占位）

    # ---- 运动解算 ----
    pose_arrived: bool = False            # 是否已到达当前导航目标位姿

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

    # ---------------------------------------------------------------- 主循环

    def tick(self, snap):
        """喂一次快照，返回本轮要下发的 Command 列表（可能为空）。"""
        handler = getattr(self, "_on_" + self.state.value)
        return handler(snap) or []

    # ---------------------------------------------------------------- 各状态

    def _on_init(self, snap):
        """INIT 上电自检：等一键启动 + 407 握手就绪，然后去原料区读码。"""
        cmds = []
        if snap.start_signal and snap.f407_state == "READY":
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
            if parsed:
                self.task = parsed
        if snap.pose_arrived and self.task is not None:
            self.state = State.PICK
            self.pick = PickMachine(self._batch_colors())
        return cmds

    def _on_pick(self, snap):
        """PICK：驱动抓取子状态机，载物区抓满 3 → 去粗加工区。"""
        cmds = []
        pm = self.pick
        if pm.phase == PickPhase.DIR_UNKNOWN:
            # 阶段一：只看近点物块，方向未知。先处理方向（进阶段二优先），
            # 再按近点颜色决定抓/等，避免方向到来时误抓。
            if snap.turntable_direction:
                pm.on_turntable(snap.turntable_direction)   # 视觉给方向 → 进阶段二
            if pm.phase == PickPhase.DIR_UNKNOWN and snap.near_block_color is not None:
                d = pm.on_near_block(snap.near_block_color)
                if d == "pick":
                    cmds.append(C.align(0.0, 0.0))   # 占位：视觉伺服对准近点
                    pm.confirm_pick()
        else:
            # 阶段二：默认不动、不在就追
            if snap.grasp_found is not None:
                d = pm.on_predicted_result(snap.grasp_found)
                if d == "chase":
                    cmds.append(C.align(0.0, 0.0))   # 占位：按方向追下一位置
                elif d == "next":
                    cmds.append(C.pick(pm.current_target()))  # 占位：抓下一个目标
                # d == "done"：本批抓满，下面 pm.full() 统一转 NAV_ROUGH，不再发 pick

        if pm.full():
            self.state = State.NAV_ROUGH
            a = self.params.anchor("rough")
            cmds.append(C.nav(a.x, a.y, a.theta))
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
        if snap.ring_idx is not None and snap.pose_arrived:
            # 占位：视觉伺服对准 2 号环，逐块放下
            cmds.append(C.place("rough", snap.ring_idx))
            self.placed += 1
            self._place_pacer.start(snap.now)
        if self.placed >= 3:
            self.state = State.PICK_ROUGH
            self.picked_back = 0
            self._place_pacer.reset()
        return cmds

    def _on_pick_rough(self, snap):
        """PICK_ROUGH：粗加工区按顺序抓回 3 块。装回 → 去暂存区。

        节拍（Issue #62 缺陷 2）：同放置，每块间隔 pick_s 秒（修复前每 tick
        grasp_found=True 就白拿一块）。
        """
        cmds = []
        if self._pick_pacer.busy(snap.now):
            return cmds
        if snap.grasp_found:
            cmds.append(C.pick(self.picked_back))   # 占位：抓第 picked_back 块
            self.picked_back += 1
            self._pick_pacer.start(snap.now)
        if self.picked_back >= 3:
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
        if snap.ring_idx is not None and snap.pose_arrived:
            # 占位：batch=1 对准 2 号环平面放；batch=2 换成同色块顶面码垛
            cmds.append(C.place("temp", snap.ring_idx))
            self.placed += 1
            self._place_pacer.start(snap.now)
        if self.placed >= 3:
            self._place_pacer.reset()
            if self.batch == 1:
                # 第一批放完 → 第二批，回原料区重新抓
                self.batch = 2
                self.state = State.PICK
                self.pick = PickMachine(self._batch_colors())
            else:
                self.state = State.RETURN_HOME
                a = self.params.anchor("home")
                cmds.append(C.nav(a.x, a.y, a.theta))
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
