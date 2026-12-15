#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""states.py -- 决策层状态机：顶层状态定义（唯一基准）

本文件是决策层状态机的"状态"唯一来源。状态怎么流转、每个状态干什么、
超时与异常怎么处理，全部以这里的枚举 + 注释为准，engine.py 只做流转。
docs/决策层状态机.md 降级为人读的解释性文档，不要与这里冲突；冲突以本文件为准。

顶层流转（batch ∈ {1, 2}，两批循环）：

    INIT 上电自检
      │ 一键启动
      ▼
    NAV_READ 去原料区锚点 + 远程读码（后转盘相机）
      │ 读码完成 + 到达锚点
      ▼
    PICK(batch) 抓 3 块装车（内部走抓取子状态机 pick.py）
      │ 载物区满 3
      ▼
    NAV_ROUGH 去粗加工区
      │ 到达
      ▼
    PLACE_ROUGH 平面放 3 块（按任务码第 2/4 组位置）
      │ 3 块放完
      ▼
    PICK_ROUGH 粗加工区抓回 3 块
      │ 3 块装回
      ▼
    NAV_TEMP 去暂存区
      │ 到达
      ▼
    PLACE_TEMP 暂存区放（batch=1 平面 / batch=2 码垛）
      │ batch=1 → batch=2，回到 NAV_READ
      │ batch=2 → 继续
      ▼
    RETURN_HOME 回启停区
      │ 进入启停区
      ▼
    SHOW_STATS 屏幕显示统计 → 结束

两批流程完全相同，只有 PLACE_TEMP 在第二批是码垛（伺服对象从圆环换成
物块顶面圆心），且码垛位置由"颜色一致"决定。用 batch ∈ {1,2} 区分。
"""
from enum import Enum


class State(Enum):
    """决策层 10 个顶层状态。值是短字符串，便于日志/遥测打印。"""

    # ---- 上电自检：开机加载 match_params.yaml，等 407 握手(HELLO→READY)、
    #      自检视觉/定位/407 链路。收到"一键启动"且各链路就绪才退出。
    #      异常：某链路未就绪 → 停在 INIT 上报。超时：无（计时未开始）。
    INIT = "init"

    # ---- 去原料区 + 远程读码：下发导航目标(原料区锚点) + 同时启动后转盘相机
    #      远程读码(不去二维码板前)。退出条件 = 到达锚点 且 任务码解析完成
    #      (得到 4 组：批1颜色/批1位置/批2颜色/批2位置)。读码失败重试，N 次后降级。
    NAV_READ = "nav_read"

    # ---- 抓取一批：内部抓取子状态机(pick.py)，循环抓 3 块装入载物区(容量 3)。
    #      退出条件 = 载物区满 3。等转盘停豁免 23s(15s+8s)。
    PICK = "pick"

    # ---- 去粗加工区：下发导航目标(粗加工区锚点)，到达即退出。
    NAV_ROUGH = "nav_rough"

    # ---- 粗加工区平面放置：视觉伺服对准中间 2 号环(基准)，3 环相对位置已知；
    #      按任务码第 2 组(batch=1)/第 4 组(batch=2)位置逐块放下 3 块。
    #      硬约束：物料底面碰地=放置完毕，不可再移动(放前确认、放后不动)。
    PLACE_ROUGH = "place_rough"

    # ---- 粗加工区抓回：按顺序抓回 3 块装车。退出 = 3 块装回。
    PICK_ROUGH = "pick_rough"

    # ---- 去暂存区：下发导航目标(暂存区锚点)，到达即退出。
    NAV_TEMP = "nav_temp"

    # ---- 暂存区放置：batch=1 平面放(对准 2 号环)；batch=2 码垛(伺服对象换成
    #      已放物块顶面圆心，按"颜色一致"叠到 batch1 同色块上)。
    #      码垛掉落 → 该块不计分，继续。
    PLACE_TEMP = "place_temp"

    # ---- 回启停区：导航回配置文件指定的启停区(1/2)。退出 = 进入启停区。
    RETURN_HOME = "return_home"

    # ---- 统计显示 + 结束：屏幕显示任务码 + 抓取正确数 + 放置正确数。比赛结束。
    SHOW_STATS = "show_stats"


# 顶层状态的顺序（用于日志/审计时按流程打印）。SHOW_STATS 之后没有下一状态。
FLOW_ORDER = (
    State.INIT,
    State.NAV_READ,
    State.PICK,
    State.NAV_ROUGH,
    State.PLACE_ROUGH,
    State.PICK_ROUGH,
    State.NAV_TEMP,
    State.PLACE_TEMP,
    State.RETURN_HOME,
    State.SHOW_STATS,
)


def next_in_flow(state):
    """返回流程里 state 的下一状态；SHOW_STATS 返回 None（流程终点）。

    注意：这只描述"正常线性推进"。真正的转移由 engine.py 根据进入/退出条件
    决定，PLACE_TEMP 在 batch=1 时会跳回 PICK，不是线性走到 RETURN_HOME。
    """
    idx = FLOW_ORDER.index(state)
    return FLOW_ORDER[idx + 1] if idx + 1 < len(FLOW_ORDER) else None
