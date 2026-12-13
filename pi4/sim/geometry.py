#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""geometry.py -- 比赛仿真器几何配置（2026-12-13 全面改版：SW 装配真值驱动）

坐标系（SW 总装1005 装配系，与 sw_dump --cascade 导出一致）：
    x/y = 地面平面，z 朝上，单位 mm。
    地面 GROUND_Z = -82.0（麦轮轴心 z=-42 减轮半径 40，四轮级联一致）。

摆位数据全部来自 sw_assembly_world.json（SolidWorks COM 从总装1005.SLDASM
读出的组件根系 4x4 变换，211 组件），不在本文件手写任何位置常量。
STL 全部为 SW 文档坐标系（z 朝上）导出，直接用组件变换渲染，无轴转换。

底盘 STL 特例：底盘1005-1 组件变换为单位阵，其导出 STL 坐标即根系坐标
（bbox z 底 -82.1 与麦轮轮底自洽），同样直渲染。

来源标注：
    [SW]    sw_assembly_world.json 真值
    [推导]  由 SW 真值/契约推算
"""

import os

# ---- 文件路径 ----
_HERE = os.path.dirname(os.path.abspath(__file__))
STL_DIR = os.environ.get("SIM_STL_DIR", r"D:\gongchuang\sw模型\仿真模型")
SW_WORLD_JSON = os.environ.get(
    "SIM_SW_WORLD", os.path.join(_HERE, "sw_assembly_world.json"))


def _stl(name):
    return os.path.join(STL_DIR, name)

# ---- 地面与基准 ----
GROUND_Z = -82.0            # [SW] 麦轮轮底（联轴器 z=-42 - 半径 40）

# ---- 组件名 → STL 映射（名字与 sw_assembly_world.json 一致）----
# 静态车体：总装文档 SaveAs STL（隐藏动件后导出，坐标系=总装根系，
# 全部机构本体——底盘/麦轮/OPS9/圆盘/升降伸缩滑轨滑台/塔——都在这一个文件里）
CHASSIS_STL = _stl("车体静态1005.STL")          # [SW] sw_full_static.py 导出
CHASSIS_COMP = None                             # 根系坐标直渲染
GIMBAL_STL = _stl("云台旋转底盘1005.STL")
GIMBAL_COMP = "底盘1005-1/云台旋转底盘1005-1"   # [SW] 根系位置 (0, 85, 4)
TURNTABLE_STL = _stl("物块放置圆盘1005.STL")
TURNTABLE_COMP = "物块放置圆盘1005-1"           # [SW] 根系位置 (0, -80, 21.5)
TURNTABLE_DIAMETER = 140.0                     # [SW] STL bbox 140×139.9
BLOCK_STL = _stl("比赛物块1005.STL")
BLOCK_COMPS = ["比赛物块1005-1", "比赛物块1005-2",
               "比赛物块1005-3", "比赛物块1005-4"]
OPS9_STL = _stl("总装配.STL")                  # [SW] 旧"总装配"= OPS9 从动轮模块
OPS9_COMP = "总装配-1"                         # 180° 旋转嵌入，变换已含在 json
OMNI_WHEEL_STL = _stl("58mm全向轮.STL")
OMNI_WHEEL_COMPS = ["总装配-1/58mm全向轮-1", "总装配-1/58mm全向轮-2"]
POD_WHEEL_RADIUS = 29.0                        # [SW] STL 径向 ±29
SLIDE_TOWER_COMP = "滑轨立柱1005-1"             # [SW] 机械臂塔根系 (164.6, -91, 304.5)
SLIDE_TOWER_STL = _stl("滑轨立柱1005.STL")      # 10×10×215 立柱（示意）
SAMPLE_STL = _stl("示例1005.STL")              # [SW] (0, 360, -82) 300×300 板
SAMPLE_COMP = "示例1005-2"

# ---- 动件（组件名 → STL；动画轴为 Guess，渲染后核对）----
LIFT_PLATE_STL = _stl("同步带压板1005.STL")     # 升降压板（竖直滑台）
LIFT_PLATE_COMP = "滑轨立柱1005-1/同步带压板1005-1"
EXTEND_PLATE_STL = _stl("6mm同步带压板1005.STL")  # 伸缩压板（水平滑台）
EXTEND_PLATE_COMP = "滑轨立柱1005-1/6mm同步带压板1005-1"
GRIPPER_STL = _stl("夹抓1005改.STL")
GRIPPER_COMP = "滑轨立柱1005-1/夹抓1005改-1"
GRIPPER_MIRROR = True                          # 单侧设计，第二爪镜像

# ---- 麦轮（轮体挂联轴器组件变换；轮心=联轴器原点）----
MECANUM_WHEEL_STL = _stl("麦轮.STL")            # STL 轮轴沿零件 z，径向 80
MECANUM_RADIUS = 40.0                          # [契约] 80mm 直径
MECANUM_HUB_COMPS = [                          # [SW] 联轴器=轮轴锚点
    "底盘1005-1/联轴器1005-1", "底盘1005-1/联轴器1005-2",
    "底盘1005-1/联轴器1005-3", "底盘1005-1/联轴器1005-4",
]

# ---- 行程（供动画/测试；轴语义待与 v1 CMD 帧冻结）----
LIFT_TRAVEL_MM = (0.0, 140.0)      # [待冻结] 升降 Δz（v1 时代 149→289 是 y-up 口径）
EXTEND_TRAVEL_MM = (0.0, 200.0)    # [待冻结] 伸缩 Δd
GRIP_GAP_MAX_MM = 40.0             # [待冻结] 夹爪开口

# ---- 比赛 场地（280×287.52 规则布局，下一轮做地图场景）----
FIELD = None
