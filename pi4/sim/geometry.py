#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""geometry.py -- 比赛仿真器几何配置（单点，2026-12-13 从 SolidWorks 装配体实测/推导）

坐标系（装配系，与 STL 导出一致）：
    x/z = 地面平面，y 向上，单位 mm。
    地面 y=-17.7（由 OPS9 从动轮：轴高 11.3 - 轮半径 29 反推）。

所有数值**可改**：3D 渲染后肉眼核对，偏差改这里即可。来源标注：
    [实测] 用户在 SolidWorks 量取
    [推导] 由实测/契约几何推算
    [契约] docs/接口契约.md 冻结值

STL 清单：sw模型/仿真模型/ 下，加载时按 role 给 transform（见 MESHES）。
"""

import os

# STL 根目录（单点，可用环境变量 SIM_STL_DIR 覆盖，挪 WSL/Pi 时只改这里）
STL_DIR = os.environ.get("SIM_STL_DIR", r"D:\gongchuang\sw模型\仿真模型")


def _stl(name):
    return os.path.join(STL_DIR, name)


# ---- 地面与基准 ----
GROUND_Y = -17.7            # [推导] OPS9 轮：轴 11.3 - 半径 29
TOP_PLATE_Y = (0.0, 3.0)    # [实测] 底板底/顶面（底板 STL y 0..3）

# ---- 底盘（静态本体，来自 总装配.STL，装配坐标系原样加载）----
CHASSIS_STL = _stl("总装配.STL")

# ---- 麦轮 ×4（80mm，动力轮）----
MECANUM_WHEEL_STL = r"D:\gongchuang\sw模型\仿真模型\麦轮.STL"
MECANUM_RADIUS = 40.0       # [契约] 直径 80
# [契约+推导] 车体中心 = 底板中心 (38.05, -38.1)；轮位 X±124.76 / Y±117（契约）
# 装配系映射：车体 X → 装配 x，车体 Y → 装配 z；轮轴高 y=22.3 [推导]
CHASSIS_CENTER = (38.05, -38.1)
MECANUM_AXIS_Y = 22.3
MECANUM_POSITIONS = {       # name -> (x, y, z) 轮轴心（装配系）
    "fl": (CHASSIS_CENTER[0] - 124.76, MECANUM_AXIS_Y, CHASSIS_CENTER[1] + 117.0),
    "fr": (CHASSIS_CENTER[0] + 124.76, MECANUM_AXIS_Y, CHASSIS_CENTER[1] + 117.0),
    "rl": (CHASSIS_CENTER[0] - 124.76, MECANUM_AXIS_Y, CHASSIS_CENTER[1] - 117.0),
    "rr": (CHASSIS_CENTER[0] + 124.76, MECANUM_AXIS_Y, CHASSIS_CENTER[1] - 117.0),
}
# X 构型对角平行（FL∥RR / FR∥RL）——3D 渲染时按此排辊子朝向，初始 0°

# ---- OPS9 编码器从动轮 ×2（58mm 全向轮，里程计来源 = ENCODER 0x14 的两路）----
OMNI_WHEEL_STL = r"D:\gongchuang\sw模型\仿真模型\58mm全向轮.STL"
POD_WHEEL_RADIUS = 29.0     # [实测] 58mm 全向轮
POD_POSITIONS = {           # [推导] 从删除前总装配包围盒记录的轴心
    "pod1": (-16.3, 11.3, -56.0),
    "pod2": (56.0, 11.3, 16.3),
}

# ---- 云台（机械臂底座旋转自由度，整个云台视为绕轴旋转）----
GIMBAL_STL = r"D:\gongchuang\sw模型\仿真模型\云台旋转底盘1005.STL"
GIMBAL_DIAMETER = 110.0     # [实测]
# [推导] 轴心 (55, -21.2)：110 圆与底板前缘 x=110、"半边"线相切 —— 待 3D 肉眼确认
GIMBAL_AXIS = (55.0, -21.2)
GIMBAL_ORIGIN_Y = 75.0      # [实测] 原点面距上底板 34 → 34 + 顶板顶 41 = 75
GIMBAL_BOTTOM_Y = 41.0      # [推导] 底面贴合上底板顶面
GIMBAL_TOP_Y = 107.0        # [推导] 原点 + 32

# ---- 升降（同步带压板，平移自由度）----
LIFT_PLATE_STL = r"D:\gongchuang\sw模型\仿真模型\同步带压板1005.STL"
LIFT_PULLEY_RADIUS = None   # [待实测] 同步带轮半径 —— 压板位移 = 轴角 × 此半径
LIFT_TRAVEL = (149.0, 289.0)  # [实测] 压板底部 y：云台顶+42 → +182（行程 140）
LIFT_BASE_Y = 107.0         # [实测] 升降底座贴合云台顶，直径同云台 110

# ---- 伸缩（6mm 同步带压板，平移自由度）----
EXTEND_PLATE_STL = r"D:\gongchuang\sw模型\仿真模型\6mm同步带压板1005.STL"
EXTEND_TRAVEL = (10.0, 210.0)  # [实测] 压板内侧面距云台轴 10 → 210（行程 200）

# ---- 夹爪（舵机开合；单侧设计，两侧等效镜像）----
GRIPPER_STL = r"D:\gongchuang\sw模型\仿真模型\夹抓1005改.STL"
GRIPPER_MIRROR = True       # 第二爪 = 第一爪沿夹爪中线镜像

# ---- 转盘（物块放置圆盘，判向/抓取源头）----
TURNTABLE_STL = r"D:\gongchuang\sw模型\仿真模型\物块放置圆盘1005.STL"
TURNTABLE_DIAMETER = 140.0  # [实测]
# [推导] 车尾方向（-x，车头=+x 假设待确认）：距云台轴 165，中线 z 同云台
TURNTABLE_AXIS = (GIMBAL_AXIS[0] - 165.0, GIMBAL_AXIS[1])
TURNTABLE_TRAY_Y = 64.5     # [实测] 托盘面 = 上底板顶 41 + 23.5

# ---- 物块（比赛物块，场上 3 块/批）----
BLOCK_STL = r"D:\gongchuang\sw模型\仿真模型\比赛物块1005.STL"

# ---- 场地（3D 里简单几何生成：280×287.52 比赛场地按规则另配）----
FIELD = None                # [待定] 场地 STL 或代码生成，暂无
