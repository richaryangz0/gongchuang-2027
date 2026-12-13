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
STL_DIR = os.environ.get("SIM_STL_DIR", os.path.abspath(
    os.path.join(_HERE, "..", "..", "sw模型", "仿真模型")))
SW_WORLD_JSON = os.environ.get(
    "SIM_SW_WORLD", os.path.join(_HERE, "sw_assembly_world.json"))


def _stl(name):
    return os.path.join(STL_DIR, name)

# ---- 地面与基准 ----
GROUND_Z = -82.0            # [SW] 麦轮轮底（联轴器 z=-42 - 半径 40）

# ---- 组件名 → STL 映射（差分提取方案，2026-12-13）----
# 车体：总装 SaveAs STL（根系坐标实证正确）；动件：差分提取（extract_diff.py），
# 三角面即根系坐标真值，动画在 root 坐标上叠加平移/旋转。
# 背景差分：嵌套子装配的 Transform2 级联与导出 STL 对不上（多次实证），
# 故动件几何一律用差分提取，不手推摆位。
CHASSIS_STL = _stl("diff_body.STL") if os.path.isfile(_stl("diff_body.STL")) else _stl("diff_body.stl")
# 1005 版 diff_body 中的车外孤立网格，包围盒向外取整到 mm，仅供实时显示去除。
DETACHED_MESHES = (
    ((-150, 210, -83), (150, 510, 59), 1020),  # 示例1005-2 (0,360,-82)
    ((241, -205, 296), (262, -172, 330), 1368),  # 游离齿轮
)
GIMBAL_STL = _stl("gimbal_root.STL")            # [SW差分] 根系 z[-30,36]，中心 (0,85)
LIFT_STL = _stl("lift_root.STL")                # [SW差分] 升降组 z[180,254]
EXTEND_STL = _stl("extend_root.STL")            # [SW差分] 伸缩组 z[226,246]
GRIPPER_STL = _stl("grip_root.STL")             # [SW差分] 夹爪(单侧) x[31,91] y[-81,-12] z[112,166]
BLOCK_STL = _stl("比赛物块1005.STL")
BLOCK_COMPS = ["比赛物块1005-1", "比赛物块1005-2",
               "比赛物块1005-3", "比赛物块1005-4"]
POD_WHEEL_RADIUS = 29.0                        # [SW] STL 径向 ±29
MECANUM_RADIUS = 40.0                          # [契约] 麦轮 80mm 直径（demo 轮角换算）

# ---- 动画轴（root 坐标；[Guess] 待 demo 肉眼核对）----
GIMBAL_AXIS = (0.0, 85.0)           # [SW差分] 云台几何中心 (x=0, y=85)
LIFT_DIR = (0.0, 0.0, 1.0)          # 升降沿世界 z（导轨竖直）
EXTEND_DIR = (0.0, -1.0, 0.0)       # [Guess] 伸缩悬臂朝 -y（法兰 y=-144 最远端）
GRIP_DIR = (1.0, 0.0, 0.0)          # [Guess] 夹爪开口沿 x（左右分爪）

# ---- 行程（供动画/测试；轴语义待与 v1 CMD 帧冻结）----
LIFT_TRAVEL_MM = (0.0, 140.0)      # [待冻结] 升降 Δz
EXTEND_TRAVEL_MM = (0.0, 200.0)    # [待冻结] 伸缩 Δd
GRIP_GAP_MAX_MM = 40.0             # [待冻结] 夹爪开口

# ---- 比赛场地（2027 工程实践大赛 搬运赛项 初赛场地，docs 命题与运行 PDF 图1）----
# 场地 2400×2400，中心为原点；x 向右、y 向上（与图1 同向），z 基准=GROUND_Z。
# 随机项（转盘 x、启停区 y、障碍物）取图示范围中值，待现场校准。
FIELD_SIZE = 2400.0
FIELD_LANE_W = 400.0          # 十字灰色行车道宽
FIELD_PAD_SIZE = 450.0        # 四个淡黄色区域
FIELD_PAD_CENTER = 425.0      # 淡黄区中心距中线（200 车道半宽 + 225 半区）
FIELD_START_SIZE = 300.0      # 启停区 300×300（蓝色，2 处，右侧上下角）
FIELD_START1_CENTER = (1050.0, 900.0)    # [图1] 右上，距顶 300，距右 150
FIELD_START2_CENTER = (1050.0, -900.0)   # [图1] 右下对称
FIELD_STORAGE_SIZE = (150.0, 580.0)      # 暂存区 宽×长（左侧竖放）
FIELD_STORAGE_CENTER = (-1125.0, 0.0)    # [图1] 贴左边界
FIELD_ROUGH_SIZE = (580.0, 150.0)        # 粗加工区 长×宽（底边横放）
FIELD_ROUGH_CENTER = (0.0, -1125.0)      # [图1] 贴底边界
FIELD_RING_PITCH = 300.0                 # 区域内 3 圆环间距
FIELD_TURNOUT_DIA = 300.0                # 原料区转盘顶面直径
FIELD_TURNOUT_H = 100.0                  # 转盘总高 80-100
FIELD_TURNOUT_CENTER = (0.0, 1025.0)     # [图1] 距顶边 ~175，x 随机 1100-1300 取中
FIELD_QR_POS = (1170.0, 0.0)             # 二维码板（右缘中部，A4 横放）
FIELD_OBS_SIZE = (50.0, 100.0)           # 障碍物 φ50×100（黑色，随机抽签）
FIELD_OBS_SAMPLES = [(-600.0, 600.0), (600.0, -600.0), (-600.0, -600.0)]
