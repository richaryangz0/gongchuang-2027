"""总装 1005 的显示几何（mm）。SW 地面 x 右、y 上、z 向上。"""
import math
import os
from pathlib import Path

STL_DIR = Path(os.environ.get("SIM_STL_DIR", Path(__file__).resolve().parents[2] / "sw模型/仿真模型"))
RIG_PATH = STL_DIR / "joints1005.npz"
GROUND_Z = -82.0
MECANUM_RADIUS = 40.0
POD_WHEEL_RADIUS = 29.0

# 以下各轴为总装导出姿态，在该姿态上施加关节增量。
GIMBAL_AXIS = (0., 85., 0.)
TRAY_AXIS = (0., -80., 0.)
TRAY_Z = 25.5
TRAY_RADIUS = 44.
TRAY_CAD_ZERO = -4.16  # 舵机中位对齐中槽，1005 网格的装配偏角
# SW 1005 后摄镜筒直径 12 的外端面中心和朝外法线，实际光心需独立标定。
REAR_LENS = (63.73108, -110.7761, 31.5)
REAR_FORWARD = (.896862356, -.442309750, 0.)
EXTEND_DIR = (0.544450593, -0.838792913, 0.)  # 滑台1005-1 局部 +X
# 0° 指向 1005 电池中部，射线经过 SW 平面坐标约 (93.25, 93.2) mm。
GIMBAL_HOME_YAW_DEG = 5.
GIMBAL_HOME_OFFSET_DEG = GIMBAL_HOME_YAW_DEG - math.degrees(math.atan2(EXTEND_DIR[1], EXTEND_DIR[0]))
CROSS_DIR = (-EXTEND_DIR[1], EXTEND_DIR[0], 0.)
JAW_AXES = ((45.298956, -12.339306, 157.944431), (70.462750, 3.994217, 157.944421))
CAMERA_CENTER = (87.008, -49.048, 175.)  # 仅几何检查，光学外参待标定
TOOL_CENTER = (87.270292, -49.450589, 115.944431)  # SW 第四块中心线与夹指接触高度
# 显示轮轴取 SW 联轴器，FL/FR/RL/RR。这里 y=±94，不能反写到物理模型。
WHEEL_AXES = ((-112.7, 94., -42.), (112.7, 94., -42.),
              (-112.7, -94., -42.), (112.7, -94., -42.))
POD_AXES = ((-17.208064, -20.158523, -58.7), (-58.958064, 21.591477, -58.7))
# SW 转轴的基准点在轮面内侧。双排滚子宽 26 mm，等载时用两排中面。
# SW x 向右、y 向前，地图正偏航对应 SW 顺时针。每 rad 导致前轮 -x、右轮 +y mm。
POD_TREAD_HALF_MM = 13.
POD_YAW_MM = (-(POD_AXES[0][0]+POD_TREAD_HALF_MM), POD_AXES[1][1]+POD_TREAD_HALF_MM)
# 自由态测量轮低于麦轮；平场工作姿态按麦轮接地面限位，行程仅用于显示。
POD_COMPRESSION_MM = GROUND_Z - (POD_AXES[0][2] - POD_WHEEL_RADIUS)

# docs 命题与运行 PDF 图 1 至 5，原料盘与二维码板随机位置取区间中值。
FIELD_SIZE = 2400.
FIELD_LANE_W = 400.
FIELD_PAD_SIZE = 450.
FIELD_PAD_CENTER = 425.
FIELD_START_SIZE = 300.
STARTS = {1: (1050., 1050.), 2: (1050., -1050.)}
# 启停区保持相对 CAD 的收车角，换算到新的云台中位。
START_GIMBAL_DEG = -3.75 - GIMBAL_HOME_OFFSET_DEG


def start_pose(zone):
    return (*STARTS[zone], 183. if zone == 1 else 3.)


FIELD_STORAGE_CENTER = (-1125., 0.)
FIELD_ROUGH_CENTER = (0., -1125.)
FIELD_RING_PITCH = 150.  # 图 3 两端环心跨距 300
RING_DIAMETERS = (53., 58., 65., 75., 85., 95.)  # 物料最大直径 50 + 表 3
RING_STROKE = 1.5
RAW_RADIUS = 150.
RAW_HEIGHT = 90.
RAW_CENTER = (0., FIELD_SIZE/2 + RAW_RADIUS - 80.)  # 转盘伸入场内 75~85
QR_POS = (1200., 0.)
TASK = "156+123+516+231"
# 命题与运行图 5，沿轴线自底向上的 (高度, 半径)，单位 mm。
BLOCK_PROFILE = ((0., 25.), (8., 25.), (52., 15.), (60., 15.))
BLOCK_HEIGHT = BLOCK_PROFILE[-1][0]
BLOCK_RADIUS = BLOCK_PROFILE[0][1]


def ring_xyz(station, ring):
    offset = FIELD_RING_PITCH * (ring - 2)
    if station == "rough":
        return (-offset, FIELD_ROUGH_CENTER[1], GROUND_Z)
    return (FIELD_STORAGE_CENTER[0], offset, GROUND_Z)


def pod_option(arms):
    """导航与离线解算共享标定参数。历史零杆臂记录不使用新几何。"""
    if (not isinstance(arms, (tuple, list)) or len(arms) != 2 or
            not all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= 500 for v in arms)):
        raise ValueError("OPS9 杆臂须为两个有限的 mm/rad 数值")
    return "--pod-yaw-mm=" + ",".join(map(str, arms))
