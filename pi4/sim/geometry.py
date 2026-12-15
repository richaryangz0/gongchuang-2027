"""总装 1005 的显示几何（mm）。SW 地面 x 右、y 上、z 向上。"""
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
EXTEND_DIR = (0.544450593, -0.838792913, 0.)  # 滑台1005-1 局部 +X
CROSS_DIR = (-EXTEND_DIR[1], EXTEND_DIR[0], 0.)
JAW_AXES = ((45.298956, -12.339306, 157.944431), (70.462750, 3.994217, 157.944421))
CAMERA_CENTER = (87.008, -49.048, 175.)  # 仅几何检查，光学外参待标定
TOOL_CENTER = (87.270292, -49.450589, 115.944431)  # SW 第四块中心线与夹指接触高度
# 显示轮轴取 SW 联轴器，FL/FR/RL/RR。这里 y=±94，不能反写到物理模型。
WHEEL_AXES = ((-112.7, 94., -42.), (112.7, 94., -42.),
              (-112.7, -94., -42.), (112.7, -94., -42.))
POD_AXES = ((-17.208064, -20.158523, -58.7), (-58.958064, 21.591477, -58.7))

# docs 命题与运行 PDF 图 1 至 5，原料盘与二维码板随机位置取区间中值。
FIELD_SIZE = 2400.
FIELD_LANE_W = 400.
FIELD_PAD_SIZE = 450.
FIELD_PAD_CENTER = 425.
FIELD_START_SIZE = 300.
STARTS = {1: (1050., 1050.), 2: (1050., -1050.)}
# 1005 参考姿态的横梁超出车中心 ±150。以下仅使模型起姿投影入框。
START_GIMBAL_DEG = -3.75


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
