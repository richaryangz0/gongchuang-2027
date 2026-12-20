"""运动副正解。输入为反馈量，输出为总装参考网格到场景的齐次变换（mm）。"""
from functools import lru_cache
import math
import numpy as np

import geometry as G
from mechanism import AXES


def translation(xyz):
    m = np.eye(4)
    m[:3, 3] = xyz
    return m


def rotate(axis, pivot, degrees):
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    x, y, z = a
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    angle = math.radians(degrees)
    r = np.eye(3) + math.sin(angle)*k + (1-math.cos(angle))*(k @ k)
    m = np.eye(4)
    m[:3, :3] = r
    m[:3, 3] = pivot - r @ pivot
    return m


def validate(pose, wheel_deg, pod_deg, joints):
    if (len(pose) != 3 or len(wheel_deg) != 4 or len(pod_deg) != 2 or
            not all(math.isfinite(v) for v in (*pose, *wheel_deg, *pod_deg))):
        raise ValueError("底盘位姿或轮角无效")
    if joints.keys() != AXES.keys() or not all(
            s.minimum <= joints[k] <= s.maximum for k, s in AXES.items()):
        raise ValueError("关节反馈缺失或越界")


def _arm(chassis, gimbal_deg, lift_mm, extend_mm):
    tower = chassis @ rotate((0., 0., 1.), G.GIMBAL_AXIS, G.GIMBAL_HOME_OFFSET_DEG + gimbal_deg)
    lift = tower @ translation((0., 0., lift_mm-AXES["lift_mm"].reference))
    shift = extend_mm-AXES["extend_mm"].reference
    tool = lift @ translation(shift * np.asarray(G.EXTEND_DIR))
    return tower, lift, tool


@lru_cache(maxsize=1)
def tool_center_local(gimbal_deg, lift_mm, extend_mm):
    """只复用相同关节反馈对应的车体系夹爪中心。车身位姿、物块和指尖仍逐拍更新。"""
    _, _, tool = _arm(np.eye(4), gimbal_deg, lift_mm, extend_mm)
    x, y, z, _ = tool @ [*G.TOOL_CENTER, 1.]
    return float(x), float(y), float(z)


def forward(pose, wheel_deg, pod_deg, joints, tray_zero_deg=0.):
    """底盘位姿和关节必须使用同一快照。每帧从零位计算，不累乘上一帧。"""
    validate(pose, wheel_deg, pod_deg, joints)
    x, y, heading = pose
    z = (0., 0., 1.)
    chassis = translation((x, y, 0.)) @ rotate(z, (0., 0., 0.), heading)
    tower, lift, tool = _arm(chassis, joints["gimbal_deg"], joints["lift_mm"], joints["extend_mm"])
    jaw = joints["jaw_deg"]
    tray = chassis @ rotate(z, G.TRAY_AXIS, joints["tray_deg"]+tray_zero_deg)
    transforms = {
        "body": chassis,
        "tower": tower,
        "lift": lift,
        "tool": tool,
        "camera": tool,
        "jaw0": tool @ rotate(G.EXTEND_DIR, G.JAW_AXES[0], -jaw),
        "jaw1": tool @ rotate(G.EXTEND_DIR, G.JAW_AXES[1], jaw),
        "tray": tray,
        "tray_camera": tray,
    }
    # 滚动时接地点相对轮心速度与车速相反。SW 前向 +Y，故轮轴取 -X。
    for i, value in enumerate(wheel_deg):
        transforms[f"wheel{i}"] = chassis @ rotate((-1, 0, 0), G.WHEEL_AXES[i], value)
    for i, axis in enumerate(((-1, 0, 0), (0, 1, 0))):
        transforms[f"pod{i}"] = (chassis @ translation((0., 0., G.POD_COMPRESSION_MM)) @
                                 rotate(axis, G.POD_AXES[i], pod_deg[i]))
    return transforms
