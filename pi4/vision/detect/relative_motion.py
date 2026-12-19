"""俯视物块的运动证据。只消费采集时刻的测量，独立于图像生成器、导航和串口。"""
from dataclasses import dataclass
from functools import lru_cache
import math

import cv2
import numpy as np


def normalize_plate(frame):
    """近点白色盘面提供灰度参照。仅限盘面占主要视野的工位，过暗或缺参照时拒绝。"""
    small = cv2.resize(frame, (80, 45), interpolation=cv2.INTER_AREA).astype(np.float32)
    # 排除左右夹指。中部候选必须近中性，少量白色反光不构成参考面。
    roi = small[:, 20:60]
    neutral = roi[np.ptp(roi, axis=2) <= .18 * np.max(roi, axis=2)]
    if len(neutral) < roi.shape[0]*roi.shape[1]*.2:
        return None
    white = np.percentile(neutral, 85, axis=0)
    if min(white) < 90.:
        return None
    gain = np.clip(240./white, 1., 2.7)
    lut = np.minimum(np.arange(256)[:, None, None]*gain, 255).astype(np.uint8)
    return cv2.LUT(frame, lut)


@lru_cache(maxsize=1)
def _centroid_table():
    """图 5 的三个直段/锥台投影轮廓，沿径向预计算中心偏差。只用于原料高位。"""
    # 镜头离原料面 167 mm，现有 WorkcellVision 以底座上缘 159 mm 换算。
    angle = np.arange(64)*math.tau/64
    circle = np.column_stack((np.cos(angle), np.sin(angle)))
    profile = ((0., 25.), (8., 25.), (52., 15.), (60., 15.))
    offsets = np.arange(0., 61., .5)
    projected = []
    for x in offsets:
        pts = np.vstack([(circle*r + (x, 0.))*159./(167.-z) for z, r in profile])
        moments = cv2.moments(cv2.convexHull(pts.astype(np.float32)))
        projected.append(moments["m10"]/moments["m00"])
    return projected, offsets


def high_center(center_mm):
    """将高位完整轮廓的形心换算成柱轴落点。升降途中及遮挡时不可复用此比例。"""
    if center_mm is None:
        return None
    radius = math.hypot(*center_mm)
    if not math.isfinite(radius) or radius > 60.:
        return None
    scale = float(np.interp(radius, *_centroid_table()))/radius if radius > 1e-6 else 1.
    return tuple(x*scale for x in center_mm)


@dataclass(frozen=True)
class CameraPlane:
    """初始车右、车前为平面 +X、+Y。yaw 为图像右轴相对 +X 的逆时针弧度。"""
    stamp: float
    x_mm: float
    y_mm: float
    yaw: float

    def point(self, center_mm):
        u, v = center_mm  # 由当前工作高度的标定得到，向右、向下为正
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.x_mm + c*u + s*v, self.y_mm + s*u - c*v


@dataclass(frozen=True)
class Motion:
    state: str = "unknown"
    speed: float | None = None
    vx: float = 0.  # 在初始车右方向的分量，仅在原料近点可用于判向


class RelativeMotion:
    """从同色连续帧中消去相机自身平移和转动。缺观测、不同步、跳变均不给静止票。"""
    def __init__(self):
        self.last_stamp = -math.inf
        self.clear()

    def clear(self):
        self.last = None
        self.still = 0

    def update(self, stamp, color, center_mm, camera, now):
        if (not math.isfinite(stamp) or stamp <= self.last_stamp or not math.isfinite(now)
                or not 0 <= now-stamp <= .1):
            self.clear()
            return Motion()
        self.last_stamp = stamp
        if (camera is None or center_mm is None or color not in range(1, 7)
                or not all(map(math.isfinite, (*center_mm, camera.stamp, camera.x_mm,
                                               camera.y_mm, camera.yaw)))
                or abs(camera.stamp-stamp) > .01):
            self.clear()
            return Motion()
        point = camera.point(center_mm)
        previous = self.last
        self.last = stamp, color, point
        if previous is None or previous[1] != color or not .025 <= stamp-previous[0] <= .15:
            self.still = 0
            return Motion()
        dt = stamp-previous[0]
        speed = math.dist(point, previous[2])/dt
        vx = (point[0]-previous[2][0])/dt
        # 模型转盘半径 100 mm、6–10 s/圈，对应 63–105 mm/s。
        # 低速段容纳轮廓中心的视差。中间段立即停跟，但不推算停位。
        self.still = self.still+1 if speed <= 16. else 0
        if 32. <= speed <= 145.:
            return Motion("moving", speed, vx)
        return Motion("still" if self.still >= 2 else "unknown", speed, vx)
