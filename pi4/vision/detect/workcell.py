"""双路相机的工位检测。仅消费 read() 的 BGR 帧和当前工作平面。"""
from dataclasses import dataclass
import math
import time

import cv2
import numpy as np

from detect_block import detect_blocks
from detect_qr import QrVoter, decode_qr
from detect_ring import detect_rings
from detect_turntable import TurntableTracker
from relative_motion import NearCalibration
from verify_grasp import VerifyGraspTracker
import obs_client


def preview_pair(top, rear):
    """两路同一拍画面，预览不消费检测队列。"""
    views = [cv2.resize(im, (416, 234), interpolation=cv2.INTER_AREA) for im in (rear, top)]
    ok, data = cv2.imencode(".jpg", np.vstack(views), [cv2.IMWRITE_JPEG_QUALITY, 82])
    if not ok:
        raise RuntimeError("预览编码失败")
    return data.tobytes()


@dataclass
class Observation:
    stamp: float
    mode: str
    lines: list
    measure: object = None
    color: int = 0
    radius: float = 0.
    preview: bytes = b""
    center_mm: tuple = None
    block_conf: float = 0.


class StopEdge:
    """只用高位同色图像的位移估计停盘起点。相机换位不允许跨帧作差。"""
    def __init__(self):
        self.last = self.moving = self.anchor = None

    def update(self, result):
        t, center = result.stamp, result.center_mm
        key = result.mode, result.color
        if self.last and t <= self.last[0]:
            return None
        if (not self.last or self.last[1] != key or not center or not self.last[2]
                or t - self.last[0] > .18):
            self.moving = None
        else:
            dt = t - self.last[0]
            speed = math.dist(center, self.last[2])/dt
            # R100、8 s/圈，标称线速度约 78.5 mm/s。用运动段较早的一帧保守计时。
            if 30. <= speed <= 125.:
                self.moving = self.last[0]
            elif speed > 125.:
                self.moving = None
            elif (self.moving is not None and speed <= 10. and
                  .14 <= t-self.moving <= .85 and result.measure is not None):
                self.anchor = self.moving
                self.moving = None
        self.last = t, key, center
        return self.anchor


class LiftCheck:
    """一次抬升的校验结果。输入是带采集时间的测量，不依赖仿真或传输方式。

    前三帧确认趋势，从第 3 帧开始逐帧发给决策，第 6 帧起允许机构交接。
    决策锁存结论后若再出现反证，禁止机构自行翻转结果。
    """
    def __init__(self, stale_s=.3):
        self.stale_s = stale_s
        self.reset()

    def reset(self):
        self.stamp = None
        self.value = None
        self.count = 0

    def update(self, stamp, measurement):
        """返回 (可转发当前帧, 可结束校验)。重复和倒序图像均不计票。"""
        if self.stamp is not None:
            if stamp <= self.stamp:
                return False, False
            stale = stamp - self.stamp > self.stale_s
            if self.count >= 3:
                if stale or (measurement is not None and measurement != self.value):
                    raise RuntimeError("夹持校验结论中断或矛盾，停止后盘交接")
            elif stale or measurement != self.value:
                self.reset()
        if measurement is None:
            return False, False
        self.stamp, self.value = stamp, measurement
        self.count += 1
        return self.count >= 3, self.count >= 6


class WorkcellVision:
    """top / rear 可以直接接 camera.open_cap 的返回值。去畸变后按焦距换算。"""

    def __init__(self, top, rear, focal, preview=False, near=NearCalibration()):
        self.top, self.rear = top, rear
        self.focal = focal
        self.near = near
        self.top_map = None
        self.preview = preview
        self.half_centering = True
        self.voter = QrVoter()
        self.tracker = TurntableTracker(window_s=.55, min_frames=3, jump_px=105., free_sign=-1)
        self.last_mode = ""
        # 空抓后物块留在盘面，投影半径约为近距时的 0.56 倍。持物时约为 1。
        self.grip = VerifyGraspTracker(shrink_ratio=.8)
        self.track_px = self.grip.track_px
        self.first_lift = False
        self.grip_color = None
        self.baseline_center = None

    def configure_top(self, intr):
        """将实拍下视图校正到仿真相同的居中针孔模型。每次更换内参只建一次表。"""
        k = np.asarray(intr["K"], dtype=np.float64)
        d = np.asarray(intr["D"], dtype=np.float64).ravel()
        if (intr.get("resolution") != [1280, 720] or k.shape != (3, 3) or d.size != 5
                or not np.isfinite(k).all() or not np.isfinite(d).all()
                or k[0, 0] <= 0 or k[1, 1] <= 0 or not np.array_equal(k[2], [0., 0., 1.])
                or not 0 <= k[0, 2] < 1280 or not 0 <= k[1, 2] < 720):
            raise ValueError("下视内参或分辨率与 1280×720 不符")
        new_k = np.array([[self.focal, 0., 640.], [0., self.focal, 360.], [0., 0., 1.]])
        self.top_map = cv2.initUndistortRectifyMap(k, d, None, new_k, (1280, 720), cv2.CV_16SC2)

    def rectify_top(self, frame):
        if self.top_map is None:
            return frame
        if frame.shape[:2] != (720, 1280):
            raise ValueError("下视分辨率与标定不符")
        return cv2.remap(frame, *self.top_map, cv2.INTER_LINEAR)

    def read(self, mode, station, stamp=None):
        stamp = time.monotonic() if stamp is None else stamp
        ok, top = self.top.read()
        rear_ok, rear = self.rear.read()
        if not ok or not rear_ok:
            raise RuntimeError("双相机取帧失败")
        return self.process(top, rear, mode, station, stamp)

    def process(self, top, rear, mode, station, stamp):
        """接收采集、虚拟投影或回放的 BGR 图像，标注只在当前检测帧上进行。"""
        if self.top_map is not None and mode and mode != "qr":
            top = self.rectify_top(top)
        result = Observation(stamp, mode, [])
        if mode != self.last_mode:
            self.tracker.reset()
            self.voter.reset()
            if mode.partition(":")[0] == "baseline":
                self.grip.reset()
                self.grip_color = None
                self.baseline_center = None
            self.first_lift = mode == "verify" and self.grip.baseline is not None
            self.last_mode = mode
        if mode == "qr":
            text, corners, _, _ = decode_qr(rear)
            voted = self.voter.push(text)
            if voted:
                result.lines.append(obs_client.fmt_qr(stamp, voted))
                result.measure = voted
            if corners is not None:
                cv2.polylines(rear, [corners.astype(np.int32)], True, (45, 210, 48), 3)
        elif mode.partition(":")[0] == "ring":
            self.ring(top, station, result)
        elif mode:
            self.block(top, station, result)
        if self.preview:
            # 画面取自检测器的同一帧。叠加在检测之后进行。
            result.preview = preview_pair(top, rear)
        return result

    def calibration(self, frame, distance):
        h, w = frame.shape[:2]
        scale = distance/self.focal
        return dict(H=np.array([[scale, 0., -w*.5*scale],
                                [0., scale, -h*.5*scale], [0., 0., 1.]]))

    def ring(self, frame, station, result):
        meta = self.calibration(frame, 257.)
        rings = detect_rings(frame, meta, method="radial")
        if not rings:
            return
        r = min(rings, key=lambda r: math.hypot(r.cx_mm, r.cy_mm))
        if math.hypot(r.cx_mm, r.cy_mm) > 30.:
            return
        result.measure = (r.cx_mm, r.cy_mm)
        tag = "c" if station == "rough" else "s"
        # 环号来自当前观察位。径向检测只估计圆心，不具备数字 OCR 能力。
        idx = int(result.mode.partition(":")[2] or "2")
        result.lines.append(obs_client.fmt_ring(result.stamp, tag, idx, r.cx_mm, r.cy_mm, r.conf))
        cv2.circle(frame, (round(r.u), round(r.v)), round(r.r_px), (26, 164, 47), 3)

    def block(self, frame, station, result):
        mode, _, color = result.mode.partition(":")
        # 图 5：远处由底座上缘 (z=8) 确定外轮廓；夹持近距时由顶面 (z=60) 确定。
        distance = self.near.rim_depth_mm if station == "raw" else 249.
        if mode == "stack":
            distance = 189.
        if mode in ("verify", "baseline"):
            distance = 53.
        meta = self.calibration(frame, distance)
        if mode == "centering" and self.half_centering and frame.shape[:2] == (720, 1280):
            # 只在高位使用半分辨率，像素中心 (u,v) 在原图为 (2u+0.5,2v+0.5)。
            sub = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)
            meta["H"] = meta["H"] @ np.array([[2., 0., .5], [0., 2., .5], [0., 0., 1.]])
            blocks = [b._replace(u=2*b.u+.5, v=2*b.v+.5, r_px=2*b.r_px)
                      for b in detect_blocks(sub, meta)]
        else:
            blocks = detect_blocks(frame, meta)
        candidates = [b for b in blocks if not color or b.cid == int(color)]
        t = result.stamp
        if mode in ("baseline", "verify"):
            focus = (frame.shape[1]/2., frame.shape[0]/2.)
            if mode == "baseline" and station == "raw":
                # 下降到位且轴已停住。只在这个固定高度比较同一块的中心。
                b = min(candidates, key=lambda c: math.hypot(c.cx_mm, c.cy_mm), default=None)
                if self.baseline_center is not None:
                    cid, x, y = self.baseline_center
                    if b is None or b.cid != cid or math.hypot(b.cx_mm-x, b.cy_mm-y) > 1.5:
                        self.grip.reset()
                        result.measure = False  # 立刻张爪抬升，不等 0.85 s 的失联上限
                        return
                elif b is not None:
                    self.baseline_center = (b.cid, b.cx_mm, b.cy_mm)
            # 抬升校验只跟踪本次夹持前建立的基线。断轨后 tracker 会清基线，
            # 继续按缺失帧处理，不能在 verify 阶段拿下一块重新学习尺寸。
            tracked = [] if mode == "verify" and self.grip.baseline is None else candidates
            # 合爪可使同色物块居中。仅首个抬升样本允许夹持偏移 9 mm 的投影，
            # 后续帧恢复跟踪门限。基线丢失时绝不放大范围或跨颜色重建。
            self.grip.track_px = max(self.track_px, 9.*self.focal/53.) if self.first_lift else self.track_px
            ok, confidence = self.grip.update(t, tracked, focus=focus)
            if ok is not None or self.grip.baseline is None:
                self.first_lift = False
            if mode == "baseline" and self.grip.baseline is not None:
                result.measure = self.grip.baseline
            if mode == "verify" and ok is not None:
                result.measure = bool(ok)
                result.lines.append(obs_client.fmt_grasp_ok(t, ok, confidence))
        if not candidates:
            self.tracker.lost()
            result.lines.append(obs_client.fmt_lost(t, "block"))
            return
        b = min(candidates, key=lambda b: math.hypot(b.cx_mm, b.cy_mm))
        if math.hypot(b.cx_mm, b.cy_mm) > 60.:
            return
        result.color, result.radius = b.cid, b.r_px
        result.center_mm = (b.cx_mm, b.cy_mm)
        result.block_conf = b.conf
        cv2.circle(frame, (round(b.u), round(b.v)), round(b.r_px), (15, 222, 38), 3)
        if mode == "centering":
            return  # 车在动，交给采样时刻的相机位姿消去自运动
        if mode == "baseline":
            self.grip_color = b.cid
            return
        if mode == "verify":
            return
        if station == "raw":
            rot, direction, conf = self.tracker.update_no_center(t, b.u, b.v, color=b.cid)
            # 样本不足或时间戳未前进时没有可信结论，不能把 rot=0 当作停稳。
            if conf <= 0.:
                return
            result.lines.append(obs_client.fmt_turntable(t, rot, direction, conf))
            if rot:
                return
        if math.hypot(b.cx_mm, b.cy_mm) <= 30.:
            result.measure = (b.cx_mm, b.cy_mm)
            result.lines.append(obs_client.fmt_block(t, b.cid, b.cx_mm, b.cy_mm, b.conf))


class WorkcellFeedback:
    """双摄工作模式、视觉投票、发布与工位测量。只依赖 Pi 端输入和通信接口。"""

    def __init__(self, vision, obs, cmd):
        self.vision, self.obs, self.cmd = vision, obs, cmd
        self.lift = LiftCheck()
        self.stop = StopEdge()

    @staticmethod
    def mode(arm, station):
        mode = arm.step.watch if arm.step else ""
        if not arm.step and station == "raw" and getattr(arm, "retry_pose", None) and arm.position:
            return ""  # 抬升判空后夹爪仍在远点，不能把该处的颜色报告成近点。
        if not arm.step and (station in ("raw", "rough") or
                             (station == "temp" and arm.batch == 2)):
            mode = "near"
        return mode

    def deliver(self, result, station):
        mode, measurement = result.mode, result.measure
        if station == "raw" and (mode == "near" or mode.startswith("block:")):
            anchor = self.stop.update(result)
            if mode.startswith("block:") and measurement is not None:
                return (*measurement, result.stamp, anchor)
        else:
            if station != "raw":
                self.stop.anchor = None
            self.stop.last = None
        # 空抓后也发布新的近点观测。是否还有时间下探由机构层判断。
        if mode == "verify":
            publish, complete = self.lift.update(result.stamp, measurement)
            if not publish:
                return None
        else:
            self.lift.reset()
        if mode in ("qr", "ring", "stack", "verify", "near") and result.lines:
            self.obs.sendall(("\n".join(result.lines) + "\n").encode("ascii"))
        if mode == "near":
            self.cmd.sendall(f"grasp_found {int(measurement is not None)}\n".encode("ascii"))
        if mode == "verify" and not complete:
            return None
        return measurement
