"""原料站高位对中。输入是采样位姿和下视检测，输出为导航子进程的限时请求。"""
from collections import deque
import math

from handling import RAW
from obs_client import fmt_grasp
from raw_alignment import NearAlignment, reach_margin
from relative_motion import CameraPlane, RelativeMotion, NearCalibration


class NearServo:
    def __init__(self, send, now, focal, calibration=NearCalibration()):
        self.send = send
        self.start = now
        self.poses = deque(maxlen=64)
        self.track = RelativeMotion()
        self.align = NearAlignment()
        self.pending = None
        self.last_drive = None
        self.finishing = False
        self.calibration = calibration
        self.scale = calibration.scale(focal)
        self.frames = self.requests = self.moving = self.unknown = 0
        self.expired = 0
        self.max_age = 0.
        self.first_mm = self.last_mm = None
        self.send(f"near_begin {self.scale:.9f}")

    def pose(self, stamp, x, y, theta):
        if not all(map(math.isfinite, (stamp, x, y, theta))):
            raise RuntimeError("非有限原料伺服位姿")
        if self.poses and stamp <= self.poses[-1][0]:
            raise RuntimeError("原料伺服位姿时序异常")
        self.poses.append((stamp, x, y, theta))

    @staticmethod
    def optical_axis(stamp, x, y, theta):
        yaw = math.remainder(math.pi/2-theta, math.tau)
        return CameraPlane(stamp, -1000*x-RAW[1]*math.sin(yaw),
                           1000*y+RAW[1]*math.cos(yaw), yaw)

    def camera(self, stamp):
        # 图像已校正到抓取基准。用该基准的车心杆臂补偿自运动，避免重复扣镜头偏置。
        for a, b in zip(self.poses, list(self.poses)[1:]):
            if a[0] <= stamp <= b[0] and b[0]-a[0] <= .020:
                k = (stamp-a[0])/(b[0]-a[0])
                x, y, theta = (u+k*(v-u) for u, v in zip(a[1:], b[1:]))
                return self.optical_axis(stamp, x, y, theta)
        return None

    def stopped_at(self, t, camera):
        if camera is None or (self.last_drive is not None and t-self.last_drive < .10):
            return False
        # 检查整个 100 ms 窗口，防止端点相同但中途晃动或有采样空洞。
        last = t-.10
        before = self.camera(last)
        if before is None or math.hypot(camera.x_mm-before.x_mm, camera.y_mm-before.y_mm) > .3:
            return False
        for pose in self.poses:
            if not last < pose[0] < t:
                continue
            p = self.optical_axis(*pose)
            if pose[0]-last > .020 or math.hypot(camera.x_mm-p.x_mm, camera.y_mm-p.y_mm) > .3:
                return False
            last = pose[0]
        return t-last <= .020

    def tick(self, now, obs):
        if now-self.start >= 14.:
            raise RuntimeError(f"原料对中超时，未许可抓取。{self.frames} 帧，过期 {self.expired}，"
                               f"运动 {self.moving}，未知 {self.unknown}，请求 {self.requests}")
        if self.finishing:
            return
        if obs is not None:
            self.pending = obs
        obs = self.pending
        if obs is None:
            return  # C++ 也独立按采集时间撤销过期轮速
        t = obs.stamp
        if (not self.poses or t > self.poses[-1][0]) and 0 <= now-t < .08:
            return  # 等采集时刻之后的第一对传感器样本，不用最新位姿替代曝光位姿
        self.pending = None
        self.frames += 1
        self.max_age = max(self.max_age, now-t)
        self.expired += now-t >= .1
        camera = self.camera(t)
        point = self.calibration.error(obs)
        motion = self.track.update(t, obs.color, point, camera, now)
        self.moving += motion.state == "moving"
        self.unknown += motion.state == "unknown"
        if point and motion.state == "still":
            self.last_mm = round(math.hypot(*point), 3)
            if self.first_mm is None:
                self.first_mm = self.last_mm
        # 曝光前 100 ms 内光轴仍在移动时，不能把路过画面中心当成停车。
        error = self.align.update(motion, obs.color, point, t, stopped=self.stopped_at(t, camera))
        if self.align.conflict:
            self.send("near_stop")
            raise RuntimeError("对中期间原料盘旋向矛盾")
        if self.align.locked:
            margin = reach_margin(math.hypot(*point), abs(math.degrees(camera.yaw)))
            if min(margin) < 0:
                self.send("near_stop")
                raise RuntimeError("当前航向与对中误差无法保证远点行程")
            self.finishing = True
            self.send("near_end")
        elif error is None or max(map(abs, error)) <= 2.:
            self.send("near_stop")
        else:
            x, y = error
            self.last_drive = t
            self.requests += 1
            self.send(fmt_grasp(t, x, y, self.calibration.top_depth_mm,
                                -x/self.scale, -y/self.scale, obs.block_conf))

    def report(self, now):
        if not self.finishing:
            raise RuntimeError("未锁定即收到对中完成")
        a = self.align
        pair = a.adjacent and a.direction is not None
        return dict(seconds=round(now-self.start, 3), frames=self.frames, moving=self.moving,
                    expired=self.expired, max_age_ms=round(self.max_age*1000, 1),
                    unknown=self.unknown, requests=self.requests, first_mm=self.first_mm,
                    residual_mm=self.last_mm, previous=a.colors[-2] if pair else 0,
                    current=a.colors[-1], direction=a.direction if pair else "na")
