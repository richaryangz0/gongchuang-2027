"""初赛时间诊断。只观察车体、关节和工位反馈，绝不改变决策或物理时间。"""
from collections import Counter


LIMIT_S = 180.  # 智能+工程创新赛道评分与规则，第 3 页，2.3 节


def timer_text(seconds):
    if seconds > LIMIT_S:
        return f"已超时  +{seconds-LIMIT_S:.1f} s   继续联调"
    return f"剩余  {LIMIT_S-seconds:.1f} s    /    180 s"


class MatchClock:
    """按前一观测分配区间。离线采样误差不超过跨越状态切换的相邻帧间隔。"""
    def __init__(self):
        self.by_station = Counter()
        self.last = self.anchor = None
        self.wait_since = self.longest_wait = 0.
        self.at_limit = None
        self.motion_warnings = []
        self.warned = False
        self.waiting_for_disk = True

    def update(self, seconds, scene):
        if self.last is not None:
            prev, station, stage = self.last
            if seconds < prev:
                raise ValueError("比赛时间倒退")
            self.by_station[station] += seconds-prev
            if prev < LIMIT_S <= seconds:
                self.at_limit = dict(station=station, stage=stage)
        station, stage = scene["station"], scene["stage"]
        self.last = seconds, station, stage
        # 忽略小于 1 mm 或 0.5 度的反馈抖动。原料盘和图像运动不算机器人动作。
        pose = scene["pose"]
        joints = scene["joints"]
        motion = (*pose[:2], pose[2]*2, *(v["position"]*(2 if k.endswith("_deg") else 1)
                                         for k, v in sorted(joints.items())))
        if self.anchor is None or any(abs(x-y) >= 1. for x, y in zip(motion, self.anchor)):
            self.anchor = motion
            self.wait_since = seconds
            self.waiting_for_disk = True
            self.warned = False
        self.waiting_for_disk &= station == "raw" and stage in ("", "定位物块")
        duration = seconds-self.wait_since
        self.longest_wait = max(self.longest_wait, duration)
        threshold = 23. if self.waiting_for_disk else 15.
        if not self.warned and duration >= threshold:
            self.motion_warnings.append(dict(start_s=round(self.wait_since, 2), station=station,
                                             stage=stage, threshold_s=threshold))
            self.warned = True

    def report(self):
        if self.last is None:
            return None
        seconds = self.last[0]
        return dict(limit_s=LIMIT_S, elapsed_s=round(seconds, 2),
                    overrun_s=round(max(0., seconds-LIMIT_S), 2), at_limit=self.at_limit,
                    station_s={k: round(v, 2) for k, v in self.by_station.items()},
                    longest_static_s=round(self.longest_wait, 2), static_warnings=self.motion_warnings)
