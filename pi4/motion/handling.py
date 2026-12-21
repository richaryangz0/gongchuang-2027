"""可移植的工位动作。输入为轴反馈和相机测量，输出为下一组关节目标。

局部坐标 x 向右、y 向车头、z 向上，mm。角度从中位逆时针为正。
"""
from dataclasses import dataclass
import math

from actuators import Actuators
from arm_config import load_arm_config

# SW 1005 参考位。装车后按同一坐标系标定。
GIMBAL_ZERO = 5.
PIVOT_Y = 85.
TOOL_MIN_RADIUS = 157.02
TOOL_MIN_BOTTOM = -83.05557
# 舵机绝对角。机械中位对准中槽，三个交接位距 ±135° 硬限位至少 15°。
TRAY_INDEX = (-120., 0., 120.)
TRANSFER = (0., -124., 25.5)
OPEN = 24.
CLOSED = 0.
# 原料工位到码板的标称方向 atan2(-825, 1200)，扣除后摄安装角
# -26.251° 和镜头相对径向的 0.587 mm 横向偏置。真机按实测外参回填。
LOOK_QR = -4.12  # 原装配位 -8.28°，扣除中槽装配偏角 -4.16°
RAW = (0., 265., 8.)
FLOOR = -82.
# 高位短查与等候相邻停位分开。后者只限制搜索时间，不能授权下探。
PROBE_S = .85
NEXT_SLOT_S = 11.
# 行车保持第一槽在交接点。首批到站单独转向读码，再将首槽转回。
STOW = {"lift_mm": 145., "extend_mm": 3.271232217, "jaw_deg": 0., "tray_deg": TRAY_INDEX[0]}


def raw_target(position):
    """从车头看 0 近、1 右远、2 左远，以盘心每步逆时针 120°。"""
    if position not in (0, 1, 2):
        raise ValueError("原料位置必须为 0/1/2")
    a = position * math.tau / 3.
    return (100.*math.sin(a), RAW[1]+100.*(1.-math.cos(a)), RAW[2])


def inverse(x, y, bottom):
    """夹持物底面中心 → 云台、伸缩与升降目标。越界由轴驱动拒绝。"""
    radius = math.hypot(x, y - PIVOT_Y)
    angle = math.degrees(math.atan2(y - PIVOT_Y, x)) - GIMBAL_ZERO
    return dict(gimbal_deg=angle, extend_mm=radius - TOOL_MIN_RADIUS,
                lift_mm=bottom - TOOL_MIN_BOTTOM)


def above(target):
    return {**inverse(*target), "lift_mm": 145.}


def ring_target(number, stacked=False):
    return ((number - 2)*150., 275., FLOOR + (60. if stacked else 0.))


@dataclass(frozen=True)
class Step:
    name: str
    targets: dict
    watch: str = ""


class Handling:
    """同一入口接受位置目标与到位反馈。机构层不读取场景坐标或物块归属。"""

    def __init__(self, axes: Actuators, calibration=None):
        self.axes = axes
        self.config = calibration or load_arm_config()
        self.stop_end = None
        self.deferred = 0
        self.probe_s = PROBE_S
        self.last_stop = None
        self.dwell_s = self.config.stop_s
        self.retry_pose = None
        self.last_radius = None
        self.station = "home"
        self.raw_since = None
        self.batch = 0
        self.slots = []
        self.rough = []
        self.step = None
        self.sequence = None
        self.started = 0.
        self.accepted = True
        self.observation = None
        self.position = 0
        self.searches = 0
        self.direction = 0
        self.color = None
        self.failure = None

    def start(self, steps, now):
        if self.sequence:
            raise RuntimeError("上一动作未结束")
        self.sequence = steps
        self.accepted = True
        self.failure = None
        self._next(now)

    def _next(self, now):
        self.started = now
        self.last_radius = None
        self.step = next(self.sequence, None)
        if self.step:
            self.axes.command(**self.step.targets)
        else:
            self.sequence = None

    def observe_target(self, stamp, color, center):
        """目标向画面中心进入时延长高位观察。不能据此下探或更新停盘时间。"""
        if (not self.step or self.step.watch != f"block:{self.color}" or self.station != "raw"
                or self.probe_s >= 2*PROBE_S or stamp < self.started or not math.isfinite(stamp)):
            return
        if center is None or color != self.color:
            self.last_radius = None
            return
        radius = math.hypot(*center)
        if self.last_radius:
            t, old = self.last_radius
            if stamp <= t:
                return
            dt = stamp-t
            if .025 <= dt <= .18 and 25. <= (old-radius)/dt <= 145.:
                # 每处最多补一个短观察窗。丢帧、离开或静止不能无限重置超时。
                self.probe_s = min(2*PROBE_S, stamp-self.started+PROBE_S)
        self.last_radius = stamp, radius

    def tick(self, now, measurement=None):
        if not self.step:
            return
        if now - self.started > (25. if self.step.watch.startswith("block:") else 12.):
            raise RuntimeError(f"动作超时 {self.step.name}")
        if not self.axes.settled():
            return
        if self.step.watch:
            if (self.station == "raw" and self.step.watch.startswith("block:")
                    and measurement is not None and measurement is not False):
                dx, dy, stamp, anchor = measurement
                self.stop_end = self.pick_window(now, stamp, anchor)
                if self.stop_end is None:
                    self.deferred += 1
                    # 看见目标但时间不够，保持高位。
                    measurement = None
                else:
                    measurement = (dx, dy)
            if self.step.watch.startswith("baseline:") and (
                    now-self.started >= self.config.baseline_s or
                    now + self.retreat_s() >= self.stop_end):
                measurement = False
            if measurement is None:
                # 不把超时当成功。高位找不到按方向搜索，低位丢失先收回。
                probing = self.station == "raw" and self.step.watch.startswith("block:")
                if probing and now-self.started >= self.probe_s:
                    measurement = False
                else:
                    return
            self.observation = measurement
        self._next(now)

    def retreat_s(self):
        return (OPEN/self.config.jaw_deg_s + self.lift_travel()/self.config.lift_mm_s
                + self.config.servo_settle_s + self.config.guard_s)

    @staticmethod
    def lift_travel():
        return STOW["lift_mm"] - inverse(*RAW)["lift_mm"]

    def pick_window(self, now, stamp, anchor):
        """只使用图像测出的停稳起点。过期起点不按预设周期外推。"""
        if (anchor is None or not 0 <= now-stamp < .25 or
                not math.isfinite(anchor) or anchor > stamp
                or (self.raw_since is not None and anchor < self.raw_since)):
            return None
        c = self.config
        if self.last_stop is not None and anchor != self.last_stop:
            # 相邻停稳沿的间隔减去转动时间。漏看一停或异常短间隔不延长窗口。
            interval = anchor - self.last_stop
            minimum = c.stop_s + c.turn_s
            if interval < minimum - c.guard_s:
                return None  # 乱序或同一停位内的抖动不能刷新截止时间
            if interval < min(NEXT_SLOT_S, 2*minimum - c.guard_s):
                self.dwell_s = max(c.stop_s, interval - c.turn_s - c.drift_s)
            else:
                self.dwell_s = c.stop_s
        self.last_stop = anchor
        end = anchor + self.dwell_s
        return end if now + c.budget(self.lift_travel(), OPEN) < end else None

    def prepare(self, station):
        self.station = station
        if station == "raw":
            self.batch += 1
            self.raw_since = self.started
            self.last_stop = None
            self.stop_end = None
            self.dwell_s = self.config.stop_s
            self.retry_pose = None
            self.rough.clear()
            if self.batch == 1:
                yield Step("后相机转向码板", {"tray_deg": LOOK_QR})
                yield Step("远程读码", {}, "qr")
            yield Step("观察原料近点", {**above(RAW), "jaw_deg": OPEN, "tray_deg": TRAY_INDEX[0]})
        elif station == "home":
            yield Step("后盘回中", {"tray_deg": 0.})
        elif station in ("rough", "temp"):
            yield Step("观察工位", {**above(ring_target(2)), "jaw_deg": OPEN})
            yield Step("识别工位", {}, "stack" if station == "temp" and self.batch == 2 else "ring")

    def corrected(self, target):
        # 像素偏移已由视觉按工作平面换成相机平面 mm，x 右、y 下。
        x, y, z = target
        yaw = math.atan2(y - PIVOT_Y, x)
        dx, dy = self.observation
        if math.hypot(dx, dy) > 30.:
            raise RuntimeError("视觉修正超出工位搜索范围")
        return (x + dx*math.sin(yaw) - dy*math.cos(yaw),
                y - dx*math.cos(yaw) - dy*math.sin(yaw), z)

    def grasp(self, target, raw=False):
        yield Step("下降抓取", {**inverse(*target), "jaw_deg": OPEN})
        if raw:
            yield Step("夹持前测量", {}, f"baseline:{self.color}")
            if self.observation is False:
                self.accepted = False
                self.failure = "夹持前丢失"
                yield Step("目标离开，抬升避让", {"lift_mm": 145., "jaw_deg": OPEN})
                return
        yield Step("夹爪闭合", {"jaw_deg": CLOSED})
        yield Step("抬升", {"lift_mm": 145.})
        if raw:
            yield Step("抬升校验", {}, "verify")
            self.accepted = bool(self.observation)
            if not self.accepted:
                self.failure = "抬升判空"

    def release(self, target):
        yield Step("下降放置", inverse(*target))
        yield Step("夹爪张开", {"jaw_deg": OPEN})
        yield Step("抬升避让", {"lift_mm": 145.})

    def pick(self, target, position=0, direction=0):
        raw = self.station == "raw"
        if len(self.slots) >= 3:
            raise RuntimeError("后盘已满")
        slot = next(i for i in range(3) if all(k != i for k, _ in self.slots))
        if direction not in (-1, 0, 1) or (not raw and (position or direction)):
            raise ValueError("无效追盘参数")
        self.position, self.direction, self.searches = position, direction, 0
        if raw:
            color = target
        else:
            ring, color = self.rough[target]
        self.color = color
        self.probe_s = PROBE_S
        retry, self.retry_pose = self.retry_pose, None
        if not raw or not retry or retry[0] != color:
            retry = None
        else:
            self.position = retry[1]
        # 交接/空抓后若本次窗口不足，抢在下一停前到相邻槽高位等候。
        # 只改变本次找料起点，不改决策层保存的颜色排列。
        if raw and not retry and direction and self.last_stop is not None:
            elapsed = self.started - self.last_stop
            if (elapsed + self.config.budget(self.lift_travel(), OPEN) >= self.dwell_s
                    and elapsed < self.config.stop_s + self.config.turn_s):
                self.position = (position + direction) % 3
                self.probe_s = NEXT_SLOT_S
        # 每条指令最多长等一次，给 35 s 回执期限留出移轴和交接时间。
        waited = self.probe_s == NEXT_SLOT_S
        deferred = self.deferred
        while True:
            if retry:
                pos = retry[2]
                retry = None
                yield Step("原位复查", {}, f"block:{color}")
            else:
                pos = raw_target(self.position) if raw else ring_target(ring)
                yield Step("接近抓取点", {**above(pos), "jaw_deg": OPEN, "tray_deg": TRAY_INDEX[slot]})
                yield Step("定位物块" if not self.searches else "追踪下一位", {}, f"block:{color}")
            if self.observation is not False:
                pos = self.corrected(pos)
                yield Step("视觉对准", above(pos))
                if not raw or self.started + self.config.budget(self.lift_travel(), OPEN) < self.stop_end:
                    yield from self.grasp(pos, raw)
                    if raw and self.failure == "抬升判空":
                        self.retry_pose = (color, self.position, pos)
                        yield Step("原位松爪", {"jaw_deg": OPEN})
                        return
                    break
                self.deferred += 1
                if not direction:
                    self.accepted = False
                    self.failure = "停盘余量不足"
                    break
            # 已见目标但剩余时间不足，直接在下一停位等它到来，避免高位绕盘追逐。
            late = self.deferred > deferred
            deferred = self.deferred
            if not direction or self.searches >= 2:
                self.accepted = False
                self.failure = "停盘余量不足" if late else ("三处未定位" if direction else "近点未定位")
                break
            self.probe_s = NEXT_SLOT_S if late and not waited else PROBE_S
            waited = waited or late
            self.searches += 1
            self.position = (self.position + direction) % 3
        if self.accepted:
            yield Step("转向后盘", above(TRANSFER))
            yield from self.release(TRANSFER)
            self.slots.append((slot, color))
        self.direction = 0
        if len(self.slots) < 3:
            look = RAW if raw else ring_target(self.rough[len(self.slots)][0])
            yield Step("回观察位", {**above(look), "jaw_deg": OPEN})
            yield Step("后盘换位", {"tray_deg": TRAY_INDEX[len(self.slots)]})

    def place(self, ring, requested_color=None):
        # 可以任意指定已装载的物块；无指定时按装载顺序。
        item = next((pair for pair in self.slots
                     if requested_color is None or pair[1] == requested_color), None)
        if item is None:
            raise RuntimeError("后盘没有指定的物块")
        slot, color = item
        stack = self.station == "temp" and self.batch == 2
        dest = ring_target(ring, stack)
        yield Step("对准放置位", {**above(dest), "tray_deg": TRAY_INDEX[slot], "jaw_deg": OPEN})
        yield Step("确认下层物块" if stack else "定位圆环", {},
                   f"stack:{color}" if stack else f"ring:{ring}")
        dest = self.corrected(dest)
        yield Step("转向后盘", above(TRANSFER))
        yield from self.grasp(TRANSFER)
        yield Step("转向放置位", above(dest))
        yield from self.release(dest)
        self.slots.remove(item)
        if self.station == "rough":
            self.rough.append((ring, color))
            if not self.slots:
                yield Step("准备抓回", above(ring_target(self.rough[0][0])))
        elif stack and self.slots:
            yield Step("观察下一层", above(ring_target(2, True)))
