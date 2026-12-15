"""可移植的工位动作。输入为轴反馈和相机测量，输出为下一组关节目标。

局部坐标 x 向右、y 向车头、z 向上，mm。角度从中位逆时针为正。
"""
from dataclasses import dataclass
import math

from actuators import Actuators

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

    def __init__(self, axes: Actuators):
        self.axes = axes
        self.station = "home"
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
        self.step = next(self.sequence, None)
        self.started = now
        if self.step:
            self.axes.command(**self.step.targets)
        else:
            self.sequence = None

    def tick(self, now, measurement=None):
        if not self.step:
            return
        if now - self.started > (25. if self.step.watch.startswith("block:") else 12.):
            raise RuntimeError(f"动作超时 {self.step.name}")
        if not self.axes.settled():
            return
        if self.step.watch:
            if measurement is None:
                # 不把超时当成功。高位找不到按方向搜索，低位丢失先收回。
                probing = self.direction and self.step.watch.startswith("block:")
                if (probing or self.step.watch.startswith("baseline:")) and now-self.started >= .85:
                    measurement = False
                else:
                    return
            self.observation = measurement
        self._next(now)

    def prepare(self, station):
        self.station = station
        if station == "raw":
            self.batch += 1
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
        while True:
            pos = raw_target(self.position) if raw else ring_target(ring)
            yield Step("接近抓取点", {**above(pos), "jaw_deg": OPEN, "tray_deg": TRAY_INDEX[slot]})
            yield Step("定位物块" if not self.searches else "追踪下一位", {}, f"block:{color}")
            if self.observation is not False:
                pos = self.corrected(pos)
                yield Step("视觉对准", above(pos))
                yield from self.grasp(pos, raw)
                break
            if self.searches >= 2:
                self.accepted = False
                self.failure = "三处未定位"
                break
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
