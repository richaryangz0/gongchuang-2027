"""可移植的工位动作。输入为轴反馈和相机测量，输出为下一组关节目标。

局部坐标 x 向右、y 向车头、z 向上，mm。角度从中位逆时针为正。
"""
from dataclasses import dataclass
import math

# SW 1005 参考位。装车后按同一坐标系标定。
GIMBAL_ZERO = 5.
PIVOT_Y = 85.
TOOL_MIN_RADIUS = 157.02
TOOL_MIN_BOTTOM = -83.05557
TRAY_INDEX = (-124.16, -4.16, 115.84)
TRANSFER = (0., -124., 25.5)
OPEN = 24.
CLOSED = 0.
# 原料工位到码板的标称方向 atan2(-825, 1200)，扣除后摄安装角
# -26.251° 和镜头相对径向的 0.587 mm 横向偏置。真机按实测外参回填。
LOOK_QR = -8.28
RAW = (0., 265., 8.)
FLOOR = -82.
# 行车保持第一槽在交接点。首批到站单独转向读码，再将首槽转回。
STOW = {"lift_mm": 145., "extend_mm": 3.271232217, "jaw_deg": 0., "tray_deg": TRAY_INDEX[0]}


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

    def __init__(self, axes):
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

    def start(self, steps, now):
        if self.sequence:
            raise RuntimeError("上一动作未结束")
        self.sequence = steps
        self.accepted = True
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
        if not all(fb["reached"] for fb in self.axes.snapshot().values()):
            return
        if self.step.watch:
            if measurement is None:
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
            yield Step("夹持前测量", {}, "baseline")
        yield Step("夹爪闭合", {"jaw_deg": CLOSED})
        yield Step("抬升", {"lift_mm": 145.})
        if raw:
            yield Step("抬升校验", {}, "verify")
            self.accepted = bool(self.observation)

    def release(self, target):
        yield Step("下降放置", inverse(*target))
        yield Step("夹爪张开", {"jaw_deg": OPEN})
        yield Step("抬升避让", {"lift_mm": 145.})

    def pick(self, target):
        raw = self.station == "raw"
        if len(self.slots) >= 3:
            raise RuntimeError("后盘已满")
        slot = len(self.slots)
        if raw:
            pos = RAW
            color = target
        else:
            ring, color = self.rough[target]
            pos = ring_target(ring)
        yield Step("接近抓取点", {**above(pos), "jaw_deg": OPEN, "tray_deg": TRAY_INDEX[slot]})
        yield Step("定位物块", {}, f"block:{color}")
        pos = self.corrected(pos)
        yield Step("视觉对准", above(pos))
        yield from self.grasp(pos, raw)
        if self.accepted:
            yield Step("转向后盘", above(TRANSFER))
            yield from self.release(TRANSFER)
            self.slots.append((slot, color))
        if len(self.slots) < 3:
            look = RAW if raw else ring_target(self.rough[len(self.slots)][0])
            yield Step("回观察位", {**above(look), "jaw_deg": OPEN})
            yield Step("后盘换位", {"tray_deg": TRAY_INDEX[len(self.slots)]})

    def place(self, ring):
        slot, color = self.slots[0]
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
        self.slots.pop(0)
        if self.station == "rough":
            self.rough.append((ring, color))
            if not self.slots:
                yield Step("准备抓回", above(ring_target(self.rough[0][0])))
        elif stack and self.slots:
            yield Step("观察下一层", above(ring_target(2, True)))
