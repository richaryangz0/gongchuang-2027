"""虚拟执行元件。关节量由调用方提供，不读取真机设备或图形窗口。

正方向：云台/后盘按 SW +Z，升降朝上，伸缩离开立柱，夹爪为单指张开角。
"""
from dataclasses import dataclass, asdict
import math


@dataclass(frozen=True)
class AxisSpec:
    minimum: float
    maximum: float
    reference: float
    speed: float   # 仅用于软件测试，mm/s 或 °/s


# 1005 的 LimitDistance1 为 5..150，LimitDistance2 为 10..200。
# 后者距离在伸出时减小。角限位和速度为仿真假设，不能作为实物标定参数。
AXES = {
    "gimbal_deg": AxisSpec(-135., 135., 0., 75.),
    "lift_mm": AxisSpec(0., 145., 145., 80.),
    "extend_mm": AxisSpec(0., 190., 3.271232217, 100.),
    "jaw_deg": AxisSpec(0., 25., 0., 45.),
    "tray_deg": AxisSpec(-135., 135., 0., 90.),
}


@dataclass(frozen=True)
class Feedback:
    position: float
    target: float
    reached: bool
    lower: bool
    upper: bool


class Axis:
    def __init__(self, spec):
        self.spec = spec
        self.speed = spec.speed
        self.position = self.target = spec.reference

    def tick(self, dt):
        delta = self.target - self.position
        step = self.speed * dt
        if abs(delta) <= step:
            self.position = self.target
        else:
            self.position += math.copysign(step, delta)

    def feedback(self):
        return Feedback(self.position, self.target, self.position == self.target,
                        self.position == self.spec.minimum, self.position == self.spec.maximum)


class Mechanism:
    """节点输入为部分关节目标，输出为独立位置、到位和上下限。无图形依赖。"""

    def __init__(self, **initial):
        self.speed_scale = 1.
        self.stalled = None
        self.axes = {name: Axis(spec) for name, spec in AXES.items()}
        self.command(**initial)
        for axis in self.axes.values():
            axis.position = axis.target

    def command(self, **targets):
        # 整批校验后再落目标，越界不能夹紧后伪报到位。
        for name, value in targets.items():
            spec = AXES.get(name)
            if (not spec or type(value) not in (int, float) or
                    not spec.minimum <= value <= spec.maximum):
                raise ValueError(f"无效关节目标 {name}={value!r}")
        for name, value in targets.items():
            self.axes[name].target = value

    def settled(self):
        return all(axis.feedback().reached for axis in self.axes.values())

    def hold(self):
        for axis in self.axes.values():
            axis.target = axis.position

    def tick(self, dt):
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt 必须为有限非负秒")
        for name, axis in self.axes.items():
            if name != self.stalled:
                axis.tick(dt * self.speed_scale)

    def snapshot(self):
        return {key: asdict(axis.feedback()) for key, axis in self.axes.items()}


# 仅供独立机构检查。每次等待反馈到位，动作不绑定渲染帧和绝对时间。
SEQUENCE = (
    {"gimbal_deg": 123., "tray_deg": 120.},
    {"extend_mm": 170., "jaw_deg": 22.},
    {"lift_mm": 32.}, {"jaw_deg": 0.}, {"lift_mm": 145.},
    {"extend_mm": 0.}, {"gimbal_deg": -33., "tray_deg": -120.},
    {"lift_mm": 110.}, {"jaw_deg": 22.}, {"lift_mm": 145.},
    {key: spec.reference for key, spec in AXES.items()},
)


class JointDemo:
    def __init__(self, plant):
        self.plant = plant
        self.index = 0

    def tick(self, dt):
        if all(axis.feedback().reached for axis in self.plant.axes.values()):
            self.plant.command(**SEQUENCE[self.index])
            self.index = (self.index + 1) % len(SEQUENCE)
        self.plant.tick(dt)
