"""原料近点的移车许可。限定夹爪保持高位、朝前；不会因为没看见就猜测盘转了一格。"""
import math

from actuators import LIMITS
from handling import PIVOT_Y, RAW, inverse, raw_target


def reach_margin(near_error_mm, yaw_error_deg):
    """近点误差界 + 绕近点的盘位角度误差界。仅检查平面行程，不能保证无碰撞。"""
    if (not math.isfinite(near_error_mm) or near_error_mm < 0.
            or not 0. <= yaw_error_deg <= 180.):
        raise ValueError("需要非负有限的近点误差界与 0..180° 的角度误差界")
    mm, deg = math.inf, math.inf
    for i in range(3):
        point = raw_target(i)
        nominal = inverse(*point)
        delta = near_error_mm + 2.*math.dist(point, RAW)*math.sin(math.radians(yaw_error_deg)/2.)
        radius = math.hypot(point[0], point[1]-PIVOT_Y)
        angle = math.degrees(math.asin(delta/radius)) if delta < radius else 180.
        for axis, bound in (("extend_mm", delta), ("gimbal_deg", angle)):
            lo, hi = LIMITS[axis]
            margin = min(nominal[axis]-lo, hi-nominal[axis])-bound
            if axis == "extend_mm":
                mm = min(mm, margin)
            else:
                deg = min(deg, margin)
    return mm, deg


class NearAlignment:
    def __init__(self):
        self.wait_for_change = None
        self.colors = []
        self.direction = None
        self.conflict = False
        self.run = 0
        self.centered = 0
        self.locked = False
        self.last_still = None
        self.turn_colors = set()
        self.adjacent = False

    def update(self, motion, color, center_mm, stamp, *, stopped=True):
        """返回本拍允许送给伺服外环的中心偏差，None 要求零速。每次重新对准新建实例。"""
        if self.locked or self.conflict:
            return None
        if motion.state == "moving":
            self.centered = 0
            # 一个正在离开的物块不能再把底盘带走。下一块入场时也在运动，
            # 不能把它覆盖成新的禁止颜色。
            if self.colors and color == self.colors[-1]:
                self.wait_for_change = color
            sign = 1 if motion.vx > 32. else -1 if motion.vx < -32. else 0
            self.run = self.run+sign if sign*self.run > 0 else sign
            if abs(self.run) >= 2:
                direction = "ccw" if self.run > 0 else "cw"
                if self.direction and direction != self.direction:
                    self.conflict = True
                self.direction = direction
                self.turn_colors.add(color)
            return None
        self.run = 0
        if motion.state != "still" or center_mm is None or self.wait_for_change == color:
            self.centered = 0
            return None
        if not self.colors or self.colors[-1] != color:
            # 两个稳态间隔必须短于模型最短停顿，且确实看见前者离开、后者进入。
            # 遮挡过久时只移交当前色，禁止跨盲区推算转过几格。
            self.adjacent = bool(self.colors and {self.colors[-1], color} <= self.turn_colors
                                 and 0 < stamp-self.last_still < 4.)
            self.colors.append(color)
            self.centered = 0
        self.turn_colors.clear()
        self.last_still = stamp
        self.wait_for_change = None
        self.centered = self.centered+1 if stopped and max(map(abs, center_mm)) <= 2. else 0
        self.locked = self.centered >= 3
        return None if self.locked else center_mm

    def seed_pick(self, machine):
        """只向本批新建的 PickMachine 提供观察，不产生动作，不扣减任务队列。"""
        if not self.locked or self.conflict or machine.seen or machine.grabbed:
            return False
        if self.adjacent and all(c in machine.remaining for c in self.colors[-2:]):
            for color in self.colors[-2:]:
                machine.on_near_block(color)
            return machine.on_turntable(self.direction)
        machine.on_near_block(self.colors[-1])
        return False
