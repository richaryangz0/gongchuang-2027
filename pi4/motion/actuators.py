"""Pi 工程量接口。轴序和定点格式与 docs/接口契约.md 一致，不依赖仿真模型。"""
from dataclasses import dataclass
import time
from typing import Protocol


# 位置向上、向外为正。两转轴按 +Z 逆时针，夹爪为单指张角。
LIMITS = {"gimbal_deg": (-135., 135.), "lift_mm": (0., 145.),
          "extend_mm": (0., 190.), "jaw_deg": (0., 25.), "tray_deg": (-135., 135.)}
ALL = (1 << len(LIMITS)) - 1
LINEAR = 0b00110
TIMEOUT_S = .300


class Actuators(Protocol):
    def command(self, **targets: float) -> None: ...
    def settled(self) -> bool: ...


@dataclass(frozen=True)
class Feedback:
    command_id: int
    stamp_us: int
    position: tuple  # 与线上相同，千分之一度或千分之一毫米
    valid: int
    homed: int
    reached: int
    lower: int
    upper: int
    fault: int


class SerialActuators:
    """最多一个在途动作。跨进程用整数传递，C++ 节点负责会话绑定与 CRC。"""

    def __init__(self, send, clock=time.monotonic, bias=None, servo_timing=None):
        self.send = send
        self.clock = clock
        self.bias = dict(bias or {})
        self.servo_timing = servo_timing
        self.required = LINEAR if servo_timing else ALL
        self.wait_s = 0.
        self.estimated_at = None
        self.command_id = 0
        self.goals = {}
        self.last = None
        self.deadline = None
        self.error = None

    def _fail(self, message):
        self.error = message
        raise RuntimeError(message)

    def check(self):
        if self.error:
            raise RuntimeError(self.error)
        if self.deadline is not None and self.clock() >= self.deadline:
            self._fail(f"五轴反馈超时，命令 {self.command_id}")

    def command(self, **targets):
        self.check()
        if not targets:
            return  # 纯观察步骤保留原目标和命令号
        if self.command_id and not self.settled():
            self._fail("上一组五轴动作尚未完成")
        pending = self.goals.copy()
        for name, value in targets.items():
            if (name not in LIMITS or type(value) not in (float, int)
                    or not LIMITS[name][0] <= value <= LIMITS[name][1]):
                raise ValueError(f"无效关节目标 {name}={value!r}")
            # 只校正新增目标。pending 中沿用的是已经校正过的驱动坐标。
            corrected = value + self.bias.get(name, 0.)
            if not LIMITS[name][0] <= corrected <= LIMITS[name][1]:
                raise ValueError(f"{name} 偏置后越界 {corrected}")
            pending[name] = round(corrected * 1000)
        if pending.keys() != LIMITS.keys():
            raise ValueError("首个目标必须明确给出全部五轴")
        if self.command_id == 0xffffffff:
            self._fail("五轴命令号已耗尽")
        if self.servo_timing:
            # 首组角度未知，按整段行程预留。三路并行，从首次同号回执起算。
            c = self.servo_timing
            times = []
            for key in ("gimbal_deg", "tray_deg", "jaw_deg"):
                lo, hi = LIMITS[key]
                distance = abs(pending[key]-self.goals[key])/1000 if self.goals else hi-lo
                if distance:
                    times.append(distance/getattr(c, key+"_s") + c.servo_settle_s)
            self.wait_s = max(times, default=0.)
            self.estimated_at = None
        self.command_id += 1
        self.goals = pending
        self.deadline = self.clock() + TIMEOUT_S
        self.send(f"axes {self.command_id} " + " ".join(str(pending[k]) for k in LIMITS))

    def receive(self, line):
        self.check()
        fields = line.split()
        if len(fields) != 14 or fields[0] != "axes":
            self._fail("五轴反馈字段不完整")
        try:
            values = list(map(int, fields[1:]))
        except ValueError:
            self._fail("五轴反馈格式错误")
        f = Feedback(*values[:2], tuple(values[2:7]), *values[7:])
        if (not 0 < f.command_id <= self.command_id or not 0 <= f.stamp_us <= 0xffffffff
                or any(mask & ~ALL for mask in values[7:]) or f.lower & f.upper
                or f.valid != self.required or f.homed != self.required or f.fault
                or (f.reached | f.lower | f.upper) & ~self.required):
            self._fail(f"无效、未回零或故障的五轴反馈 {f}")
        if f.command_id != self.command_id:
            return
        if self.last and not 0 < ((f.stamp_us - self.last.stamp_us) & 0xffffffff) < 0x80000000:
            return  # 重复或乱序采样不能续时，允许 u32 自然回绕
        for i, (name, (lo, hi)) in enumerate(LIMITS.items()):
            pos = f.position[i]
            if not lo*1000 <= pos <= hi*1000:
                self._fail(f"{name} 反馈越界")
            if f.reached & (1 << i) and abs(pos - self.goals[name]) > 1:
                self._fail(f"{name} 到位标志与位置不符")
        self.last = f
        if self.estimated_at is None:
            self.estimated_at = self.clock() + self.wait_s
        self.deadline = self.clock() + TIMEOUT_S

    def settled(self):
        self.check()
        return (self.last is not None and self.last.command_id == self.command_id
                and self.last.reached == self.required and self.clock() >= self.estimated_at)
