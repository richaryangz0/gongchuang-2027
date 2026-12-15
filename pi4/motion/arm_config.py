"""Pi 侧标定。单位 mm、度、秒。默认仅用于软件模型。"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

from actuators import LIMITS


@dataclass(frozen=True)
class ArmConfig:
    bias: dict
    lift_mm_s: float
    jaw_deg_s: float
    gimbal_deg_s: float
    tray_deg_s: float
    servo_settle_s: float
    baseline_s: float
    guard_s: float
    stop_s: float
    turn_s: float
    drift_s: float

    def __post_init__(self):
        def number(x):
            return type(x) in (int, float) and math.isfinite(x)

        if (not isinstance(self.bias, dict) or self.bias.keys() != LIMITS.keys()
                or not all(number(v) for v in self.bias.values())
                or not all(number(v) and v > 0 for k, v in vars(self).items() if k != "bias")):
            raise ValueError("机械臂标定项缺失或越界")

    def budget(self, travel, close):
        # 留足完整空抓抬升时间，不能假定物块一定跟着走。
        return (2*travel/self.lift_mm_s + close/self.jaw_deg_s + self.servo_settle_s
                + self.baseline_s + self.guard_s)


def load_arm_config(path=Path(__file__).with_name("arm_config.json")):
    try:
        return ArmConfig(**json.loads(Path(path).read_text(encoding="utf-8")))
    except TypeError as exc:
        raise ValueError("机械臂配置字段错误") from exc
