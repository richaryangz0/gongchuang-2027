"""12 月 19 日场地数据的虚拟外设参数，独立于 Pi 加载的 field_1219_run.cfg。"""
from pathlib import Path

from firmware import Firmware407
from sim_main import make_sim

FIELD_CONFIG = Path(__file__).with_name("field_1219_run.cfg")
GYRO_BIAS, GYRO_NOISE = -1.3882, .04  # °/s


def field_plant(zone, *, chassis_only=False):
    s = make_sim(zone, lambda **kw: Firmware407(fast=True, **kw))
    s.enable_wheel_bus(installed=True, chassis_only=chassis_only)
    s.forward_channel = 1
    # 前向读数比卷尺少 0.32%，仅作注入假设。单位 mm/count，顺序为前向、右向。
    s.pod_mm_per_count = (.044006/.9968, -.04431732239441711)
    s.gyro_gain = -1.00584798
    s.gyro_bias_dps, s.gyro_noise_dps = GYRO_BIAS, GYRO_NOISE
    s.sensor_rng.seed(407)
    return s
