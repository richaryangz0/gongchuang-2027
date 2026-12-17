"""在主机上运行 F407 Core。时钟、运动学及虚拟传感器场景仍由 SimF407 提供。"""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import struct
import time

from f407sim import SimF407, STEPS_PER_MOTOR_REV


@lru_cache(maxsize=2)
def load_core(fast=False):
    name = "libsim_f407_fast.so" if fast else "libsim_f407_core.so"
    path = Path(__file__).resolve().parents[1]/"motion/build"/name
    if not path.is_file():
        raise RuntimeError(f"缺少 {name}，请先构建 sim_nav_v2")
    lib = ct.CDLL(str(path))
    ptr, u16, u32, size = ct.c_void_p, ct.c_uint16, ct.c_uint32, ct.c_size_t
    for f, ret, params in (
        (lib.gc_host_size, size, []),
        (lib.gc_host_enable_bus, None, [ptr] + [ct.c_uint8]*4),
        (lib.gc_host_wheels, u32, [ptr, ptr]),
        (lib.gc_host_drive, size, [ct.c_uint8, ct.c_int32, u16, ptr]),
        (lib.gc_host_init, ct.c_int, [ptr, u32]),
        (lib.gc_host_poll, ct.c_int, [ptr, u32, ct.c_char_p, size, ptr]),
        (lib.gc_host_axes, size, [ptr, u32, u16, ct.c_char_p, ptr]),
        (lib.gc_host_status, size, [ptr, u32, u16, ptr]),
        (lib.gc_host_wheel_fault, size, [ptr, u16, ptr]),
        (lib.gc_host_fast, size, [ptr, u32, u16, u16, u32, u32, ct.c_int16, ct.c_int32, ptr]),
    ):
        f.argtypes, f.restype = params, ret
    return lib


class Firmware407(SimF407):
    """用固定宽度 C ABI 传数据，Python 不依赖固件结构体布局。"""
    def __init__(self, *, fast=False, **kwargs):
        super().__init__(**kwargs)
        self.lib = load_core(fast)
        self.ctx = ct.create_string_buffer(self.lib.gc_host_size())
        self.buf = ct.create_string_buffer(144)
        self.drive_frames = {}
        self.wheel_input = self.wheel_output = None
        self.bus_steps = None
        self.next_fault_us = 0
        self.motor_signs = (1, 1, 1, 1)
        self.speed_writes = 0
        if not self.lib.gc_host_init(self.ctx, self.boot_id):
            raise RuntimeError("虚拟 MPU6050 初始化失败")

    def enable_wheel_bus(self, chassis_only=False, drop_speed_ack=0, *,
                         drop_disable_ack=0, moving_at_verify=0, installed=False):
        """故障按 CAN 地址注入，0 表示关闭。实车 Pi 配置已经对右侧电机反号。"""
        faults = (drop_speed_ack, drop_disable_ack, moving_at_verify)
        if any(addr not in range(5) for addr in faults):
            raise ValueError("CAN 地址应为 1..4，0 表示不注入")
        self.motor_signs = (1, -1, 1, -1) if installed else (1, 1, 1, 1)
        self.bus_steps = (ct.c_int16 * 4)()
        self.lib.gc_host_enable_bus(self.ctx, chassis_only, *faults)

    def _request(self, addr, value, rpm=0):
        n = self.lib.gc_host_drive(addr, value, rpm, self.buf)
        p = self.buf[:n]
        if (not 5 <= n <= 18 or p[:2] != bytes((0xc5, addr)) or p[-1] != 0x5c
                or p[-2] != sum(p[:-2]) % 256):
            raise RuntimeError(f"虚拟 PDxxS1 请求无效，地址 {addr}")
        self.drive_frames[addr] = p
        return p

    def _wheel_targets(self):
        if self.bus_steps is not None:
            self.speed_writes = self.lib.gc_host_wheels(self.ctx, self.bus_steps)
            # 物理装配由逐轴观察独立给出，避免直接逆用固件配置把错线抵消。
            rr, rl, fl, fr = self.bus_steps
            return [step*sign for step, sign in zip((fl, fr, rl, rr), self.motor_signs)]
        if self.wheel_input != tuple(self.targets):
            applied = []
            for addr, value in enumerate(self.targets, 1):
                p = self._request(addr, value)
                if p[2] == 0xfc and len(p) == 5:
                    applied.append(0)
                elif p[2] == 0xf1 and len(p) == 11 and p[3] in (0, 1):
                    rpm = struct.unpack_from(">f", p, 5)[0] * (-1 if p[3] else 1)
                    applied.append(round(rpm * STEPS_PER_MOTOR_REV / 60.))
                else:
                    raise RuntimeError("虚拟底盘电机收到非速度/刹车指令")
            self.wheel_input, self.wheel_output = tuple(self.targets), applied
        return self.wheel_output

    def _joint_targets(self, goals):
        targets = super()._joint_targets(goals)
        # 机构几何与 Core 独立。F2 绝对值从上限、缩回端起算，51200 单位/转。
        for addr, name, pitch in ((5, "lift_mm", 48.), (6, "extend_mm", 40.)):
            axis = self.mechanism.axes[name]
            rpm = round(axis.spec.speed * 60 / pitch)
            p = self._request(addr, round(targets[name]*1000), rpm)
            if len(p) != 13 or p[2:4] != b"\xf2\x00":
                raise RuntimeError("虚拟直线电机的模式或方向不符")
            speed, counts = struct.unpack_from(">HI", p, 5)
            travel = counts * pitch / 51200.
            targets[name] = round(145.-travel if addr == 5 else travel, 3)
            axis.speed = speed * pitch / 60.
        return targets

    def _poll(self, now_us, data=b""):
        n = self.lib.gc_host_poll(self.ctx, now_us, data, len(data), self.buf)
        previous_epoch = self.stop_epoch
        (_, self.state, self.faults, self.token, _, age, seq, self.capabilities,
         self.reject_count, self.bad_frame_count, self.stop_epoch,
         *self.targets) = struct.unpack_from("<BBHIIIHBxIII4h", self.buf)
        self.last_session_seq = None if age == 0xffffffff else seq
        self.last_session_us = None if age == 0xffffffff else now_us-age
        cmd_id, *goals = struct.unpack_from("<I5i", self.buf, 60)
        if self.stop_epoch != previous_epoch:
            # 同一 USB 批次内也可能换会话，新旧首条命令的 id 都是 1。
            self._apply_axes(0, ())
        if n == 60:
            code, picked, placed = struct.unpack_from("<16sHH", self.buf, 40)
            code = code.split(b"\x00", 1)[0]
            if any(ch not in b"0123456789+" for ch in code):
                raise RuntimeError("DISPLAY 任务码含非法字符")
            self.display = [code.decode("ascii"), picked, placed]
        # _request 复用输出缓冲区，必须先读完本次状态和 DISPLAY。
        self._apply_axes(cmd_id, goals)

    def _expire(self, now_us):
        self._poll(now_us)

    def feed(self, data, now=None):
        self._poll(round((time.monotonic() if now is None else now)*1e6), data)

    def _fast_frames(self, now_us):
        a, b = self._pod_counts()
        n = self.lib.gc_host_fast(self.ctx, now_us, self.tx_seq, self.enc_seq,
                                  a, b, self._gyro_raw(), self.imu_offset_us, self.buf)
        if n != 60:
            raise RuntimeError("407 Core 采样失败")
        self.tx_seq += 2
        self.enc_seq += 1
        self.imu_seq += 1
        return self.buf[:32], self.buf[32:n]

    def _axis_frame(self, now_us, sample):
        n = self.lib.gc_host_axes(self.ctx, now_us, self.tx_seq, sample, self.buf)
        if n != 46:
            raise RuntimeError("407 Core 五轴反馈失败")
        return self.buf[:n]

    def tick(self, now, dt):
        frames = super().tick(now, dt)
        now_us = round(now*1e6)
        if self.bus_steps is not None and self.faults & 4 and now_us >= self.next_fault_us:
            n = self.lib.gc_host_wheel_fault(self.ctx, self.tx_seq, self.buf)
            if n:
                frames.append(self.buf[:n])
                self.tx_seq += 1
                self.next_fault_us = now_us + 250000
        return frames

    def _status_frame(self, now_us):
        n = self.lib.gc_host_status(self.ctx, now_us, self.tx_seq, self.buf)
        self.tx_seq += 1
        return self.buf[:n]
