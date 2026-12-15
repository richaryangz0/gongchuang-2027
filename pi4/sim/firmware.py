"""在主机上运行 F407 Core。时钟、运动学及虚拟传感器场景仍由 SimF407 提供。"""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import struct
import time

from f407sim import SimF407, POD_MM_PER_COUNT


@lru_cache(maxsize=1)
def load_core():
    path = Path(__file__).resolve().parents[1]/"motion/build/libsim_f407_core.so"
    if not path.is_file():
        raise RuntimeError("缺少 libsim_f407_core.so，请先构建 sim_nav_v2")
    lib = ct.CDLL(str(path))
    ptr, u16, u32, size = ct.c_void_p, ct.c_uint16, ct.c_uint32, ct.c_size_t
    for f, ret, params in (
        (lib.gc_host_size, size, []),
        (lib.gc_host_init, ct.c_int, [ptr, u32]),
        (lib.gc_host_poll, ct.c_int, [ptr, u32, ct.c_char_p, size, ptr]),
        (lib.gc_host_axes, size, [ptr, u32, u16, ct.c_char_p, ptr]),
        (lib.gc_host_status, size, [ptr, u32, u16, ptr]),
        (lib.gc_host_fast, size, [ptr, u32, u16, u16, u32, u32, ct.c_int16, ct.c_int32, ptr]),
    ):
        f.argtypes, f.restype = params, ret
    return lib


class Firmware407(SimF407):
    """用固定宽度 C ABI 传数据，Python 不依赖固件结构体布局。"""
    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self.lib = load_core()
        self.ctx = ct.create_string_buffer(self.lib.gc_host_size())
        self.buf = ct.create_string_buffer(144)
        if not self.lib.gc_host_init(self.ctx, self.boot_id):
            raise RuntimeError("虚拟 MPU6050 初始化失败")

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
        self._apply_axes(cmd_id, goals)
        if n == 60:
            code, picked, placed = struct.unpack_from("<16sHH", self.buf, 40)
            code = code.split(b"\x00", 1)[0]
            if any(ch not in b"0123456789+" for ch in code):
                raise RuntimeError("DISPLAY 任务码含非法字符")
            self.display = [code.decode("ascii"), picked, placed]

    def _expire(self, now_us):
        self._poll(now_us)

    def feed(self, data, now=None):
        self._poll(round((time.monotonic() if now is None else now)*1e6), data)

    def _fast_frames(self, now_us):
        a, b = (round(d/POD_MM_PER_COUNT) for d in self.pod_disp)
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

    def _status_frame(self, now_us):
        n = self.lib.gc_host_status(self.ctx, now_us, self.tx_seq, self.buf)
        self.tx_seq += 1
        return self.buf[:n]
