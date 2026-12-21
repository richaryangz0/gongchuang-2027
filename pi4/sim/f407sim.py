#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""f407sim.py -- 仿真 F407：v2 协议端点 + 理想执行元件 + 遥测生成

对 Pi 侧 serial_node_v2 而言，本进程扮演一块"虚拟 407"：
    * 收 CONTROL（HELLO/ARM/DISARM/CLEAR）→ 会话状态机
    * 收 SESSION_CMD（mode=1 目标轮速）→ 理想执行元件立即跟随（响应时间常数=0，
      非理想参数位已留：time_constant_s，实测后填）
    * 发 STATUS 50Hz / ENCODER 0x14 200Hz / IMU 0x13 200Hz

帧格式与 docs/接口契约.md 逐字段一致（AA 55 TYPE LEN SEQ payload CRC16-CCITT-FALSE，
CRC 覆盖 TYPE..payload，小端）。换算参数（步数/轮径/减速比）单点在本文件顶部，
标注口径来源；v2 模型用直连，保留 v1 仿真占位值（Issue #51 待冻结）。

通信：TCP server（Pi 侧用 socat pty 桥接，serial_node_v2 打开 pty 当真串口）。
"""
import math
import random
import struct
import time

from mechanism import AXES, Mechanism
from geometry import POD_YAW_MM, TRAY_CAD_ZERO

# ---------------------------------------------------------------- 帧常量（契约）

FRAME_HEAD0, FRAME_HEAD1 = 0xAA, 0x55
TYPE_CMD = 0x01
TYPE_CONTROL = 0x10
TYPE_STATUS = 0x11
TYPE_SESSION_CMD = 0x12
TYPE_IMU = 0x13
TYPE_ENCODER = 0x14
TYPE_AXES_TARGET = 0x16
TYPE_AXES_STATE = 0x17
AXIS_NAMES = ("gimbal_deg", "lift_mm", "extend_mm", "jaw_deg", "tray_deg")

STATUS_LEN = 40
IMU_LEN = 20
ENCODER_LEN = 24
SESSION_CMD_LEN = 20

STATE_DISARMED, STATE_READY, STATE_ARMED, STATE_FAULT = 0, 1, 2, 3
CAP_BENCH = 0x01
CAP_IMU = 0x02
CAP_AXES = 0x08

# ---------------------------------------------------------------- 换算参数（单点）

# 电机步数→轮角速度的换算。口径：**v2 契约"无减速比"，电机轴直连轮**
# （6400 步/s ÷ 3200 步/转 × 0.251m = 0.50 m/s，等于 2026-12-20 起的包络上限）。
# v1 仿真链路的 GEAR_RATIO=30 占位口径是 Issue #51 待冻结项 —— 仿真器按契约
# 口径实现，#51 冻结结论与此不一致时回填此处。
STEPS_PER_MOTOR_REV = 3200.0     # [待实测] 200 整步 × 16 细分，与驱动器核对
GEAR_RATIO = 1.0                 # [契约] 电机直连轮，无减速比（#51）
WHEEL_RADIUS_M = 0.040           # [契约] 麦轮 80mm 直径
HALF_TRACK_M = 0.12476           # [契约] 轮位 X±124.76
HALF_WHEELBASE_M = 0.117         # [契约] 轮位 Y±117

# 理想正交编码器：轴 1 前向、轴 2 右向，均过车中心。实物符号和杆臂待标定。
POD_WHEEL_DIAMETER_MM = 58.0     # [实测] 58mm 全向轮
POD_COUNTS_PER_REV = 4096.0      # [契约] 1024 线 × 4 四倍频
POD_MM_PER_COUNT = (math.pi * POD_WHEEL_DIAMETER_MM) / POD_COUNTS_PER_REV

# [契约] 软件输入包络，与 407/Core/safety.h 的 CMD_LIMIT_STEPS_S、Pi 的
# MAX_WHEEL_STEPS 同一个数。2026-12-20 由 4000 提到 6400（≈0.50 m/s），
# 虚拟板必须同步，否则仿真比实车更严、合法目标会被误拒。
MAX_WHEEL_STEPS = 6400

TELEM_STATUS_HZ = 50.0
TELEM_FAST_HZ = 200.0            # ENCODER 与 IMU 同拍（各自独立 5ms 调度）

SESSION_DEADLINE_US = 200_000
ARM_ZERO_AGE_US = 100_000


def crc16_ccitt_false(data):
    """CRC16-CCITT-FALSE（poly 0x1021, init 0xFFFF）—— 与 407 固件 wire.h 一致。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(ftype, seq, payload):
    """AA 55 TYPE LEN SEQ(2,LE) payload CRC(2,LE，覆盖 TYPE..payload)。"""
    n = len(payload)
    if n > 64:
        raise ValueError("payload 超过 64 字节")
    frame = bytearray(4 + 2 + n + 2)
    frame[0], frame[1] = FRAME_HEAD0, FRAME_HEAD1
    frame[2], frame[3] = ftype, n
    frame[4], frame[5] = seq & 0xFF, (seq >> 8) & 0xFF
    frame[6:6 + n] = payload
    crc = crc16_ccitt_false(frame[2:6 + n])
    frame[6 + n] = crc & 0xFF
    frame[7 + n] = (crc >> 8) & 0xFF
    return bytes(frame)


# ---------------------------------------------------------------- 仿真 F407

class SimF407:
    """虚拟 407：会话状态机 + 理想执行元件 + 遥测帧生成。

    用法（仿真器主循环驱动）：
        sim = SimF407()
        sim.feed(rx_bytes)                    # 喂 Pi 发来的字节流
        frames = sim.tick(now, dt)            # 推进一步，拿回要回发的帧列表
        tx_bytes = b"".join(frames)           # 回发到虚拟串口
    """

    def __init__(self, boot_id=None, mechanism=None):
        self.mechanism = mechanism if mechanism is not None else Mechanism()
        self.display = None
        self.boot_id = boot_id if boot_id is not None else random.getrandbits(32)
        self._nonce = self.boot_id
        self.rx_buf = b""
        self.tx_seq = 0
        self.enc_seq = 0
        self.imu_seq = 0
        self.token = 0                        # 0 = 无会话
        self.state = STATE_DISARMED
        self.faults = 0                       # bit: timeout1 rx2 can4 platform8
        self.reject_count = 0
        self.bad_frame_count = 0
        self.stop_epoch = 0
        self.last_session_us = None           # 最后合法指令时刻（未截断的单调 us）
        self._zero_us = None
        self.last_session_seq = None
        self.targets = [0, 0, 0, 0]           # 接受的目标等效步/s（i16）
        self.capabilities = CAP_BENCH | CAP_IMU | CAP_AXES
        self.axis_id = 0
        self.linear_only = False

        # ---- 理想执行元件状态 ----
        self.wheel_steps = [0, 0, 0, 0]       # 当前实际步/s（理想：跟随 targets）
        # 非理想参数位（Issue：实测后启用）：
        #   time_constant_s: 一阶响应时间常数；默认 0 = 理想（立即跟随）
        self.time_constant_s = 0.0
        self.slip = 0.0
        self.wheel_slip = (0., 0., 0., 0.)
        # 接地停滞（Issue #98）：轮子照常转，但车体从开始运动满 stall_after_motion_s
        # 秒后不再位移。用于复现"给了轮速、车不走"的实车末段。
        self.stall_after_motion_s = None
        self._motion_start_us = None
        self.pod_mm_per_count = (POD_MM_PER_COUNT, POD_MM_PER_COUNT)
        self.forward_channel = 0
        self.gyro_gain = 1.
        self.imu_offset_us = 0
        self.gyro_bias_dps = 0.0
        self.gyro_noise_dps = 0.0
        self.sensor_rng = random.Random(0)

        # ---- 世界模型（理想积分）----
        # 车体系速度（m/s, rad/s）—— 由 wheel_steps 经麦轮 FK 反解
        self.body_v = [0.0, 0.0, 0.0]         # vx(车头), vy(横向), w
        # 装配系位姿 [x_m, y_m, theta_rad]，与 geometry.py（SW 装配系）对齐：
        #   地面平面 = x/y，z 朝上；theta=0 车头 = SW 装配朝向（云台侧 +y），
        #   车体 y+ 向右、z 向下，故地图正 w 对应 SW 航向减小。
        self.pose = [0.0, 0.0, 0.0]
        # 四轮累计转过的步数（viewer 换轮自转角用）
        self.wheel_travel = [0.0, 0.0, 0.0, 0.0]
        # OPS9 编码器 tot（mm 位移沿各自滚动轴积分 → counts）
        self.pod_disp = [0.0, 0.0]            # 前向、右向 mm

        # 遥测节拍
        self._next_status_us = None
        self._next_fast_us = None
        self._last_byte_us = None

    # ------------------------------------------------------------ 接收

    def _apply_axes(self, command_id, goals):
        if command_id == self.axis_id:
            return
        if command_id:
            self.mechanism.command(**self._joint_targets(goals))
        else:
            self.mechanism.hold()
        self.axis_id = command_id

    def _joint_targets(self, goals):
        return {k: v/1000 for k, v in zip(AXIS_NAMES, goals)}

    def _wheel_targets(self):
        return self.targets

    def _disarm(self):
        self._apply_axes(0, ())
        self.targets = [0] * 4
        self.token = 0
        self.last_session_us = self.last_session_seq = self._zero_us = None
        self.state = STATE_FAULT if self.faults else STATE_DISARMED
        self.stop_epoch += 1

    def _expire(self, now_us):
        if self.rx_buf and now_us - self._last_byte_us >= 5000:
            self.rx_buf = b""
            self.bad_frame_count += 1
        if self._zero_us is not None and now_us - self._zero_us > ARM_ZERO_AGE_US:
            self._zero_us = None
        if (self.state == STATE_ARMED and
                now_us - self.last_session_us >= SESSION_DEADLINE_US):
            self.faults |= 1
            self._disarm()

    def feed(self, data, now=None):
        """now 与 tick 共用单调秒。先检查超时，迟到的帧不能救活旧会话。"""
        now_us = round((time.monotonic() if now is None else now) * 1e6)
        self._expire(now_us)
        if not data:
            return
        self._last_byte_us = now_us
        self.rx_buf += data
        while True:
            i = self.rx_buf.find(b"\xaa\x55")
            if i < 0:
                self.rx_buf = b"\xaa" if self.rx_buf.endswith(b"\xaa") else b""
                return
            self.rx_buf = self.rx_buf[i:]
            if len(self.rx_buf) < 4:
                return
            n = self.rx_buf[3]
            if n <= 64 and len(self.rx_buf) < n + 8:
                return
            if (n > 64 or crc16_ccitt_false(self.rx_buf[2:6+n]) !=
                    struct.unpack_from("<H", self.rx_buf, 6+n)[0]):
                self.bad_frame_count += 1
                self.rx_buf = self.rx_buf[1:]
                continue
            seq = struct.unpack_from("<H", self.rx_buf, 4)[0]
            if not self._accept(self.rx_buf[2], seq, self.rx_buf[6:6+n], now_us):
                self.reject_count += 1
            self.rx_buf = self.rx_buf[n+8:]

    def _accept(self, ftype, seq, payload, now_us):
        if ftype == TYPE_AXES_TARGET:
            if len(payload) != 28 or self.state != STATE_ARMED or self.faults:
                return False
            token, cmd_id, *goals = struct.unpack("<II5i", payload)
            if not token or token != self.token or cmd_id != self.axis_id + 1:
                return False
            if any(not AXES[k].minimum <= v/1000 <= AXES[k].maximum
                   for k, v in zip(AXIS_NAMES, goals)):
                return False
            self._apply_axes(cmd_id, goals)
            return True
        if ftype == 0x15 and len(payload) == 20:
            code, picked, placed = struct.unpack("<16sHH", payload)
            code = code.split(b"\0", 1)[0]
            if any(ch not in b"0123456789+" for ch in code):
                return False
            self.display = [code.decode("ascii"), picked, placed]
            return True
        # 对齐 407/Core/safety.c。模型没有外设 live_faults。
        if ftype == TYPE_CONTROL and len(payload) == 8:
            op, version, reserved, token = struct.unpack("<BBHI", payload)
            if version != 2 or reserved:
                return False
            if op == 1 and token == 0 and not self.faults:
                self._disarm()
                self._nonce = ((self._nonce + 0x9e3779b9) & 0xffffffff) or 1
                self.token = self._nonce
                self.state = STATE_READY
            elif (op == 2 and self.state == STATE_READY and token == self.token
                  and self._zero_us is not None):
                self.state = STATE_ARMED
                self.last_session_us = now_us
            elif op == 3:
                self._disarm()
            elif op == 4 and token == 0 and self.state == STATE_FAULT:
                self.faults = 0
                self._disarm()
            else:
                return False
            return True
        if ftype == TYPE_CMD and len(payload) == 16 and payload[:2] == b"\0\0":
            self._disarm()
            return True
        if ftype != TYPE_SESSION_CMD or len(payload) != SESSION_CMD_LEN:
            return False
        token, mode, flags, *wheel = struct.unpack_from("<IBB4h", payload)
        if (mode > 1 or flags or any(payload[14:]) or
                any(abs(w) > MAX_WHEEL_STEPS for w in wheel)):
            return False
        if mode == 0:
            self._disarm()
            return True
        if token != self.token or self.state not in (STATE_READY, STATE_ARMED):
            return False
        if self.last_session_seq is not None:
            delta = (seq - self.last_session_seq) & 0xffff
            if not 0 < delta < 0x8000:
                return False
        if self.state == STATE_READY:
            if any(wheel):
                return False
            self._zero_us = now_us
        self.targets = wheel
        self.last_session_us = now_us
        self.last_session_seq = seq
        return True

    # ------------------------------------------------------------ 步进

    def tick(self, now, dt):
        """推进一步（秒）。返回要回发的帧字节列表。"""
        out = []

        now_us = round(now * 1e6)
        self._expire(now_us)

        self.mechanism.tick(dt)

        # 理想执行元件：实际轮速立即跟随目标（非理想参数位：time_constant_s）
        applied = self._wheel_targets()
        if self.time_constant_s > 0.0 and dt > 0:
            k = dt / self.time_constant_s
            self.wheel_steps = [s + (t - s) * min(1.0, k)
                                for s, t in zip(self.wheel_steps, applied)]
        else:
            self.wheel_steps = list(applied)

        # 麦轮 FK（理想）：步/s → 轮角速度 → 车体系速度
        # 按 FL/FR/RL/RR 独立注入接地损失。轴仍转动，仅减小参与正解的滚动分量。
        wheel_w = [w * (1.-loss) / STEPS_PER_MOTOR_REV / GEAR_RATIO * 2 * math.pi
                   for w, loss in zip(self.wheel_steps, self.wheel_slip, strict=True)]
        r = WHEEL_RADIUS_M
        a, b = HALF_TRACK_M, HALF_WHEELBASE_M
        denom = 4.0 * (a + b)
        vx = r * (wheel_w[0] + wheel_w[1] + wheel_w[2] + wheel_w[3]) / 4.0
        # 正轮速沿车头方向，右移时前左/后右向前，顺时针转时左轮向前。
        vy = r * (wheel_w[0] - wheel_w[1] - wheel_w[2] + wheel_w[3]) / 4.0
        w = r * (wheel_w[0] - wheel_w[1] + wheel_w[2] - wheel_w[3]) / denom
        # 驱动轮空转部分保留在轮角上，从动测量轮只感受真实车体位移。
        scale = 1.0-self.slip
        vx, vy, w = vx*scale, vy*scale, w*scale
        self.body_v = [vx, vy, w]

        # 接地停滞（Issue #98）：轮子照转、给定照收，从开始运动满 N 秒后车体不再位移。
        if any(self.wheel_steps) and self._motion_start_us is None:
            self._motion_start_us = now_us
        if (self.stall_after_motion_s is not None
                and self._motion_start_us is not None
                and now_us - self._motion_start_us > self.stall_after_motion_s * 1e6):
            vx = vy = w = 0.0
            self.body_v = [0.0, 0.0, 0.0]

        # 位姿积分（装配系 z 朝上、绕 z 右手系）：
        #   车头 (-sinθ, cosθ)，车右 (cosθ, sinθ)。恒定车体速度按圆弧精确积分。
        if dt > 0:
            half = -0.5 * w * dt
            th = self.pose[2] + half
            c, s = math.cos(th), math.sin(th)
            scale = dt * (math.sin(half) / half if half else 1.0)
            self.pose[0] += (-s * vx + c * vy) * scale
            self.pose[1] += (c * vx + s * vy) * scale
            self.pose[2] += 2 * half

        # 轮子累计行程（步）→ viewer 轮自转角
        if dt > 0:
            self.wheel_travel = [t + w * dt
                                 for t, w in zip(self.wheel_travel,
                                                 self.wheel_steps)]

        # OPS9 编码器：位移沿滚动轴积分 → tot（counts）
        if dt > 0:
            # 测量轮在各自接地点滚动。原地转动也有行程，取实际车体角速度。
            self.pod_disp[0] += (vx * 1000.0 + POD_YAW_MM[0] * w) * dt
            self.pod_disp[1] += (vy * 1000.0 + POD_YAW_MM[1] * w) * dt

        # ---- 遥测 ----
        # 绝对节拍防止轮询抖动逐拍累积。错过采样只跳号，不补发重复测量。
        fast_us = round(1e6 / TELEM_FAST_HZ)
        status_us = round(1e6 / TELEM_STATUS_HZ)
        if self._next_fast_us is None:
            self._next_fast_us = now_us + fast_us
            self._next_status_us = now_us + status_us
        if now_us >= self._next_fast_us:
            skipped = (now_us - self._next_fast_us) // fast_us
            self._next_fast_us += (skipped + 1) * fast_us
            self.enc_seq += skipped
            self.imu_seq += skipped
            out.extend(self._fast_frames(now_us))
        if now_us >= self._next_status_us:
            self._next_status_us += ((now_us - self._next_status_us) // status_us + 1) * status_us
            out.append(self._status_frame(now_us))
            if self.axis_id:
                out.append(self._axis_frame(now_us, self._axis_sample()))
                self.tx_seq += 1
        return out

    # ------------------------------------------------------------ 帧构造

    def _axis_sample(self):
        # 只有虚拟机构提供五路绝对位置及已回零标志。实机不能从目标反推反馈。
        axes = [self.mechanism.axes[k].feedback() for k in AXIS_NAMES]
        masks = [sum(1 << i for i, a in enumerate(axes) if getattr(a, key))
                 for key in ("reached", "lower", "upper")]
        valid = 0x06 if self.linear_only else 0x1f
        positions = [round(a.position*1000) if valid & (1 << i) else 0
                     for i, a in enumerate(axes)]
        return struct.pack("<5i6B", *positions, valid, valid, *(m & valid for m in masks), 0)

    def _axis_frame(self, now_us, sample):
        header = struct.pack("<III", self.token, self.axis_id, now_us & 0xffffffff)
        return build_frame(TYPE_AXES_STATE, self.tx_seq, header + sample)

    def _fast_frames(self, now_us):
        return self._enc_frame(now_us), self._imu_frame(now_us + self.imu_offset_us)

    def _gyro_raw(self):
        dps = math.degrees(self.body_v[2]) / self.gyro_gain + self.gyro_bias_dps
        if self.gyro_noise_dps:
            dps += self.sensor_rng.gauss(0., self.gyro_noise_dps)
        return max(-32768, min(32767, round(dps*65.5)))

    def _pod_counts(self):
        f, r = (round(d/k) for d, k in zip(self.pod_disp, self.pod_mm_per_count))
        return (r, f) if self.forward_channel else (f, r)

    def _enc_frame(self, now_us):
        # 按 i32 的补码位模式写入，累计量跨过 ±2^31 时仍可差分。
        a, b = self._pod_counts()
        p = struct.pack("<IIIIIHH",
                        now_us & 0xffffffff,
                        a & 0xffffffff, b & 0xffffffff,
                        0, 0,                              # Z 相累计（仿真无 Z）
                        self.enc_seq & 0xFFFF, 0)
        self.enc_seq += 1
        f = build_frame(TYPE_ENCODER, self.tx_seq, p)
        self.tx_seq += 1
        return f

    def _imu_frame(self, now_us):
        ts = now_us & 0xffffffff
        gz_raw = self._gyro_raw()
        p = struct.pack("<I hhh hhh h H",
                        ts, 0, 0, 8192,                   # accel：z 1g（理想水平）
                        0, 0, gz_raw,                     # gyro：偏航角速度
                        round((25 - 36.53) * 340),
                        self.imu_seq & 0xFFFF)
        self.imu_seq += 1
        f = build_frame(TYPE_IMU, self.tx_seq, p)
        self.tx_seq += 1
        return f

    def _status_frame(self, now_us):
        since = (0xFFFFFFFF if self.last_session_us is None
                 else now_us - self.last_session_us)
        p = struct.pack("<BBH II I H BB III 4h",
                        2, self.state, self.faults & 0xFFFF,
                        self.token, self.boot_id,
                        since & 0xFFFFFFFF,
                        (self.last_session_seq or 0) & 0xFFFF,
                        self.capabilities, 0,
                        self.reject_count & 0xFFFFFFFF,
                        self.bad_frame_count & 0xFFFFFFFF,
                        self.stop_epoch & 0xFFFFFFFF,
                        *[max(-32768, min(32767, t)) for t in self.targets])
        f = build_frame(TYPE_STATUS, self.tx_seq, p)
        self.tx_seq += 1
        return f

    # ------------------------------------------------------------ viewer 快照

    def snapshot(self):
        """viewer 联动用状态快照（装配系 mm / deg，可直接渲染）。

        pose 为车中心，轮角是累计量。joints 仅供仿真观测，v2 保留字段不变。
        """
        return {
            "joints": self.mechanism.snapshot(),
            "tray_zero_deg": TRAY_CAD_ZERO,
            "display": self.display,
            "pose": [self.pose[0] * 1000.0, self.pose[1] * 1000.0,
                     math.degrees(self.pose[2])],
            "wheel_deg": [t / STEPS_PER_MOTOR_REV * 360.0
                          for t in self.wheel_travel],
            "pod_deg": [d / (POD_WHEEL_DIAMETER_MM / 2.0) * 180.0 / math.pi
                        for d in self.pod_disp],
        }
