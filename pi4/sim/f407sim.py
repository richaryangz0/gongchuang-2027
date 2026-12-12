#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""f407sim.py -- 仿真 F407：v2 协议端点 + 理想执行元件 + 遥测生成

对 Pi 侧 serial_node_v2 而言，本进程扮演一块"虚拟 407"：
    * 收 CONTROL（HELLO/ARM/DISARM/CLEAR）→ 会话状态机
    * 收 SESSION_CMD（mode=1 目标轮速）→ 理想执行元件立即跟随（响应时间常数=0，
      非理想参数位已留：MotorModel.time_constant_s，实测后填）
    * 发 STATUS 50Hz / ENCODER 0x14 200Hz / IMU 0x13 200Hz

帧格式与 docs/接口契约.md 逐字段一致（AA 55 TYPE LEN SEQ payload CRC16-CCITT-FALSE，
CRC 覆盖 TYPE..payload，小端）。换算参数（步数/轮径/减速比）单点在本文件顶部，
标注口径来源；GEAR_RATIO 口径为 v1 仿真占位（Issue #51 待冻结，勿悄悄改）。

通信：TCP server（Pi 侧用 socat pty 桥接，serial_node_v2 打开 pty 当真串口）。
"""
import math
import random
import struct
import time

# ---------------------------------------------------------------- 帧常量（契约）

FRAME_HEAD0, FRAME_HEAD1 = 0xAA, 0x55
TYPE_CONTROL = 0x10
TYPE_STATUS = 0x11
TYPE_SESSION_CMD = 0x12
TYPE_IMU = 0x13
TYPE_ENCODER = 0x14

STATUS_LEN = 40
IMU_LEN = 20
ENCODER_LEN = 24
SESSION_CMD_LEN = 20

STATE_DISARMED, STATE_READY, STATE_ARMED, STATE_FAULT = 0, 1, 2, 3
CAP_BENCH = 0x01

# ---------------------------------------------------------------- 换算参数（单点）

# 电机步数→轮角速度的换算。口径：**v2 契约"无减速比"，电机轴直连轮**
# （4000 步/s ÷ 3200 步/转 × 0.251m = 0.313 m/s ≈ V_MAX，与契约速度上限自洽）。
# v1 仿真链路的 GEAR_RATIO=30 占位口径是 Issue #51 待冻结项 —— 仿真器按契约
# 口径实现，#51 冻结结论与此不一致时回填此处。
STEPS_PER_MOTOR_REV = 3200.0     # [待实测] 200 整步 × 16 细分，与驱动器核对
GEAR_RATIO = 1.0                 # [契约] 电机直连轮，无减速比（#51）
WHEEL_RADIUS_M = 0.040           # [契约] 麦轮 80mm 直径
HALF_TRACK_M = 0.12476           # [契约] 轮位 X±124.76
HALF_WHEELBASE_M = 0.117         # [契约] 轮位 Y±117

# OPS9 从动轮（ENCODER 来源）：正交布置，pod1 沿装配系 x 滚动、pod2 沿 z
POD_WHEEL_DIAMETER_MM = 58.0     # [实测] 58mm 全向轮
POD_COUNTS_PER_REV = 4096.0      # [契约] 1024 线 × 4 四倍频
POD_MM_PER_COUNT = (math.pi * POD_WHEEL_DIAMETER_MM) / POD_COUNTS_PER_REV

MAX_WHEEL_STEPS = 4000           # [契约] 软件输入包络

TELEM_STATUS_HZ = 50.0
TELEM_FAST_HZ = 200.0            # ENCODER 与 IMU 同拍（各自独立 5ms 调度）

SESSION_DEADLINE_S = 0.20        # [契约] ARMED 下 200ms 无合法 SESSION_CMD → FAULT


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

    def __init__(self, boot_id=None):
        self.boot_id = boot_id if boot_id is not None else random.getrandbits(32)
        self.rx_buf = b""
        self.tx_seq = 0
        self.enc_seq = 0
        self.token = 0                        # 0 = 无会话
        self.state = STATE_DISARMED
        self.faults = 0                       # bit: timeout1 rx2 can4 platform8
        self.reject_count = 0
        self.bad_frame_count = 0
        self.stop_epoch = 0
        self.last_session_us = None           # 距最后合法 SESSION_CMD 的 us
        self.last_session_seq = None
        self.targets = [0, 0, 0, 0]           # 接受的目标等效步/s（i16）
        self.capabilities = CAP_BENCH

        # ---- 理想执行元件状态 ----
        self.wheel_steps = [0, 0, 0, 0]       # 当前实际步/s（理想：跟随 targets）
        # 非理想参数位（Issue：实测后启用）：
        #   time_constant_s: 一阶响应时间常数；默认 0 = 理想（立即跟随）
        self.time_constant_s = 0.0

        # ---- 世界模型（理想积分）----
        # 车体系速度（m/s, rad/s）—— 由 wheel_steps 经麦轮 FK 反解
        self.body_v = [0.0, 0.0, 0.0]         # vx(车头), vy(横向), w
        # 装配系位姿 [x_m, y_m, theta_rad]，与 geometry.py（SW 装配系）对齐：
        #   地面平面 = x/y，z 朝上；theta=0 车头 = SW 装配朝向（云台侧 +y），
        #   正 w 绕 +z 右手系转。vy 正方向 = Rz(θ)·(0,1,0)。
        self.pose = [0.0, 0.0, 0.0]
        # 四轮累计转过的步数（viewer 换轮自转角用）
        self.wheel_travel = [0.0, 0.0, 0.0, 0.0]
        # OPS9 编码器 tot（mm 位移沿各自滚动轴积分 → counts）
        self.pod_disp = [0.0, 0.0]            # pod1 沿 x（mm），pod2 沿 z（mm）

        # 遥测节拍
        self._last_status_t = None
        self._last_fast_t = None
        self._last_rx_t = None

    # ------------------------------------------------------------ 接收

    def feed(self, data):
        self.rx_buf += data
        while True:
            i = self.rx_buf.find(bytes([FRAME_HEAD0, FRAME_HEAD1]))
            if i < 0 or len(self.rx_buf) < i + 6:
                if i > 0:
                    self.rx_buf = self.rx_buf[i:]      # 丢头前噪声
                break
            n = self.rx_buf[i + 3]
            total = 6 + n + 2
            if len(self.rx_buf) < i + total:
                self.rx_buf = self.rx_buf[i:]
                break
            frame = self.rx_buf[i:i + total]
            self.rx_buf = self.rx_buf[i + total:]
            crc = crc16_ccitt_false(frame[2:6 + n])
            crc_in = frame[6 + n] | (frame[7 + n] << 8)
            if crc != crc_in:
                self.bad_frame_count += 1
                continue
            self._handle_frame(frame[2], frame[4] | (frame[5] << 8),
                               frame[6:6 + n])

    def _handle_frame(self, ftype, seq, payload):
        now_us = int(time.monotonic() * 1e6) & 0xFFFFFFFF
        self._last_rx_t = time.monotonic()
        if ftype == TYPE_CONTROL and len(payload) == 8:
            op = payload[0]
            version = payload[1]
            token = struct.unpack_from("<I", payload, 4)[0]
            if version != 2:
                self.reject_count += 1
                return
            if op == 1:                                    # HELLO：token 必须 0
                if token != 0:
                    self.reject_count += 1
                    return
                self.token = random.getrandbits(31)
                self.state = STATE_READY
                self.last_session_us = None
            elif op == 2:                                  # ARM：token 匹配
                if token != self.token or self.state != STATE_READY:
                    self.reject_count += 1
                    return
                self.state = STATE_ARMED
            elif op == 3:                                  # DISARM：token 不检查
                self.state = STATE_DISARMED
                self.token = 0
                self.targets = [0, 0, 0, 0]
                self.stop_epoch += 1
            elif op == 4:                                  # CLEAR：须 FAULT 且 token=0
                if token != 0 or self.state != STATE_FAULT:
                    self.reject_count += 1
                    return
                self.faults = 0
                self.state = STATE_DISARMED
            else:
                self.reject_count += 1
        elif ftype == TYPE_SESSION_CMD and len(payload) == SESSION_CMD_LEN:
            token = struct.unpack_from("<I", payload, 0)[0]
            mode = payload[4]
            wheel = list(struct.unpack_from("<4h", payload, 6))
            if self.state != STATE_ARMED or token != self.token:
                self.reject_count += 1
                return
            if mode == 0:                                  # 撤销/停止
                self.targets = [0, 0, 0, 0]
                self.stop_epoch += 1
                self.last_session_us = now_us
                self.last_session_seq = seq
                return
            if mode != 1 or payload[5] != 0 or any(payload[14 + i * 2] or
                                                   payload[15 + i * 2]
                                                   for i in range(3)):
                self.reject_count += 1
                return
            if any(abs(w) > MAX_WHEEL_STEPS for w in wheel):
                self.reject_count += 1
                return
            self.targets = wheel
            self.last_session_us = now_us
            self.last_session_seq = seq

    # ------------------------------------------------------------ 步进

    def tick(self, now, dt):
        """推进一步（秒）。返回要回发的帧字节列表。"""
        out = []

        # 会话看门狗：ARMED 下 200ms 无合法 SESSION_CMD → FAULT
        if (self.state == STATE_ARMED and self._last_rx_t is not None
                and now - self._last_rx_t > SESSION_DEADLINE_S):
            self.state = STATE_FAULT
            self.faults |= 0x0001                         # timeout1
            self.targets = [0, 0, 0, 0]
            self.stop_epoch += 1

        # 理想执行元件：实际轮速立即跟随目标（非理想参数位：time_constant_s）
        if self.time_constant_s > 0.0 and dt > 0:
            k = dt / self.time_constant_s
            self.wheel_steps = [s + (t - s) * min(1.0, k)
                                for s, t in zip(self.wheel_steps, self.targets)]
        else:
            self.wheel_steps = list(self.targets)

        # 麦轮 FK（理想）：步/s → 轮角速度 → 车体系速度
        wheel_w = [w / STEPS_PER_MOTOR_REV / GEAR_RATIO * 2 * math.pi
                   for w in self.wheel_steps]             # rad/s（轮）
        r = WHEEL_RADIUS_M
        a, b = HALF_TRACK_M, HALF_WHEELBASE_M
        denom = 2.0 * (a + b)
        vx = r * (wheel_w[0] + wheel_w[1] + wheel_w[2] + wheel_w[3]) / 4.0
        vy = r * (-wheel_w[0] + wheel_w[1] + wheel_w[2] - wheel_w[3]) / 4.0
        w = r * (-wheel_w[0] + wheel_w[1] - wheel_w[2] + wheel_w[3]) / denom
        self.body_v = [vx, vy, w]

        # 位姿积分（装配系 z 朝上、绕 z 右手系）：
        #   车头方向 Rz(θ)·(0,1,0) = (-sinθ, cosθ)；横向 Rz(θ)·(1,0,0) = (cosθ, -sinθ)
        if dt > 0:
            th = self.pose[2]
            c, s = math.cos(th), math.sin(th)
            self.pose[0] += (self.body_v[0] * (-s) + self.body_v[1] * c) * dt
            self.pose[1] += (self.body_v[0] * c + self.body_v[1] * (-s)) * dt
            self.pose[2] += self.body_v[2] * dt

        # 轮子累计行程（步）→ viewer 轮自转角
        if dt > 0:
            self.wheel_travel = [t + w * dt
                                 for t, w in zip(self.wheel_travel,
                                                 self.wheel_steps)]

        # OPS9 编码器：位移沿滚动轴积分 → tot（counts）
        if dt > 0:
            self.pod_disp[0] += self.body_v[0] * dt * 1000.0     # mm
            self.pod_disp[1] += self.body_v[1] * dt * 1000.0     # 横向 → pod2

        # ---- 遥测 ----
        if self._last_fast_t is None:
            self._last_fast_t = now
        if now - self._last_fast_t >= 1.0 / TELEM_FAST_HZ:
            self._last_fast_t = now
            out.append(self._enc_frame(now))
            out.append(self._imu_frame(now))
        if self._last_status_t is None:
            self._last_status_t = now
        if now - self._last_status_t >= 1.0 / TELEM_STATUS_HZ:
            self._last_status_t = now
            out.append(self._status_frame(now))
        return out

    # ------------------------------------------------------------ 帧构造

    def _enc_frame(self, now):
        ts = int(now * 1e6) & 0xFFFFFFFF
        p = struct.pack("<Iii II H H",
                        ts,
                        int(round(self.pod_disp[0] / POD_MM_PER_COUNT)),
                        int(round(self.pod_disp[1] / POD_MM_PER_COUNT)),
                        0, 0,                              # Z 相累计（仿真无 Z）
                        self.enc_seq & 0xFFFF, 0)
        self.enc_seq += 1
        f = build_frame(TYPE_ENCODER, self.tx_seq, p)
        self.tx_seq += 1
        return f

    def _imu_frame(self, now):
        ts = int(now * 1e6) & 0xFFFFFFFF
        gz = self.body_v[2]                               # rad/s（车体系）
        gz_raw = int(gz * 65.5)                           # gyro/65.5 = °/s → rad 需换算
        p = struct.pack("<I hhh hhh h H",
                        ts, 0, 0, 8192,                   # accel：z 1g（理想水平）
                        0, 0, gz_raw,                     # gyro：偏航角速度
                        int(25 * 340 + 36.53) & 0xFFFF,
                        self.enc_seq & 0xFFFF)            # 占位序号（复用 enc_seq）
        f = build_frame(TYPE_IMU, self.tx_seq, p)
        self.tx_seq += 1
        return f

    def _status_frame(self, now):
        since = (0xFFFFFFFF if self.last_session_us is None
                 else (int(now * 1e6) & 0xFFFFFFFF) - self.last_session_us)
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

        目前只驱动底盘（pose / 麦轮自转 / OPS9 从动轮）；
        云台 / 升降 / 伸缩 / 夹爪待 v1 CMD 舵机帧解析接入后补字段。
        """
        return {
            "pose": [self.pose[0] * 1000.0, self.pose[1] * 1000.0,
                     math.degrees(self.pose[2])],
            "wheel_deg": [t / STEPS_PER_MOTOR_REV * 360.0
                          for t in self.wheel_travel],
            "pod_deg": [d / (POD_WHEEL_DIAMETER_MM / 2.0) * 180.0 / math.pi
                        for d in self.pod_disp],
        }
