#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""test_f407sim.py -- 仿真 407 冒烟测试：会话握手 + 遥测 + 编码器积分（纯逻辑）"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from f407sim import (SimF407, build_frame, crc16_ccitt_false,
                     TYPE_CONTROL, TYPE_SESSION_CMD, TYPE_STATUS,
                     TYPE_ENCODER, TYPE_IMU, STATE_READY, STATE_ARMED,
                     STATE_DISARMED, STATE_FAULT)

FAIL = []


def check(name, cond, extra=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, extra))
    if not cond:
        FAIL.append(name)


def frames_of(rx):
    """把回发字节流切成帧列表。"""
    out = []
    buf = rx
    while True:
        i = buf.find(bytes([0xAA, 0x55]))
        if i < 0 or len(buf) < i + 6:
            break
        n = buf[i + 3]
        total = 6 + n + 2
        if len(buf) < i + total:
            break
        frame = buf[i:i + total]
        crc = crc16_ccitt_false(frame[2:6 + n])
        crc_in = frame[6 + n] | (frame[7 + n] << 8)
        if crc == crc_in:
            out.append(frame)
        buf = buf[i + total:]
    return out


def session_cmd(token, mode, wheels, seq=1):
    payload = struct.pack("<I B B 4h 3H", token, mode, 0, *wheels, 0, 0, 0)
    return build_frame(TYPE_SESSION_CMD, seq, payload)


import math
import struct
import time

def main():
    sim = SimF407(boot_id=12345)

    # 1. HELLO（token=0）→ READY + 返回帧里带 token
    sim.feed(build_frame(TYPE_CONTROL, 1,
                         struct.pack("<B B H I", 1, 2, 0, 0)))
    rx = b""
    for i in range(10):                        # 多 tick：STATUS 50Hz 每 20ms 一帧
        rx += b"".join(sim.tick(1.0 + i * 0.005, 0.005))
    fr = frames_of(rx)
    st = [f for f in fr if f[2] == TYPE_STATUS]
    check("HELLO → 回 STATUS", len(st) >= 1)
    check("状态 READY", st[-1][7] == STATE_READY if st else False)
    check("STATUS 帧长 40B", all(f[3] == 40 for f in st))
    check("ENCODER 帧长 24B", all(f[3] == 24 for f in fr if f[2] == TYPE_ENCODER))
    check("IMU 帧长 20B", all(f[3] == 20 for f in fr if f[2] == TYPE_IMU))
    token = sim.token
    check("HELLO 分配 token", token != 0)

    # 2. ARM → ARMED
    sim.feed(build_frame(TYPE_CONTROL, 2, struct.pack("<B B H I", 2, 2, 0, token)))
    sim.tick(1.1, 0.005)
    check("ARM → ARMED", sim.state == STATE_ARMED)

    # 3. SESSION_CMD：四轮同速 1000 步/s → 前进（vx>0）
    sim.feed(session_cmd(token, 1, [1000, 1000, 1000, 1000]))
    check("接受目标", sim.targets == [1000, 1000, 1000, 1000])
    t0 = 1.2
    rx = b""
    for i in range(200):                       # 200×5ms = 1s
        rx += b"".join(sim.tick(t0 + i * 0.005, 0.005))
    fr = frames_of(rx)
    check("持续遥测有帧", len(fr) > 100, "n=%d" % len(fr))
    # 理想执行元件：轮速立即=目标
    check("轮速跟随目标", sim.wheel_steps == [1000, 1000, 1000, 1000])
    # 车体前进：vx = r × w_avg，w = 1000/3200/30 × 2π
    check("车体前进 vx>0", sim.body_v[0] > 0, "%.4f m/s" % sim.body_v[0])
    check("速度符合契约口径(~0.1m/s @1000步)",
          0.05 < sim.body_v[0] < 0.2, "%.4f" % sim.body_v[0])
    # OPS9 编码器积分：1s 正向位移 → pod1 tot 增长
    check("pod1 编码器累计>0", sim.pod_disp[0] > 0, "%.1f mm" % sim.pod_disp[0])

    # 4. ENCODER 帧里的 tot 解出来对得上
    enc = [f for f in fr if f[2] == TYPE_ENCODER]
    if enc:
        last = enc[-1]
        tot1 = struct.unpack_from("<i", last, 6 + 4)[0]
        check("ENCODER tot1=位移/count", abs(
            tot1 - int(round(sim.pod_disp[0] / (3.14159 * 58 / 4096)))) <= 2,
            "tot1=%d disp=%.1fmm" % (tot1, sim.pod_disp[0]))

    # 4.5 位姿积分：直线前进 θ=0 车头=+y、横向 0、y=里程
    check("直线前进 pose.y>0", 0.05 < sim.pose[1] < 0.2,
          "%.4f m" % sim.pose[1])
    check("直线前进 pose.x=0", abs(sim.pose[0]) < 1e-9)
    check("直线前进 θ=0", abs(sim.pose[2]) < 1e-9)
    check("轮行程累计≈目标×时长", abs(sim.wheel_travel[0] - 1000.0) < 1.0,
          "%.1f 步" % sim.wheel_travel[0])
    snap = sim.snapshot()
    check("snapshot 字段齐", all(k in snap for k in
          ("pose", "wheel_deg", "pod_deg"))
          and len(snap["wheel_deg"]) == 4 and len(snap["pod_deg"]) == 2)
    check("snapshot 轮角=行程/3200×360",
          abs(snap["wheel_deg"][0] - 1000.0 / 3200.0 * 360.0) < 0.5,
          "%.1f°" % snap["wheel_deg"][0])

    # 5. 停止指令 mode=0 → 目标清零
    sim.feed(session_cmd(token, 0, [0, 0, 0, 0], seq=2))
    check("mode=0 撤销", sim.targets == [0, 0, 0, 0])

    # 5.5 位姿积分旋转语义（新实例干净测）：原地旋转 → 位移 0、θ 变；
    #     转后直线前进 → 位移沿车头方向 (-sinθ, cosθ)
    sim2 = SimF407(boot_id=99)
    sim2.feed(build_frame(TYPE_CONTROL, 1, struct.pack("<B B H I", 1, 2, 0, 0)))
    sim2.tick(1.0, 0.005)
    tok2 = sim2.token
    sim2.feed(build_frame(TYPE_CONTROL, 2, struct.pack("<B B H I", 2, 2, 0, tok2)))
    sim2.tick(1.1, 0.005)
    sim2.feed(session_cmd(tok2, 1, [1000, -1000, 1000, -1000]))
    for i in range(200):                       # 1s 原地旋转
        sim2.tick(1.2 + i * 0.005, 0.005)
    check("原地旋转位移≈0", abs(sim2.pose[0]) < 1e-6 and abs(sim2.pose[1]) < 1e-6)
    check("原地旋转 θ≠0", abs(sim2.pose[2]) > 0.1,
          "θ=%.3f rad" % sim2.pose[2])
    th = sim2.pose[2]
    sim2.feed(session_cmd(tok2, 1, [500, 500, 500, 500], seq=3))
    for i in range(200):                       # 再直线前进 1s
        sim2.tick(1.5 + i * 0.005, 0.005)
    dx, dy = sim2.pose[0], sim2.pose[1]
    L = math.hypot(dx, dy)
    check("转后前进沿车头方向", L > 0.01
          and abs(dx - (-L * math.sin(th))) < 1e-4
          and abs(dy - (L * math.cos(th))) < 1e-4,
          "方向偏差 x=%.2e y=%.2e" % (abs(dx - (-L * math.sin(th))),
                                     abs(dy - (L * math.cos(th)))) if L > 0 else "")

    # 6. 会话看门狗：ARMED 下停喂 → FAULT
    sim.state = STATE_ARMED
    sim._last_rx_t = 1.9                       # 仿真时基：最后字节 1.9s
    sim.tick(3.0, 0.005)                       # now=3.0 → 1.1s 无字节 > 200ms
    check("看门狗超时 → FAULT", sim.state == STATE_FAULT and (sim.faults & 1) == 1)

    # 7. CLEAR → 回 DISARMED
    sim.feed(build_frame(TYPE_CONTROL, 3, struct.pack("<B B H I", 4, 2, 0, 0)))
    check("CLEAR → DISARMED", sim.state == STATE_DISARMED)

    print("")
    if FAIL:
        print("=== 失败 %d 项: %s ===" % (len(FAIL), ", ".join(FAIL)))
        return 1
    print("=== 全通过 ===")
    return 0


if __name__ == "__main__":
    sys.exit(main())
