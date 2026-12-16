#!/usr/bin/env python3
"""被动监听 407 USB CDC：解码 v2 二进制帧，同时透传固件文本行（imutrace）。

不发任何字节。用于 IMU 诊断固件（F407_ChassisImuDiag）定位失败阶段，
以及修复后的验收统计（启动号、IMU 有效位、序号缺口、最长采样间隔）。

用法：
    python tools/f407_imu_trace.py --port COM4 --seconds 60
输出：每秒一条 JSON 摘要 + imutrace 文本行（加主机时间戳）+ 结尾汇总 JSON。
"""
import argparse
import binascii
import json
import struct
import time

STATUS, IMU, ENCODER = 0x11, 0x13, 0x14


def parse_status(data):
    return dict(version=data[0], state=data[1],
                faults=struct.unpack_from('<H', data, 2)[0],
                token=struct.unpack_from('<I', data, 4)[0],
                boot_id=struct.unpack_from('<I', data, 8)[0],
                capabilities=data[18], rejected=struct.unpack_from('<I', data, 20)[0],
                rx_errors=struct.unpack_from('<I', data, 24)[0])


def feed(buf):
    """从流缓冲里取出全部 CRC 合法帧，返回剩余字节。帧外字节交给文本行解析。"""
    out = []
    text = bytearray()
    while True:
        pos = buf.find(b'\xaa\x55')
        if pos < 0:
            keep = buf[-1:] if buf[-1:] == b'\xaa' else b''
            text.extend(buf[:-1] if keep else buf)
            buf[:] = keep
            return out, text
        if pos:
            text.extend(buf[:pos])
            del buf[:pos]
        if len(buf) < 4:
            return out, text
        n = buf[3] + 8
        if n > 72:
            del buf[0]
            continue
        if len(buf) < n:
            return out, text
        if binascii.crc_hqx(buf[2:n - 2], 0xffff) != struct.unpack_from('<H', buf, n - 2)[0]:
            del buf[0]
            continue
        out.append((buf[2], bytes(buf[6:n - 2])))
        del buf[:n]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', required=True)
    ap.add_argument('--seconds', type=float, default=60.0)
    args = ap.parse_args()
    try:
        import serial
    except ImportError:
        raise SystemExit('需要 pyserial：python -m pip install pyserial==3.5')

    port = serial.Serial(args.port, 921600, timeout=.05)
    counts = {'status': 0, 'imu': 0, 'encoder': 0}
    last_seq, first_ts, last_ts = {}, {}, {}
    gaps = {'imu': 0, 'encoder': 0}
    max_imu_dt = None
    last_imu_received = None
    discontinuities = {k: 0 for k in gaps}
    boot_ids, caps_seen, faults_seen = set(), set(), set()
    buf = bytearray()
    line_buf = bytearray()
    window = {'status': 0, 'imu': 0, 'encoder': 0}
    started = time.monotonic()
    next_second = 1
    text_lines = 0
    while time.monotonic() - started < args.seconds:
        chunk = port.read(max(1, port.in_waiting))
        if chunk:
            buf.extend(chunk)
            items, text = feed(buf)
            line_buf.extend(text)
            while True:
                nl = line_buf.find(b'\n')
                if nl < 0:
                    if len(line_buf) > 400:  # 二进制残渣，丢弃防积压
                        line_buf.clear()
                    break
                line = bytes(line_buf[:nl]).strip()
                del line_buf[:nl + 1]
                if line:
                    text_lines += 1
                    print(f'{time.monotonic() - started:7.3f}  {line.decode("ascii", "backslashreplace")}',
                          flush=True)
            for kind, payload in items:
                name = {STATUS: 'status', IMU: 'imu', ENCODER: 'encoder'}.get(kind)
                if name is None or len(payload) != {STATUS: 40, IMU: 20, ENCODER: 24}[kind]:
                    continue
                counts[name] += 1
                window[name] += 1
                if name == 'status':
                    s = parse_status(payload)
                    boot_ids.add(s['boot_id'])
                    caps_seen.add(s['capabilities'])
                    faults_seen.add(s['faults'])
                else:
                    if name == 'imu':
                        last_imu_received = time.monotonic()
                    ts = struct.unpack_from('<I', payload, 0)[0]
                    seq = struct.unpack_from('<H', payload, 18 if name == 'imu' else 20)[0]
                    if name in last_seq:
                        advance = (seq - last_seq[name]) & 0xffff
                        if advance != 1:
                            discontinuities[name] += 1
                        if 1 < advance < 0x8000:
                            gaps[name] += advance - 1
                    if name == 'imu' and name in last_ts:
                        dt = (ts - last_ts[name]) & 0xffffffff
                        if dt < 0x80000000:
                            max_imu_dt = max(max_imu_dt or 0, dt)
                    first_ts.setdefault(name, ts)
                    last_ts[name] = ts
                    last_seq[name] = seq
        elapsed = time.monotonic() - started
        if elapsed >= next_second:
            print(json.dumps(dict(second=round(next_second), counts=dict(window),
                                  total_boot=sorted(boot_ids), caps=sorted(caps_seen),
                                  faults=sorted(faults_seen))), flush=True)
            window = {'status': 0, 'imu': 0, 'encoder': 0}
            next_second += 1
    ended = time.monotonic()
    print(json.dumps(dict(
        elapsed=round(ended - started, 1), counts=counts,
        boot_ids=sorted(boot_ids), caps=sorted(caps_seen), faults=sorted(faults_seen),
        first_imu_ts=first_ts.get('imu'), last_imu_ts=last_ts.get('imu'),
        imu_seq_gaps=gaps['imu'], encoder_seq_gaps=gaps['encoder'],
        max_imu_dt_us=max_imu_dt, text_lines=text_lines,
        imu_tail_silence_ms=round(1000 * (ended - (last_imu_received or started)), 1),
        seq_discontinuities=discontinuities,
        imu_hz=round(counts['imu'] / elapsed, 2),
        encoder_hz=round(counts['encoder'] / elapsed, 2),
        imu_valid_throughout=bool(caps_seen) and all(c & 2 for c in caps_seen)
    )), flush=True)
    port.close()


if __name__ == '__main__':
    main()
