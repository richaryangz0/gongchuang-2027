#!/usr/bin/env python3
"""F407 binary-link monitor / zero-output bench acceptance. Python stdlib +
optional pyserial for real ports. --peer runs the actual portable C core on a PTY.
This tool NEVER sends nonzero wheel or servo commands.
"""
import argparse
import binascii
import json
import math
import os
import select
import struct
import subprocess
import time

CONTROL, STATUS, SESSION_CMD, IMU, ENCODER, DISPLAY = range(0x10, 0x16)
WHEEL_FAULT = 0x18


def wheel_fault(data):
    stages = ("无在途事务", "速度模式", "使能", "调速", "单轮失能", "撤销失能",
              "启动失能", "启动测速", "停车测速", "补救刹车", "补救失能")
    causes = ("", "等待有效应答超时", "发送超时", "发送失败", "拒绝或回显不符",
              "测速非零", "总线关闭", "初始化失败")
    if len(data) != 40:
        raise ValueError("WHEEL_FAULT 长度错误")
    v, stage, cause, addr, boot, ts, elapsed, esr, fn, check, n, reserved, rpm, limit, raw, rx_id = (
        struct.unpack("<4B4I4BhH8sI", data))
    if (v != 2 or stage >= len(stages) or not 1 <= cause < len(causes)
            or addr > 4 or n > 8 or reserved):
        raise ValueError("WHEEL_FAULT 字段错误")
    return dict(boot=boot, at_us=ts, elapsed_us=elapsed, stage=stages[stage],
                cause=causes[cause], address=addr, wheel=("未知", "右后", "左后", "左前", "右前")[addr],
                function=f"0x{fn:02X}", stop_pass=check, rpm=rpm if cause == 5 else None,
                limit_steps_s=limit, rx_id=rx_id, rx=raw[:n].hex(" ").upper(),
                esr=f"{esr:08X}", tec=(esr>>16)&255, rec=esr>>24, lec=(esr>>4)&7,
                bus_off=bool(esr & 4))


def monitor_wheel_fault(client, seconds):
    """等待同一启动号的 STATUS 和首错快照，允许先收到其中任一种。"""
    snapshot = None
    def observe(kind, seq, data):
        nonlocal snapshot
        if kind == WHEEL_FAULT:
            snapshot = wheel_fault(data)

    end = time.monotonic() + seconds
    while time.monotonic() < end:
        client.poll(observe)
        st = client.latest
        if snapshot and st and st["boot_id"] == snapshot["boot"] and st["faults"] & 4:
            return snapshot
    if client.latest is None:
        raise TimeoutError("没有有效 STATUS")
    raise TimeoutError("未收到同启动号的 CAN 故障和首错快照，请核对固件与供电")


def encode(kind, payload, seq=0):
    body = struct.pack('<BBH', kind, len(payload), seq) + payload
    return b'\xaa\x55' + body + struct.pack('<H', binascii.crc_hqx(body, 0xffff))


class Decoder:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data):
        self.buf.extend(data)
        frames = []
        while True:
            pos = self.buf.find(b'\xaa\x55')
            if pos < 0:
                self.buf[:] = self.buf[-1:] if self.buf[-1:] == b'\xaa' else b''
                break
            del self.buf[:pos]
            if len(self.buf) < 4:
                break
            n = self.buf[3] + 8
            if n > 72:
                del self.buf[0]
                continue
            if len(self.buf) < n:
                break
            if binascii.crc_hqx(self.buf[2:n-2], 0xffff) != struct.unpack_from('<H', self.buf, n-2)[0]:
                del self.buf[0]
                continue
            frames.append((self.buf[2], struct.unpack_from('<H', self.buf, 4)[0], bytes(self.buf[6:n-2])))
            del self.buf[:n]
        return frames


def status(data):
    if len(data) != 40 or data[0] != 2 or data[19] != 0:
        raise RuntimeError('Unsupported firmware STATUS layout')
    return dict(version=data[0], state=data[1], faults=struct.unpack_from('<H', data, 2)[0],
                token=struct.unpack_from('<I', data, 4)[0], boot_id=struct.unpack_from('<I', data, 8)[0],
                age_us=struct.unpack_from('<I', data, 12)[0], last_seq=struct.unpack_from('<H', data, 16)[0],
                capabilities=data[18], rejected=struct.unpack_from('<I', data, 20)[0],
                rx_errors=struct.unpack_from('<I', data, 24)[0], stop_epoch=struct.unpack_from('<I', data, 28)[0],
                wheel=struct.unpack_from('<4h', data, 32))


class Peer:
    def __init__(self, executable):
        import pty
        import tty
        self.fd, slave = pty.openpty()
        tty.setraw(slave)
        self.proc = subprocess.Popen([executable], stdin=slave, stdout=slave)
        os.close(slave)

    def write(self, data):
        while data:
            n = os.write(self.fd, data)
            data = data[n:]

    def read(self):
        if select.select([self.fd], [], [], .005)[0]:
            return os.read(self.fd, 4096)
        return b''

    def close(self):
        os.close(self.fd)
        self.proc.terminate()
        result = self.proc.wait(timeout=3)
        if result not in (0, -15):
            raise RuntimeError(f'Firmware peer failed with exit code {result}')


class SerialPort:
    def __init__(self, port):
        try:
            import serial
        except ImportError as exc:
            raise SystemExit('Real port requires pyserial: python -m pip install pyserial==3.5') from exc
        self.port = serial.Serial(port, 921600, timeout=.005, write_timeout=.1)

    def read(self):
        return self.port.read(max(1, self.port.in_waiting))

    def write(self, data):
        if self.port.write(data) != len(data):
            raise RuntimeError('Short serial write')

    def close(self):
        self.port.close()


class Client:
    def __init__(self, transport):
        self.transport = transport
        self.decoder = Decoder()
        self.seq = 0
        self.latest = None

    def send(self, kind, data):
        seq = self.seq
        self.seq = (seq + 1) & 0xffff
        frame = encode(kind, data, seq)
        self.transport.write(frame)
        return frame, seq

    def control(self, op, token=0):
        return self.send(CONTROL, struct.pack('<BBHI', op, 2, 0, token))

    def zero(self, token):
        return self.send(SESSION_CMD, struct.pack('<IBB4h3H', token, 1, 0, 0, 0, 0, 0, 0, 0, 0))

    def poll(self, on_frame=None):
        out = []
        for kind, seq, data in self.decoder.feed(self.transport.read()):
            if on_frame is not None:
                on_frame(kind, seq, data)
            if kind == STATUS:
                self.latest = status(data)
                out.append(self.latest)
        return out

    def expect(self, predicate, timeout=1.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for s in self.poll():
                if predicate(s):
                    return s
        raise AssertionError(f'Expected firmware state did not arrive: {self.latest}')


def bench_test(c):
    initial = c.expect(lambda s: True)
    if initial['capabilities'] & 5 != 1:
        raise RuntimeError('Bench test requires CAP_BENCH and no CAP_MOTION')
    c.transport.write(b'\xaa\x55\x10\x40\x00\x00')  # truncated legal-size frame
    time.sleep(.02)  # endpoint must expire partial frames after 5ms idle
    c.control(3)
    s = c.expect(lambda s: s['state'] in (0, 3))
    if s['state'] == 3:
        c.control(4)
        c.expect(lambda s: s['state'] == 0)
    c.control(1)
    s = c.expect(lambda s: s['state'] == 1 and s['token'] != 0)
    token = s['token']
    _, seq = c.zero(token)
    c.expect(lambda s: s['state'] == 1 and s['last_seq'] == seq)
    c.control(2, token)
    c.expect(lambda s: s['state'] == 2)
    start, next_send = time.monotonic(), time.monotonic()
    while time.monotonic() - start < .3:
        if time.monotonic() >= next_send:
            duplicate, seq = c.zero(token)
            next_send += .01
        c.poll()
    c.expect(lambda s: s['state'] == 2 and s['last_seq'] == seq)
    # CRC failure, valid-CRC wrong length, legacy run, old token, duplicate and garbage
    # must all fail to refresh the 200ms deadline.
    bad_crc = bytearray(duplicate)
    bad_crc[-1] ^= 1
    c.transport.write(b'noise\xaa\x55\x10\xff' + bytes(bad_crc))
    c.send(SESSION_CMD, b'\0' * 19)
    c.send(0x01, b'\x01' + b'\0' * 15)
    c.zero(token ^ 1)
    end = time.monotonic() + .35
    fault = None
    while time.monotonic() < end:
        c.transport.write(duplicate)
        for s in c.poll():
            if s['state'] == 3:
                fault = s
        time.sleep(.005)
    if not fault or not (fault['faults'] & 1) or any(fault['wheel']):
        raise AssertionError(f'Watchdog/replay failure: {c.latest}')
    c.control(1)
    c.expect(lambda s: s['state'] == 3)  # no automatic restart
    c.control(4)
    c.expect(lambda s: s['state'] == 0)
    c.control(1)
    s = c.expect(lambda s: s['state'] == 1 and s['token'] != token)
    new_token = s['token']
    rejected = s['rejected']
    c.zero(token)
    s = c.expect(lambda s: s['state'] == 1 and s['token'] == new_token and s['rejected'] > rejected)
    if any(s['wheel']):
        raise AssertionError('Stale session accepted')
    c.control(2, new_token)  # rejected: this session has no fresh zero command
    c.expect(lambda s: s['state'] == 1 and s['rejected'] > rejected + 1)
    c.control(3)
    s = c.expect(lambda s: s['state'] == 0)
    print(json.dumps(dict(result='PASS', transport='binary stream', layer='portable core / zero-output bench',
                          checks=['handshake', '100Hz zero commands', 'bad CRC/length', 'legacy run rejection',
                                  'duplicate/old-session rejection', '200ms latched timeout', 'explicit recovery'],
                          final=s), ensure_ascii=False))


def match_inputs(c, seconds, chassis=False):
    """PC acts as Pi for the input-only match profile. Never send ARM or SESSION_CMD."""
    c.expect(lambda _: True)
    initial = c.latest
    if (initial['capabilities'] & 13 != (5 if chassis else 1) or initial['state'] not in (0, 3) or
            initial['token'] or any(initial['wheel'])):
        raise RuntimeError('Expected idle firmware matching the selected input profile')
    boot_id = initial['boot_id']
    counts = {'status': 0, 'encoder': 0, 'imu': 0}
    first, last = {}, {}
    gaps = {'encoder': 0, 'imu': 0}
    imu_valid = False
    faults = set()

    def observe(kind, _seq, payload):
        nonlocal imu_valid
        if kind == STATUS:
            s = status(payload)
            if s['boot_id'] != boot_id:
                raise RuntimeError('407 restarted during the test')
            if s['state'] == 2 or any(s['wheel']):
                raise RuntimeError('Unexpected active actuator session')
            faults.add(s['faults'])
            imu_valid |= bool(s['capabilities'] & 2)
            counts['status'] += 1
        elif kind in (ENCODER, IMU):
            if kind == ENCODER:
                name = 'encoder'
                ts, tot1, tot2, z1, z2, seq, reserved = struct.unpack('<IiiIIHH', payload)
                if reserved:
                    raise RuntimeError('Incorrect ENCODER reserved field')
                sample = dict(ts_us=ts, tot=(tot1, tot2), z=(z1, z2), seq=seq)
            else:
                name = 'imu'
                ts, ax, ay, az, gx, gy, gz, temp, seq = struct.unpack('<I7hH', payload)
                sample = dict(ts_us=ts, accel=(ax, ay, az), gyro=(gx, gy, gz),
                              temperature_raw=temp, seq=seq)
            if name in last:
                advance = (seq - last[name]['seq']) & 0xffff
                if 1 < advance < 0x8000:
                    gaps[name] += advance - 1
            first.setdefault(name, sample)
            last[name] = sample
            counts[name] += 1

    def capture(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            c.poll(observe)

    # If an existing platform fault prevents READY, still test display and inputs.
    ready = False
    if initial['faults'] == 0 and initial['state'] == 0:
        c.control(1)
        capture(.2)
        ready = c.latest['state'] == 1 and not c.latest['faults'] and bool(c.latest['token'])
        if c.latest['state'] == 1:
            c.control(3)
            capture(.2)
        ready = ready and c.latest['state'] == 0 and c.latest['token'] == 0
    task = b'156+123+516+231'
    for picked, placed in ((0, 0), (8, 5)):
        c.send(DISPLAY, struct.pack('<16sHH', task, picked, placed))
        print(f'DISPLAY task={task.decode()} picked={picked} placed={placed}', flush=True)
        capture(seconds)
    result = (ready and not any(faults) and counts['encoder'] >= 2 and
              counts['imu'] >= 2 and imu_valid)
    print(json.dumps(dict(result='PASS' if result else 'INCOMPLETE',
                          hello_and_disarm=ready, imu_valid=imu_valid, counts=counts,
                          faults=sorted(faults), first=first, last=last, sample_gaps=gaps,
                          display='sent; check physical screen', final=c.latest),
                     ensure_ascii=False), flush=True)
    return result


def encoders(c, seconds, window=0.5):
    """Read-only ENCODER 0x14 monitor: never transmits, prints per-window deltas.

    用于装轮后的手转验证：tot/z 应随转动变化，enc_seq 无缺口，ts_us 单调递增。
    """
    state = {'n': 0, 'gaps': 0, 'ts0': None, 'ts_wrap': 0, 'last': None,
             'win_n': 0, 'win_dtot': [0, 0], 'win_dz': [0, 0], 'moved': False}

    def observe(kind, _seq, payload):
        if kind != ENCODER or len(payload) != 24:
            return
        ts, tot1, tot2, z1, z2, seq, reserved = struct.unpack('<IiiIIHH', payload)
        if reserved:
            raise RuntimeError('ENCODER reserved field must be 0')
        if state['ts0'] is None:
            state['ts0'] = ts
        elif ts < state['last'][0]:  # u32 ts_us 约 71.6 分钟回绕
            state['ts_wrap'] += 1
        if state['last'] is not None:
            advance = (seq - state['last'][5]) & 0xffff
            if 1 < advance < 0x8000:
                state['gaps'] += advance - 1
        state['n'] += 1
        state['win_n'] += 1
        cur = (ts, tot1, tot2, z1, z2, seq)
        if state['last'] is not None:
            state['win_dtot'][0] += tot1 - state['last'][1]
            state['win_dtot'][1] += tot2 - state['last'][2]
            state['win_dz'][0] += z1 - state['last'][3]
            state['win_dz'][1] += z2 - state['last'][4]
            if any(state['win_dtot']) or any(state['win_dz']):
                state['moved'] = True
        state['last'] = cur

    end = time.monotonic() + seconds
    next_print = time.monotonic()
    while time.monotonic() < end:
        c.poll(observe)
        now = time.monotonic()
        if now >= next_print:
            next_print += window
            last = state['last']
            if last is None:
                print(f'[{time.strftime("%H:%M:%S")}] 尚未收到 ENCODER 帧', flush=True)
                continue
            moving = any(state['win_dtot']) or any(state['win_dz'])
            mark = '  <-- 在转' if moving else ''
            print(f"tot1={last[1]:>8d} (Δ{state['win_dtot'][0]:>6d})  "
                  f"tot2={last[2]:>8d} (Δ{state['win_dtot'][1]:>6d})  "
                  f"z1={last[3]} (Δ{state['win_dz'][0]})  z2={last[4]} (Δ{state['win_dz'][1]})  "
                  f"seq={last[5]} 帧/窗={state['win_n']}{mark}", flush=True)
            state['win_n'] = 0
            state['win_dtot'] = [0, 0]
            state['win_dz'] = [0, 0]
    last = state['last']
    if last is None:
        print(json.dumps(dict(result='NO_DATA', hint='检查 COM 口与固件'), ensure_ascii=False))
        return False
    span_s = (last[0] - state['ts0']) / 1e6 if state['ts0'] is not None else 0
    result = dict(result='OK', frames=state['n'], seq_gaps=state['gaps'],
                  ts_wraps=state['ts_wrap'], span_s=round(span_s, 3),
                  final=dict(ts_us=last[0], tot=(last[1], last[2]),
                             z=(last[3], last[4]), seq=last[5]),
                  moved=state['moved'])
    print(json.dumps(result, ensure_ascii=False))
    return not state['gaps']


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument('--port', help='real serial port, e.g. COM3')
    group.add_argument('--peer', help='Linux bench_peer executable (software test)')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--bench-test', action='store_true', help='logical arm with zero commands, CAP_BENCH firmware only')
    mode.add_argument('--match-inputs', action='store_true', help='test HELLO/DISARM, encoders, IMU and display, without ARM')
    mode.add_argument('--chassis-inputs', action='store_true', help='same test on the four-wheel build, without ARM')
    mode.add_argument('--encoders', action='store_true', help='read-only ENCODER 0x14 monitor, never transmits')
    mode.add_argument('--wheel-fault', action='store_true', help='只读首个底盘 CAN 异常，不发送任何帧')
    ap.add_argument('--seconds', type=float, default=5.0, help='monitor duration or display hold per page')
    args = ap.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        ap.error('--seconds must be positive and finite')
    if (args.match_inputs or args.chassis_inputs) and not args.port:
        ap.error('--match-inputs requires a real port')
    transport = Peer(args.peer) if args.peer else SerialPort(args.port)
    try:
        c = Client(transport)
        if args.bench_test:
            bench_test(c)
        elif args.wheel_fault:
            print(json.dumps(monitor_wheel_fault(c, args.seconds), ensure_ascii=False))
        elif args.match_inputs or args.chassis_inputs:
            if not match_inputs(c, args.seconds, args.chassis_inputs):
                raise SystemExit(1)
        elif args.encoders:
            if not encoders(c, args.seconds):
                raise SystemExit(1)
        else:
            end = time.monotonic() + args.seconds
            while time.monotonic() < end:
                for s in c.poll():
                    print(json.dumps(s))
            if c.latest is None:
                raise TimeoutError('No valid STATUS received; verify target, port and 921600 baud')
    finally:
        transport.close()


if __name__ == '__main__':
    main()
