#!/usr/bin/env python3
"""F407 binary-link monitor / zero-output bench acceptance. Python stdlib +
optional pyserial for real ports. --peer runs the actual portable C core on a PTY.

默认只监听与零速验收，绝不发送非零轮速。唯一的例外是 --single-axis：它只在固件
自报 CAP_MOTION 时才会运行，退出（含异常/Ctrl-C）时无条件归零并撤销使能。
"""
import argparse
import binascii
import json
import os
import select
import struct
import subprocess
import time

CONTROL, STATUS, SESSION_CMD = 0x10, 0x11, 0x12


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

    def poll(self):
        out = []
        for kind, _, data in self.decoder.feed(self.transport.read()):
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


def single_axis(c, steps_s, seconds):
    """单轴运动验收（唯一会发非零目标的路径）。

    固件必须自报 CAP_MOTION，否则直接拒绝——那说明镜像没有单轴通路，
    发非零目标只会被当成"接受但不执行"，看起来成功其实电机不动。
    无论正常结束、异常还是 Ctrl-C，退出前都归零并撤销使能。
    """
    initial = c.expect(lambda s: True)
    if not initial['capabilities'] & 4:
        raise RuntimeError('固件未上报 CAP_MOTION：这是无执行器输出的台架镜像，拒绝发非零目标')
    if initial['state'] == 3:
        c.control(4)
        c.expect(lambda s: s['state'] == 0)
    c.control(1)
    s = c.expect(lambda s: s['state'] == 1 and s['token'] != 0)
    token = s['token']
    _, seq = c.zero(token)
    c.expect(lambda s: s['state'] == 1 and s['last_seq'] == seq)
    c.control(2, token)
    c.expect(lambda s: s['state'] == 2)
    try:
        end, next_send = time.monotonic() + seconds, time.monotonic()
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                c.send(SESSION_CMD, struct.pack('<IBB4h3H', token, 1, 0, steps_s, 0, 0, 0, 0, 0, 0))
                next_send += .01
            c.poll()
    finally:
        c.zero(token)
        time.sleep(.05)
        c.poll()
        c.control(3)
        s = c.expect(lambda s: s['state'] == 0)
    print(json.dumps(dict(result='PASS', layer='single-axis motion (hardware, unverified tool)',
                          steps_s=steps_s, seconds=seconds, final=s), ensure_ascii=False))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    group = ap.add_mutually_exclusive_group(required=True)
    group.add_argument('--port', help='real serial port, e.g. COM3')
    group.add_argument('--peer', help='Linux bench_peer executable (software test)')
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--bench-test', action='store_true',
                      help='logical arm with zero commands, CAP_BENCH firmware only')
    mode.add_argument('--single-axis', type=int, metavar='STEPS_S',
                      help='drive axis 1 only (CAP_MOTION firmware); zeroes and disarms on exit')
    ap.add_argument('--seconds', type=float, default=5.0)
    args = ap.parse_args()
    if args.single_axis is not None and not 0 < abs(args.single_axis) <= 4000:
        raise SystemExit('--single-axis 必须在 ±4000 等效步/s 的软件包络内且非零')
    transport = Peer(args.peer) if args.peer else SerialPort(args.port)
    try:
        c = Client(transport)
        if args.bench_test:
            bench_test(c)
        elif args.single_axis is not None:
            single_axis(c, args.single_axis, args.seconds)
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
