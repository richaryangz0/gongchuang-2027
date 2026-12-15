"""核对 407 生成的比赛 CAN 帧，并实机读取六个驱动器的反馈。"""
import argparse
import re
import struct
import sys
import time

from f407_can6 import addresses, query


READS = {
    0x29: ("转速 RPM", 8),
    0x2a: ("位置 count", 10),
    0x2d: ("堵转标志", 7),
    0x2f: ("使能状态", 7),
    0x30: ("到位标志", 7),
    0x96: ("回零状态", 7),
}
FRAME = re.compile(r"CAN6 PREVIEW ([ES]) ([0-9A-F]{8}) ([0-9A-F]+)")
REPLY = re.compile(r"CAN6 ([ES]) ([0-9A-F]{2}) "
                   r"(?:(OK|REJECT) ([ES]) ([0-9A-F]{8}) (-?[0-9]+) ([0-9A-F]+)"
                   r"|(NO_REPLY|TX_ERROR|BUS_OFF|INIT_ERROR))")


def expected_preview(address, mode):
    """按两版厂家手册独立构造固定样例。只用于核对 407 编码。"""
    if mode == "E":
        payloads = [b"\x62\x01", b"\xf1\x00\x64" + struct.pack(">f", 60.)]
        can_id = 0x1000 | address
    else:
        payloads = [
            b"\x62\x01",
            b"\xf1\x00\x64" + struct.pack(">f", 60.),
            b"\x62\x00",
            b"\xf2\x00\x64" + struct.pack(">HI", 60, 51200),
            b"\x91\x02\x00" + struct.pack(">IH", 10, 0),
            b"\x92\x02",
            b"\x93",
        ]
        can_id = address
    payloads.extend((b"\xfa\x00", b"\xfa\x01", b"\xfc"))
    result = []
    for payload in payloads:
        data = bytes((0xc5, address)) + payload
        packet = data + bytes((sum(data) % 256, 0x5c))
        result.append((mode, can_id, packet))
    return result


def check_preview(port, address, mode):
    seen = []

    def accept(line):
        if line == "CAN6 PREVIEW END":
            return True
        m = FRAME.fullmatch(line)
        if m:
            seen.append((m[1], int(m[2], 16), bytes.fromhex(m[3])))
        return None

    if not query(port, f"P {mode} {address:02X}", accept):
        raise ValueError(f"地址 {address} 的帧核对超时")
    if seen != expected_preview(address, mode):
        raise ValueError(f"地址 {address} 的 407 编码样例不匹配")
    print(f"地址 {address} {mode} 帧预览 {len(seen)}/{len(seen)} 字节级匹配")
    return len(seen)


def read_reply(line, address, mode, function):
    m = REPLY.fullmatch(line)
    if not m or m[1] != mode or int(m[2], 16) != address:
        return None
    if m[8]:
        return m[8], None, None, None
    raw = bytes.fromhex(m[7])
    size = READS[function][1]
    if (len(raw) != size or raw[:3] != bytes((0xc5, address, function))
            or raw[-1] != 0x5c or raw[-2] != sum(raw[:-2]) % 256
            or (m[3] == "OK") != (raw[3] == 1)):
        raise ValueError(f"地址 {address} 功能码 0x{function:02X} 回包不匹配")
    value = None
    if m[3] == "OK":
        value = int.from_bytes(raw[4:-2], "big", signed=(size != 7))
        if value != int(m[6]):
            raise ValueError(f"地址 {address} 功能码 0x{function:02X} 数值不匹配")
    return m[3], m[4], int(m[5], 16), value


def check(port, nodes):
    port.reset_input_buffer()
    if not query(port, "CAN6+", lambda line: True if line == "CAN6 FRAME READY" else None):
        raise ValueError("未识别比赛帧核验版固件，请检查 CAN6 工程是否已下载")
    previews = passed = total = 0
    for addr in nodes:
        mode = "E" if addr <= 4 else "S"
        time.sleep(.015)  # 前一节点的末笔查询也受固件的 2 ms 停顿约束
        previews += check_preview(port, addr, mode)
        funcs = tuple(fn for fn in READS if fn != 0x96 or mode == "S")
        for fn in funcs:
            time.sleep(.015)
            result = query(port, f"Q {mode} {addr:02X} {fn:02X}",
                           lambda line: read_reply(line, addr, mode, fn))
            if result is None:
                raise ValueError(f"地址 {addr} 功能码 0x{fn:02X} USB 应答超时")
            status, rx_mode, rx_id, value = result
            if status in ("BUS_OFF", "INIT_ERROR"):
                raise ValueError(f"CAN {status}，测试已停止")
            print(f"地址 {addr} 0x{fn:02X} {READS[fn][0]} {status}" +
                  (f" RX={rx_mode}:0x{rx_id:X} 值={value}" if rx_id is not None else ""))
            total += 1
            passed += status == "OK"
    print(f"407 编码样例 {previews}/{previews} 通过，现场只读回包 {passed}/{total} 通过")
    return 0 if passed == total else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True)
    ap.add_argument("--nodes", type=addresses, default=[1, 2, 3, 4, 5, 6])
    args = ap.parse_args()
    if any(a > 6 for a in args.nodes):
        ap.error("比赛节点地址是 1..6")
    try:
        from serial import Serial
        with Serial(args.port, 115200, timeout=.05, write_timeout=.5) as port:
            return check(port, args.nodes)
    except (ImportError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
