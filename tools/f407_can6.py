"""USB CDC 上的六电机只读探测。需要 BOARD_USB_TEST=6 和 pyserial。"""
import argparse
import re
import sys
import time


REPLY = re.compile(r"CAN6 ([ES]) ([0-9A-F]{2}) "
                   r"(?:(OK|REJECT) ([ES]) ([0-9A-F]{8}) (-?[0-9]+) ([0-9A-F]{16})"
                   r"|(NO_REPLY|TX_ERROR|BUS_OFF|INIT_ERROR))")
ERROR_DETAIL = re.compile(r"CAN6 ERR ([0-9A-F]{8}) ([0-9A-F]{8})")
LEC = ("无错误码", "填充错误", "格式错误", "ACK 错误", "隐性位错误",
       "显性位错误", "CRC 错误", "软件写入")


def parse_result(line, addr, mode):
    match = REPLY.fullmatch(line)
    if not match or match[1] != mode or int(match[2], 16) != addr:
        return None
    if match[8]:
        return match[8], None, None, None, None
    status, rx_mode, can_id, rpm, raw = match.group(3, 4, 5, 6, 7)
    frame = bytes.fromhex(raw)
    rx_id = int(can_id, 16)
    rpm = int(rpm)
    if (rx_id > (0x1fffffff if rx_mode == "E" else 0x7ff)
            or frame[:3] != bytes((0xc5, addr, 0x29))
            or frame[-1] != 0x5c or frame[-2] != sum(frame[:6]) % 256
            or (frame[3] == 1) != (status == "OK")
            or (status == "OK" and rpm != int.from_bytes(frame[4:6], "big", signed=True))):
        raise ValueError(f"回包校验失败 {line}")
    return status, rx_mode, rx_id, rpm if status == "OK" else None, raw


def query(port, command, accept, timeout=.6):
    port.write((command + "\n").encode("ascii"))
    deadline = time.monotonic() + timeout
    pending = bytearray()
    while time.monotonic() < deadline:
        # read_until 在串口超时时可能只返回半行，继续拼接。
        pending.extend(port.read_until(b"\n", size=128))
        if pending.endswith(b"\n"):
            line = pending.decode("ascii", errors="replace").strip()
            pending.clear()
            detail = ERROR_DETAIL.fullmatch(line)
            if detail:
                esr, tsr = (int(v, 16) for v in detail.groups())
                print(f"  CAN ESR=0x{esr:08X} TSR=0x{tsr:08X} "
                      f"LEC={LEC[(esr >> 4) & 7]} TEC={(esr >> 16) & 255} REC={(esr >> 24) & 255}")
            value = accept(line)
            if value is not None:
                return value
        elif len(pending) > 128:
            pending.clear()
    return None


def addresses(text):
    try:
        values = [int(item) for item in text.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("地址用十进制逗号分隔") from exc
    if not 1 <= len(values) <= 6 or len(set(values)) != len(values) or any(
            not 1 <= a <= 127 for a in values):
        raise argparse.ArgumentTypeError("最多六个互异的单播地址，范围 1..127")
    return values


def standard_addresses(text):
    return addresses(text) if text else []


def probe_nodes(port, nodes, standard, rounds, fallback):
    port.reset_input_buffer()
    ready = None
    for _ in range(3):
        ready = query(port, "CAN6?", lambda line: line if line in (
            "CAN6 READY 1 500", "CAN6 INIT_ERROR") else None)
        if ready:
            break
    if ready != "CAN6 READY 1 500":
        raise ValueError(ready or "未识别 CAN6 固件，请核对 USB CDC 端口和诊断固件")
    print("USB CDC 已握手，CAN1 500 kbit/s")
    success = dict.fromkeys(nodes, 0)
    modes = {a: "S" if a in standard else "E" for a in nodes}
    for index in range(1, rounds+1):
        for addr in nodes:
            mode = modes[addr]
            result = query(port, f"R {mode} {addr:02X}",
                           lambda line: parse_result(line, addr, mode))
            if result is None:
                raise ValueError(f"USB 应答超时，地址 {addr}，已停止本轮")
            if result[0] == "NO_REPLY" and fallback and addr <= 15:
                alt = "S" if mode == "E" else "E"
                time.sleep(.015)
                other = query(port, f"R {alt} {addr:02X}",
                              lambda line: parse_result(line, addr, alt))
                if other is None:
                    raise ValueError(f"USB 应答超时，地址 {addr}，已停止本轮")
                print(f"[{index}/{rounds}] 地址 {addr:3d} TX={mode} NO_REPLY，改用 {alt}")
                mode, result = alt, other
            status, rx_mode, rx_id, rpm, raw = result
            print(f"[{index}/{rounds}] 地址 {addr:3d} TX={mode} {status}" + (
                f"  RX={rx_mode}:0x{rx_id:X}  RPM={rpm if rpm is not None else '-'}  {raw}"
                if raw else ""))
            if status in ("BUS_OFF", "INIT_ERROR"):
                raise ValueError(f"CAN {status}，测试已停止")
            if status == "OK":
                success[addr] += 1
                modes[addr] = mode
            time.sleep(.015)
    for addr, count in success.items():
        print(f"地址 {addr:3d}  收到有效 RPM 回包 {count}/{rounds}")
    passed = sum(count == rounds for count in success.values())
    print(f"通过 {passed}/{len(nodes)} 个节点")
    return 0 if passed == len(nodes) else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="407 USB CDC 端口，如 COM4")
    parser.add_argument("--nodes", type=addresses, default=[1, 2, 3, 4, 5, 6])
    parser.add_argument("--standard", type=standard_addresses, default=[5, 6],
                        help="使用标准帧的地址，其余走扩展帧。全扩展用 --standard=")
    parser.add_argument("--rounds", type=int, default=3)
    parser.add_argument("--try-other-format", action="store_true",
                        help="CAN TX 成功但未收回复时，用另一种帧格式再查一次")
    args = parser.parse_args()
    if not 1 <= args.rounds <= 30:
        parser.error("--rounds 范围 1..30")
    if any(a > 15 and a not in args.standard for a in args.nodes):
        parser.error("大于 15 的地址须列入 --standard")
    try:
        from serial import Serial
        with Serial(args.port, 115200, timeout=.05, write_timeout=.5) as port:
            return probe_nodes(port, args.nodes, set(args.standard), args.rounds, args.try_other_format)
    except (ImportError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
