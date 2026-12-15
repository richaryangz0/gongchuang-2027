"""六电机 CAN 空载组转速诊断。默认只查询固件。"""
import argparse
import sys

from f407_can6 import query

PHASES = ("", "起始回读", "预先失能", "速度模式", "使能", "下发转速", "转速回读",
          "停车失能", "备用刹车", "重试失能", "停车回读")


def targets(text):
    try:
        rpm = [int(field) for field in text.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("输入逗号分隔的整数 RPM") from exc
    if len(rpm) not in (4, 6) or not any(rpm) or any(
            value and not 10 <= abs(value) <= 20 for value in rpm):
        raise argparse.ArgumentTypeError("填 4 或 6 个目标，非零目标限制为 ±10 至 ±20 RPM")
    return rpm + [0] * (6 - len(rpm))


def bench(port, rpm=None):
    port.reset_input_buffer()
    if not query(port, "SPEED?", lambda line: line == "CAN6 SPEED READY 6 20 600" or None):
        raise ValueError("六电机点动固件未就绪，请检查 USB 端口、500 kbit/s 设置和 407 是否已复位")
    print("六电机点动工程就绪", flush=True)
    if rpm is None:
        return 0

    staged = "V " + " ".join(f"{value:+03d}" for value in rpm)
    if not query(port, staged, lambda line: line == "CAN6 SPEED ARMED" or None):
        raise ValueError("目标未获 407 接受")

    def report(line):
        parts = line.split()
        if parts[:3] == ["CAN6", "SPEED", "RESULT"] and len(parts) == 8:
            return tuple(int(item, 16) for item in parts[3:])
        if parts[:2] == ["CAN6", "SPEED"] and len(parts) == 6:
            tag, address, phase, value = parts[2:]
            if tag == "RPM":
                print(f"地址 {address} 实测 {value} RPM", flush=True)
            if tag == "FAULT":
                print(f"地址 {address} {PHASES[int(phase)]}异常，转速字段 {value}", flush=True)
        if line == "CAN6 SPEED REJECT":
            raise ValueError("启动请求被 407 拒绝")
        return None

    try:
        result = query(port, "GO6", report, timeout=5.0)
    except (KeyboardInterrupt, OSError, ValueError):
        try:
            port.write(b"X\n")
        except OSError:
            pass
        raise
    if result is None:
        port.write(b"X\n")
        raise ValueError("未收到运动结果，无法确认停车，请切断电机供电")
    selected, observed, stopped, disabled, failed = result
    expected = sum(1 << i for i, value in enumerate(rpm) if value)
    if selected != expected:
        raise ValueError("回包目标与下发地址不符，请切断电机供电")
    for i, value in enumerate(rpm):
        if value:
            bit = 1 << i
            print(f"地址 {i + 1} 目标 {value:+d} RPM，"
                  f"速度{'通过' if observed & bit else '未通过'}，"
                  f"停车{'确认' if stopped & disabled & bit else '未确认'}")
    if stopped & disabled != selected:
        raise ValueError("部分电机未确认失能和零速，请切断电机供电")
    return int(bool(failed or observed != selected))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--rpm", type=targets, help="按地址填 4 或 6 个目标值，有负数时用 --rpm=...")
    args = parser.parse_args()
    try:
        from serial import Serial
        with Serial(args.port, 115200, timeout=.02, write_timeout=.2) as port:
            return bench(port, args.rpm)
    except KeyboardInterrupt:
        print("已尝试取消。如有电机仍在运动，请切断电机供电", file=sys.stderr)
        return 130
    except (ImportError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
