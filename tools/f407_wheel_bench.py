"""地址 1 单轮空载、20 RPM、600 ms 诊断。默认只验证固件握手。"""
import argparse
import sys

from f407_can6 import query

PHASES = {1: "启动前转速", 2: "首次失能", 3: "速度模式", 4: "使能", 5: "速度应答",
          6: "转速回读", 7: "停止失能", 8: "备用刹车", 9: "再次失能", 10: "停止后转速"}


def bench(port, run=False):
    port.reset_input_buffer()
    if not query(port, "WHEEL?", lambda line: True if line == "WHEEL READY 1 20 600" else None):
        raise ValueError("没有识别到地址 1 单轮诊断固件，或者本次上电的动作额度已用完")
    print("诊断固件就绪。地址 1、20 RPM、最长 600 ms", flush=True)
    if not run:
        return 0
    if not query(port, "WHEEL ARM", lambda line: True if line == "WHEEL ARMED" else None):
        raise ValueError("单轮动作未被接受")

    def accept(line):
        parts = line.split()
        if parts[:2] == ["WHEEL", "STEP"] and len(parts) == 5:
            phase, ok, rpm = map(int, parts[2:])
            name = PHASES.get(phase, str(phase))
            print(f"{name} {'收到应答' if ok else '失败'}" +
                  (f"，{rpm} RPM" if phase in (1, 6, 10) and ok else ""), flush=True)
        if parts[:2] == ["WHEEL", "RESULT"] and len(parts) == 3:
            return parts[2]
        return None

    try:
        result = query(port, "WHEEL GO", accept, timeout=2.)
    except KeyboardInterrupt:
        port.write(b"X\n")
        raise
    except (OSError, ValueError) as exc:
        try:
            port.write(b"X\n")
        except OSError:
            pass
        raise ValueError(f"动作后回读异常，请现场切断电机电源。{exc}") from exc
    if result == "PASS":
        print("单轮速度与停车回读通过")
        return 0
    if result == "STOPPED_NO_PASS":
        print("驱动器已报停，速度验证未通过")
        return 1
    port.write(b"X\n")
    raise ValueError("没有确认停止回执，立即切断电机电源")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True)
    ap.add_argument("--run", action="store_true", help="触发一次台架运动，确认空载且能切断电机电源")
    args = ap.parse_args()
    try:
        from serial import Serial
        with Serial(args.port, 115200, timeout=.02, write_timeout=.2) as port:
            return bench(port, args.run)
    except KeyboardInterrupt:
        print("已尝试发送停止。请现场切断电机供电", file=sys.stderr)
        return 130
    except (ImportError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
