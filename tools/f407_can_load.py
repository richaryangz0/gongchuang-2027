"""通过 USB 启动 407 定时的 CAN 只读压力测试，记录成功率和往返时间。"""
import argparse
from dataclasses import dataclass
import sys

from f407_can6 import query


DEFAULT_RATES = (25, 50, 100, 150, 200, 250, 300, 350, 400, 450, 500)
STATES = {"DONE", "CANCELLED", "BUS_OFF", "NO_REPLY", "TX_ERROR", "REJECT", "INIT_ERROR"}


@dataclass(frozen=True)
class Stage:
    workload: str
    target: int
    duration_us: int
    sent: int
    sum_us: int
    max_us: int
    replies: tuple
    status: str

    @property
    def ok(self):
        return sum(self.replies)

    @property
    def rate(self):
        return self.ok * 1000000 / self.duration_us

    @property
    def passed(self):
        return (self.status == "DONE" and self.sent == self.ok
                and all(self.replies) and self.rate >= .95 * self.target)


def parse_stage(line, workload, target, seconds):
    parts = line.split()
    if parts[:2] != ["CAN6", "LOAD"]:
        return None
    if len(parts) != 15 or parts[2] != workload or parts[-1] not in STATES:
        raise ValueError(f"压力测试应答不完整或模式异常 {line!r}")
    numbers = list(map(int, parts[3:-1]))
    stage = Stage(workload, *numbers[:5], tuple(numbers[5:]), parts[-1])
    if (stage.target != target or any(v < 0 for v in numbers) or
            not 0 < stage.duration_us <= seconds * 1000000 + 50000 or
            stage.ok > stage.sent or stage.sent - stage.ok > 1 or
            stage.sum_us < stage.max_us or stage.max_us > 30000 or
            (stage.status == "DONE" and stage.duration_us < seconds * 1000000) or
            max(stage.replies) - min(stage.replies) > 1):
        raise ValueError(f"压力测试应答数据异常 {line!r}")
    return stage


def sweep(port, rates, duration, workload, bitrate):
    port.reset_input_buffer()
    if not query(port, "LOAD?", lambda line: True if line == "CAN6 LOAD READY" else None):
        raise ValueError("未发现压力测试版 CAN6 固件")
    if not query(port, f"B {bitrate:04}", lambda line: True if line == "CAN6 BITRATE OK" else None):
        raise ValueError(f"407 CAN1 无法设置为 {bitrate} kbit/s")
    fastest = None
    print(f"{bitrate} kbit/s 线速，固件每档定时轮询六台")
    for target in rates:
        try:
            stage = query(port, f"L {workload} {target:03} {duration:02}",
                          lambda line: parse_stage(line, workload, target, duration),
                          timeout=duration + 1.)
        except KeyboardInterrupt:
            port.write(b"X\n")
            raise
        if stage is None:
            port.write(b"X\n")
            raise ValueError(f"{target} 次/秒这档没有收到 USB 结果，已要求停止轮询")
        average = stage.sum_us / stage.ok / 1000 if stage.ok else 0.
        counts = "/".join(map(str, stage.replies))
        result = "通过" if stage.passed else ("达到轮询上限" if stage.status == "DONE" else stage.status)
        print(f"{target} 次/秒目标，实际 {stage.rate:.1f} 次/秒 | 回包 {stage.ok}/{stage.sent} | "
              f"各节点 {counts} | 往返均值/最大 {average:.3f}/{stage.max_us/1000:.3f} ms | {result}")
        if not stage.passed:
            break
        fastest = stage
    if fastest is None:
        print("未通过最低测试档位")
        return 1
    print(f"最高通过档位 {fastest.target} 次/秒，实测 {fastest.rate:.1f} 次/秒")
    return 0 if stage.status == "DONE" else 1


def rate_list(text):
    try:
        rates = [int(x) for x in text.split(",")]
    except ValueError as exc:
        raise argparse.ArgumentTypeError("档位用逗号分隔") from exc
    if any(r < 10 or r > 500 for r in rates) or sorted(set(rates)) != rates:
        raise argparse.ArgumentTypeError("档位须按升序排列且在 10..500 次/秒内")
    return rates


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True)
    ap.add_argument("--rates", type=rate_list, default=DEFAULT_RATES)
    ap.add_argument("--seconds", type=int, default=5, help="每档持续秒数，1..30")
    ap.add_argument("--bitrate", type=int, choices=(125, 250, 500, 1000), default=500,
                    help="407 的 CAN 线速 kbit/s，六台驱动器须事先设成相同值")
    ap.add_argument("--rpm-only", action="store_true", help="只测转速读回，默认与位置查询交替")
    args = ap.parse_args()
    if not 1 <= args.seconds <= 30:
        ap.error("--seconds 需在 1..30 内")
    try:
        from serial import Serial
        with Serial(args.port, 115200, timeout=.05, write_timeout=.5) as port:
            return sweep(port, args.rates, args.seconds, "R" if args.rpm_only else "M", args.bitrate)
    except KeyboardInterrupt:
        print("压力测试已中断", file=sys.stderr)
        return 130
    except (ImportError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
