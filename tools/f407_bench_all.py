"""BenchAll 4/5 综合只读检查。只发握手和只读查询，绝不写使能、速度、位置或 PWM。
BenchAll 6 的伸缩轴单步工具另见 f407_arm_step.py。"""
import argparse
import time

from f407_can6 import parse_result


def fields(line):
    return dict(item.split("=", 1) for item in line.split()[1:])


def check(port, rounds=3, seconds=6):
    """串口必须有短读写超时。保留逐行输出供现场复盘。"""
    line_buffer = bytearray()
    start = latest = None
    num_io = num_imu = count = 0

    def wait_for(prefix, timeout):
        nonlocal num_io, num_imu, latest
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            line_buffer.extend(port.read_until(b"\n", size=200))
            if len(line_buffer) > 256:
                raise ValueError("串口行过长")
            if not line_buffer.endswith(b"\n"):
                continue
            line = line_buffer.decode("ascii", "replace").strip()
            line_buffer.clear()
            print(line, flush=True)
            if line.startswith("bench boot="):
                latest = fields(line)
                if latest.get("valid") != "1" or latest.get("can") != "1":
                    raise ValueError("IMU 无效或 CAN 未初始化")
                if int(latest["esr"], 16):
                    raise ValueError("CAN ESR 非零")
                if start is not None:
                    if any(latest[k] != start[k] for k in ("boot", "who", "addr", "err", "fault")):
                        raise ValueError("启动号、芯片或错误计数发生变化")
                    if int(latest["gap_us"]) > 20000:
                        raise ValueError("IMU 采样间隔超过 20 ms")
            elif line.startswith("io enc="):
                io = fields(line)
                if io["pwm"] != "0,0,0":
                    raise ValueError("舵机 PWM 非零")
                for key in ("enc", "z"):
                    if len(tuple(map(int, io[key].split(",")))) != 2:
                        raise ValueError("编码器通道数不符")
                num_io += 1
            elif line.startswith("imu g="):
                num_imu += 1
            elif line.startswith(("CAN6 BUSY", "CAN6 INIT_ERROR", "REJECT ")):
                raise ValueError(line)
            if line.startswith(prefix):
                return line
        raise ValueError(f"等待 {prefix} 超时")

    port.reset_input_buffer()
    port.write(b"?\n")
    ready = wait_for("BENCHALL READY ", 1.5)
    # 档 9 现在同时含只读与受限动作（仅机械臂 5/6），用版本号区分旧固件。
    if ready not in ("BENCHALL READY 4 CAN6_RO IMU ENC LCD SERVO ARM5_6",
                     "BENCHALL READY 5 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP",
                     "BENCHALL READY 6 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP HOME91"):
        raise ValueError(f"固件版本不符（需 BenchAll 4/5/6）：{ready}")
    port.write(b"CAN6?\n")
    if wait_for("CAN6 READY ", 1) != "CAN6 READY 1 500":
        raise ValueError("CAN 速率不符")
    wait_for("bench boot=", 1.6)
    start = latest
    num_io = num_imu = 0
    wait_for("io enc=", .6)
    wait_for("imu g=", .6)
    for cycle in range(rounds):
        for addr in range(1, 7):
            mode = "E" if addr <= 4 else "S"
            time.sleep(.115)
            command = f"R {mode} {addr:02X}\n"
            port.write(command.encode("ascii"))
            reply = wait_for(f"CAN6 {mode} {addr:02X} ", .6)
            parsed = parse_result(reply, addr, mode)
            if not parsed or parsed[:4] != ("OK", mode, 1, 0):
                raise ValueError(f"第 {cycle+1} 轮地址 {addr} 通信或静止检查未通过")
            count += 1
    # 至少等一条全部查询结束后的状态行，按板端时钟处理微秒计数回绕。
    deadline = time.monotonic() + seconds + 2
    while True:
        wait_for("bench boot=", 1.6)
        elapsed = ((int(latest["us"]) - int(start["us"])) & 0xffffffff) / 1e6
        if elapsed >= seconds:
            break
        if time.monotonic() > deadline:
            raise ValueError("407 时钟未推进")
    rate = ((int(latest["imu"]) - int(start["imu"])) & 0xffffffff) / elapsed
    if ((int(latest["ok"]) - int(start["ok"])) & 0xffffffff) != count:
        raise ValueError("板端成功计数与本轮查询不符")
    if not 180 <= rate <= 210 or min(num_imu, num_io) < elapsed * 4:
        raise ValueError(f"IMU {rate:.1f} Hz 或遥测行数不足")
    print(f"PASS boot={start['boot']} CAN={count}/{rounds*6} RPM=0 "
          f"IMU={rate:.1f}Hz IO={num_io} PWM=0,0,0")
    return count


def main():
    import serial
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--rounds", type=int, choices=range(1, 11), default=3)
    parser.add_argument("--seconds", type=int, default=6, help="最少观测秒数，范围 3..180")
    args = parser.parse_args()
    if not 3 <= args.seconds <= 180:
        parser.error("--seconds 需为 3..180")
    try:
        with serial.Serial(args.port, 115200, timeout=.08, write_timeout=.4, exclusive=True) as port:
            check(port, args.rounds, args.seconds)
    except (KeyError, ValueError, OSError, serial.SerialException) as exc:
        parser.exit(1, f"STOP {exc}\n")


if __name__ == "__main__":
    main()
