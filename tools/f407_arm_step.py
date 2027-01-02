"""BenchAll 6 专用。默认只读 6 号，单次进程最多提交一个伸缩轴动作。"""
import argparse
from contextlib import nullcontext
import json
import os
import re
import struct
import sys
import time

READY = "BENCHALL READY 6 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP HOME91"
SIZES = {0x20: (8,), 0x23: (8,), 0x24: (10,), 0x29: (8,), 0x2A: (10,), 0x2B: (10,), 0x2C: (7,),
         0x2D: (7,), 0x2F: (7,), 0x30: (7,), 0x94: (23,), 0x96: (7,), 0x32: (37, 50)}
# 本工具低速台架的观测报警值。只对已收到的样本有效，不能限制驱动器内部轨迹。
MAX_RPM = 15        # 旧格式 h 与 j/k 的输入上限
SEEK_MAX_RPM = 25   # 带电流寻零的输入上限；407 的 prep 也只收 1..25
RPM_CEILING = 100   # 监护期绝对转速上限，与 407 固件 BENCH_RPM_CEILING 对齐
COUNTS_PER_MM = 1280  # 6 号直连 20 齿 2GT，同步带每转 40 mm，51200 计数/转。
STILL_COUNTS = 200  # 沿用静置计数容差，6 号约 0.156 mm。只在静止时检查跟随误差。


def require(ok, why):
    if not ok:
        raise ValueError(why)


def frame(fn, data):
    data = bytes((0xC5, 6, fn)) + data
    return data + bytes((sum(data) & 255, 0x5C))


def encode(step):
    """独立构造预计 CAN 收发帧。只允许 DIR 左有限位、小距离相对点动和必要配置。"""
    require(re.fullmatch(r"[hHctjk] 6( [0-9]{1,6}){1,4}", step), "只能给 6 号一条命令")
    tag = step[0]
    args = tuple(map(int, step.split()[2:]))
    if tag == "h" and len(args) in (3, 4) and args[:2] == (2, 0):
        rpm = args[2]
        if len(args) == 4:
            ma = args[3]
            require(1 <= rpm <= SEEK_MAX_RPM and ma in (300, 1000), "寻零只接受 1..25 RPM、300 或 1000 mA")
        else:
            require(1 <= rpm <= MAX_RPM, "旧格式不带电流，只允许 1..15 RPM")
            ma = 0
        fn, body = 0x91, struct.pack(">BBIH", 2, 0, rpm, ma)
    elif tag == "H" and len(args) == 1 and args[0] <= 2:
        fn, body = 0x92, bytes(args)
    elif tag == "c" and args in ((0,), (7,)):
        fn, body = 0x62, bytes(args)
    elif tag == "t" and len(args) == 1 and 500 <= args[0] <= 15000:
        fn, body = 0x95, struct.pack(">I", args[0])
    elif tag in "jk" and len(args) == 2 and 1 <= args[0] <= MAX_RPM and 1 <= args[1] <= 6400:
        fn, body = 0xF3, struct.pack(">BBHI", int(tag == "k"), 100, *args)
    else:
        raise ValueError("本轮只支持 h 6 2 0 rpm [mA]、H 6 0/1/2、c 6 0/7、t 6 ms、j/k 6 rpm counts")
    ack = frame(fn, b"\x01" + (b"" if fn == 0xF3 else body))
    tag = {"h": "H", "H": "G", "c": "C", "t": "T"}.get(tag, tag)
    return frame(fn, body), f"MOTOR {tag} addr=6 OK fn={fn:02X} raw={ack.hex().upper()}"


def budget(step, ms, max_mm):
    seek = bool(step and step.startswith("h "))
    limit = 190 if seek else 20
    require(1000 <= ms <= 15000 and 1 / COUNTS_PER_MM <= max_mm <= limit,
            f"监护需 1000..15000 ms，位置警戒大于等于 1 计数且不超过 {limit} mm")
    if seek:
        rpm = int(step.split()[4])  # 先通过 encode 校验
        # 警戒距离不是目标位移。只对显式长程预算做匀速可行性检查。
        travel_ms = 1500 * max_mm / rpm
        if max_mm > 20:
            require(len(step.split()) == 6, "长程监护需明确 91h 电流字段")
            require(travel_ms + 650 <= ms, "长程监护不足，降低行程上限或增加监护时间，不能超 15 s")
        return travel_ms
    return None


def decode(line, fn):
    fields = line.split()
    require(len(fields) == 8 and fields[:6] == ["CAN6", "S", "06", "OK", "S", "00000001"],
            "CAN 回包来源或状态异常 " + line)
    raw = bytes.fromhex(fields[-1])
    require(len(raw) in SIZES[fn] and raw[3] == 1 and raw == frame(fn, raw[3:-2]),
            f"{fn:02X} 回包帧型、长度、结果或校验错误")
    value = (int.from_bytes(raw[4:-2], "big", signed=True)
             if fn in (0x23, 0x24, 0x29, 0x2A, 0x2B) else raw[4])
    require(int(fields[6]) == value, "407 解码值与原始字节不符")
    return raw[4:-2]


def number(data):
    return int.from_bytes(data, "big", signed=True)


class Bench:
    def __init__(self, port, log):
        self.port, self.log = port, log
        self.boot = None
        self.rx = bytearray()
        self.active = False

    def send(self, line):
        self.log("TX " + line)
        raw = (line + "\n").encode("ascii")
        require(self.port.write(raw) == len(raw), "串口写入不完整")

    def wait(self, prefix, timeout=0.15):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            self.rx.extend(self.port.read_until(b"\n", size=256))
            require(len(self.rx) <= 256, "串口行过长")
            if not self.rx.endswith(b"\n"):
                continue
            line = self.rx.decode("ascii").strip()
            self.rx.clear()
            self.log("RX " + line)
            require(not line.startswith(("GUARD", "STOP ", "REJECT", "CAN6 ERR", "CAN6 PARTIAL",
                                         "CAN6 BUSY", "CAN6 INIT_ERROR")) and " FAULT" not in line,
                    "板端异常 " + line)
            if line.startswith("bench boot="):
                fields = dict(x.split("=", 1) for x in line.split()[1:])
                boot = int(fields["boot"])
                require(0 < boot <= 0xFFFFFFFF and self.boot in (None, boot), "407 重启或启动号无效")
                self.boot = boot
                require(fields["can"] == "1" and not int(fields["esr"], 16)
                        and fields["stop"] == fields["sfail"] == "0", "CAN 或停车状态异常")
                if not self.active:
                    require(fields["act"] == fields["watch"] == "0", "已有动作或监护")
                else:
                    require(fields["watch"] in ("0", "6"), "监护轴异常")
            if line.startswith(prefix):
                return line
            if line.startswith(("CAN6 ", "BENCHALL ", "MOTOR ", "TICKET ", "STEP ")):
                raise ValueError("意外回复 " + line)
        raise TimeoutError("等待超时 " + prefix)

    def identify(self):
        # CDC 重新打开时先排空板端积压遥测，避免握手首行被 2 KiB 环形缓冲区覆盖。
        time.sleep(0.4)
        self.port.reset_input_buffer()
        self.send("?")
        require(self.wait("BENCHALL ", 1.5) == READY, "必须是 BenchAll 6 HOME91，不回退")
        self.send("CAN6?")
        require(self.wait("CAN6 READY ", 1) == "CAN6 READY 1 500", "CAN 速率不符")
        self.wait("bench boot=", 1.6)

    def read(self, fn):
        time.sleep(0.004)  # 上一笔完成后留出手册要求的 2 ms 间隔
        self.send(f"p 6 {fn:02X}")
        return decode(self.wait("CAN6 "), fn)

    def sample(self, pos0=None, counts=0, seek_rpm=None):
        rpm = number(self.read(0x29))
        # 先判断首个转速样本，不能等其余四笔轮询完才处理瞬动。
        if seek_rpm is None:
            require(abs(rpm) <= RPM_CEILING, f"转速异常 {rpm} RPM")
        else:
            require(0 <= rpm <= RPM_CEILING, f"寻零反转或超速 {rpm} RPM")
        pos = number(self.read(0x2A))
        if pos0 is not None:
            require(abs(pos - pos0) <= counts, "位置变化越界或坐标跳变")
            if seek_rpm is not None:
                require(pos >= pos0 - STILL_COUNTS, "寻零朝外运动或位置坐标回跳")
        run = number(self.read(0x2C))
        require(run in (0, 1, 2), "运行状态异常")
        stall = number(self.read(0x2D))
        require(stall == 0, "堵转状态异常")
        home = number(self.read(0x96))
        require(home in (0, 1, 2), "回零状态异常")
        return rpm, pos, run, stall, home

    def check_idle_error(self):
        error = number(self.read(0x2B))
        require(abs(error) <= STILL_COUNTS, f"静置时位置误差过大 {error} counts")

    def snapshot(self):
        d = {fn: self.read(fn) for fn in SIZES}
        auto, home, current, left, timeout, right, limits = struct.unpack(">BBhiIiB", d[0x94])
        mode = d[0x32]
        state = dict(fw=d[0x20][0] / 10, hw=d[0x20][1] / 10,
                     volts=struct.unpack(">f", d[0x24])[0], rpm=number(d[0x29]),
                     phase_ma=number(d[0x23]), error=number(d[0x2B]),
                     position=number(d[0x2A]), run=d[0x2C][0], stall=d[0x2D][0],
                     enable_raw=d[0x2F][0], arrived=d[0x30][0], home=d[0x96][0],
                     auto=auto, home94=home, current_ma=current, left=left, right=right,
                     timeout_ms=timeout, limits=limits, mode=mode[0], echo=mode[1],
                     can_kbps=int.from_bytes(mode[6:8], "big"))
        self.log("SNAPSHOT " + json.dumps(state, allow_nan=False))
        return state

    def monitor(self, started, ms, pos0, counts, key, seek_rpm=None):
        quiet = None
        moved = False
        low = high = anchor = pos0
        seen = set()
        while time.monotonic() - started < ms / 1000:
            rpm, pos, run, _, home = self.sample(pos0, counts, seek_rpm)
            now = time.monotonic()
            if seek_rpm is not None:
                if 1 in seen:
                    require(home != 0 and (2 not in seen or home == 2), "寻零状态倒退")
                elif home == 1:
                    seen.clear()  # 首次运行前可能还读到上轮的完成位
            seen.add(home)
            low, high = min(low, pos), max(high, pos)
            if rpm or run == 2 or home == 1:
                quiet = None
                moved = True
            elif quiet is None or abs(pos - anchor) > STILL_COUNTS:
                quiet, anchor = now, pos
            # 0x91 启动比 0x92 慢，寻零要有起步宽限，否则「还没动」会被判成「已停稳」。
            # 一旦见到运动就回到 0.65 s 判据，避免拖长正常完成的寻零。
            elif now - quiet >= 0.18 and now - started >= (2.5 if seek_rpm is not None and not moved else 0.65):
                if seek_rpm is not None:
                    require(moved, "寻零未启动：2.5 s 内无转速、运行状态或回零状态变化")
                    require(1 in seen and home == 2, "未观察到新的回零完成 1→2")
                self.check_idle_error()
                require(time.monotonic() - started < ms / 1000, "监护已到期")
                self.send("finish " + key)
                require(self.wait("STEP ") == "STEP drive stopped", "未确认停车")
                self.active = False
                self.log(f"STOPPED pos0={pos0} min={low} max={high} end={pos} home_seen={sorted(seen)}")
                return seen
        raise TimeoutError("监护超时")

    def brake_after_error(self, verify_abort=False):
        # 队列通知可能先于 93h 和 FCh 的实际回执。只收集证据，绝不把排队当作停稳。
        self.send("b 6")
        aborted = False
        deadline = time.monotonic() + 0.25
        while time.monotonic() < deadline:
            self.rx.extend(self.port.read_until(b"\n", size=256))
            if len(self.rx) > 256:
                self.rx.clear()
            if self.rx.endswith(b"\n"):
                line = self.rx.decode("ascii", "replace").strip()
                self.rx.clear()
                self.log("RX " + line)
                if line.startswith("MOTOR X addr=6 "):
                    aborted = line == "MOTOR X addr=6 OK fn=93 raw=C50693015F5C"
                if line.startswith("MOTOR B addr=6 "):
                    if verify_abort:
                        require(aborted and line == "MOTOR B addr=6 OK fn=FC raw=C506FC01C85C",
                                "中止或刹车回执不完整，需现场断动力")
                    return
        self.log("NO BRAKE REPLY")
        require(not verify_abort, "未确认刹车，需现场断动力")

    def quiet_probe(self, started, pos0):
        # 限时对照。板端 300 ms 无反馈保护不变，运动期间无主机查询，也没有实时位置报警。
        time.sleep(max(0.0, started + 0.200 - time.monotonic()))
        self.brake_after_error(verify_abort=True)
        self.active = False
        # 仅在两条回执都匹配后读取。不能凭应答认定已停稳或已回零。
        prior = None
        for _ in range(2):
            time.sleep(0.09)
            rpm = number(self.read(0x29))
            pos = number(self.read(0x2A))
            run = number(self.read(0x2C))
            stall = number(self.read(0x2D))
            home = number(self.read(0x96))
            error = number(self.read(0x2B))
            self.log(f"PROBE200 delta={pos-pos0} rpm={rpm} run={run} stall={stall} home={home} "
                     f"error={error} homing_unconfirmed")
            require(not rpm and not stall and run in (0, 1, 8) and home in (0, 2),
                    "中止后反馈异常，需现场断动力")
            require(prior is None or abs(pos - prior) <= STILL_COUNTS, "中止后仍有位置变化")
            prior = pos
        require(-STILL_COUNTS <= pos - pos0 <= 5 * COUNTS_PER_MM and abs(error) <= STILL_COUNTS,
                "短测后位置变化或误差异常，禁止继续动作")

    def run(self, step=None, execute=False, ms=2000, max_mm=5, *, probe_boot=None):
        require(not execute or step, "--execute 需指定一条 --step")
        seek_rpm = None
        if step:
            tx, ack = encode(step)
            if tx[2] == 0x91:
                seek_rpm = int.from_bytes(tx[5:9], "big")
        travel_ms = budget(step, ms, max_mm)
        if probe_boot is not None:
            require(step == "h 6 2 0 25 300" and ms == 2000 and max_mm == 5
                    and type(probe_boot) is int and 0 < probe_boot <= 0xFFFFFFFF,
                    "200 ms 对照仅限 6 号同帧、固定时限和指定启动号")
        self.identify()
        if probe_boot is not None:
            require(self.boot == probe_boot, "短测启动号不符")
        before = self.snapshot()
        if not step:
            return before
        self.log("EXPECTED " + tx.hex().upper())
        if probe_boot is not None:
            require(before["mode"] == 7 and before["fw"] == 1.2, "短测需原回零模式和 PD35 V1.2")
            self.log("PROBE200 no_poll_until_abort no_live_position_alarm watchdog_ms=300")
        elif seek_rpm is not None:
            self.log(f"SEEK rpm={seek_rpm} alarm_mm={max_mm} nominal_ms={travel_ms:.1f} "
                     f"watch_ms={ms} drive_timeout_ms={before['timeout_ms']} auto={before['auto']}")
        if not execute:
            return before  # 预览只在本机编码，不占板上的票
        require(before["auto"] == 0, "上电自动回零仍开启，单步工具不会自动修改驱动器配置")
        if seek_rpm is not None and max_mm > 20:
            require(travel_ms < before["timeout_ms"], "驱动器回零超时不足以覆盖长程，不自动写入 95h")
        require(before["can_kbps"] == 500 and before["echo"] == 0 and before["mode"] in (0, 7)
                and before["enable_raw"] == 0
                and before["home"] == before["home94"] in (0, 2)
                and before["run"] in (0, 1) and not before["rpm"] and not before["stall"],
                "回读不满足单步条件，不自动改模式、使能或清故障")
        require(abs(before["error"]) <= STILL_COUNTS, "有残留位置误差，禁止提交")
        if step[0] in "jk":
            require(before["mode"] == 0 and int(step.split()[-1]) <= COUNTS_PER_MM * max_mm,
                    "点动模式或计数范围不符")
        time.sleep(0.12)
        rpm, pos, run, stall, home = self.sample()
        require(not rpm and run in (0, 1) and not stall and home == before["home"]
                and abs(pos - before["position"]) <= STILL_COUNTS, "静置复核失败")
        self.check_idle_error()
        time.sleep(0.004)
        self.send(f"prep {ms} {step}")
        ticket = self.wait("TICKET ").split()
        require(len(ticket) == 5 and ticket[1] == str(self.boot) and ticket[2].isdecimal()
                and 0 < int(ticket[2]) <= 0xFFFFFFFF and ticket[3] == str(ms)
                and ticket[4] == tx.hex().upper(), "预览不符，未提交")
        key = f"{self.boot} {ticket[2]}"
        started = time.monotonic()
        self.active = True
        try:
            self.send("go " + key)
            require(self.wait("MOTOR ") == ack, "驱动器回执或回显不符")
            if probe_boot is not None:
                return self.quiet_probe(started, pos)
            seen = self.monitor(started, ms, pos, int(COUNTS_PER_MM * max_mm), key, seek_rpm)
        except BaseException:
            if self.active:
                # 不补发 go。不假定 ACK 丢失代表未执行。板端在监护中会按需先发 93h。
                try:
                    self.brake_after_error()
                except (Exception, KeyboardInterrupt):
                    pass  # 保留首个异常，依靠板端超时兜底。没有物理停车保证。
            raise
        after = self.snapshot()
        require(not after["rpm"] and not after["stall"] and after["run"] in (0, 1)
                and after["home"] == after["home94"] in (0, 2), "停车复核异常")
        require(abs(after["error"]) <= STILL_COUNTS, "停车后位置误差过大")
        if seek_rpm is not None:
            require(after["home"] == 2 and 1 in seen and 2 in seen, "寻零结束复查未确认完成")
            self.log(f"HOME91 driver_done left={after['left']} position={after['position']} physical_switch=unverified")
        if step[0] == "H":
            require(after["home"] == 2 and (before["home"] != 2 or 1 in seen),
                    "未观察到新的回零完成状态，禁止按成功处理")
        if step[0] in "ct":
            field = "mode" if step[0] == "c" else "timeout_ms"
            require(after[field] == int(step.split()[-1]), "写后回读不符")
        return after


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--port", help="407 的 USB 串口，不是驱动器直连口")
    parser.add_argument("--offline", action="store_true", help="只编码验帧，不打开任何串口")
    parser.add_argument("--log", help="独占创建的原始记录文件，不指定则输出到终端")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--identify", action="store_true", help="仅 USB 握手，不发 CAN")
    group.add_argument("--home-rpm", type=int, help="6 号左有限位正转，1..25 整数 RPM，电流字段 300 mA")
    group.add_argument("--step", help="单条命令，默认只查询并在本机预览")
    parser.add_argument("--execute", action="store_true", help="有当次现场许可时才提交")
    parser.add_argument("--ms", type=int, default=2000, help="407 监护时长，非 95h 参数")
    parser.add_argument("--max-mm", type=float, default=5, help="Pi 位置变化报警距离（默认 5 mm），不是运动目标，不能替代限位")
    parser.add_argument("--probe-200-boot", type=int, help="指定 407 启动号，只做 25 RPM 200 ms 无查询中止对照")
    args = parser.parse_args()
    if args.probe_200_boot is not None and (args.offline or args.home_rpm != 25 or not args.log):
        parser.error("限时对照要求指定 --home-rpm 25、--log 和启动号")
    if args.home_rpm is not None:
        args.step = f"h 6 2 0 {args.home_rpm} 300"
    if args.execute and not args.step:
        parser.error("--execute 必须明确指定一个动作")
    if args.offline and (args.port or args.execute or args.log or not args.step):
        parser.error("--offline 仅搭配动作预览，不能连接、执行或写日志")
    if args.step:
        try:
            tx, ack = encode(args.step)
            nominal = budget(args.step, args.ms, args.max_mm)
        except ValueError as exc:
            parser.error(str(exc))
        if args.offline:
            print("OFFLINE", args.step)
            print("TX", tx.hex(" ").upper())
            print("EXPECTED", ack)
            if nominal is not None:
                print(f"SEEK_RPM {tx[8]}  CURRENT_FIELD_MA {int.from_bytes(tx[9:11], 'big')}")
                print(f"PI_ALARM_MM {args.max_mm} (not a travel target)  WATCH_MS {args.ms}")
                print(f"NOMINAL_TIME_TO_ALARM_MS {nominal:.1f}")
            return
    if not args.port:
        parser.error("指定 --port 或使用 --offline 预览")
    import serial
    target = open(args.log, "x", encoding="utf-8") if args.log else nullcontext(sys.stdout)
    with target as out:
        def log(line):
            print(time.time_ns(), time.monotonic_ns(), line, file=out, flush=True)
        try:
            with serial.Serial(args.port, 115200, timeout=0.01, write_timeout=0.05,
                               exclusive=os.name == "posix") as port:
                bench = Bench(port, log)
                if args.identify:
                    bench.identify()
                else:
                    bench.run(args.step, args.execute, args.ms, args.max_mm, probe_boot=args.probe_200_boot)
        except (Exception, KeyboardInterrupt) as exc:
            log(f"ERROR {exc!r}")
            raise SystemExit("本次中止，禁止自动重试。若已提交，请现场确认停稳并隔离动力。") from exc


if __name__ == "__main__":
    main()
