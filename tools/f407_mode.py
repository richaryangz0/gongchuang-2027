"""DualMode 启动与静置检测。默认只收。显式选档只发送启动问询与本次启动号，不发 CONTROL。"""
import argparse
import json
import math
import re
import time

from chassis_calibrate import sample
from f407_link import Client, Decoder, STATUS, status


def detect(port, seconds=1.4):
    """等待一个完整的 BenchAll 状态行或通过 CRC 的 v2 STATUS。未知流量禁止尝试选档。"""
    decoder, buf = Decoder(), bytearray()
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        data = port.read(512)
        if not data:
            continue
        for kind, _, payload in decoder.feed(data):
            if kind == STATUS:
                st = status(payload)
                # v2 input-only images use the same layout. Never advertise
                # those as a motion-capable chassis just because a CRC passes.
                label = "chassis" if st["capabilities"] & 4 else "v2"
                return dict(mode=label, boot=st["boot_id"], status=st)
        buf.extend(data)
        match = re.search(rb"bench boot=(\d+) who=([A-F0-9]{2}) addr=([A-F0-9]{2}) [^\n]*\n", buf)
        if match:
            return dict(mode="bench", boot=int(match[1]), line=match[0].decode("ascii").strip())
        del buf[:-1024]
    if buf:
        raise ValueError("有数据但无法确认协议，未尝试切换")
    return dict(mode="silent")


def select_mode(port, desired=None):
    if desired not in (None, "chassis", "bench"):
        raise ValueError("未知模式")
    current = detect(port)
    if not desired:
        return current
    if current["mode"] != "silent":
        if current["mode"] != desired:
            raise ValueError(f"已有其他模式或缺少运动能力，不能热切换 {current}")
        # An old single-mode image can have the same telemetry format.
        return dict(current, selected=False)
    query = b"@GC407?\n"
    if port.write(query) != len(query):
        raise IOError("启动问询发送不完整")
    line = port.readline(64)
    offer = re.fullmatch(rb"@GC407 WAIT 1 ([0-9A-F]{8})\r\n", line)
    if not offer or not int(offer[1], 16):
        raise ValueError("未收到有效的 DualMode 启动号，不选档")
    cmd = b"@GC407 " + desired.upper().encode("ascii") + b" 1 " + offer[1] + b"\n"
    if port.write(cmd) != len(cmd):
        raise IOError("选档发送不完整，未重试")
    actual = detect(port, 2.5)
    if actual["mode"] != desired or actual.get("boot") != int(offer[1], 16):
        raise ValueError(f"未收到同一次启动的目标遥测，未重试 {actual}")
    return dict(actual, selected=True)


def check_still(port, info, seconds):
    if info["mode"] != "chassis":
        raise ValueError("高频静置检测需要底盘 v2 遥测")
    st = info["status"]
    if not info["boot"] or st["state"] or st["token"] or st["faults"] or any(st["wheel"]):
        raise ValueError(f"启动状态异常 {st}")
    class Reader:
        def read(self):
            return port.read(128)

    port.timeout = .005
    client = Client(Reader())
    boot = info["boot"]
    # 初始化 IMU 时第一帧 STATUS 可能还没有 CAP_IMU。
    end = time.monotonic() + 3.
    while time.monotonic() < end:
        for st in client.poll():
            if (st["boot_id"] != boot or st["state"] or st["token"] or
                    st["faults"] or any(st["wheel"])):
                raise ValueError(f"底盘非静置状态 {st}")
            if st["capabilities"] & 2:
                result = sample(client, seconds, boot, stationary=True)
                g = result["gravity"]
                result["tilt_deg"] = math.degrees(math.atan2(math.hypot(*g[:2]), abs(g[2])))
                result["bias_dps"] = [v/result["seconds"] for v in result["angles"]]
                return result
    raise ValueError("等待有效 IMU 超时")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", required=True)
    ap.add_argument("--select", choices=("bench", "chassis"))
    ap.add_argument("--still", type=int, help="选填，底盘模式静置检测秒数 6–120")
    args = ap.parse_args()
    if args.still is not None and (not 6 <= args.still <= 120 or args.select == "bench"):
        ap.error("--still 仅适用于底盘模式，6–120 秒")
    import serial
    with serial.Serial(args.port, 921600, timeout=.2, write_timeout=.3, exclusive=True) as port:
        info = select_mode(port, args.select)
        print(json.dumps(info, ensure_ascii=False), flush=True)
        if info["mode"] == "silent":
            raise SystemExit("静默，无数据。默认只收，未发送选档指令。")
        if args.still:
            result = check_still(port, info, args.still)
            print(json.dumps(dict(boot=info["boot"], **result), ensure_ascii=False))


if __name__ == "__main__":
    main()
