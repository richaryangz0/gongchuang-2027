#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""main.py -- 决策层进程入口（薄壳：只做 I/O 与打包，不装决策逻辑）

拓扑（2026-12-09 用户确认，独立进程）：
    视觉(zch) ──TCP 观测行──> 本进程 ──TCP 指令行──> 运动解算(yangsen) ──USB CDC v2帧──> F407

接线：
    监听 --obs-port（默认 6002）：收视觉观测行（obs_client 格式，observations.py 解析）
    连接 --cmd-host:--cmd-port（默认 127.0.0.1:7000）：发指令行；同一连接反向收状态行

指令行（出，唯一序列化实现 commands.fmt_cmd，冻结前标暂定）：
    nav <t> <x> <y> <theta> | align <t> <du> <dv> | pick <t> <target>
    pick_at <t> <color> <position> <direction>  （需协商 indexed_pick）
    place <t> <station> <ring> | show_stats <t> <task_code> <picked> <placed>

状态行（入，骨架占位，待与运动解算/控制信号方冻结）：
    arrived <0|1>       到达当前导航目标（电平；本进程发出 nav 后自动清 0）
    f407 <STATE>        407 状态转发：DISARMED/READY/ARMED/FAULT
    start               一键启动（置位后保持）
    grasp_found <0|1>   目标观测事件，每 tick 消费后清空
    motion_feedback 1 | indexed_pick 1  依次协商动作回执和三位置抓取
    near_lock <nav_t> <previous|0> <current> <cw|ccw|na>  到站前可选的高位对中结果
    action_done <t> | verify_ready <t> | pick_done <t> <ok> <position>

薄壳纪律：本文件不写任何决策逻辑；状态流转在 engine.py，抓取在 pick.py，
解析在 observations.py，序列化在 commands.py。main 只负责 socket 收发与
Snapshot 打包。到达 SHOW_STATS 终态自动退出。

自检（无相机无硬件，本机自闭环）：
    python3 main.py --demo --seconds 12
"""
import argparse
from dataclasses import asdict
import json
import select
import socket
import sys
import threading
import time

import commands as C
import match_params
import observations
from engine import DecisionEngine, Snapshot
from states import State


def _drain_lines(buf, data):
    """字节流 → 完整行列表。返回 (剩余缓冲, 行列表)。"""
    buf = buf + data
    lines = []
    while b"\n" in buf:
        raw, buf = buf.split(b"\n", 1)
        line = raw.decode("utf-8", "replace").strip()
        if line:
            lines.append(line)
    return buf, lines


class DecisionMain:
    """决策层进程主体：观测连接 + 指令连接 + 定时 tick。

    测试可直接实例化后调 build_snapshot/handle_status_line/tick_and_send
    验证打包逻辑；run() 是阻塞主循环。
    """

    def __init__(self, params=None, obs_port=6002,
                 cmd_host="127.0.0.1", cmd_port=7000, hz=20.0, obs_host="0.0.0.0"):
        self.engine = DecisionEngine(params=params or match_params.load())
        self.cmd_host, self.cmd_port = cmd_host, cmd_port
        self.period = 1.0 / max(hz, 0.1)
        self.latest = {}          # kind -> (t, fields)，观测行的"最新值"
        self.grasp_received = None
        self.motion_feedback = False
        self.indexed_pick = False
        self.pending_indexed = self.verify_ready = False
        self.pick_result = self.pick_position = None
        self.pending_action = None
        self.nav_stamp = self.near_lock = None
        self.trace = None
        # 状态行最新值（骨架占位，语义见模块 docstring）
        self.status = {"arrived": False, "f407": "DISARMED",
                       "start": False, "grasp_found": None}

        # 观测监听：bind 时就定端口（port=0 时由系统分配，测试用）
        self.obs_listen = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.obs_listen.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.obs_listen.bind((obs_host, obs_port))
        self.obs_listen.listen(1)
        self.obs_port_actual = self.obs_listen.getsockname()[1]
        self.obs_conn = None
        self.obs_buf = b""

        self.cmd_sock = None
        self.cmd_buf = b""
        self._last_cmd_try = 0.0

    # ---------------------------------------------------- 输入处理

    def handle_obs_line(self, line):
        """观测行 → latest 表（按 kind 存最新值）。坏行静默丢弃。"""
        kind, t, fields = observations.parse_obs_line(line)
        if kind is not None:
            if kind == "lost":
                self.latest.pop(fields["what"], None)
                return
            if kind == "grasp_ok":
                if self.indexed_pick and not (self.pending_indexed and self.verify_ready):
                    return
                previous = self.latest.get(kind)
                if fields["conf"] <= 0 or (previous is not None and t <= previous[0]):
                    return
                self.grasp_received = time.monotonic()
            self.latest[kind] = (t, fields)

    def handle_status_line(self, line):
        """状态行 → status 表。未知行忽略。"""
        parts = line.split()
        if not parts:
            return
        head = parts[0]
        if head == "arrived" and len(parts) == 2:
            self.status["arrived"] = parts[1] == "1"
        elif (head == "near_lock" and self.indexed_pick and len(parts) == 5
              and self.engine.state == State.NAV_READ and self.nav_stamp == parts[1]
              and not self.status["arrived"] and self.near_lock is None):
            prev, cur, direction = parts[2:]
            colors = ("1", "2", "3", "4", "5", "6")
            if cur in colors and ((prev == "0" and direction == "na") or
                                  (prev in colors and prev != cur and direction in ("cw", "ccw"))):
                self.near_lock = (int(prev), int(cur), direction)
        elif head == "f407" and len(parts) == 2:
            self.status["f407"] = parts[1]
        elif head == "start":
            self.status["start"] = True
        elif head == "grasp_found" and len(parts) == 2:
            self.status["grasp_found"] = parts[1] == "1"
        elif parts == ["motion_feedback", "1"]:
            self.motion_feedback = True
        elif parts == ["indexed_pick", "1"] and self.motion_feedback:
            self.indexed_pick = True
        elif self.pending_indexed and parts == ["verify_ready", self.pending_action]:
            self.verify_ready = True
        elif (head == "pick_done" and self.pending_indexed and len(parts) == 4
              and (self.verify_ready or parts[2] == "0")
              and parts[1] == self.pending_action and parts[2] in ("0", "1")
              and parts[3] in ("0", "1", "2")):
            self.pick_result = parts[2] == "1"
            self.pick_position = int(parts[3])
            self.pending_action = None
            self.pending_indexed = self.verify_ready = False
        elif (not self.pending_indexed and head == "action_done"
              and len(parts) == 2 and parts[1] == self.pending_action):
            self.pending_action = None
        # 未知状态行忽略（不进控制环）

    def build_snapshot(self, now):
        """latest + status → Snapshot（引擎唯一输入）。"""
        s = Snapshot(now=now)
        s.motion_busy = self.pending_action is not None
        s.motion_feedback = self.motion_feedback
        s.indexed_pick = self.indexed_pick
        s.near_lock = self.near_lock
        s.pick_result, s.pick_position = self.pick_result, self.pick_position
        qr = self.latest.get("qr")
        if qr:
            s.qr_text = qr[1]["text"]
        blk = self.latest.get("block")
        if blk:
            s.near_block_color = blk[1]["color"]
        ring = self.latest.get("ring")
        if ring:
            s.ring_idx = ring[1]["idx"]
        tt = self.latest.get("turntable")
        if tt:
            # 只把确定的方向喂引擎；na（从未判出）不当作方向（PR #38 格式）
            d = tt[1]["dir"]
            s.turntable_direction = d if d in ("cw", "ccw") else None
        gok = self.latest.get("grasp_ok")
        if gok:
            s.grasp_ok = bool(gok[1]["ok"])
            s.grasp_stamp = gok[0]
            s.grasp_received = self.grasp_received
        s.pose_arrived = self.status["arrived"]
        s.f407_state = self.status["f407"]
        s.start_signal = self.status["start"]
        s.grasp_found = self.status["grasp_found"]
        return s

    def tick_and_send(self, now, on_command=None):
        """打一拍：Snapshot → engine.tick → 指令行发出。返回发出的行列表。"""
        snapshot = self.build_snapshot(now)
        cmds = self.engine.tick(snapshot)
        lines = []
        for c in cmds:
            line = C.fmt_cmd(c, now)
            if c.kind == C.KIND_NAV:
                self.nav_stamp = line.split()[1]
                self.near_lock = None
            lines.append(line)
            print("[decision] send: %s" % line, file=sys.stderr)
            self._send_cmd(line)
            if self.motion_feedback and c.kind in (C.KIND_PICK, C.KIND_PLACE):
                self.pending_action = line.split()[1]
                self.pending_indexed = line.startswith("pick_at ")
                self.verify_ready = False
                self.pick_result = self.pick_position = None
                self.latest.pop("grasp_ok", None)
                self.latest.pop("block", None)
            if on_command:
                on_command(line)
        # 薄壳层语义（占位，冻结时与运动解算对齐）：
        #   发出新 nav 目标 = 旧"到达"作废；
        #   grasp_found 是事件量，消费后清空，避免一个事件被重复消费。
        if any(c.kind == C.KIND_NAV for c in cmds):
            self.status["arrived"] = False
            if self.motion_feedback:
                for name in ("block", "ring", "turntable", "grasp_ok"):
                    self.latest.pop(name, None)
        self.status["grasp_found"] = None
        if self.engine.state != State.NAV_READ:
            self.near_lock = None
        if self.trace is not None:
            print(json.dumps([asdict(snapshot), lines]), file=self.trace)
        return lines

    # ---------------------------------------------------- socket

    def _ensure_cmd_conn(self, now):
        """主动维持到运动解算的连接（与是否发指令无关）。

        必须先连上才能收到 f407 状态/一键启动等状态行——如果等第一条指令
        才连接，INIT 状态会因为没有 READY/start 永远发不出第一条指令（死锁）。
        0.5s 节流；失败不影响主循环。"""
        if self.cmd_sock is not None:
            return
        if now - self._last_cmd_try < 0.5:
            return
        self._last_cmd_try = now
        try:
            s = socket.create_connection((self.cmd_host, self.cmd_port),
                                         timeout=1.0)
            s.setblocking(False)
            self.cmd_sock = s
            self.cmd_buf = b""
            print("[decision] cmd 链路已连接 %s:%d"
                  % (self.cmd_host, self.cmd_port), file=sys.stderr)
        except OSError as e:
            print("[decision] cmd 连接失败(%s)，稍后重试" % e, file=sys.stderr)

    def _send_cmd(self, line):
        """发指令行到运动解算。未连接则丢弃（连接由 _ensure_cmd_conn 维持）。"""
        if self.cmd_sock is None:
            return
        try:
            self.cmd_sock.sendall((line + "\n").encode("utf-8"))
        except OSError as e:
            print("[decision] cmd 发送失败(%s)，重连" % e, file=sys.stderr)
            try:
                self.cmd_sock.close()
            except OSError:
                pass
            self.cmd_sock = None

    def _accept_obs(self):
        """接受观测连接（vision 断线重连时覆盖旧连接）。"""
        try:
            conn, addr = self.obs_listen.accept()
            conn.setblocking(False)
            if self.obs_conn is not None:
                try:
                    self.obs_conn.close()
                except OSError:
                    pass
            self.obs_conn = conn
            self.obs_buf = b""
            self.latest.pop("grasp_ok", None)
            self.grasp_received = None
            print("[decision] 观测链路已连接 %r" % (addr,), file=sys.stderr)
        except (OSError, BlockingIOError):
            pass

    # ---------------------------------------------------- 主循环

    def run(self, seconds=0.0, on_command=None):
        """阻塞主循环。seconds<=0 表示不限时；到达 SHOW_STATS 提前退出。"""
        deadline = None if seconds <= 0 else time.monotonic() + seconds
        next_tick = time.monotonic()
        while True:
            now = time.monotonic()
            if deadline is not None and now >= deadline:
                break
            if self.engine.state == State.SHOW_STATS:
                break

            # ---- 连：主动维持指令链路（先连才能收状态行，见 _ensure_cmd_conn）----
            self._ensure_cmd_conn(now)

            # ---- 收：观测 accept / 读行 / 状态行 ----
            wait = []
            if self.obs_conn is not None:
                wait.append(self.obs_conn)
            else:
                wait.append(self.obs_listen)
            if self.cmd_sock is not None:
                wait.append(self.cmd_sock)
            readable, _, _ = select.select(wait, [], [], 0.02)
            for s in readable:
                if s is self.obs_listen:
                    self._accept_obs()
                elif s is self.obs_conn:
                    try:
                        data = s.recv(4096)
                    except (BlockingIOError, OSError):
                        continue
                    if data:
                        self.obs_buf, lines = _drain_lines(self.obs_buf, data)
                        for line in lines:
                            self.handle_obs_line(line)
                    else:
                        # 新连接可以重置发送时钟。清掉上一连接的抓取校验。
                        self.latest.pop("grasp_ok", None)
                        self.grasp_received = None
                        try:
                            s.close()
                        except OSError:
                            pass
                        self.obs_conn = None
                        self.obs_buf = b""
                elif s is self.cmd_sock:
                    try:
                        data = s.recv(4096)
                    except (BlockingIOError, OSError):
                        continue
                    if data:
                        self.cmd_buf, lines = _drain_lines(self.cmd_buf, data)
                        for line in lines:
                            self.handle_status_line(line)
                    else:
                        try:
                            s.close()
                        except OSError:
                            pass
                        self.cmd_sock = None
                        self.cmd_buf = b""

            # ---- 定时打拍 ----
            now = time.monotonic()
            if now >= next_tick:
                next_tick = max(next_tick + self.period, now)
                self.tick_and_send(now, on_command)
                # 刚转入终态：再补一拍跑 _on_show_stats，把统计指令发出去再退出
                if self.engine.state == State.SHOW_STATS:
                    self.tick_and_send(now, on_command)
                    break

        print("[decision] 退出（state=%s）" % self.engine.state.value,
              file=sys.stderr)
        self.close()

    def close(self):
        for s in (self.obs_conn, self.cmd_sock, self.obs_listen):
            if s is not None:
                try:
                    s.close()
                except OSError:
                    pass
        self.obs_conn = self.cmd_sock = None


# ---------------------------------------------------------------- 自闭环演示


# 假视觉脚本：(延时秒, 观测行)。电平语义——行发出后 main 里保持为最新值。
# 时序设计：先给 qr/首块颜色/方向/环，0.6s 后给第二块颜色（让引擎先抓第 1 块）；
# 3.0s 后 batch2 的两个颜色（任务码 452+321+254+312 → batch2=[2,5,4]）。
DEMO_OBS_SCRIPT = [
    (0.0, "qr 1.0 452+321+254+312"),
    (0.0, "block 2.0 4 1 1 0.9"),
    (0.0, "turntable 3.0 1 cw 0.9"),
    (0.0, "ring 4.0 c 2 1 1 0.9"),
    (0.6, "block 5.0 5 1 1 0.9"),
    (3.0, "block 6.0 2 1 1 0.9"),
    (4.2, "block 7.0 5 1 1 0.9"),
]


class FakeVision(threading.Thread):
    """假视觉：按脚本时序把观测行发到 main 的观测端口。

    loop_lines 非空时，脚本播完后按模拟帧节拍循环，用当拍时钟给观测行打戳。
    """

    def __init__(self, port, script=None, loop_lines=None):
        super().__init__(daemon=True)
        self.port = port
        self.script = script if script is not None else DEMO_OBS_SCRIPT
        self.loop_lines = loop_lines or []

    def run(self):
        time.sleep(0.15)   # 等 main 起来
        try:
            s = socket.create_connection(("127.0.0.1", self.port), timeout=2)
        except OSError as e:
            print("[fake-vision] 连接失败 %s" % e, file=sys.stderr)
            return
        t0 = time.monotonic()
        for delay, line in self.script:
            wait = t0 + delay - time.monotonic()
            if wait > 0:
                time.sleep(wait)
            s.sendall((line + "\n").encode("utf-8"))
        i = 0
        try:
            while self.loop_lines:
                time.sleep(0.08)
                kind, _, raw = self.loop_lines[i % len(self.loop_lines)].split(maxsplit=2)
                s.sendall(f"{kind} {time.monotonic():.6f} {raw}\n".encode("utf-8"))
                i += 1
        except OSError:
            pass
        finally:
            s.close()


class FakeMotion(threading.Thread):
    """假运动解算：收指令行记录，并按节奏回发状态行（--demo 与 E2E 测试共用）。

    节奏：连接后先发 f407 READY + start；之后每 0.35s 发 arrived 1（导航推进）、
    每 0.7s 发 grasp_found 1（抓取推进）。抓取校验 grasp_ok 是视觉观测行，
    由 FakeVision 的 loop_lines 提供（走观测通道），不在本线程发。
    均为占位语义，见模块 docstring。
    """

    def __init__(self):
        super().__init__(daemon=True)
        self.received = []
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.ready_evt = threading.Event()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.listen(1)
        self.port = self.sock.getsockname()[1]

    def run(self):
        self.ready_evt.set()
        try:
            conn, _ = self.sock.accept()
        except OSError:
            return
        conn.settimeout(0.2)

        def sender():
            try:
                conn.sendall(b"f407 READY\n")
                conn.sendall(b"start\n")
                while not self.stop_evt.is_set():
                    conn.sendall(b"arrived 1\n")
                    self.stop_evt.wait(0.35)
                    conn.sendall(b"grasp_found 1\n")
                    self.stop_evt.wait(0.35)
            except OSError:
                pass

        threading.Thread(target=sender, daemon=True).start()
        buf = b""
        while not self.stop_evt.is_set():
            try:
                data = conn.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            buf, lines = _drain_lines(buf, data)
            with self.lock:
                self.received.extend(lines)
        conn.close()

    def stop(self):
        self.stop_evt.set()


def run_demo(seconds=12.0):
    """本机自闭环：假运动解算 + 决策层主循环 + 假视觉，无硬件跑通全链路。"""
    mot = FakeMotion()
    mot.start()
    mot.ready_evt.wait(2.0)
    dm = DecisionMain(obs_port=0, cmd_host="127.0.0.1", cmd_port=mot.port, hz=20)
    print("[demo] obs 端口 %d，cmd 端口 %d，%.0f s"
          % (dm.obs_port_actual, mot.port, seconds), file=sys.stderr)
    vis = FakeVision(dm.obs_port_actual)
    vis.start()
    dm.run(seconds)
    mot.stop()
    mot.join(timeout=1.0)
    with mot.lock:
        cmds = list(mot.received)
    kinds = [ln.split()[0] for ln in cmds if ln.split()]
    print("[demo] 运动解算共收到 %d 条指令: %s" % (len(cmds), sorted(set(kinds))),
          file=sys.stderr)
    return cmds


def main():
    ap = argparse.ArgumentParser(description="决策层进程入口（薄壳）")
    ap.add_argument("--obs-port", type=int, default=6002,
                    help="观测监听端口（视觉连这里）")
    ap.add_argument("--obs-host", default="0.0.0.0", help="观测监听地址")
    ap.add_argument("--params", default=match_params.DEFAULT_YAML, help="比赛参数文件")
    ap.add_argument("--trace", help="记录决策输入与输出供离线复算，不覆盖旧文件")
    ap.add_argument("--cmd-host", default="127.0.0.1", help="运动解算地址")
    ap.add_argument("--cmd-port", type=int, default=7000, help="运动解算指令端口")
    ap.add_argument("--hz", type=float, default=20.0, help="tick 频率")
    ap.add_argument("--demo", action="store_true",
                    help="本机自闭环（假视觉 + 假运动解算，无硬件）")
    ap.add_argument("--seconds", type=float, default=0.0,
                    help="运行秒数；0=不限（demo 模式默认 12）")
    args = ap.parse_args()

    if args.demo:
        run_demo(args.seconds or 12.0)
        return 0
    dm = DecisionMain(params=match_params.load(args.params), obs_port=args.obs_port,
                      cmd_host=args.cmd_host, cmd_port=args.cmd_port, hz=args.hz,
                      obs_host=args.obs_host)
    if args.obs_port == 0:
        print(dm.obs_port_actual, flush=True)
    print("[decision] obs 监听 %d，cmd -> %s:%d"
          % (dm.obs_port_actual, args.cmd_host, args.cmd_port), file=sys.stderr)
    if args.trace:
        with open(args.trace, "x", encoding="utf-8", buffering=1) as dm.trace:
            dm.run(args.seconds)
    else:
        dm.run(args.seconds)
    return 0


if __name__ == "__main__":
    sys.exit(main())
