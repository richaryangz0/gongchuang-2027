"""Pi 比赛进程的通信层。导航通过标准流，决策通过本地 TCP，不依赖虚拟场地。"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile

from actuators import SerialActuators
from arm_config import load_arm_config
from competition import Competition, ACTION_TIME
from course import route_data

PI = Path(__file__).resolve().parents[1]
DECISION = PI / "decision/main.py"


@contextmanager
def child(args, **kwargs):
    with subprocess.Popen(args, **kwargs) as proc:
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()


class Lines:
    """为本机 socket/子进程 stdout 保留分段的文本行。"""
    def __init__(self):
        self.buf = b""

    def push(self, data):
        *lines, self.buf = (self.buf + data).split(b"\n")
        if len(self.buf) > 4096 or any(len(line) > 4096 for line in lines):
            raise RuntimeError("本机进程返回了超长行")
        return [line.decode("utf-8") for line in lines if line]


def launch_decision(stack, zone, home, trace_dir=None):
    """子进程、临时参数和连接由调用方 ExitStack 管理。"""
    server = stack.enter_context(socket.socket())
    server.bind(("127.0.0.1", 0))
    server.listen(1)
    server.settimeout(5.)
    tmp = Path(stack.enter_context(tempfile.TemporaryDirectory()))
    params = tmp / "match.json"  # JSON 是 YAML 的子集，沿用真实参数读取入口。
    anchors, _ = route_data(zone, home)
    params.write_text(json.dumps({"start_zone": zone, "anchors": anchors,
                                  "action_durations": ACTION_TIME}), encoding="utf-8")
    trace = []
    if trace_dir:
        (trace_dir/"params.json").write_bytes(params.read_bytes())
        trace = ["--trace", trace_dir/"decision.jsonl"]
    decision = stack.enter_context(child(
        [sys.executable, DECISION, "--obs-host", "127.0.0.1", "--obs-port", "0",
         "--cmd-port", str(server.getsockname()[1]), "--params", params, *trace],
        stdout=subprocess.PIPE))
    if not select.select([decision.stdout], [], [], 5.)[0]:
        raise RuntimeError("决策进程没有公开观测端口")
    port = int(decision.stdout.readline())
    obs = stack.enter_context(socket.create_connection(("127.0.0.1", port), timeout=2.))
    cmd = stack.enter_context(server.accept()[0])
    cmd.settimeout(2.)
    return decision, obs, cmd


class CompetitionIO:
    def __init__(self, zone, home, stow_deg, nav, cmd, observe, calibration=None, estimate_servos=False):
        self.nav, self.cmd = nav, cmd
        self.nav_lines, self.cmd_lines = Lines(), Lines()
        self.cmd_open = True
        self.result = None
        calibration = calibration or load_arm_config()
        self.axes = SerialActuators(self.send_nav, bias=calibration.bias,
                                    servo_timing=calibration if estimate_servos else None)
        self.program = Competition(self.axes, zone, home, stow_deg, self.send_nav,
                                   lambda line: cmd.sendall((line+"\n").encode("ascii")),
                                   observe, calibration)

    def send_nav(self, line):
        self.nav.stdin.write((line+"\n").encode("ascii"))
        self.nav.stdin.flush()

    def poll(self, now, timeout=.002):
        """单拍读取两路输入。正常收尾需要决策终场指令、串口写完和导航进程退出。"""
        if not self.program.finished:
            self.axes.check()
        sources = [self.nav.stdout]
        if self.cmd_open:
            sources.append(self.cmd)
        readable, _, _ = select.select(sources, [], [], timeout)
        if self.cmd in readable:
            data = self.cmd.recv(4096)
            self.cmd_open = bool(data)
            for line in self.cmd_lines.push(data):
                self.program.on_cmd(line, now)
            if not data and not self.program.final_requested:
                raise RuntimeError("决策进程在输出比赛结果前断开")
        if self.nav.stdout in readable:
            data = os.read(self.nav.stdout.fileno(), 4096)
            for line in self.nav_lines.push(data):
                if line.startswith("axes "):
                    self.axes.receive(line)
                elif line.startswith("{"):
                    self.result = json.loads(line)
                else:
                    self.program.on_nav(line, now)
            if not data:
                if self.nav.wait(timeout=2) or not self.program.finished or not self.result:
                    raise RuntimeError("运动进程在完成比赛前退出")
                return True
        return False
