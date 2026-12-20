"""Pi 整场调度。只接轴、串口导航行、决策行和相机测量，不读取模型或真实设备。

外部驱动按单调时间调用 tick。observe 只输出事件，返回值永不参与控制。
"""
from collections import deque
import math

from course import center, laser, route_data
from handling import Handling, Step, STOW


# 有动作回执时的决策节拍。仅限定排队与超时，不代替到位或抬升反馈。
ACTION_TIME = dict(align_s=.05, grasp_close_s=.1, lift_s=.1, verify_timeout_s=35.,
                   pick_s=.25, place_s=.25, retry_cooldown_s=.25)


class Competition:
    def __init__(self, axes, zone, home, stow_deg, send_nav, send_status,
                 observe=lambda event, value, now: None, calibration=None):
        self.arm = Handling(axes, calibration)
        self.anchors, self.routes = route_data(zone, home)
        self.stow_deg = stow_deg
        self.send_nav, self.send_status, self.observe = send_nav, send_status, observe
        self.station = self.last_station = "home"
        self.action = self.leg = self.destination = None
        self.legs = deque()
        self.preparing = self.departed = self.raw_action = False
        self.ready = self.started = False
        self.display_deadline = None
        self.final_requested = self.finished = False
        self.near_setup = self.servo = self.nav_stamp = None

    def start(self):
        if not self.ready or self.started:
            raise RuntimeError("运动端未就绪或重复启动")
        self.started = True
        self.send_status("motion_feedback 1")
        self.send_status("indexed_pick 1")
        self.send_status("f407 ARMED")
        self.send_status("start")

    def on_nav(self, line, now):
        if self.servo is not None and line.startswith("near_pose "):
            self.servo.pose(*map(float, line.split()[1:]))
            return
        if self.servo is not None and line == "near_done":
            report = self.servo.report(now)
            self.observe("near_lock", report, now)
            self.send_status(f"near_lock {self.nav_stamp} {report['previous']} "
                             f"{report['current']} {report['direction']}")
            self.servo = None
            self.preparing = False
            self.send_status("arrived 1")
            return
        if line == "ready":
            self.ready = True
            return
        if line == "display_sent" and self.display_deadline is not None:
            self.display_deadline = None
            if self.final_requested:
                self.send_nav("quit")
                self.finished = True
            return
        if line != "arrived" or self.leg is None:
            raise RuntimeError(f"异常的导航回执 {line!r}")
        _, pose = self.leg
        self.leg = None
        self.observe("waypoint", center(pose), now)
        if not self.legs:
            self.station = self.last_station = self.destination
            self.destination = None
            self.observe("station", self.station, now)
            self.arm.start(self.arm.prepare(self.station), now)
            self.preparing = self.arm.step is not None
            if not self.preparing:
                self.send_status("arrived 1")

    def tick(self, now, measurement=None):
        if not self.started:
            return
        if self.display_deadline is not None and now > self.display_deadline:
            raise RuntimeError("DISPLAY 写出超时")
        if self.servo is not None:
            if not self.arm.axes.settled():
                raise RuntimeError("对中时机械臂离开观察位")
            self.servo.tick(now, measurement)
            return
        self.advance_leg()
        step = self.arm.step
        self.arm.tick(now, measurement)
        if (self.raw_action and self.arm.step is not step and self.arm.step
                and self.arm.step.watch == "verify"):
            self.send_status(f"verify_ready {self.action}")
        if step and self.arm.step is None:
            if self.action:
                if self.raw_action:
                    self.send_status(f"pick_done {self.action} {int(self.arm.accepted)} {self.arm.position}")
                    self.observe("pick_result", (self.arm.accepted, self.arm.position, self.arm.searches), now)
                    self.raw_action = False
                else:
                    self.send_status(f"action_done {self.action}")
                self.action = None
            elif self.preparing:
                if self.station == "raw" and self.near_setup is not None:
                    from near_servo import NearServo
                    self.servo = NearServo(self.send_nav, now, *self.near_setup)
                    return
                self.send_status("arrived 1")
                self.preparing = False

    def advance_leg(self):
        if self.leg is not None or not self.legs or self.arm.step:
            return
        if not self.departed:
            self.send_nav("depart")
            self.departed = True
        mode, pose = self.leg = self.legs.popleft()
        xyz = laser(pose) if mode == "goal" else center(pose)
        self.send_nav(mode + " " + " ".join(f"{v:.9f}" for v in xyz))

    def on_cmd(self, line, now):
        kind, stamp, *args = line.split()
        if (not self.started or self.final_requested or self.action or self.destination
                or (self.preparing and kind != "show_stats")):
            raise RuntimeError(f"启动前或上一动作未结束就收到指令 {line!r}")
        if kind == "nav":
            self.nav_stamp = stamp
            xyz = list(map(float, args))
            target = next((k for k, a in self.anchors.items()
                           if math.dist(xyz, list(a.values())) < .002), None)
            if self.destination or (self.last_station, target) not in self.routes:
                raise RuntimeError(f"无效工位转场 {self.last_station} → {target}")
            self.station = "moving"
            self.observe("depart", target, now)
            self.arm.start(iter([Step("收车", {**STOW, "gimbal_deg": self.stow_deg})]), now)
            self.destination = target
            self.legs.extend(self.routes[self.last_station, target])
        elif kind == "align":
            if self.station != "raw" or not all(math.isfinite(float(v)) for v in args):
                raise RuntimeError(f"无效对准 {line}")
        elif kind == "pick_at":
            color, position, direction = map(int, args)
            if (self.station != "raw" or color not in range(1, 7) or position not in (0, 1, 2)
                    or direction not in (-1, 0, 1) or (direction == 0 and position != 0)):
                raise RuntimeError(f"无效原料指令 {line}")
            self.arm.start(self.arm.pick(color, position, direction), now)
            self.raw_action = True
            self.action = stamp
            self.observe("seek", (color, position, direction), now)
        elif kind == "pick":
            self.arm.start(self.arm.pick(int(args[0])), now)
            self.action = stamp
        elif kind == "place":
            if args[0] != self.station:
                raise RuntimeError(f"放置指令发往错误工位 {line}")
            self.arm.start(self.arm.place(int(args[1])), now)
            self.action = stamp
        elif kind == "show_stats":
            if self.display_deadline is not None or self.station not in ("raw", "home"):
                raise RuntimeError(f"显示指令时序异常 {line}")
            code, picked, placed = args
            self.display_deadline = now + 1.
            self.final_requested = self.station == "home"
            self.send_nav(f"display {code} {picked} {placed}")
            self.observe("display", [code, int(picked), int(placed)], now)
        else:
            raise RuntimeError(f"未接入的决策指令 {line!r}")
