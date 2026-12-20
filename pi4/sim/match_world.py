"""虚拟场地。物体归属只由夹指位置、开度与支撑面接触改变。"""
from dataclasses import dataclass
import math
import re

import geometry as G
import rig
from finger_contact import FingerGuard

# 实物 HSV 范围见 detect_block.py，颜色值为投影材质的近似。
RGB = {1: [.88, .11, .07], 2: [.95, .77, .1], 3: [.16, .25, .66],
       4: [.26, .65, .19], 5: [.13, .14, .15], 6: [.47, .68, .81]}
POCKET_ANGLES = (34.16, -85.84, 154.16)
GRIP_HEIGHT = 54.
XY_TOL = 9.
Z_TOL = 3.


@dataclass(frozen=True)
class Block:
    batch: int
    slot: int
    color: int

    @property
    def name(self):
        return f"{self.batch + 1}-{self.slot + 1}"


def rotate(x, y, degrees):
    a = math.radians(degrees)
    return x*math.cos(a) - y*math.sin(a), x*math.sin(a) + y*math.cos(a)


def vehicle_point(pose, point):
    x, y = rotate(*point[:2], pose[2])
    return (x + pose[0], y + pose[1], point[2])


def pocket_xyz(pose, angle, slot):
    x, y = rotate(G.TRAY_RADIUS, 0., angle + G.TRAY_CAD_ZERO + POCKET_ANGLES[slot])
    return vehicle_point(pose, (x, y + G.TRAY_AXIS[1], G.TRAY_Z))


def grip_xyz(snap):
    joints = {k: v["position"] for k, v in snap["joints"].items()}
    rig.validate(snap["pose"], snap["wheel_deg"], snap["pod_deg"], joints)
    local = rig.tool_center_local(joints["gimbal_deg"], joints["lift_mm"], joints["extend_mm"])
    x, y, z = vehicle_point(snap["pose"], local)
    return (x, y, z-GRIP_HEIGHT)


def touches(point, target):
    return (math.dist(point[:2], target[:2]) <= XY_TOL
            and abs(point[2] - target[2]) <= Z_TOL)


def footprint_gap(pose, center, half):
    """有向车体矩形与场地轴对齐矩形的分离轴间隙下界，mm。非正表示相交。"""
    x, y, angle = pose
    dx, dy = center[0]-x, center[1]-y
    c, s = math.cos(math.radians(angle)), math.sin(math.radians(angle))
    # 接口契约车体 287.52 × 280，额外计入后盘 y=-150 的伸出量。
    dx -= 5*s
    dy += 5*c
    a, b = 143.76, 145.
    w, h = half
    return max(abs(dx) - w - a*abs(c) - b*abs(s),
               abs(dy) - h - a*abs(s) - b*abs(c),
               abs(dx*c+dy*s) - a - w*abs(c) - h*abs(s),
               abs(dy*c-dx*s) - b - w*abs(s) - h*abs(c))


MARKERS = [((x, y), (225., 225.)) for x in (-425., 425.) for y in (-425., 425.)]
MARKERS += [(G.FIELD_STORAGE_CENTER, (75., 290.)), (G.FIELD_ROUGH_CENTER, (290., 75.))]


def raw_offset(value):
    try:
        xy = tuple(map(float, value.replace("，", ",").split(",")))
        if len(xy) == 2 and math.hypot(*xy) <= 60.:
            return xy
    except ValueError:
        pass
    raise ValueError("原料盘偏移填右,前，合计不超过 60 mm")


def validate_scene(task, order):
    """赛题场景与决策解析相互独立。order 是每批三个槽的取料序号。"""
    if not re.fullmatch(r"[1-6]{3}\+[1-3]{3}\+[1-6]{3}\+[1-3]{3}", task):
        raise ValueError("任务码需要两组颜色和两组环号")
    first, rough1, second, rough2 = task.split("+")
    if len(set(first)) != 3 or set(first) != set(second):
        raise ValueError("两批需使用相同的三种不同颜色")
    slots = order.split("+")
    if len(slots) != 2 or any(sorted(row) != list("123") for row in [rough1, rough2, *slots]):
        raise ValueError("两批环号和摆盘顺序均须为 123 的排列")


class World:
    def __init__(self, sim, fail_first=False, clockwise=False, task=G.TASK, order="123+123",
                 raw_stop_s=4.):
        validate_scene(task, order)
        if not math.isfinite(raw_stop_s) or raw_stop_s <= 0:
            raise ValueError("原料盘停留时间必须为有限正数")
        self.raw_stop_s = raw_stop_s
        self.task = task
        self.order = order.split("+")
        self.sim = sim
        self.station = "home"
        self.batch = -1
        self.raw = {}
        self.tray = {}
        self.rough = {}
        self.temp = {1: [], 2: [], 3: []}
        self.placed_xyz = {}
        self.held = None
        self.raw_since = None
        self.raw_offset = (0., 0.)
        self.raw_phase_s = 0.
        self.fail_first = fail_first
        self.direction = -1 if clockwise else 1
        self.failed_attempts = 0
        self.picked = 0
        self.closed = True
        self.last_pose = None
        self.min_gap = math.inf
        self.events = []
        self.raw_grips = []
        self.fingers = FingerGuard()
        self.colors, self.rings = [], []
        groups = task.split("+")
        for i in (0, 2):
            self.colors.append(tuple(map(int, groups[i])))
            self.rings.append(tuple(map(int, groups[i+1])))
        self.load_raw()

    def load_raw(self):
        if self.raw or self.batch >= 1:
            raise RuntimeError("原料盘批次错误")
        self.batch += 1
        for position, number in enumerate(self.order[self.batch]):
            slot = int(number)-1
            self.raw[position] = Block(self.batch, slot, self.colors[self.batch][slot])

    def depart(self):
        if self.held:
            raise RuntimeError("夹持物块转场")
        if self.station == "raw" and (self.raw or len(self.tray) != 3):
            raise RuntimeError("原料未装完")
        if self.station == "temp" and self.batch == 0:
            self.load_raw()
        self.station = "moving"

    def arrive(self, station, now):
        self.station = station
        if station == "raw" and self.raw_since is None:
            self.raw_since = now - self.raw_phase_s

    def raw_xyz(self, slot, now):
        # 匀速阶段 8 s/圈，停留时间仅供场地使用，不能传给抓取控制器。
        elapsed = self.raw_phase_s if self.raw_since is None else max(0., now - self.raw_since)
        count, phase = divmod(elapsed, self.raw_stop_s + 8./3.)
        steps = count + max(0., phase - self.raw_stop_s) * 3./8.
        x, y = rotate(0., -100., 120.*(self.direction*steps - slot))
        return (G.RAW_CENTER[0]+self.raw_offset[0]+x, G.RAW_CENTER[1]+self.raw_offset[1]+y,
                G.GROUND_Z+G.RAW_HEIGHT)

    def clearance(self, pose):
        if self.last_pose == pose:
            return
        self.last_pose = pose
        for center, half in MARKERS:
            gap = footprint_gap(pose, center, half)
            self.min_gap = min(self.min_gap, gap)
            if gap <= 0:
                raise RuntimeError(f"车体与地标 {center} 相交，车体位姿 {pose}")
        for xyz in self.placed_xyz.values():
            if footprint_gap(pose, xyz[:2], (G.BLOCK_RADIUS, G.BLOCK_RADIUS)) <= 0:
                raise RuntimeError(f"车体碰到已放物料 {xyz}")

    def sources(self, snap, now):
        for slot, block in self.raw.items():
            yield "raw", slot, block, self.raw_xyz(slot, now)
        for slot, block in self.rough.items():
            yield "rough", slot, block, self.placed_xyz[block]
        for slot, block in self.tray.items():
            yield "tray", slot, block, self.pocket(snap, slot)

    @staticmethod
    def pocket(snap, slot):
        return pocket_xyz(snap["pose"], snap["joints"]["tray_deg"]["position"], slot)

    def close(self, snap, now, grip):
        for origin, slot, block, xyz in self.sources(snap, now):
            if not touches(grip, xyz):
                continue
            if origin == "raw" and self.fail_first and self.failed_attempts == 0:
                break
            if origin == "tray":
                self.check_transfer(snap, grip)
            self.held = getattr(self, origin).pop(slot)
            if origin == "raw" and self.raw_since is not None:
                # 仅供赛后核对同一次停顿抓了几件，禁止反馈给控制器。
                elapsed = now - self.raw_since
                stop, phase = divmod(elapsed, self.raw_stop_s + 8./3.)
                self.raw_grips.append(dict(block=block.name, stop=int(stop), phase_s=round(phase, 3)))
            self.placed_xyz.pop(block, None)
            self.log("grip", block, origin, slot)
            return
        if self.station == "raw":
            self.failed_attempts += 1
            print("[contact] 空抓", grip, flush=True)
        else:
            raise RuntimeError(f"{self.station} 夹爪闭合处没有物块 {grip}")

    @staticmethod
    def check_transfer(snap, grip):
        target = vehicle_point(snap["pose"], (0., -124., G.TRAY_Z))
        if math.dist(grip, target) > 2. or not snap["joints"]["tray_deg"]["reached"]:
            raise RuntimeError("交接点偏移或后盘未到位")

    def release(self, snap, grip):
        block = self.held
        for slot in range(3):
            if not touches(grip, self.pocket(snap, slot)):
                continue
            self.check_transfer(snap, grip)
            if slot in self.tray:
                raise RuntimeError("后盘槽已占用")
            if self.station == "raw":
                if block.slot != self.picked % 3:
                    raise RuntimeError("原料抓取顺序错误")
                self.picked += 1
            self.tray[slot] = block
            self.held = None
            self.log("release", block, "tray", slot)
            return
        if self.station not in ("rough", "temp"):
            raise RuntimeError(f"物块未放入后盘 {grip}")
        if self.station == "rough":
            ring = self.rings[block.batch][block.slot]
            if ring in self.rough or len(self.rough) != block.slot:
                raise RuntimeError("粗加工顺序或位置错误")
            target = G.ring_xyz("rough", ring)
        else:
            ring = self.rings[0][self.colors[0].index(block.color)]
            stack = self.temp[ring]
            if len(stack) != block.batch or (stack and stack[0].color != block.color):
                raise RuntimeError("暂存码垛错误")
            target = G.ring_xyz("temp", ring)
            if stack:
                x, y, z = self.placed_xyz[stack[0]]
                target = (x, y, z + G.BLOCK_HEIGHT)
        if not touches(grip, target):
            raise RuntimeError(f"放置偏差过大 {grip} → {target}")
        self.placed_xyz[block] = (*grip[:2], target[2])
        if self.station == "rough":
            self.rough[ring] = block
        else:
            self.temp[ring].append(block)
        self.held = None
        self.log("release", block, self.station, ring)

    def log(self, event, block, station, slot):
        self.events.append((event, block.name, station, slot))
        print("[contact]", *self.events[-1], flush=True)

    def tick(self, now):
        snap = self.sim.snapshot()
        self.clearance(snap["pose"])
        jaw = snap["joints"]["jaw_deg"]
        # 不把检测结果反馈给控制器。检查在 close() 改变归属之前进行。
        if self.station not in ("raw", "rough", "temp"):
            self.fingers.previous.clear()
            self.closed = jaw["position"] < 2.
            return
        snap["station"] = self.station
        others = [(b.name, xyz) for _, _, b, xyz in self.sources(snap, now)]
        others.extend((b.name, self.placed_xyz[b]) for stack in self.temp.values() for b in stack)
        grip = grip_xyz(snap)
        self.fingers.scene(snap, grip, others)
        if self.closed and jaw["position"] >= 12.:
            self.closed = False
            if self.held:
                self.release(snap, grip)
        elif not self.closed and jaw["position"] <= 1.:
            self.closed = True
            self.close(snap, now, grip)

    def blocks(self, now):
        def entry(block, xyz):
            return {"id": block.name, "xyz": xyz, "rgb": RGB[block.color]}

        snap = self.sim.snapshot()
        out = [entry(b, xyz) for _, _, b, xyz in self.sources(snap, now)]
        for stack in self.temp.values():
            out.extend(entry(b, self.placed_xyz[b]) for b in stack)
        if self.held:
            out.append(entry(self.held, grip_xyz(snap)))
        return out

    def result(self):
        if (self.station != "home" or self.tray or self.rough or self.raw or self.held
                or self.picked != 6 or len(self.events) != 48
                or any(len(stack) != 2 for stack in self.temp.values())):
            raise RuntimeError("比赛结束时物块流转或工位未完成")
        return [self.task, self.picked, sum(map(len, self.temp.values()))]
