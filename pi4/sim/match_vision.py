"""异步双摄像头节点。单个在途帧，避免检测积压挤占串口时钟。"""
from cameras import SyntheticCapture, TOP_FOCAL
from workcell import WorkcellVision
import geometry as G


class VisionNode:
    def __init__(self, args, obs, cmd, send_view):
        self.args, self.obs, self.cmd = args, obs, cmd
        self.send_view = send_view
        self.vision = WorkcellVision(SyntheticCapture("top", G.TASK, TOP_FOCAL),
                                     SyntheticCapture("rear", G.TASK, args.rear_focal),
                                     TOP_FOCAL, bool(args.viewer_port or args.capture_dir))
        self.pending = None
        self.votes = []
        self.next_image = 0.
        self.saved = set()
        self.missed_color = None

    def capture(self, mode, snap, stamp):
        self.vision.top.snap = self.vision.rear.snap = snap
        return self.vision.read(mode, snap["station"], stamp)

    def tick(self, worker, now, arm, station, snapshot):
        mode = arm.step.watch if arm.step else ""
        if not arm.step and (station in ("raw", "rough") or
                             (station == "temp" and arm.batch == 2)):
            mode = "near"
        measurement = None
        if self.pending and self.pending.done():
            result = self.pending.result()
            self.pending = None
            if result.preview:
                self.send_view(b"V"+result.preview)
            if (mode and result.mode == mode and result.stamp >= arm.started
                    and now-result.stamp < .5):
                measurement = self.deliver(result, station)
        if not self.pending and now >= self.next_image and (mode or self.args.viewer_port):
            self.pending = worker.submit(self.capture, mode, snapshot(now), now)
            self.next_image = now + (.085 if mode else .125)
        return measurement

    def deliver(self, result, station):
        mode, measurement = result.mode, result.measure
        # 空抓后不在同一次停顿的尾部抢抓。等近点换块或该块转出画面。
        if mode == "near" and station == "raw" and self.missed_color:
            if self.missed_color == result.color:
                return None
            self.missed_color = None
        if measurement is not None and self.args.capture_dir and mode not in self.saved:
            self.saved.add(mode)
            name = mode.replace(":", "-")
            (self.args.capture_dir / f"{name}.jpg").write_bytes(result.preview)
        if mode in ("qr", "ring", "stack", "verify", "near") and result.lines:
            self.obs.sendall(("\n".join(result.lines) + "\n").encode("ascii"))
        if mode == "near":
            self.cmd.sendall(f"grasp_found {int(measurement is not None)}\n".encode("ascii"))
        if mode == "verify":
            if measurement is None or (self.votes and measurement != self.votes[-1]):
                self.votes.clear()
            if measurement is not None:
                self.votes.append(measurement)
            if len(self.votes) < 6:
                return None
            if not measurement:
                self.missed_color = self.vision.grip_color
        else:
            self.votes.clear()
        return measurement
