"""异步双摄像头节点。单个在途帧，避免检测积压挤占串口时钟。"""
from cameras import SyntheticCapture
from workcell import WorkcellVision, preview_pair
import random


class VisionNode:
    def __init__(self, args, obs, cmd, send_view):
        self.args, self.obs, self.cmd = args, obs, cmd
        self.send_view = send_view
        self.vision = WorkcellVision(SyntheticCapture("top", args.task_code, args.top_focal),
                                     SyntheticCapture("rear", args.task_code, args.rear_focal),
                                     args.top_focal, bool(args.viewer_port or args.capture_dir))
        self.acquiring = self.detecting = None
        self.preview = None
        self.next_detection = 0.
        self.received = self.dropped = 0
        self.first_stamp = self.last_stamp = None
        self.max_gap = 0.
        self.rng = random.Random(args.seed)
        self.recorder = args.recorder
        self.votes = []
        self.next_image = 0.
        self.saved = set()
        self.missed_color = None

    def capture(self, mode, snap, stamp):
        self.vision.top.snap = self.vision.rear.snap = snap
        ok_top, top = self.vision.top.read()
        ok_rear, rear = self.vision.rear.read()
        if not ok_top or not ok_rear:
            raise RuntimeError("双相机取帧失败")
        jpeg = preview_pair(top, rear) if self.args.viewer_port else None
        return (stamp, mode, snap, top, rear, jpeg,
                self.vision.top.jpeg, self.vision.rear.jpeg)

    def detect(self, top, rear, mode, site, stamp):
        result = self.vision.process(top, rear, mode, site, stamp)
        if self.recorder:
            self.recorder.observation(result)
        return result

    def stats(self):
        duration = (self.last_stamp or 0.) - (self.first_stamp or 0.)
        return dict(pairs=self.received, dropped=self.dropped,
                    fps=round((self.received-1)/duration, 1) if duration else 0.,
                    max_gap_ms=round(self.max_gap*1000, 1))

    def tick(self, worker, now, arm, station, snapshot):
        mode = arm.step.watch if arm.step else ""
        if not arm.step and (station in ("raw", "rough") or
                             (station == "temp" and arm.batch == 2)):
            mode = "near"
        measurement = None
        if self.detecting and self.detecting.done():
            result = self.detecting.result()
            self.detecting = None
            if self.preview and self.preview[0] == result.stamp and result.preview:
                self.preview = (result.stamp, result.preview)
            if (mode and result.mode == mode and result.stamp >= arm.started
                    and now-result.stamp < .5):
                measurement = self.deliver(result, station)
        if self.acquiring and self.acquiring.done():
            stamp, tag, snap, top, rear, jpeg, top_jpg, rear_jpg = self.acquiring.result()
            site = snap["station"]
            self.acquiring = None
            if self.last_stamp is not None:
                self.max_gap = max(self.max_gap, stamp-self.last_stamp)
            else:
                self.first_stamp = stamp
            self.last_stamp = stamp
            self.received += 1
            if jpeg:
                # 只缓存一拍等待对应的标注。检测慢时照常送原图，不回插旧结果。
                if self.preview:
                    self.send_view(b"V"+self.preview[1])
                self.preview = (stamp, jpeg)
            detect = (tag and tag == mode and site == station and stamp >= arm.started
                      and stamp >= self.next_detection and self.detecting is None)
            if detect:
                self.detecting = worker.submit(self.detect, top, rear, tag, site, stamp)
                self.next_detection = stamp + .075
            if self.recorder:
                self.recorder.pair(stamp, tag if detect else "", site, top_jpg, rear_jpg, scene=snap)
        if not self.acquiring and now >= self.next_image and (mode or self.args.viewer_port
                                                               or self.recorder):
            self.next_image = now + (.05 if self.args.viewer_port else .08)
            if self.rng.random() < self.args.camera_drop:
                self.dropped += 1
            else:
                self.acquiring = worker.submit(self.capture, mode, snapshot(now), now)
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
