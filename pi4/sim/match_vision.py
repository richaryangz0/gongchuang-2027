"""异步双摄像头节点。单个在途帧，避免检测积压挤占串口时钟。"""
import random

from cameras import SyntheticCapture
from relative_motion import NearCalibration
from workcell import WorkcellFeedback, WorkcellVision, preview_pair


class VisionNode(WorkcellFeedback):
    def __init__(self, args, obs, cmd, send_view):
        self.args = args
        self.send_view = send_view
        vision = WorkcellVision(SyntheticCapture("top", args.task_code, args.top_focal),
                                 SyntheticCapture("rear", args.task_code, args.rear_focal),
                                 args.top_focal, bool(args.viewer_port or args.capture_dir),
                                 getattr(args, "near", NearCalibration()))
        super().__init__(vision, obs, cmd)
        self.acquiring = self.detecting = None
        self.preview = None
        self.next_detection = 0.
        self.received = self.dropped = 0
        self.first_stamp = self.last_stamp = None
        self.max_gap = 0.
        self.rng = random.Random(args.seed)
        self.recorder = args.recorder
        self.next_image = 0.
        self.saved = set()

    def capture_rear(self, snap):
        self.vision.rear.snap = snap
        return self.vision.rear.read()

    def capture(self, mode, snap, stamp, rear_frame):
        self.vision.top.snap = snap
        ok_top, top = self.vision.top.read()
        ok_rear, rear = rear_frame.result()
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

    def tick(self, worker, now, arm, station, snapshot, servo=None):
        mode = "centering" if servo else self.mode(arm, station)
        measurement = None
        if self.detecting and self.detecting.done():
            result = self.detecting.result()
            self.detecting = None
            if self.preview and self.preview[0] == result.stamp and result.preview:
                self.preview = (result.stamp, result.preview)
            if (mode and result.mode == mode and result.stamp >= arm.started
                    and now-result.stamp < .5):
                # 移车期间只走补偿自运动的通道，禁发原始像素判向和抓取许可。
                measurement = result if servo else self.deliver(result, station)
                if station == "raw" and mode.startswith("block:") and 0 <= now-result.stamp < .18:
                    arm.observe_target(result.stamp, result.color, result.center_mm)
                self.save(result)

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
                # 停盘时间有限。定位与夹持前测量用每个可用新帧，仍最多一个检测在途。
                urgent = site == "raw" and tag.partition(":")[0] in ("centering", "near", "block", "baseline")
                self.next_detection = stamp + (0. if urgent else .075)
            if self.recorder:
                self.recorder.pair(stamp, tag if detect else "", site, top_jpg, rear_jpg, scene=snap)
        if not self.acquiring and now >= self.next_image and (mode or self.args.viewer_port
                                                               or self.recorder):
            self.next_image = now + .05  # 开关窗口不改变相机采样周期
            if self.rng.random() < self.args.camera_drop:
                self.dropped += 1
            else:
                # 同一曝光快照只读共享。先排后摄，再排下视，任一时刻最多一对在途。
                snap = snapshot(now)
                rear = worker.submit(self.capture_rear, snap)
                self.acquiring = worker.submit(self.capture, mode, snap, now, rear)
        return measurement

    def save(self, result):
        mode, measurement = result.mode, result.measure
        if measurement is not None and self.args.capture_dir and mode not in self.saved:
            self.saved.add(mode)
            name = mode.replace(":", "-")
            (self.args.capture_dir / f"{name}.jpg").write_bytes(result.preview)
