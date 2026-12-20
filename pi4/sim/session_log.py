"""本地记录格式。原始上行字节、主机收包时刻和成对 JPEG，采集线程不等待磁盘。"""
import bisect
from contextlib import contextmanager
import json
import math
from pathlib import Path
from queue import Queue, Full
import shutil
import struct
from tempfile import TemporaryDirectory
from threading import Thread

PAIR = struct.Struct("<dIII")  # 主机单调秒，元数据、下视、后视字节数
RX = struct.Struct("<dI")


class Recorder:
    def __init__(self, folder, meta):
        self.path = Path(folder)
        self.path.mkdir(parents=True, exist_ok=False)
        (self.path/"session.json").write_text(
            json.dumps(dict(meta, version=2, centering_observations=True, half_centering=True)),
            encoding="utf-8")
        self.queue = Queue(maxsize=256)
        self.complete = False
        self.error = None
        self.worker = Thread(target=self._write, daemon=True)
        self.worker.start()

    @contextmanager
    def motion_log(self):
        """仅 PTY 比赛使用。子进程退出后归档，再由 close 写入清单。"""
        # SerialNodeV2 在收发线程内同步刷日志。不要让 /mnt/d 的录像写入
        # 延迟阻塞会话续命。保留原始字节和异常退出时已经刷出的部分。
        with TemporaryDirectory(prefix="gc-match-") as temp:
            log = Path(temp) / "motion.evlog"
            try:
                yield log
            finally:
                if log.is_file() or self.complete:
                    try:
                        with log.open("rb") as src, (self.path/log.name).open("xb") as dst:
                            shutil.copyfileobj(src, dst)
                    except OSError:
                        self.complete = False
                        raise

    def _write(self):
        try:
            with (self.path/"cameras.bin").open("xb") as images, \
                    (self.path/"wire.bin").open("xb") as wire, \
                    (self.path/"arrival.bin").open("xb") as arrival, \
                    (self.path/"vision.jsonl").open("xb") as vision:
                while True:
                    item = self.queue.get()
                    if item is None:
                        return
                    if isinstance(item, bytes):
                        vision.write(item)
                    elif len(item) == 2:
                        stamp, data = item
                        wire.write(data)
                        arrival.write(RX.pack(stamp, len(data)))
                    else:
                        stamp, info, top, rear = item
                        images.write(PAIR.pack(stamp, len(info), len(top), len(rear)))
                        images.write(info)
                        images.write(top)
                        images.write(rear)
        except Exception as exc:
            self.error = exc

    def _submit(self, item):
        if self.error:
            raise self.error
        try:
            self.queue.put_nowait(item)
        except Full:
            raise RuntimeError("录制磁盘积压，停止本次录制，不能保证数据完整")

    def observation(self, result):
        self._submit(observation_line(result))

    def wire(self, stamp, data):
        if data:
            self._submit((stamp, data))

    def pair(self, stamp, mode, station, top, rear, **details):
        info = json.dumps(dict(details, mode=mode, station=station)).encode("utf-8")
        if len(info) > 16384 or not (0 < len(top) <= 8000000 and 0 < len(rear) <= 8000000):
            raise ValueError("双摄数据尺寸错误")
        self._submit((stamp, info, top, rear))

    def close(self):
        while self.worker.is_alive():
            try:
                self.queue.put(None, timeout=.2)
                break
            except Full:
                continue
        self.worker.join()
        if self.error:
            raise self.error
        sizes = {name: (self.path/name).stat().st_size for name in LOG_FILES
                 if (self.path/name).is_file()}
        (self.path/"manifest.json").write_text(
            json.dumps(dict(complete=self.complete, sizes=sizes)), encoding="utf-8")


LOG_FILES = ("vision.jsonl", "cameras.bin", "wire.bin", "arrival.bin", "params.json",
             "decision.jsonl", "motion.evlog")


def observation_line(result, centering=True):
    # 比对视觉线上发出的文本和供工位动作使用的测量。坐标只保留到微米，避免浮点尾差。
    value = result.measure
    if isinstance(value, tuple):
        value = [round(float(v), 3) for v in value]
    elif isinstance(value, float):
        value = round(float(value), 3)
    if centering and result.mode == "centering":
        point = None if result.center_mm is None else [round(float(x), 3) for x in result.center_mm]
        value = [int(result.color), point, round(float(result.block_conf), 4)]
    return (json.dumps([result.stamp, result.mode, result.lines, value]) + "\n").encode()


def check_record(folder):
    manifest = json.loads((folder/"manifest.json").read_text(encoding="utf-8"))
    for name in LOG_FILES:
        size = manifest["sizes"].get(name)
        path = folder/name
        if (path.stat().st_size if path.is_file() else None) != size:
            raise ValueError(f"记录文件缺失或长度不符 {name}")
    return manifest["complete"]


def arrivals(folder):
    """校验主机收到的分块与原始字节流一一对应。主机间隔不能当作 MCU 采样时间。"""
    total = count = 0
    prev, gap = None, 0.
    with (folder/"arrival.bin").open("rb") as f:
        while chunk := f.read(RX.size):
            if len(chunk) != RX.size:
                raise ValueError("收包记录截断")
            stamp, n = RX.unpack(chunk)
            if not n or not math.isfinite(stamp) or (prev is not None and stamp < prev):
                raise ValueError("收包记录时间或长度异常")
            if prev is not None:
                gap = max(gap, stamp-prev)
            prev = stamp
            count += 1
            total += n
    if total != (folder/"wire.bin").stat().st_size:
        raise ValueError("收包记录与原始上行字节数不符")
    return dict(chunks=count, bytes=total, max_gap_ms=round(1000*gap, 2))


def pair_header(f, prev):
    data = f.read(PAIR.size)
    if not data:
        return None
    if len(data) != PAIR.size:
        raise ValueError("双摄记录头截断")
    stamp, meta_len, a, b = PAIR.unpack(data)
    if not math.isfinite(stamp) or (prev is not None and stamp <= prev):
        raise ValueError("双摄时间戳异常")
    if not (0 < meta_len <= 16384 and 0 < a <= 8000000 and 0 < b <= 8000000):
        raise ValueError("双摄记录长度错误")
    return stamp, meta_len, a, b


def read_pair(f, header):
    stamp, meta_len, a, b = header
    info = json.loads(f.read(meta_len))
    top, rear = f.read(a), f.read(b)
    if len(top) != a or len(rear) != b:
        raise ValueError("双摄图像截断")
    return stamp, info, top, rear


def pairs(folder):
    prev = None
    with (folder/"cameras.bin").open("rb") as f:
        while header := pair_header(f, prev):
            prev = header[0]
            yield read_pair(f, header)


def is_centering(stage):
    return bool(stage and stage.startswith(("高位移车对中", "高位对中")))


class PairIndex:
    """Windows 按需读取同拍 3D 和双路画面。内存仅随帧数增长，不缓存视频。"""
    def __init__(self, folder):
        self.complete = check_record(folder)
        self.settings = json.loads((folder/"session.json").read_text(encoding="utf-8"))
        self.chapters = {}
        self.center_origins = {}
        self.path = folder/"cameras.bin"
        self.stamps, self.offsets = [], []
        size = self.path.stat().st_size
        with self.path.open("rb") as f:
            prev = last_pose = origin = None
            was_centering = False
            while header := pair_header(f, prev):
                stamp, meta_len, a, b = header
                self.stamps.append(stamp)
                self.offsets.append(f.tell()-PAIR.size)
                # 只读元数据定位关键帧，不预解码相机图像。转向取首次明显原地转动。
                scene = json.loads(f.read(meta_len)).get("scene", {})
                stage, pose = scene.get("stage"), scene.get("pose")
                index = len(self.stamps)-1
                centering = is_centering(stage)
                if centering and not was_centering:
                    origin = pose[:2] if pose else None
                    key = "二批对中" if "高位对中" in self.chapters else "高位对中"
                    self.chapters.setdefault(key, index)
                # 拖动、跳章或倒放仍使用这一段首帧的车中心，绝不改写录像。
                if centering and origin is not None:
                    self.center_origins[index] = origin
                was_centering = centering
                if stage in ("远程读码", "夹爪闭合", "后盘换位", "抬升校验", "追踪下一位"):
                    self.chapters.setdefault(stage, index)
                if scene.get("pick", {}).get("failure"):
                    self.chapters.setdefault("首次失败", self.at(max(0., stamp-self.stamps[0]-1.5)))
                    if scene["pick"]["failure"] == "抬升判空":
                        self.chapters.setdefault("抬升判空", self.at(max(0., stamp-self.stamps[0]-1.5)))
                if (pose and last_pose and math.dist(pose[:2], last_pose[:2]) < 1. and
                        abs(math.remainder(pose[2]-last_pose[2], 360.)) > 15.*(stamp-prev)):
                    self.chapters.setdefault("原地转向", index-1)
                prev, last_pose = stamp, pose
                if f.seek(a+b, 1) > size:
                    raise ValueError("双摄图像截断")
        if not self.stamps:
            raise ValueError("该记录没有图像")
        self.duration = self.stamps[-1]-self.stamps[0]
        # 最后一条显示指令可能晚于最后一帧相机。单独显示终场命令，保留采集帧原样。
        self.final_display = None
        if self.complete and (folder/"decision.jsonl").is_file():
            with (folder/"decision.jsonl").open(encoding="utf-8") as trace:
                last = None
                for last in trace:
                    pass
            if last:
                for line in json.loads(last)[1]:
                    if line.startswith("show_stats "):
                        self.final_display = line.split()[2:]

    def at(self, seconds):
        return max(0, bisect.bisect_right(self.stamps, self.stamps[0]+seconds)-1)

    def frame(self, index):
        with self.path.open("rb") as f:
            f.seek(self.offsets[index])
            return read_pair(f, pair_header(f, None))
