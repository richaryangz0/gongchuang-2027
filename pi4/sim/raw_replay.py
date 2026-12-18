"""生成独立的近点回放。只接收已采集的相机帧和实验记录。"""
import base64
import json
from pathlib import Path

import cv2

from raw_alignment import reach_margin


class Replay:
    def __init__(self):
        self.images = []
        self.cases = {}

    def frame(self, bgr):
        thumb = cv2.resize(bgr, (480, 270), interpolation=cv2.INTER_AREA)
        ok, encoded = cv2.imencode(".jpg", thumb, [cv2.IMWRITE_JPEG_QUALITY, 78])
        if not ok:
            raise RuntimeError("回放缩略图编码失败")
        self.images.append(base64.b64encode(encoded).decode("ascii"))

    def save(self, name, rows, summary=None):
        if len(rows) != len(self.images):
            raise RuntimeError("回放帧与记录数量不一致")
        self.cases[name] = dict(rows=rows, images=self.images, summary=summary)
        self.images = []

    def write(self, output, filtered):
        data = dict(cases=self.cases, filtered=filtered,
                    margins=[round(reach_margin(*bounds)[0], 2)
                             for bounds in ((0, 0), (2, 1), (2, 1.5))])
        template = Path(__file__).with_name("raw_replay.html").read_text(encoding="utf-8")
        blob = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")
        output.write_text(template.replace("/*DATA*/null", blob), encoding="utf-8")
