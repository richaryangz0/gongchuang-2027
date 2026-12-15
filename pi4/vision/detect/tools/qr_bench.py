#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""二维码离线统计。用 --vote 回放同目录同前缀的连续编号图片，详见 README.md。"""
import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import dataclass
import math
import os
from pathlib import Path
import shutil
import sys

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import detect_qr  # noqa: E402

EXTS = (".png", ".jpg", ".jpeg", ".bmp")


def split_frame(path, sep):
    stem = Path(path).stem
    prefix, _, index = stem.rpartition(sep)
    if prefix and index.isascii() and index.isdigit():
        return prefix, int(index)
    # 兼容工况目录下的 001.png、002.png。
    if stem.isascii() and stem.isdigit():
        return "", int(stem)
    return stem, None


def group_of(path, root, depth, sep):
    rel = Path(os.path.relpath(path, root))
    if depth and rel.parent.parts:
        return "/".join(rel.parent.parts[:depth])
    return split_frame(rel, sep)[0] or rel.parent.as_posix()


@dataclass
class Frame:
    path: Path
    t_ms: float | None = None
    visible: str = ""
    reason: str = ""
    text: str = ""
    box: bool = False
    ms: float | None = None
    level: int = -1


def read_metadata(filename, frames):
    seen = set()
    with open(filename, encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream, strict=True):
            key = row.get("path")
            if key not in frames or key in seen:
                raise ValueError(f"标注中存在未知或重复图片 {key!r}")
            seen.add(key)
            frame = frames[key]
            frame.reason = row.get("reason") or ""
            frame.visible = row.get("visible") or ""
            if frame.visible not in ("0", "1", ""):
                raise ValueError(f"{key} 的 visible 必须为 0、1 或空")
            if row.get("t_ms"):
                frame.t_ms = float(row["t_ms"])
                if not math.isfinite(frame.t_ms) or frame.t_ms < 0:
                    raise ValueError(f"{key} 的 t_ms 必须为非负有限数")
    if len(seen) != len(frames):
        raise ValueError("标注必须覆盖每张输入图，可留空未知字段")


def measure(frame, root):
    try:
        data = np.fromfile(root / frame.path, dtype=np.uint8)
        image = cv2.imdecode(data, cv2.IMREAD_COLOR) if data.size else None
    except (OSError, cv2.error):
        image = None
    if image is None:
        return
    frame.text, pts, frame.ms, frame.level = detect_qr.decode_qr(image, retry=True)
    # decode_qr 失败会丢弃角点。独立补测原图定位，不把补测耗时混入解码耗时。
    if pts is None:
        hit, pts = cv2.QRCodeDetector().detect(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        if not hit:
            return
    if pts is not None and pts.size == 8 and np.isfinite(pts).all():
        corners = np.asarray(pts, dtype=np.float32).reshape(4, 2)
        frame.box = cv2.isContourConvex(corners) and cv2.contourArea(corners) > 0


def success(frame, expect):
    return bool(frame.text) and (expect is None or frame.text == expect)


def percent(ok, total):
    return f"{100 * ok / total:.1f}%"


def frame_stats(frames, expect):
    ok = sum(success(f, expect) for f in frames)
    decoded = sum(bool(f.text) for f in frames)
    levels = Counter(f.level for f in frames if success(f, expect))
    ms = [f.ms for f in frames if f.ms is not None]
    retry = "/".join(map(str, [levels[0], levels[1], levels[2], len(frames) - ok]))
    labels = [f.visible for f in frames if f.visible]
    return [len(frames), ok, percent(ok, len(frames)), sum(f.box for f in frames),
            decoded - ok if expect else "-", len(ms) - decoded, len(frames) - len(ms),
            f"{labels.count('1')}/{len(labels)}" if labels else "-",
            f"{np.mean(ms):.1f}/{np.percentile(ms, 95):.1f}" if ms else "-", retry]


def trials(frames, sep, timeout):
    runs = defaultdict(dict)
    for frame in frames:
        prefix, index = split_frame(frame.path, sep)
        if index is None:
            raise ValueError(f"投票需要数字帧号，无法排序 {frame.path}")
        run = runs[frame.path.parent, prefix]
        if index in run:
            raise ValueError(f"同次连拍帧号重复 {frame.path}")
        run[index] = frame
    for (folder, prefix), run in sorted(runs.items()):
        sequence = sorted(run.items())
        times = [f.t_ms for _, f in sequence if f.t_ms is not None]
        if times or timeout is not None:
            if len(times) != len(run) or any(b <= a for a, b in zip(times, times[1:])):
                raise ValueError(f"{folder}/{prefix} 需要完整且按帧号严格递增的 t_ms")
        yield (folder / prefix).as_posix(), sequence


def vote(sequence, expect, timeout):
    voter = detect_qr.QrVoter()
    first = next((f.t_ms for _, f in sequence if f.text == expect), None)
    previous = sequence[0][0] - 1
    for index, frame in sequence:
        if timeout is not None and frame.t_ms > timeout:
            return first, None, "超时"
        # 缺号和坏图都占窗口，不能把相距很远的成功帧拼成一次通过。
        for _ in range(min(index - previous - 1, voter.n)):
            voter.push("")
        previous = index
        result = voter.push(frame.text)
        if result:
            return first, frame.t_ms, "通过" if result == expect else "误锁"
    expired = timeout is not None and sequence[-1][1].t_ms >= timeout
    return first, None, "超时" if expired else "未锁定"


def vote_stats(results, timeout):
    counts = Counter(row[-1] for row in results)
    return [len(results), counts["通过"], percent(counts["通过"], len(results)),
            counts["误锁"], counts["超时"] if timeout is not None else "-", counts["未锁定"]]


def table(headers, rows):
    def cell(value):
        if value is None:
            return "-"
        if isinstance(value, float) and value.is_integer():
            return str(int(value))
        return str(value).replace("|", r"\|").replace("\n", " ")

    def line(values):
        return "| " + " | ".join(map(cell, values)) + " |"

    return "\n".join([line(headers), line(["---"] * len(headers)), *map(line, rows)])


def evaluate(args):
    root = args.dir
    if not root.is_dir():
        raise ValueError(f"目录不存在 {root}")
    frames = {}
    for folder, dirs, names in os.walk(root, onerror=raise_error):
        dirs.sort()
        if Path(folder) == root and "failures" in dirs:
            dirs.remove("failures")
        for name in sorted(names):
            path = (Path(folder) / name).relative_to(root)
            if path.suffix.lower() in EXTS:
                frames[path.as_posix()] = Frame(path)
    if not frames:
        raise ValueError(f"目录里没有输入图片 {root}")
    if args.metadata:
        read_metadata(args.metadata, frames)
    groups = defaultdict(list)
    for frame in frames.values():
        group = group_of(root / frame.path, root, args.group_depth, args.separator)
        groups[group].append(frame)

    runs = {}
    if args.vote:
        for group, batch in groups.items():
            runs[group] = list(trials(batch, args.separator, args.timeout_ms))

    for frame in frames.values():
        measure(frame, root)
        if not success(frame, args.expect) and not args.no_failures:
            dst = root / "failures" / frame.path
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(root / frame.path, dst)

    rows = [[g, *frame_stats(groups[g], args.expect)] for g in sorted(groups)]
    rows.append(["TOTAL", *frame_stats(frames.values(), args.expect)])
    passed = all(success(f, args.expect) for f in frames.values())
    report = [
        "# QR bench",
        f"目录 `{root}`，期望原文 `{args.expect or '未指定，仅统计非空解码'}`，"
        f"分组深度 {args.group_depth}，分隔符 `{args.separator}`，OpenCV {cv2.__version__}",
        table(["工况", "总帧", "正确" if args.expect else "非空", "成功率", "码框",
               "误码", "未解出", "坏图", "可见/标注", "解码 ms 均值/p95", "重试 0/1/2/失败"], rows),
        "坏图计入总帧，不计解码耗时。码框按四角定位统计。横线表示无数据或未启用。",
    ]
    if args.vote:
        summary, details = [], []
        for g in sorted(runs):
            results = [[name, *vote(seq, args.expect, args.timeout_ms)] for name, seq in runs[g]]
            summary.append([g, *vote_stats(results, args.timeout_ms)])
            details.extend(results)
        summary.append(["TOTAL", *vote_stats(details, args.timeout_ms)])
        passed = passed and all(row[-1] == "通过" for row in details)
        report.extend([
            "## 连拍回放（5 帧内 3 票，按首次锁定判定）",
            (f"超时阈值 {args.timeout_ms} ms。" if args.timeout_ms else "未指定超时阈值。") +
            "时间取自采集标注，相对本轮开始。首个正确帧在全序列中查找，锁定仅看截止时刻内。",
            table(["工况", "轮数", "通过", "通过率", "误锁", "超时", "未锁定"], summary),
            table(["连拍", "首个正确帧 ms", "首次锁定帧 ms", "结果"], details),
        ])
    notes = [[f.path.as_posix(), f.reason] for f in frames.values() if f.reason]
    if notes:
        report.append(table(["图片", "人工备注"], notes))
    return passed, "\n\n".join(report)


def raise_error(error):
    raise error


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--dir", type=Path, required=True, help="图片目录")
    ap.add_argument("--expect", help="正确内容，省略时仅统计非空解码")
    ap.add_argument("--group-depth", type=int, default=0, help="前 N 级目录分组，0 按文件名")
    ap.add_argument("--separator", default="_", help="末尾数字帧号之前的分隔符")
    ap.add_argument("--out", type=Path, help="Markdown 报告路径")
    ap.add_argument("--no-failures", action="store_true", help="不复制失败样本")
    ap.add_argument("--vote", action="store_true", help="按目录和文件名前缀分别回放，需 --expect")
    ap.add_argument("--metadata", type=Path, help="人工标注 CSV，列为 path,t_ms,visible,reason")
    ap.add_argument("--timeout-ms", type=float, help="相对本轮开始的投票截止时间，需 --vote 和 t_ms")
    args = ap.parse_args(argv)
    if args.group_depth < 0 or not args.separator or args.expect == "":
        ap.error("分组深度不能为负，分隔符和期望文本不能为空")
    if args.vote and not args.expect:
        ap.error("--vote 需要 --expect")
    if args.timeout_ms is not None and (
            not args.vote or not args.metadata or not math.isfinite(args.timeout_ms) or args.timeout_ms <= 0):
        ap.error("--timeout-ms 需要正的有限数、--vote 和 --metadata")
    if args.out and (args.out.suffix.lower() in EXTS or
                     args.metadata and args.out.resolve() == args.metadata.resolve()):
        ap.error("报告路径不能覆盖图片或标注")
    try:
        passed, report = evaluate(args)
        print(report)
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(report + "\n", encoding="utf-8")
        return 0 if passed else 1
    except (OSError, ValueError, csv.Error, cv2.error) as exc:
        print(f"QR bench 失败，{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
