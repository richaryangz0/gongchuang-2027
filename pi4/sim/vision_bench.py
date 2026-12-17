#!/usr/bin/env python3
"""原料工位双摄离线实验。只向 Pi 检测器提供图像，场景参数用于投影与评分。"""
import argparse
import csv
from itertools import product
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np

PI = Path(__file__).resolve().parents[1]
DETECT = PI / "vision/detect"
sys.path[:0] = [str(PI / "motion"), str(DETECT), str(DETECT / "tools")]

from cameras import HEIGHT, WIDTH, REAR_FOCAL, TOP_FOCAL, SyntheticCapture, plane_board
from course import route_data
import geometry as G
from handling import Handling, LOOK_QR, OPEN, above, raw_target
from match_world import World, grip_xyz
import qr_bench
from sim_main import make_sim
from workcell import WorkcellVision

TASKS = (G.TASK, "234+312+423+213")
YAW = (-5, 0, 5)
# 相邻图像微小角度变化，避免把一张成功照片当作五次独立采样。
JITTER_DEG = (0., .03, -.04, .02, -.01)
# 只在高位比较取景点，未向真实控制器下发扫描动作。
PROBES_MM = (0, -50, 50, -100, 100)


def station(task, yaw):
    _, routes = route_data(1, G.start_pose(1))
    x, y, angle = routes["home", "raw"][-1][1]
    sim = make_sim(None)
    sim.pose = [x / 1000., y / 1000., math.radians(angle + yaw)]
    world = World(sim, task=task)
    world.arrive("raw", 0.)
    return sim, world


def settle(sim, **goals):
    sim.mechanism.command(**goals)
    sim.mechanism.tick(6.)
    if not sim.mechanism.settled():
        raise RuntimeError("虚拟关节未到位")
    return sim.snapshot()


def write_csv(path, rows):
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def rear_trial(root, task, focal, blur, dy, yaw):
    sim, world = station(task, yaw)
    scene = settle(sim, tray_deg=LOOK_QR)
    scene.update(board_dy_mm=dy, blocks=world.blocks(0.))
    camera = SyntheticCapture("rear", task, focal, blur_px=blur)
    camera.snap = scene
    name = Path(f"f{focal:g}_s{blur:g}") / f"y{dy:+}_a{yaw:+}"
    (root / name).mkdir(parents=True)
    heading = scene["pose"][2]
    samples, meta = [], []
    for i, jitter in enumerate(JITTER_DEG):
        scene["pose"][2] = heading + jitter
        ok, _ = camera.read()
        if not ok:
            raise RuntimeError("后摄取帧失败")
        path = name / f"{i:03d}.jpg"
        (root / path).write_bytes(camera.jpeg)
        frame = qr_bench.Frame(path, t_ms=i*100)
        qr_bench.measure(frame, root)
        samples.append((i, frame))
        uv = camera.project(plane_board(80., 80., dy))
        visible = uv is not None and np.all((uv >= 0) & (uv < (WIDTH, HEIGHT)))
        width = np.linalg.norm(uv[0]-uv[1]) if visible else 0.
        meta.append(dict(path=path.as_posix(), t_ms=frame.t_ms, visible=int(visible),
                         reason="" if visible else "码面未完整入镜", width_px=round(float(width), 2),
                         jitter_deg=jitter))
    first, locked, verdict = qr_bench.vote(samples, task, None)
    row = dict(task=task, focal_px=focal, blur_px=blur, board_dy_mm=dy, yaw_deg=yaw,
               width_px=meta[0]["width_px"], visible=sum(m["visible"] for m in meta),
               boxes=sum(f.box for _, f in samples), correct=sum(f.text == task for _, f in samples),
               wrong=sum(bool(f.text) and f.text != task for _, f in samples),
               first_ms=first, lock_ms=locked, result=verdict, image=meta[0]["path"])
    return row, meta


def rear_batch(out, task):
    root = out / task / "rear"
    rows, metadata = [], []
    for params in product((850, 1500, REAR_FOCAL), (0, 1, 2), (-100, 0, 100), YAW):
        result, frames = rear_trial(root, task, *params)
        rows.append(result)
        metadata.extend(frames)
    write_csv(root.parent / "frames.csv", metadata)
    return rows


def observe(sim, camera, point, center, blocks, mode):
    scene = settle(sim, **above(point), jaw_deg=OPEN)
    scene.update(blocks=blocks, raw_center=center)
    camera.snap = scene
    # 取景点间不复用上一处的静止票。检测只接收解压后的 BGR。
    vision = WorkcellVision(None, None, TOP_FOCAL)
    for i in range(4):
        ok, top = camera.read()
        if not ok:
            raise RuntimeError("下视取帧失败")
        result = vision.process(top, None, mode, "raw", i*.05)
    return result


def top_trial(out, task, dx, yaw, position):
    """各观察位独立静置。先用原观察位，再对近点检查高位横向取景的覆盖。"""
    sim, world = station(task, yaw)
    camera = SyntheticCapture("top", task, TOP_FOCAL)
    arm = Handling(sim.mechanism)
    # 仅比较第一批停盘取景，平移时盘面及其三块同时移动。无需改变行车地图。
    blocks = world.blocks(0.)
    for block in blocks:
        x, y, z = block["xyz"]
        block["xyz"] = (x + dx, y, z)
    center = (G.RAW_CENTER[0] + dx, G.RAW_CENTER[1])
    target = raw_target(position)
    # 模型按顺时针编号，Pi 从近点向右远点逆时针编号。
    slot = (-position) % 3
    requested = int(task[slot])
    mode = "near" if position == 0 else f"block:{requested}"
    row = dict(task=task, disk_dx_mm=dx, yaw_deg=yaw, position=position, expected=requested,
               fixed_color=0, fixed_mm=None, fixed_ok=False, probe_mm=None,
               color=0, residual_mm=None, second_mm=None, image="", found_image="", check_image="")
    for shift in (PROBES_MM if position == 0 else (0,)):
        point = (target[0]+shift, *target[1:])
        result = observe(sim, camera, point, center, blocks, mode)
        name = f"x{dx:+}_a{yaw:+}_p{position}_u{shift:+}.jpg"
        if not shift:
            row.update(fixed_color=result.color, fixed_ok=result.measure is not None, image=name)
            if result.center_mm is not None:
                row["fixed_mm"] = round(math.hypot(*result.center_mm), 2)
        if not shift or result.measure is not None:
            (out / name).write_bytes(camera.jpeg)
        if result.measure is None:
            continue
        arm.observation = result.measure
        corrected = arm.corrected(point)
        grip = grip_xyz(settle(sim, **above(corrected)))
        # 高位居中后再拍一次，复核同色才进行第二次修正。不下降或合爪。
        again = observe(sim, camera, corrected, center, blocks, mode)
        row["check_image"] = "check_" + name
        (out / row["check_image"]).write_bytes(camera.jpeg)
        second = None
        if again.measure is not None and again.color == result.color:
            arm.observation = again.measure
            second = grip_xyz(settle(sim, **above(arm.corrected(corrected))))
        # 做完换算才用场地真值评分。未通过时不借助真值继续试探。
        x, y, _ = world.raw_xyz(slot, 0.)
        row.update(probe_mm=shift, color=result.color, found_image=name,
                   residual_mm=round(math.dist(grip[:2], (x + dx, y)), 2))
        if second is not None:
            row["second_mm"] = round(math.dist(second[:2], (x + dx, y)), 2)
        break
    return row


def top_batch(out, task):
    root = out / task / "top"
    root.mkdir(parents=True)
    cases = [(x, yaw, 0) for x, yaw in product(range(-100, 101, 25), YAW)]
    cases.extend((0, yaw, pos) for yaw, pos in product(YAW, (1, 2)))
    return [top_trial(root, task, *case) for case in cases]


def write_report(out, results):
    template = Path(__file__).with_suffix(".html").read_text(encoding="utf-8")
    payload = json.dumps(results, ensure_ascii=False, allow_nan=False).replace("<", r"\u003c")
    (out / "index.html").write_text(template.replace("/*RESULTS*/null", payload), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True, help="新目录，防止不同场次混用图片")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    if args.out.exists():
        parser.error("输出位置已存在，请指定新目录")
    args.out.mkdir(parents=True)
    results = {}
    for name, batch in (("top", top_batch), ("rear", rear_batch)):
        rows = [row for task in TASKS for row in batch(args.out, task)]
        results[name] = rows
        write_csv(args.out / f"{name}.csv", rows)
        print(f"{name} {len(rows)} 组，结果写入 {args.out}/{name}.csv", flush=True)
    write_report(args.out, results)
    print(args.out / "index.html")


if __name__ == "__main__":
    main()
