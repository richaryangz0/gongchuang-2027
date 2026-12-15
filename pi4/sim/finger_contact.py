"""1005 夹指与图 5 物料的运动学干涉检查，单位 mm、度。无物理反力。"""
import math

import geometry as G


# SW jaw1 指板内缘，参考点 TOOL_CENTER。另一指关于工具纵向平面对称。
# 15 mm 圆弧凹口，前后唇及支臂。单指绕纵轴 (y=15, z=42) 翻开。
_EDGE = ((-49., 35.), (-49., 7.), (-34.48, 7.), (-28.17, 15.65), (-21.2, 15.65),
         (-15., 5.39), (-14., 5.39), (-13.1, 7.31), (-11.94, 9.08), (-10.54, 10.68),
         (-8.92, 12.06), (-7.13, 13.2), (-5.2, 14.07), (-3.16, 14.66), (-1.06, 14.96))
_EDGE += tuple((-x, y) for x, y in reversed(_EDGE[5:])) + ((15., 35.), _EDGE[0])


def radius(z):
    for (z0, a), (z1, b) in zip(G.BLOCK_PROFILE, G.BLOCK_PROFILE[1:]):
        if z0 <= z <= z1:
            return a + (b-a)*(z-z0)/(z1-z0)
    return 0.


def interference(x, y, z, jaw):
    """物块轴线相对工具的纵、横偏差与指板中心相对物块底面的高度。

    三层截面检查轮廓到轴线的最近点。只允许凹口内的正常接触与合拢居中。
    """
    if z > G.BLOCK_HEIGHT+6. or z < -22. or abs(x) > 75. or abs(y) > 82.:
        return False
    if x*x + y*y <= 9.**2 and z >= 51.:
        return False
    angle = math.radians(jaw)
    c, s = math.cos(angle), math.sin(angle)
    y = abs(y)
    for h in (-4., 0., 4.):
        # 取靠近物料的一侧，另一侧由镜像对称覆盖。
        for i, (u, v) in enumerate(_EDGE):
            w = 15. + (v-15.)*c + (42.-h)*s
            height = z + 42. + (v-15.)*s + (h-42.)*c
            if i:
                dx, dy = u-a, w-b
                t = max(0., min(1., ((x-a)*dx + (y-b)*dy)/(dx*dx+dy*dy)))
                d2 = (x-a-t*dx)**2 + (y-b-t*dy)**2
                if d2 < G.BLOCK_RADIUS**2 and d2 < radius(prev+t*(height-prev))**2:
                    return True
            a, b, prev = u, w, height
    return False


class FingerGuard:
    """每个仿真步检查所有非夹持物料。相邻帧间按相对位移细分，独立于显示帧率。"""
    def __init__(self):
        self.previous = {}
        self.checks = 0

    def scene(self, snap, grip, blocks):
        if snap["station"] not in ("raw", "rough", "temp"):
            self.previous.clear()
            return
        joints = snap["joints"]
        yaw = snap["pose"][2] + G.GIMBAL_HOME_YAW_DEG + joints["gimbal_deg"]["position"]
        self.check(grip, yaw, joints["jaw_deg"]["position"], blocks)

    def check(self, grip, yaw, jaw, blocks):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        current = {}
        for key, xyz in blocks:
            dx, dy = xyz[0]-grip[0], xyz[1]-grip[1]
            point = (dx*c + dy*s, dy*c - dx*s, grip[2]+54.-xyz[2], jaw)
            current[key] = point
            start = self.previous.get(key, point)
            if min(start[2], point[2]) > G.BLOCK_HEIGHT+6.:
                continue
            # 单指每度最大约 0.9 mm。2 mm 子步远小于物料最小直径 30 mm。
            n = max(1, math.ceil((math.dist(point[:3], start[:3])+abs(jaw-start[3]))/2.))
            for i in range(1, n+1):
                p = point if i == n else tuple(a+(b-a)*i/n for a, b in zip(start, point))
                self.checks += 1
                if interference(*p):
                    raise RuntimeError(f"夹指与物料 {key} 干涉，工具系 x/y/z(mm)、开角(°) "
                                       f"{tuple(round(v, 2) for v in p)}")
        self.previous = current


def audit(folder):
    """只读旧录像场景，不解码 JPEG，不依赖 WSL。缺帧之间只能做几何插值。"""
    import json
    from match_world import grip_xyz
    from session_log import pair_header

    guard = FingerGuard()
    frames = 0
    prev = None
    size = (folder/"cameras.bin").stat().st_size
    with (folder/"cameras.bin").open("rb") as f:
        while header := pair_header(f, prev):
            prev, n, a, b = header
            scene = json.loads(f.read(n)).get("scene")
            if not scene:
                raise ValueError("录像没有同步的场景数据")
            f.seek(a+b, 1)
            if f.tell() > size:
                raise ValueError("录像图像数据截断")
            frames += 1
            if scene["station"] not in ("raw", "rough", "temp"):
                guard.previous.clear()
                continue
            try:
                guard.scene(scene, grip_xyz(scene), ((o["id"], o["xyz"]) for o in scene["blocks"]))
            except RuntimeError as exc:
                raise RuntimeError(f'{scene["elapsed_s"]:.3f} s {scene["stage"]} {exc}') from exc
    if not frames or not guard.checks:
        raise ValueError("没有可核对的夹指接近记录")
    return frames, guard.checks


if __name__ == "__main__":
    import argparse
    from pathlib import Path
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    try:
        nframes, checks = audit(parser.parse_args().folder)
        print(f"已核对 {nframes} 帧、{checks} 次夹指采样，未检出干涉")
    except (RuntimeError, OSError, ValueError) as error:
        parser.exit(1, str(error)+"\n")
