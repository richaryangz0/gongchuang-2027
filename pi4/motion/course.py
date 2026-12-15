"""初赛路线。输入为 SW 场地系车中心 (mm, mm, °)，决策锚点为地图系激光点 (m, m, rad)。"""
import math


def center(pose):
    x, y, deg = pose
    heading = math.remainder(math.radians(90. - deg), math.tau)
    return 1.2 - x / 1000., 1.2 + y / 1000., heading


def laser(pose):
    x, y, theta = center(pose)
    return x + .14 * math.cos(theta), y + .14 * math.sin(theta), theta


def route_data(zone, home):
    stations = {"raw": (0., 905., 0.), "rough": (0., -850., 180.),
                "temp": (-850., 0., 90.), "home": home}
    # 保持朝向直退到十字中心，再转向。沿上侧通道横移至原料盘。
    cross = ("translate", (0., 0., 0.))
    side = ("translate", (925., 0., 0.))
    raw = ("goal", stations["raw"])
    routes = {
        ("home", "raw"): ([("goal", (925., 925., 0.)), ("translate", stations["raw"])]
                          if zone == 1 else [side, cross, raw]),
        ("raw", "rough"): [cross, ("goal", stations["rough"])],
        ("rough", "temp"): [cross, ("goal", stations["temp"])],
        ("temp", "raw"): [cross, raw],
        ("temp", "home"): [cross, side,
                           ("goal", (925., math.copysign(925., home[1]), home[2])),
                           ("park", home)],
    }
    anchors = {name: dict(zip(("x", "y", "theta"), laser(pose)))
               for name, pose in stations.items()}
    return anchors, routes
