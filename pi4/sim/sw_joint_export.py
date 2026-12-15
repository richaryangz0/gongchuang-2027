"""只读已打开的总装1005。按运动副分组导出，Windows 上用 pywin32 运行。"""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np

import geometry as G

TOWER = "滑轨立柱1005-1/"
WHEELS = {"1": 0, "3": 1, "2": 2, "4": 3}
# 塔内从动件按总装 1005 的配合分组。传动件跟随所属载体，不逐齿模拟。
LIFT = set("""
滑台1005-1 同步带压板1005-1 直线轴承1005-1 直线轴承1005-2 直线轴承1005-3 直线轴承1005-4
351005-2 滑台上轴1005-1 滑台上同步带1005-1 轴套5761005-2 6mm同步带轮1005-1 6mm同步带轮1005-2
滑台末端法兰1005-1 滑块上远端轴1005-1 472深沟球1005-3 472深沟球1005-5 582深沟球轴承1005-3
582深沟球轴承1005-4 3d56-2.5轴套1005-1 限位开关1005-1 3D_转接板_2026-11-28.step-1
""".split())
TOOL = set("""
滑块上1005-1 滑块下1005-1 舵机转接板1005-1 6mm同步带压板1005-1 565轴套1005-1 单轴舵机1005-1
2齿轮法兰1005-1 相机补光灯连接件1005-1 补光灯1005-1
""".split())
JAW0 = {"夹抓1005改-1", "20齿1模2齿轮1005-1", "2齿轮轴1005-1"}
JAW1 = {"金属主舵盘1005-1", "20齿1模齿轮1005-1", "1齿轮轴1005-1"}


def classify(name):
    leaf = name.split("/")[-1]
    if name.startswith(TOWER):
        if leaf == "圆柱齿轮20×1.5测试992-1":
            return None
        if leaf == "夹爪相机1005-1":
            return "camera"
        if "MGN9C" in leaf:
            return "rail"
        for group, names in (("lift", LIFT), ("tool", TOOL), ("jaw0", JAW0), ("jaw1", JAW1)):
            if leaf in names:
                return group
        return "tower"
    if name.startswith(("转接板-1/", "示例", "比赛物块")):
        return None
    if name.startswith(("底盘1005-1/80l1005-", "底盘1005-1/联轴器1005-")):
        return "wheel" + str(WHEELS[leaf.split("-")[-1]])
    if name.endswith("/云台旋转底盘1005-1"):
        return "tower"
    if name in ("金属主舵盘1005-1", "物块放置圆盘1005-1"):
        return "tray"
    if name == "夹爪相机1005-1":
        return "tray_camera"
    if leaf.startswith("58mm全向轮-"):
        return {"1": "pod1", "2": "pod0"}[leaf[-1]]
    return "body"


def sw_matrix(a):
    """总装上下文的 Transform2 → 作用于毫米列向量的零件到总装变换。"""
    m = np.eye(4)
    m[:3, :3] = np.asarray(a[:9]).reshape(3, 3).T * a[12]
    m[:3, 3] = np.asarray(a[9:12])*1000
    return m


def read_parts():
    import win32com.client as wc

    def get(obj, key):
        value = getattr(obj, key)
        return value() if callable(value) and not hasattr(value, "_oleobj_") else value

    app = wc.GetActiveObject("SldWorks.Application")
    doc = app.ActiveDoc
    if doc is None or Path(get(doc, "GetPathName")).name.lower() != "总装1005.sldasm":
        raise RuntimeError("请激活总装1005.SLDASM")
    cache = {}
    parts = {}
    for comp in doc.GetComponents(False):
        path = get(comp, "GetPathName")
        if not path.lower().endswith(".sldprt") or not comp.Visible:
            continue
        m = sw_matrix(comp.Transform2.ArrayData)
        key = path, comp.ReferencedConfiguration
        if key not in cache:
            part = get(comp, "GetModelDoc2")
            cache[key] = np.asarray(part.GetTessTriangles(True)).reshape(-1, 3)
        vertices = (cache[key]*1000) @ m[:3, :3].T + m[:3, 3]
        parts[comp.Name2] = vertices.reshape(-1, 3, 3).astype("f")
    return parts


def split_rail(faces):
    # 厂家 MGN9C 单个零件文件内有一根轨道和四个示例滑块。
    # 取一件并对正滑块下板四孔中心 u=34.81，保留长轨在升降组。
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components
    vertices, ids = np.unique(faces.reshape(-1, 3).round(3), axis=0, return_inverse=True)
    a, b, c = ids.reshape(-1, 3).T
    graph = coo_matrix((np.ones(len(a)*2), (np.r_[a, b], np.r_[b, c])),
                       shape=(len(vertices), len(vertices)))
    n, labels = connected_components(graph, directed=False)
    if n != 5:
        raise ValueError(f"MGN9C 实体数变为 {n}，需核对轨道和滑块")
    u = (vertices - G.GIMBAL_AXIS) @ G.EXTEND_DIR
    rail = max(range(n), key=lambda i: np.ptp(u[labels == i]))
    block = min(range(n), key=lambda i: u[labels == i].min() if i != rail else np.inf)
    coords = u[labels == block]
    offset = 34.81056 - (coords.min()+coords.max())/2
    return faces[labels[a] == rail], faces[labels[a] == block] + offset*np.array(G.EXTEND_DIR)


def assemble(parts):
    groups, members = defaultdict(list), defaultdict(list)
    for name in parts:
        key = classify(name)
        if not key:
            continue
        faces = parts[name]
        if key == "rail":
            faces, block = split_rail(faces)
            key = "lift"
            groups["tool"].append(block)
            members["tool"].append(name+" (滑块)")
        if name == TOWER+"夹抓1005改-1":
            # 总装仅建了负侧夹指。按双齿轮中面镜像另一指，反转三角绕序。
            normal = np.array(G.CROSS_DIR)
            mirror = faces - 2 * ((faces-G.GIMBAL_AXIS) @ normal)[..., None] * normal
            groups["jaw1"].append(mirror[:, ::-1])
            members["jaw1"].append(name+" (镜像)")
        groups[key].append(faces)
        members[key].append(name)
    required = {"tower", "lift", "tool", "camera", "body", "jaw0", "jaw1", "tray", "tray_camera",
                "wheel0", "wheel1", "wheel2", "wheel3", "pod0", "pod1"}
    if set(groups) != required or TOWER+"夹抓1005改-1" not in parts:
        raise ValueError(f"运动件不全，检查装配体与显示状态 {required-set(groups)}")
    # 姿态改变后不能把新顶点套进原来的轴参数。
    for name, expected in (("夹抓1005改-1", (31.245, -81.088, 111.944)),
                           ("滑台1005-1", (-93.862, -148.099, 214.0))):
        minimum = parts[TOWER+name].reshape(-1, 3).min(axis=0)
        if not np.allclose(minimum, expected, atol=.3):
            raise ValueError(f"{name} 已偏离 1005 参考姿态，需重新核对关节零点 {minimum}")
    return groups, members


def save(parts, path):
    import open3d as o3d

    groups, members = assemble(parts)
    data = {}
    for group, faces in groups.items():
        points = np.concatenate(faces).reshape(-1, 3)
        tri = np.arange(len(points), dtype=np.int32).reshape(-1, 3)
        mesh = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(points.astype(float)),
                                         o3d.utility.Vector3iVector(tri))
        voxel = 1.35 if group in ("body", "tower", "lift") else .65
        mesh = mesh.simplify_vertex_clustering(voxel_size=voxel)
        mesh.remove_degenerate_triangles()
        mesh.remove_unreferenced_vertices()
        data[group+"_v"] = np.asarray(mesh.vertices).astype("f")
        data[group+"_f"] = np.asarray(mesh.triangles).copy()
        print(group, len(faces), len(mesh.vertices), len(mesh.triangles))
    data["members"] = json.dumps(members, ensure_ascii=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        np.savez_compressed(f, **data)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=G.RIG_PATH)
    parser.add_argument("--replace", action="store_true", help="允许覆盖已导出的分组缓存")
    args = parser.parse_args()
    if args.output.suffix != ".npz" or (args.output.exists() and not args.replace):
        parser.error("请指定新的 .npz 路径，覆盖旧缓存需 --replace")
    save(read_parts(), args.output)
