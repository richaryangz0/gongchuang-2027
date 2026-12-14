"""初赛场景，尺寸取比赛命题与运行文档图 1~5。坐标为 SW 场心系，mm。"""
import math

import numpy as np
import open3d as o3d

import geometry as G

Mesh = o3d.geometry.TriangleMesh
WHITE = (.98, .98, .98)
BLACK = (.015, .018, .023)
BLUE = (.015, .07, .92)
YELLOW = (1., .982, .71)
EXAMPLE_TASK = G.TASK


def box(x, y, z, w, d, h, color):
    return Mesh.create_box(w, d, h).translate((x-w/2, y-d/2, z)).paint_uniform_color(color)


def cylinder(x, y, z, r, h, color):
    return Mesh.create_cylinder(r, h, resolution=64, split=1).translate(
        (x, y, z+h/2)).paint_uniform_color(color)


def target(number):
    """图 4 的 1/3/5 环实线，2/4/6 环虚线，外径按表 3。"""
    mesh = Mesh()
    angle = np.linspace(0, math.tau, 145)
    xy = np.column_stack((np.cos(angle), np.sin(angle), np.zeros(len(angle))))
    for index, diameter in enumerate(G.RING_DIAMETERS):
        r = diameter/2
        v = np.vstack((xy*r, xy*(r-G.RING_STROKE)))
        i = np.arange(144)
        if index % 2:
            i = i[(i % 6) < 4]
        f = np.column_stack((i, i+1, i+145, i+145, i+1, i+146))
        mesh += Mesh(o3d.utility.Vector3dVector(v), o3d.utility.Vector3iVector(f.reshape(-1, 3)))
    # 中间数字朝向场内的相机。单位 mm。
    strokes = {1: [(0, 0, 3, 28)], 2: [(7, 7, 3, 14), (-7, -7, 3, 14)],
               3: [(7, 0, 3, 28)]}[number]
    if number != 1:
        strokes += [(0, y, 17, 3) for y in (-13, 0, 13)]
    for x, y, w, d in strokes:
        mesh += box(x, y, 0, w, d, .1, BLACK)
    return mesh.paint_uniform_color(BLACK)


def surface():
    z = G.GROUND_Z
    side = G.FIELD_SIZE
    mesh = box(0, 0, z-12, side, side, 12, (.73, .74, .75))
    for x in (-G.FIELD_PAD_CENTER, G.FIELD_PAD_CENTER):
        for y in (-G.FIELD_PAD_CENTER, G.FIELD_PAD_CENTER):
            mesh += box(x, y, z, G.FIELD_PAD_SIZE, G.FIELD_PAD_SIZE, .3, YELLOW)
    for x, y in G.STARTS.values():
        mesh += box(x, y, z, G.FIELD_START_SIZE, G.FIELD_START_SIZE, .3, BLUE)
    for vertical, (x, y) in enumerate((G.FIELD_ROUGH_CENTER, G.FIELD_STORAGE_CENTER)):
        w, d = (150., 580.) if vertical else (580., 150.)
        mesh += box(x, y, z, w, d, .3, WHITE)
        for n in range(1, 4):
            offset = G.FIELD_RING_PITCH*(n-2)
            ring = target(n)
            ring.rotate(ring.get_rotation_matrix_from_xyz(
                (0, 0, math.pi/2 if vertical else math.pi)), center=(0, 0, 0))
            mesh += ring.translate((x if vertical else x-offset, y+offset if vertical else y, z+.7))
    return mesh.compute_vertex_normals()


def board(task=EXAMPLE_TASK):
    import cv2
    x, y = G.QR_POS
    z = G.GROUND_Z
    mesh = box(x+1, y, z, 2, 297, 210, WHITE)
    code = np.pad(cv2.QRCodeEncoder_create().encode(task), 2, constant_values=255)
    pitch = 80/len(code)
    # 从场内朝 +X 看，右手边为 -Y。
    for row, col in zip(*np.where(code == 0)):
        mesh += box(x-.25, y+40-(col+.5)*pitch, z+145-(row+1)*pitch,
                    .5, pitch, pitch, BLACK)
    return mesh.compute_vertex_normals()


def raw_station(include_blocks=True):
    x, y = G.RAW_CENTER
    z = G.GROUND_Z + G.RAW_HEIGHT
    mesh = cylinder(x, y, z-G.RAW_HEIGHT, 90, G.RAW_HEIGHT-10, (.32, .38, .45))
    mesh += cylinder(x, y, z-10, G.RAW_RADIUS, 10, WHITE)
    if include_blocks:
        for angle, color in zip((-90, 30, 150), ((.92, .05, .03), BLACK, (.06, .68, .96))):
            a = math.radians(angle)
            mesh += block(x+100*math.cos(a), y+100*math.sin(a), z, color)
    return mesh.compute_vertex_normals()


def block(x, y, z, color):
    """比赛图 5 的闭合旋转体。共用四圈顶点，避免内部封盖。"""
    n = 64
    a = np.arange(n)*math.tau/n
    rings = [np.column_stack((r*np.cos(a), r*np.sin(a), np.full(n, h)))
             for h, r in G.BLOCK_PROFILE]
    vertices = np.vstack([*rings, (0., 0., 0.), (0., 0., G.BLOCK_HEIGHT)])
    top = n*(len(rings)-1)
    faces = []
    for i in range(n):
        j = (i+1) % n
        faces.extend([(top+n, j, i), (top+n+1, top+i, top+j)])
        for k in range(0, top, n):
            faces.extend([(k+i, k+j, k+n+j), (k+i, k+n+j, k+n+i)])
    mesh = Mesh(o3d.utility.Vector3dVector(vertices), o3d.utility.Vector3iVector(faces))
    return mesh.translate((x, y, z)).paint_uniform_color(color).compute_vertex_normals()
