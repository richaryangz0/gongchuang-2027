"""双相机针孔投影。场景光栅化、MJPEG 编码和视觉检测都在串口循环之外。"""
import math

import cv2
import numpy as np

import geometry as G
from rig import forward


WIDTH, HEIGHT = 1280, 720
# 下视采用仓库 K 的近似去畸变值。后视焦距需实测，窄视场用于评估远距离读码。
TOP_FOCAL = 850.
REAR_FOCAL = 2100.
GREY = (181, 184, 188)
WHITE = (245, 246, 248)
INK = (25, 25, 27)


def circle(center, radius, count=64):
    x, y, z = center
    angle = np.arange(count) * (math.tau / count)
    return np.column_stack((x + radius*np.cos(angle), y + radius*np.sin(angle),
                            np.full(count, z)))


def rectangle(x, y, w, h):
    return np.array([[x+i*w/2, y+j*h/2, G.GROUND_Z]
                     for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def plane_board(w, h):
    x, y = G.QR_POS
    return np.array([[x, y+i*w/2, G.GROUND_Z+105+j*h/2]
                     for i, j in ((1, 1), (-1, 1), (-1, -1), (1, -1))])


def project_pose(snap, role):
    joints = {k: v["position"] for k, v in snap["joints"].items()}
    matrices = forward(snap["pose"], snap["wheel_deg"], snap["pod_deg"], joints)
    if role == "rear":
        m = matrices["tray_camera"]
        eye = (m @ [*G.REAR_LENS, 1.])[:3]
        direction = m[:3, :3] @ G.REAR_FORWARD
        right = np.array([direction[1], -direction[0], 0.])
        down = np.array([0., 0., -1.])
    else:
        m = matrices["camera"]
        eye = (m @ [*G.CAMERA_CENTER, 1.])[:3]
        arm = m[:3, :3] @ G.EXTEND_DIR
        right = np.array([arm[1], -arm[0], 0.])
        down = -arm
        direction = np.array([0., 0., -1.])
    return eye, np.array([right, down, direction])


class SyntheticCapture:
    """提供和 camera.open_cap 返回值相同的 read() 帧入口，每次取最新快照。"""

    def __init__(self, role, task, focal):
        self.role = role
        self.focal = focal
        self.snap = None
        code = np.pad(cv2.QRCodeEncoder_create().encode(task), 2, constant_values=255)
        self.texture = cv2.resize(code, None, fx=10, fy=10, interpolation=cv2.INTER_NEAREST)
        self.texture = cv2.cvtColor(self.texture, cv2.COLOR_GRAY2BGR)

    def project(self, points):
        coords = (np.asarray(points) - self.eye) @ self.axes.T
        if np.min(coords[:, 2]) <= 1:
            return None
        return (coords[:, :2] / coords[:, 2, None] * self.focal
                + (WIDTH/2, HEIGHT/2)).astype(np.float32)

    def polygon(self, points, color):
        uv = self.project(points)
        if uv is not None:
            cv2.fillConvexPoly(self.image, np.rint(uv).astype(np.int32), color, cv2.LINE_AA)

    def floor(self):
        self.image[:] = GREY
        if self.role == "rear":
            self.image[:HEIGHT//2] = (84, 76, 68)
        for x in (-425., 425.):
            for y in (-425., 425.):
                self.polygon(rectangle(x, y, 450., 450.), (186, 237, 241))
        for x, y in G.STARTS.values():
            self.polygon(rectangle(x, y, 300., 300.), (202, 55, 28))
        for station, (x, y) in (("temp", G.FIELD_STORAGE_CENTER), ("rough", G.FIELD_ROUGH_CENTER)):
            w, h = (150., 580.) if station == "temp" else (580., 150.)
            self.polygon(rectangle(x, y, w, h), WHITE)
            if self.role == "rear":
                continue
            scale = self.focal / (self.eye[2] - G.GROUND_Z)
            for index in (1, 2, 3):
                u, v = self.project([G.ring_xyz(station, index)])[0]
                if not -200 < u < WIDTH+200 or not -200 < v < HEIGHT+200:
                    continue
                center = round(float(u)), round(float(v))
                for k, diameter in enumerate(G.RING_DIAMETERS):
                    r = round((diameter - G.RING_STROKE) * .5 * scale)
                    step = 15 if k % 2 else 360
                    for a in range(0, 360, step):
                        cv2.ellipse(self.image, center, (r, r), 0, a, a+step*(2/3 if k % 2 else 1),
                                    INK, max(1, round(scale*G.RING_STROKE)), cv2.LINE_AA)
                cv2.putText(self.image, str(index), (center[0]-round(8*scale), center[1]+round(10*scale)),
                            cv2.FONT_HERSHEY_SIMPLEX, scale, INK, max(1, round(2*scale)), cv2.LINE_AA)
        self.polygon(circle((*G.RAW_CENTER, G.GROUND_Z + G.RAW_HEIGHT), G.RAW_RADIUS), WHITE)

    def board(self):
        self.polygon(plane_board(297., 210.), WHITE)
        dst = self.project(plane_board(80., 80.))
        if dst is None or not (np.all(dst[:, 0] >= 0) and np.all(dst[:, 0] < WIDTH)
                               and np.all(dst[:, 1] >= 0) and np.all(dst[:, 1] < HEIGHT)):
            return
        length = self.texture.shape[0] - 1
        src = np.float32([[0, 0], [length, 0], [length, length], [0, length]])
        x, y, w, h = cv2.boundingRect(dst)
        matrix = cv2.getPerspectiveTransform(src, dst - np.float32([x, y]))
        cv2.warpPerspective(self.texture, matrix, (w, h), self.image[y:y+h, x:x+w],
                            borderMode=cv2.BORDER_TRANSPARENT)

    def block(self, block):
        x, y, z = block["xyz"]
        color = np.array(block["rgb"][::-1]) * 255
        for radius in (25., 15.):
            lower = circle((x, y, z), radius)
            z += 30.
            upper = circle((x, y, z), radius)
            points = self.project(np.vstack((lower, upper)))
            if points is not None:
                hull = cv2.convexHull(points.astype(np.int32))
                cv2.fillConvexPoly(self.image, hull, tuple(color*.81), cv2.LINE_AA)
            self.polygon(upper, tuple(color),)
            color *= 1.07

    def read(self):
        if self.snap is None:
            return False, None
        self.eye, self.axes = project_pose(self.snap, self.role)
        self.image = np.empty((HEIGHT, WIDTH, 3), np.uint8)
        self.floor()
        if self.role == "rear":
            self.board()
        else:
            x, y, yaw = self.snap["pose"]
            a = math.radians(yaw)
            self.polygon(circle((x + 80*math.sin(a), y - 80*math.cos(a), G.TRAY_Z), 70.),
                         (144, 104, 98))
        for block in sorted(self.snap["blocks"], key=lambda b: math.dist(self.eye, b["xyz"]),
                            reverse=True):
            self.block(block)
        if self.role == "top":
            # 两个指尖在镜头两侧，开度随关节反馈变化。中心留出夹持物视野。
            opening = math.radians(self.snap["joints"]["jaw_deg"]["position"])
            gap = round((15. + 42.*math.sin(opening)) * self.focal / 59.)
            for sign in (-1, 1):
                x = WIDTH//2 + sign*gap
                cv2.rectangle(self.image, (x, 265), (x+sign*55, 455), (96, 98, 99), -1)
        ok, data = cv2.imencode(".jpg", self.image, [cv2.IMWRITE_JPEG_QUALITY, 92])
        return (True, cv2.imdecode(data, cv2.IMREAD_COLOR)) if ok else (False, None)
