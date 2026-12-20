"""在原料工位读取 Embodied-Intelligence 的 lighting.presets。独立近似，非其渲染器。"""
import cv2
import numpy as np

from cameras import SyntheticCapture, circle
import geometry as G


def source(spec):
    value = int(spec["color"], 16)
    bgr = np.array([(value >> i) & 255 for i in (0, 8, 16)]) / 255.
    power = float(spec["intensity"])
    if not np.isfinite(power) or power < 0 or not 0 <= value <= 0xffffff:
        raise ValueError("光源颜色或强度无效")
    return bgr**2.2 * power


def irradiance(preset):
    sun = preset["sun"]
    light = np.subtract(sun["position"], sun["target"], dtype=float)
    if light.shape != (3,) or not np.isfinite(light).all() or light[2] <= 0:
        raise ValueError("需要来自上方的平行光")
    ambient = source(preset["ambient"])
    total = ambient + source(sun) * light[2]/np.linalg.norm(light)
    return total, ambient, -light[:2]/light[2]


class LitCamera(SyntheticCapture):
    """水平接收面，环境光 + 平行光。原料三段轮廓投影到盘面，物块最后绘制遮挡阴影。"""
    def __init__(self, preset, reference, *args):
        super().__init__(*args)
        total, ambient, self.slope = irradiance(preset)
        normal = irradiance(reference)[0]
        if np.any(normal <= 0):
            raise ValueError("参考光照必须非零")
        self.cast = preset["sun"]["cast_shadow"]
        self.gain = (total/normal)**(1./2.2)
        self.shade = (ambient/np.maximum(total, 1e-9))**(1./2.2)

    def floor(self):
        super().floor()
        if not self.cast:
            return
        for block in self.snap["blocks"]:
            x, y, z = block["xyz"]
            contour = self.project(np.vstack([
                circle((x+h*self.slope[0], y+h*self.slope[1], z), r)
                for h, r in G.BLOCK_PROFILE]))
            if contour is not None:
                hull = cv2.convexHull(np.rint(contour).astype(np.int32))
                cv2.fillConvexPoly(self.image, hull, tuple(self.shade * (245, 246, 248)), cv2.LINE_AA)

    def expose(self):
        # 固定曝光，参考档保持原亮度。没有自动白平衡、腕灯、反射或多次反弹。
        lut = np.clip(np.arange(256)[:, None, None] * self.gain, 0, 255).astype(np.uint8)
        return cv2.LUT(self.image, lut)
