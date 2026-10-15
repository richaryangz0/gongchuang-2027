# OpenCV 常用函数学习笔记（面向视觉地标任务）

> 配套文档：《视觉模块技术路线.md》
> 学习方法建议：每节末尾的示例代码**亲手跑一遍**，改改参数看效果，比看十遍有用。
> 环境准备：`pip install opencv-python numpy`（Python 3.10）

---

## 目录

1. [图像的读、写、显示](#1-图像的读写显示)
2. [图像的本质：NumPy 数组](#2-图像的本质numpy-数组)
3. [色彩空间转换（BGR / Gray / HSV）](#3-色彩空间转换)
4. [视频采集 VideoCapture 全家桶](#4-视频采集)
5. [预处理：滤波、阈值、形态学](#5-预处理)
6. [轮廓操作（本任务的主力）](#6-轮廓操作本任务的主力)
7. [几何拟合与特征量](#7-几何拟合与特征量)
8. [霍夫变换](#8-霍夫变换)
9. [相机标定与坐标解算](#9-相机标定与坐标解算)
10. [二维码识别](#10-二维码识别)
11. [绘图与调试可视化](#11-绘图与调试可视化)
12. [NumPy 配合技巧](#12-numpy-配合技巧)
13. [常见坑速查表](#13-常见坑速查表)

---

## 1. 图像的读、写、显示

| 函数 | 作用 | 备注 |
|------|------|------|
| `cv2.imread(path)` | 从文件读图，返回 `ndarray` | **读失败不报错，返回 None**（最常见新手坑）；中文路径 Windows 下会失败 |
| `cv2.imwrite(path, img)` | 写图到文件 | 返回 True/False |
| `cv2.imshow(winname, img)` | 弹窗显示图像 | 必须配 `waitKey` 才会刷新 |
| `cv2.waitKey(delay)` | 等待按键，返回键值（ASCII） | `delay=0` 表示一直等；**没有它窗口就是白的/卡死的** |
| `cv2.destroyAllWindows()` | 关闭所有窗口 | 程序结束前调用 |

```python
import cv2
import numpy as np

# 中文路径的安全读法（Windows 下 cv2.imread 直接读中文路径会失败）
img = cv2.imdecode(np.fromfile(r"d:\工创\test.jpg", dtype=np.uint8), cv2.IMREAD_COLOR)

cv2.imshow("demo", img)
cv2.waitKey(0)              # 按任意键继续
cv2.destroyAllWindows()
```

**要点**：OpenCV 读进来是 **BGR 顺序**（不是 RGB！），蓝色是第 0 通道。

---

## 2. 图像的本质：NumPy 数组

图像 = 三维数组 `[高, 宽, 通道]`，dtype 通常是 `uint8`（0~255）。**先理解这个，后面所有操作才不懵。**

```python
print(img.shape)   # (720, 1280, 3) → (高, 宽, 通道)；注意是先高后宽！
print(img.dtype)   # uint8

# 访问像素 (x=100, y=50)，即第50行第100列
b, g, r = img[50, 100]        # 注意：先 y 后 x

# ROI（感兴趣区域）：裁剪一块，语法是 [y1:y2, x1:x2]
roi = img[100:300, 200:500]   # 高100~300，宽200~500

# uint8 环绕陷阱：255 + 1 = 0（溢出回绕）！
# 需要算术运算时先转 float 或用 cv2 的饱和函数
```

**要点**：
- 坐标约定全程两套，别混：**函数参数多用 (x, y)**，**数组下标是 [y, x]**。
- `uint8` 溢出回绕是隐形 bug 之源。

---

## 3. 色彩空间转换

**为什么不用 RGB 而用 HSV？**
RGB 里"颜色"混着"亮度"：同一块红色，灯光暗了三个通道全变，没法用固定阈值分割。HSV 把颜色（H 色调）、浓淡（S 饱和度）、明暗（V 明度）拆开，**只对 H 做阈值就能锁定颜色**，对光照鲁棒得多。这是本项目所有颜色识别的基础。

| 函数 | 作用 |
|------|------|
| `cv2.cvtColor(src, code)` | 色彩空间转换 |
| 常用 code | `cv2.COLOR_BGR2GRAY`（转灰度）、`cv2.COLOR_BGR2HSV`（转HSV） |

**OpenCV 的 HSV 取值范围（★必背）**：H ∈ [0,180)（实际色相 0~360 被除以 2），S ∈ [0,255]，V ∈ [0,255]。

常用颜色的 H 大致范围（OpenCV 尺度）：

| 颜色 | H 范围 | 备注 |
|------|--------|------|
| 红 | 0~10 **和** 170~180 | ★红色跨 0，要两段阈值拼接（最大坑） |
| 橙 | 10~25 | 与红/黄交界处易混 |
| 黄 | 25~35 | |
| 绿 | 35~85 | |
| 蓝 | 85~125 | |
| 紫 | 125~155 | |

```python
hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

# 提取绿色：三通道各给上下限
lower = np.array([35, 100, 100])
upper = np.array([85, 255, 255])
mask = cv2.inRange(hsv, lower, upper)   # 命中=255 白，未命中=0 黑
cv2.imshow("mask", mask)
cv2.waitKey(0)
```

---

## 4. 视频采集

`cv2.VideoCapture` 是唯一的采集入口，参数的"真实生效值"要靠 get 读回来确认。

| 函数/属性 | 作用 |
|-----------|------|
| `cv2.VideoCapture(index, apiPreference)` | 打开相机。index 是设备号；apiPreference 指定后端：Windows 用 `cv2.CAP_DSHOW`，Linux 用 `cv2.CAP_V4L2` |
| `cap.set(prop, value)` | 设置属性（见下表） |
| `cap.get(prop)` | **读回真实生效值**（set 不代表成功！） |
| `cap.read()` | 抓一帧，返回 `(是否成功, 图像)` |
| `cap.release()` | 释放相机，不释放下次打不开 |

常用 `CAP_PROP` 属性：

| 属性 | 含义 | 本项目用法 |
|------|------|-----------|
| `CAP_PROP_FRAME_WIDTH / HEIGHT` | 分辨率 | 1280×720 |
| `CAP_PROP_FPS` | 帧率 | 30 |
| `CAP_PROP_FOURCC` | 编码格式 | **必须设成 MJPG**，否则 720p 掉到 10fps |
| `CAP_PROP_BUFFERSIZE` | 内部缓冲帧数 | 设 1 降低延迟 |
| `CAP_PROP_AUTO_EXPOSURE` | 自动曝光开关 | 现场锁手动曝光（V4L2 下 0.25 常为手动模式） |
| `CAP_PROP_EXPOSURE` | 曝光时间 | 短曝光防运动模糊 |
| `CAP_PROP_AUTO_WB` | 自动白平衡 | 现场锁死，否则颜色识别漂移 |

```python
cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)          # Windows；树莓派上换 CAP_V4L2
cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
cap.set(cv2.CAP_PROP_FPS, 30)
print("实际帧率:", cap.get(cv2.CAP_PROP_FPS))       # set 后必须 get 回来验证

while True:
    ok, frame = cap.read()
    if not ok:
        break
    cv2.imshow("frame", frame)
    if cv2.waitKey(1) == 27:                       # ESC 退出
        break
cap.release()
cv2.destroyAllWindows()
```

---

## 5. 预处理

### 5.1 滤波去噪

| 函数 | 作用 | 何时用 |
|------|------|--------|
| `cv2.GaussianBlur(img, (k,k), 0)` | 高斯模糊 | 通用去噪，k 是奇数核如 (5,5) |
| `cv2.medianBlur(img, k)` | 中值滤波 | **去椒盐噪点最强**，保边缘 |

**要点**：颜色分割前用中值滤波能有效去掉地面反光的碎噪；核别太大（3~5 足够），大了边缘糊掉影响轮廓精度。

### 5.2 阈值化

| 函数 | 作用 |
|------|------|
| `cv2.threshold(src, thresh, maxval, type)` | 固定阈值二值化。type 常用 `cv2.THRESH_BINARY` |
| `cv2.adaptiveThreshold(...)` | 自适应阈值（局部均值），应对光照不均 |

本项目主要走 HSV `inRange`，`threshold` 用于灰度图场景（如二维码预处理）。

### 5.3 形态学操作（对 mask 图做，★★高频使用）

| 函数 | 作用 | 一句话记忆 |
|------|------|-----------|
| `cv2.erode(src, kernel)` | 腐蚀：白色区域收缩 | 去小白点（噪声） |
| `cv2.dilate(src, kernel)` | 膨胀：白色区域扩张 | 补小黑洞 |
| `cv2.morphologyEx(src, cv2.MORPH_OPEN, kernel)` | 开运算 = 先腐蚀后膨胀 | **去噪点且基本不伤目标尺寸**（首选） |
| `cv2.morphologyEx(src, cv2.MORPH_CLOSE, kernel)` | 闭运算 = 先膨胀后腐蚀 | **补目标内部的小缝隙/断裂** |

```python
kernel = np.ones((3, 3), np.uint8)
mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)    # 去噪
mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)   # 补洞
```

**要点**：inRange 之后**必接开运算**，地面上的反光噪点不清掉，后面轮廓全是垃圾。

---

## 6. 轮廓操作（本任务的主力 ★★★）

找形状 = "分割出 mask → 提取轮廓 → 按几何特征筛选"。这一节是圆环、矩形、物块三个任务的公共主干。

| 函数 | 作用 |
|------|------|
| `cv2.findContours(image, mode, method)` | 从二值图提取轮廓。返回 `轮廓列表, 层级` |
| `cv2.drawContours(img, [cnt], -1, color, 2)` | 把轮廓画到图上调试 |
| `cv2.contourArea(cnt)` | 轮廓围成的**面积**（像素^2），面积过滤第一把尺子 |
| `cv2.arcLength(cnt, True)` | 轮廓**周长**。第二个参数 True=封闭轮廓 |
| `cv2.approxPolyDP(cnt, epsilon, True)` | 多边形逼近：把毛糙轮廓近似成少量顶点 → **矩形识别核心** |
| `cv2.isContourConvex(cnt)` | 判断轮廓是否凸 |

**mode 参数**（找轮廓的范围）：
- `cv2.RETR_EXTERNAL`：只要最外层轮廓（识别实心物块用它）
- `cv2.RETR_CCOMP`：两层结构（外+内孔）——**识别圆环用它**（圆环内外两个轮廓）

```python
# 完整的形状筛选示例
contours, hierarchy = cv2.findContours(mask, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
for cnt in contours:
    area = cv2.contourArea(cnt)
    if area < 500:                     # ① 面积太小 = 噪点，丢弃（阈值现场调）
        continue
    peri = cv2.arcLength(cnt, True)
    circularity = 4 * np.pi * area / (peri ** 2)   # ② 圆度：圆≈1，矩形≤0.9
    if circularity > 0.75:
        print("这是个圆/圆环，周长", peri)
    approx = cv2.approxPolyDP(cnt, 0.02 * peri, True)  # ③ 逼近成多边形
    if len(approx) == 4 and cv2.isContourConvex(approx):
        print("这是个矩形")
```

**要点**：
- `findContours` 会**修改输入图像**（老版本），传 `mask.copy()` 保险。
- 三个过滤尺子按顺序用：**面积 → 圆度/顶点数 → 尺寸比例**，把垃圾轮廓逐层筛掉。
- 面积下限别拍脑袋，用"目标在地面上时占多少像素"倒推。

---

## 7. 几何拟合与特征量

轮廓筛出来之后，要从它身上提取"位置/形状"信息：

| 函数 | 作用 | 输出 |
|------|------|------|
| `cv2.minEnclosingCircle(cnt)` | 最小外接圆 | `((cx, cy), radius)` 浮点 —— **圆环中心定位用它** |
| `cv2.minAreaRect(cnt)` | 最小面积外接旋转矩形 | `((cx,cy),(w,h),angle)` —— 矩形地标中心+角度 |
| `cv2.boundingRect(cnt)` | 正置外接矩形 | `(x, y, w, h)` 整数，画框方便 |
| `cv2.moments(cnt)` | 矩（面积/质心等统计量） | `M['m10']/M['m00']`=质心x —— **物块质心用它** |

```python
# 圆环：内外轮廓的中心取平均更稳
(cx, cy), r = cv2.minEnclosingCircle(cnt)     # 注意返回的坐标是 (x, y) 浮点

# 物块质心
M = cv2.moments(cnt)
if M["m00"] != 0:
    cx = int(M["m10"] / M["m00"])
    cy = int(M["m01"] / M["m00"])

# 矩形地标
rect = cv2.minAreaRect(cnt)
box = cv2.boxPoints(rect).astype(int)         # 4个角点，可送去做透视/PnP
```

---

## 8. 霍夫变换

从**灰度/边缘图**里找解析形状。了解即可，本项目主方案是"HSV+轮廓"，霍夫是备选。

| 函数 | 作用 | 备注 |
|------|------|------|
| `cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1, minDist=..., param1=..., param2=..., minRadius=..., maxRadius=...)` | 找圆 | 全图 720p 跑 >100ms，**只在 ROI 小图上用**；对残缺圆鲁棒 |
| `cv2.HoughLinesP(edges, 1, np.pi/180, threshold, minLineLength, maxLineGap)` | 找线段 | 地图边线、停车线可能用 |
| `cv2.Canny(img, t1, t2)` | 边缘检测 | 霍夫的前置步骤 |

```python
gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
gray = cv2.medianBlur(gray, 5)
circles = cv2.HoughCircles(gray, cv2.HOUGH_GRADIENT, dp=1, minDist=50,
                           param1=120, param2=40, minRadius=10, maxRadius=100)
# 返回 None 或 shape=(N,1,3) 的 [cx, cy, r] 数组
```

---

## 9. 相机标定与坐标解算（★★★ 本项目核心）

### 9.1 棋盘格标定内参

| 函数 | 作用 |
|------|------|
| `cv2.findChessboardCorners(img, (cols, rows), None)` | 找棋盘内角点。返回 `(是否找到, 角点像素坐标)` |
| `cv2.cornerSubPix(gray, corners, (11,11), (-1,-1), criteria)` | 角点亚像素细化，**必做**，精度直接决定标定质量 |
| `cv2.calibrateCamera(obj_points, img_points, size, None, None)` | 解出内参。返回 `rms, K, dist, rvecs, tvecs` |
| `cv2.undistort(img, K, dist, None, newK)` | 用内参去畸变 |
| `cv2.getOptimalNewCameraMatrix(...)` | 去畸变时计算新的相机矩阵 |

```python
# objp：棋盘的"物理坐标"（比如每格 25mm），Z=0 平面
objp = np.zeros((6*9, 3), np.float32)
objp[:, :2] = np.mgrid[0:9, 0:6].T.reshape(-1, 2) * 25.0   # 单位 mm

obj_points, img_points = [], []
for path in image_list:
    img = cv2.imread(path)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCorners(gray, (9, 6), None)
    if ok:
        corners2 = cv2.cornerSubPix(gray, corners, (11,11), (-1,-1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
        obj_points.append(objp)
        img_points.append(corners2)

rms, K, dist, rvecs, tvecs = cv2.calibrateCamera(
    obj_points, img_points, gray.shape[::-1], None, None)
print("重投影误差 rms =", rms)      # < 0.5 很好，< 1.0 能用
np.savez("calib.npz", K=K, dist=dist)      # 存档，两边平台共用
```

**要点**：
- 内角点数是**内角点**不是格子数：9×6 格的板是 8×5 或 9×6 角点（数内角点！）。
- **标定分辨率必须等于运行分辨率**，换分辨率内参作废。
- 拍照要覆盖画面各区域 + 多种倾斜角度，20 张左右。

### 9.2 单应矩阵：像素 → 地面（mm）

| 函数 | 作用 |
|------|------|
| `cv2.findHomography(src_pts, dst_pts, cv2.RANSAC)` | 求单应矩阵 H：平面上像素坐标 → 平面上物理坐标 的映射。RANSAC 自动剔坏点 |
| `cv2.perspectiveTransform(pts, H)` | 用 H 变换一批点（输入 shape 必须 `(N,1,2)` 浮点） |

```python
# 标定：棋盘放在车底地面，格子间距 40mm
pixel_pts = corners2.reshape(-1, 2)                    # 检测到的角点像素坐标
world_pts = objp[:, :2] * 40.0 / 25.0                 # 换算成实际 mm 坐标
H, _ = cv2.findHomography(pixel_pts, world_pts, cv2.RANSAC)

# 使用：任意像素 → 地面 mm 坐标
uv = np.array([[[640, 360]]], dtype=np.float64)        # shape (N,1,2)
xy = cv2.perspectiveTransform(uv, H)                   # → [[x_mm, y_mm]]
```

**要点**：
- `perspectiveTransform` 输入 shape 必须是 `(N, 1, 2)` 且 float32/64，直接传 `(2,)` 会报错（高频报错点）。
- H 矩阵**绑定了标定时的相机姿态和高度**，相机被动过就要重标。

### 9.3 PnP：已知物体实际尺寸求距离/姿态（备用）

| 函数 | 作用 |
|------|------|
| `cv2.solvePnP(obj_pts, img_pts, K, dist)` | 已知 3D 物点和对应 2D 像素点，解相机相对物体的位姿（R 向量 + t 平移） |
| `cv2.Rodrigues(rvec)` | 旋转向量与旋转矩阵互换 |

二维码、已知边长矩形地标的距离估计走这条线，第一版可不做。

---

## 10. 二维码识别

| 函数 | 作用 |
|------|------|
| `cv2.QRCodeDetector()` | 构造检测器（建一次反复用） |
| `qcd.detectAndDecode(img)` | 一步到位：返回 `(解码内容, 角点数组(N,4,2), 二值化QR图)` |
| `cv2.wechat_qrcode.WeChatQRCode(...)` | opencv-contrib 里的微信引擎，鲁棒性最强（保底方案） |

```python
qcd = cv2.QRCodeDetector()
data, points, _ = qcd.detectAndDecode(frame)
if data:
    center = points[0].mean(axis=0)          # 4角点均值 = 二维码中心像素坐标
    print("内容:", data, "中心:", center)     # center 走单应矩阵 → 地面坐标
```

**要点**：
- 解码失败返回 `data=""`，**必须判空**。
- 小/远/斜的码识别率下降——先整帧粗检，失败时把 ROI 放大 2 倍再试一次，成功率大增。
- 距离远识别不到时别死循环硬试，靠近了再触发。

---

## 11. 绘图与调试可视化

调试全靠"把中间结果画出来"。这些函数都**原地修改**传入的图。

| 函数 | 作用 |
|------|------|
| `cv2.circle(img, (x,y), r, color, thickness)` | 画圆。thickness=-1 实心 |
| `cv2.rectangle(img, (x1,y1), (x2,y2), color, 2)` | 画矩形 |
| `cv2.line(img, pt1, pt2, color, 2)` | 画线 |
| `cv2.polylines(img, [pts], True, color, 2)` | 画多边形（如矩形地标四角点） |
| `cv2.putText(img, text, org, font, scale, color, 2)` | 写字（**不支持中文**，默认英文数字） |
| `cv2.addWeighted(a, 0.7, b, 0.3, 0)` | 两图加权叠加（overlay 显示 mask 效果） |

```python
cv2.circle(frame, (int(cx), int(cy)), 8, (0, 0, 255), -1)     # 红色实心点标中心
cv2.putText(frame, f"({x_mm:.0f},{y_mm:.0f})mm", (int(cx)+10, int(cy)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
```

**调试三板斧**（每个检测器都建议长这样）：
1. 显示 mask（看分割干不干净）；
2. 原图上画轮廓/中心点（看几何对不对）；
3. putText 打印解算坐标（看数值稳不稳）。

---

## 12. NumPy 配合技巧

视觉代码里一半的活是 NumPy，这几个用法高频：

```python
# ① mask 掩码取色：只统计目标区域的颜色
mean_bgr = cv2.mean(img, mask=mask)          # 带 mask 求均值

# ② 像素计数：判断某颜色面积（比轮廓快，粗判用）
pixel_count = cv2.countNonZero(mask)

# ③ 布尔索引：所有命中点的坐标
ys, xs = np.where(mask > 0)

# ④ ROI 裁剪后只处理小图（提速关键！）
roi = frame[y1:y2, x1:x2]
# ...在 roi 上检测，结果坐标加回 (x1, y1) 即全图坐标

# ⑤ 缩放提速：粗检用小图，精检用原图
small = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)

# ⑥ 限制 HSV 的 H 通道取值（诊断分割问题）
print("H均值:", hsv[..., 0][mask > 0].mean())
```

**性能守则**：永远别写 `for y in range(720): for x in range(1280):` 的逐像素 Python 循环——慢 100 倍。一切交给库函数和数组运算。

---

## 13. 常见坑速查表

| 坑 | 症状 | 原因/解法 |
|----|------|-----------|
| imread 返回 None | imshow 报错 | 路径错/中文路径；用 `cv2.imdecode(np.fromfile(...))` |
| 窗口一片白/卡死 | 图不显示 | 忘了 `waitKey()` |
| imshow 一闪而过 | 窗口秒关 | waitKey 参数是 0（等待）而不是 1 |
| 颜色识别全崩 | mask 全黑 | 忘了 BGR→HSV 转换；或 H 范围用错尺度（OpenCV 的 H 最大 180！） |
| 红色识别不到 | mask 空的 | 红色 H 跨 0，要 [0,10]+[170,180] 两段 mask 相加 |
| uint8 相减变正数 | 差值图像出现大片白 | uint8 环绕：`a - b` 下溢；先 `astype(np.int16)` |
| set 帧率不生效 | 实际帧率低 | set 后必须 get 确认；720p 必须设 MJPG |
| 相机越跑延迟越大 | 画面滞后几秒 | 处理 < 采集速度导致缓冲堆积；BUFFERSIZE=1 + 丢帧只处理最新 |
| perspectiveTransform 报错 | shape 不对 | 输入必须是 (N,1,2) 浮点数组 |
| findContours 找不到 | contours 空 | 传了彩色图（要二值图）；或目标全被开运算腐蚀掉了 |
| 换了分辨率精度崩 | 坐标整体偏 | 内参/H 绑定分辨率和相机姿态，变了必须重标 |
| 树莓派上打不开相机 | VideoCapture False | backend 要换 CAP_V4L2；检查 `/dev/video0` 存在与权限 |

---

## 附：综合小示例（单帧颜色地标检测 → 地面坐标）

把 3、5、6、7、9、11 节串起来，这就是视觉模块单个检测器的雏形：

```python
def detect_green_block(frame, H):
    """检测绿色物块，返回其在地面系的 mm 坐标（无则 None）"""
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array([35, 100, 100]), np.array([85, 255, 255]))
    kernel = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = max(contours, key=cv2.contourArea, default=None)
    if best is None or cv2.contourArea(best) < 500:
        return None

    M = cv2.moments(best)
    u = M["m10"] / M["m00"]                     # 质心像素坐标
    v = M["m01"] / M["m00"]

    uv = np.float64([[[u, v]]])
    x_mm, y_mm = cv2.perspectiveTransform(uv, H)[0, 0]
    return float(x_mm), float(y_mm)
```
