# Pi 5 双相机：取图入口、按角色分端口（2026-11-14）

分支 `feat/vision-pi5-dual-camera`。本文记录**本次改动、用户确认的参数、已验证与未验证**。
参数一律以 `config/cameras.yaml` 为单一来源；本文只解释为什么是这个值。

## 1. 用户确认的分工（2026-11-13/14）

| 角色 | 安装 | 参数 | 任务 | 端口 |
|---|---|---|---|---|
| `top` | 升降机构上，垂直向下 | 离地约 300 mm；随升降可动，**抓取时不动** | 识别转盘/盘心 → 物料 → 拿取 → 圆环 → 放下 | 6000 |
| `rear` | 车后转盘 | 离地 159 mm（可调）、下倾 28° | 二维码 + 障碍物扫描 + 起点黄白地标 | 6001 |

为什么 `rear` 是 159 mm / 28°（方案 A）：

- 二维码 **80×80 mm（含边框）**，板为 A4 横放 297×210 mm、竖立、码在板中间（规则文档）。
- 工作距离保持 100 mm（`qr` 站点 x=0.24，不改规划）时，相机 159 mm 高、下倾 28° 下：
  码心相对画面中心差 0.4°，上下余量约 3.6°；地面盲区约 137 mm，地面覆盖 0.14~1.35 m。
- 下倾 20° 的方案在同样高度下会把二维码下边切掉（偏下 8.4°），故不采用。

## 2. 本次改动

| 文件 | 改动 |
|---|---|
| `camera.py` | 重写为**统一取图模块 + CLI**：按 `--camera <角色>` / `--device <by-id>` / `--index` 解析设备；请求 MJPG+分辨率+帧率；分辨率不符告警；新增 `--list`、`--check` |
| `config/cameras.yaml` | 新增。两台相机的 by-id、Windows 调试编号、端口、分辨率、挂高/俯角、各平面 H 的登记位置 |
| `geo.py` | 新增 `read_config()`（一层嵌套 + 标量的 yaml 子集，不引入 PyYAML） |
| `obs_client.py` | 新增 `--camera` / `--device`；端口与检测器按角色取（top→disk/ring/block，rear→qr）；`--port` 缺省改为“角色端口 → 6000” |
| `scripts/run_vision.sh` | `CAM_INDEX` → `ROLE`；端口从配置取；不再硬编码 6000 |
| `scripts/vision@.service` | 新增模板单元（`%i` = top/rear），替换只有一路的 `vision.service` |
| `scripts/vision.service` | 删除（单相机时代的遗留，`WorkingDirectory` 还是 `/home/ubuntu/vision`） |
| `scripts/preflight.sh` | 按角色调 `camera.py --check`（设备存在 + 能读到帧），不再只看 `/dev/video0`；端口从配置读 |
| `scripts/planner.service`、`start_all.sh` | 去掉 `--obs-port`：`vision_main` 不认这个参数，传了会以“未知参数”退出（既有缺陷） |
| `tests/test_camera_spec.py` | 新增：设备解析优先级、配置读取、缺设备硬停、仓库配置齐全 |
| `tools/check-pi.sh` | 加 `compileall`（排除 .venv）+ 跑上面这个测试 |

## 3. 为什么不用 `--index`（这次改动的核心理由）

Linux 下每台 UVC 相机通常占 1~2 个 `/dev/videoN`（含 metadata 节点），插拔/枚举顺序一变编号就跳。
两台相机时**开错一台不会报错**：照样出图、照样乘 H、照样发毫米，只是发的是另一路的坐标。
所以：

- Pi 上按 `/dev/v4l/by-id/...` 选设备，设备不存在**直接硬停**，不退回编号；
- 只有 Windows 调试允许按编号**自动试 0~3**（原来的行为保留）；
- Linux 上给编号会打印警告。

## 4. 已验证（2026-11-14，Windows 本机）

| 项 | 命令 | 结果 |
|---|---|---|
| 相机解析测试 | `python tests/test_camera_spec.py` | 20 项全 PASS（Windows 分支：角色→`index_win`） |
| 配置读取 | `camera.py --list` | 读到 top=6000/index 1/h300、rear=6001/index 2/h159/28° |
| 失败路径 | `camera.py --check --device C:\nope\video0` | 返回 1 并给出下一步提示，不崩溃 |
| 未知角色 | `camera.py --check --camera nope` | 返回 1，提示现有角色 |
| 角色接线 | `obs_client.py --camera rear --image out/intr_imgs/intr_000.png --dry-run` | `role: rear  detectors: qr`，分辨率校验通过，退出码 0 |

工具版本：本机 `cv2 5.0.0`（venv），以 CI 的 Ubuntu `python3-opencv 4.5.4` 为准；
本地 5.0.0 曾因 params 里的浮点 FPS 报 `Bad argument`，已改成整数传入。

## 5. 未验证（不能当完成）

- **Pi 5 真机**：无板子，`--check` 与 by-id 名称都没在真机上跑过；
- **双端口观测链**：C++ 侧还没有任何观测监听（`obs.h` 不存在），6000/6001 目前只有 Python 端在发；
- **同一 Pi 两台 UVC 同时开**：USB3 口分配、带宽、同一控制器的并发未实测；
- **分辨率协商**：按 `1280×720 MJPG@30` 请求，实际协商值未测；
- **H 按平面选择**：`h_floor`/`h_table` 只在配置里登记，代码还没接线（`--h` 仍是单参数），
  转盘面（z≈80~100 mm）与地面（z≈0）混用会径向放大误差，接线前不要用 `top` 测圆环毫米值；
- **rear 的 159 mm / 28°** 是设计值，实际安装角度未测。

## 6. 下一步

1. `top` 按检测器选 H（`disk`/`block` 用转盘面 H，`ring` 用地面 H），接线配置里的 `h_floor`/`h_table`；
2. `detect_start.py`（黄白地标，`rear`，零标定版 + 投票锁存）—— 本文件下一节已写；
3. `detect_obstacle.py` + `scan_turntable.py`（按 `docs/接口契约.md`「障碍物观测几何」的字段与误差形状）；
4. 协议：新增 `start` / `obstacle` 行 + C++→视觉 `mode` 命令（fixture 先行）；
5. C++ 侧双端口监听（`--obs-port-top/--obs-port-rear`）。

## 7. 第二批：黄白起点地标检测（`detect_start.py`，2026-11-14）

**为什么零标定**：判 1/2 区只需要"地标在画面左半边还是右半边"，不需要像素→毫米，
所以不依赖 H/内参，相机装上就能用。毫米只在给了 H 时作为调试信息。

**为什么黄白必须成对**：只抠白会把地胶、打印纸、反光全收进来；做法是
黄域膨胀后与白域取交集（`white_adj`）当"成对闸门"，再在"黄∪白"里做测地膨胀
（`_grow_within`）扩到整条白，最后闭运算把黄白连成一块再取轮廓。
其中 `_grow_within` 是必须的：白条宽度远大于"与黄接触的那几行"，只数接触部分
会把颜色占比算歪（合成图里 4800 px 的白条只数到 296 px，置信度掉到 0.53）。

**锁存**：`ZoneVoter` n/k 投票（默认 7/5），单帧不锁存、换区要重新攒够票，
避免一键启动时在两个区之间来回切。

| 验证项（合成图，`tests/test_start_synthetic.py`） | 结果 |
|---|---|
| 左/右成对 → zone/side 正确、conf≈0.99 | PASS |
| 只有白 / 只有黄 / 相隔很远 / 面积太小 → 返回 None | PASS |
| 改黄阈值后原图不再命中（配置生效） | PASS |
| `zone_left/zone_right` 可配 | PASS |
| 投票：先锁 left、单帧不切换、连续 right 才切 | PASS |

**未验证**：真实场地黄白地标的外观（尺寸/图案/材质未拿到实物照片）、
`rear` 在 159 mm/28° 下能否拍到它（地面盲区约 137 mm，标记必须在车外 ≥0.15 m）、
现场光照下的阈值。以上都需要实拍图或装车后标定。

**尚未接线**：`start` 观测行还没加（属协议改动，和 `obstacle`、`mode` 一起做）。
当前 `detect_start.py` 只能单独跑或人工看结果。

## 8. 第三批：障碍柱检测 + 转盘几何（2026-11-15）

按 `docs/接口契约.md`「障碍物观测几何」实现，两个文件：

| 文件 | 职责 |
|---|---|
| `detect_obstacle.py` | 单帧检测：暗区分割 → 轮廓/宽高比 → **柱底接触点**（最下沿中位 x）→ 地面 H 投影到板系 mm |
| `scan_turntable.py` | 多角度：`p_t=p_c+b` → `p_b=R_z(θ+零位)·p_t+c`，跨角度聚类去重，输出横向/视线两向不确定度 |

几个刻意的取舍：

- **锚点必须取柱底**：相机低、柱顶不可见；只有柱底落在地面平面上，才满足"像素 + 地面平面"的
  单应假设。用外接框中心会整体偏高，越近偏得越多。
- **不能只靠颜色**：地胶接缝是横的（宽高比很大）、阴影是宽的（底部宽度远超 50 mm）。
  所以加了两道几何闸门：宽高比 `[0.35, 2.2]`、**柱底宽度 ≈ 50 mm 在该距离下的像素宽**（容差 0.45~2.2 倍）。
  合成测试里接缝、阴影、贴边目标都被拒。
- **盲区与远端**：`min_range_mm=137`（159 mm/28°/21.3° 半视角推算）、`max_range_mm=1350`
  （10 mm 柱在 1.35 m 处约 6 px）。盲区内默认丢弃，`--allow-blind-zone` 仅供调试。
- **角度未知就不出横向坐标**：`observation_to_car(obs, None, extr)` 直接抛 `ValueError`，
  只允许当"有/无"用（接口契约原话）。
- **外参没实测就拒发车系**：`require_extrinsics` 与 `geo.require_extrinsics` 同款闸门；
  `config/turntable.yaml` 里 `measured: false`，只有显式 `--allow-placeholder-turntable` 才放行。

| 验证项 | 结果 |
|---|---|
| `tests/test_obstacle_synthetic.py`（14 项）：正常柱、锚点在柱底、坐标/宽度对账、接缝拒绝、阴影拒绝、盲区丢弃/放行、贴边拒绝、双柱、阈值可配 | PASS |
| `tests/test_scan_geometry.py`（22 项）：旋转、往返一致（0/30/90/−45°）、零位偏置、σ 形状、角度未知报错、外参闸门、聚类、多角度合成（n_views=3）、未知角度丢弃 | PASS |
| 端到端：`scan_turntable.py --demo`；`detect_obstacle.py --image` 用 1 px=2 mm 的合成 H 跑通 | PASS |

**未验证**：真实黑柱的对比度/反光、地胶接缝的实际形态、`rear` 的实际安装角、
转盘偏心 b 与回转轴 c（全是占位值）、黑柱能否被 10 mm 高度差的地面打动（地面不平）。
**未接线**：`obstacle` 观测行还没加（协议改动，与 `start`/`mode` 一起做）。
