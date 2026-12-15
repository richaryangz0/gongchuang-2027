# vision —— 视觉工具（zch，2026-10-27）

> 下一步的执行单（今天/本周做什么、验收口径、文档地图）见 `../视觉_现在做什么_2026-10-27.md`。

组长的 `pi4/vision` 只有文档和三个半成品脚本；这里是**能跑通"像素 → 毫米"的实现**。
目前阶段：双相机（top/rear）、板系 mm + 外参闸门；2026-11-16 V2 起，抓取改走"顶面直径 → 相机 XYZ + 图像伺服"，视觉侧纯几何已落地，C++/真机尚未接。

## 文件

| 文件 | 作用 | 状态 |
|---|---|---|
| `calib_intr.py` | 内参标定（棋盘格 / 非对称圆点 / ChArUco）：实拍、检出预览、RMS、FOV 与各高度覆盖范围 | 可用（合成自检 `tests/test_calib_intr.py`） |
| `tools/make_intr_board.py` | 生成 A4 内参板（棋盘格 + 100 mm 标尺，600 dpi 1-bit，PDF/PNG） | 可用；`print/intr_chessboard_9x6_20mm_A4.pdf` 已生成 |
| `tools/field_review.py` | 场地实拍批量体检：数量 / 环号 / 半径尺度 scale / 耗时 + 失败图（真值从文件名读） | 可用（2026-11-12 加；流程见 `../视觉_场地实测_2026-11-12.md`） |
| `measure_fov.py` | 用尺子量视场：mm/像素 + 视场尺寸 + 高度换算表 | 可用 |
| `calib_h.py` | 单应标定（V2 起降级为放环粗定位/交叉校验）：四角点选 → H → holdout 误差验收 | 可用，实测 2.0 mm |
| `geo.py` | 坐标换算模块：读 H、像素→板系 mm、板系→车系（2D 刚体） | 可用；外参未填 |
| `grasp_geom.py` | **V2 抓取几何**：顶面直径→相机距离 Z、像素→相机 XYZ、夹爪目标像素与偏差；纯函数 + CLI | 可用（单测 `tests/test_grasp_geom.py`） |
| `placement_geom.py` | **V2 放环几何**：环单边间隙、块心→环心偏差、误差预算、两段式松爪步骤；纯函数 + CLI | 可用（单测 `tests/test_placement_geom.py`） |
| `detect_circle.py` | 圆形检测 → 板系毫米坐标 + 半径；支持 `--live` 实时预览 | 可用 |
| `detect_ring.py` | 圆环板：`--method contour`（默认，闭合厚环）/ `--method radial`（印刷同心环板，细线断线；按半径比值定环号，不依赖 H 精度） | 可用（radial 2026-11-12 加） |
| `detect_start.py` | 黄白起点地标：判 1/2 区，零标定（只看画面左/右），n/k 投票锁存；`rear` 相机 | 可用（合成 17 项，2026-11-14） |
| `config/start_zone.yaml` | 黄/白阈值、最小面积、左右→区号映射、投票参数 | 现场可调 |
| `camera.py` | **统一取图入口**：按角色（`top`/`rear`）/ by-id 设备路径 / 编号选相机，MJPG 1280×720，录像/存图，`--list` 列设备、`--check` 自检 | 可用（2026-11-14 双相机改造） |
| `config/cameras.yaml` | 两台相机的设备、端口、分辨率、挂高/俯角（**参数单一来源**） | 待填真实 by-id |
| `replay.py` | 回放录像 | 可用 |
| `config/homography.yaml` | 标定结果（H + 分辨率 + 高度 + holdout 误差） | **临时**，见下 |
| `records/` | 实测记录（条件、数据、结论、复盘） | 持续写 |

依赖：**只用 opencv + numpy**，不需要 PyYAML（yaml 读写是自己实现的，方便在没网的机器上跑）。

## 后盘二维码离线统计（#68）

在 WSL Ubuntu 24.04 的 `pi4/vision/detect` 下运行。用同一条已知任务码采集一批图，换码时另建输入目录。把示例中的期望原文换成实际印刷内容。

```bash
python3 tools/qr_bench.py --dir data/qr --expect 452+321+254+312 --out out/frames.md
python3 tools/qr_bench.py --dir data/qr --group-depth 1 --expect 452+321+254+312 \
  --vote --metadata data/qr/frames.csv --timeout-ms 1000 --out out/votes.md
```

- 散图默认去掉文件名最后的数字帧号，`d200_a00_01.png` 和 `d200_a15_01.png` 分属两个工况。用 `--separator -` 可匹配 `d200-a00-01.png`。
- 连拍推荐每个工况一个子目录，传 `--group-depth 1`。例如 `d200_a00/run1_00.png` 和 `d200_a00/run2_00.png` 属于同一工况的两轮。保留 `capture.py` 连拍文件的原始前缀和序号也可以。每轮须有独立的目录或前缀。只给连续采样序列加 `--vote`，散图不要投票。
- 失败副本放在输入根目录的 `failures/`，保留相对路径。该目录始终排除，`--no-failures` 可停止复制。历史副本会保留，本次统计以报告为准。

### 可选标注

没有时间记录时可同时省略 `--metadata` 和 `--timeout-ms`，仍可统计投票。若提供 UTF-8 CSV，每张输入图须有且只有一行，路径相对输入根目录，用正斜杠。以下数值仅演示格式。

```csv
path,t_ms,visible,reason
d200_a00/run1_00.png,0,0,码板在画面外
d200_a00/run1_01.png,75,1,反光
d200_a00/run1_02.png,150,1,
```

`visible` 由人工判断，1 为可见，0 为不可见，留空为未知。`reason` 填现场备注。`t_ms` 是相对本轮开始的采集时间，按帧号严格递增。每轮可整列留空，启用超时统计时必须完整。不要用文件修改时间或电脑解码耗时填充。命令中的 1000 ms 仅作示例，实测按实际读码预算填写。

### 判读结果

- 总帧包括坏图。可读帧分为正确、误码和未解出。未给 `--expect` 时仅统计非空解码，不判断正误。码框按解码返回的有效四角或原图灰度定位结果单独统计。耗时仅含 `decode_qr`，不含读盘和补测定位。
- 每轮按数字帧号排序，使用独立的 `QrVoter`，最近 5 帧有 3 票一致即锁定。缺号、坏图和未解出占空票。首锁错误计误锁，即便后面纠正也不算通过。通过率以轮数为分母。
- 截止时刻本身有效。到达或越过截止时刻仍未锁定计超时，提前结束且未锁定单列。首个正确帧及首次锁定帧时间只表示对应图像的采集时刻，端到端延迟仍需上机测量。
- 退出码 0 要求全部图片成功且启用投票时每轮均通过。存在失败样本时仍写出报告，退出码为 1。输入为空、标注异常或复制失败同样返回非零。

### 2026-12-15 离线验证

WSL Ubuntu 24.04、Python 3.12.3、OpenCV 4.6.0 下，`python3 tests/test_qr_bench.py -v` 的 12 项用例全部通过。仓库根目录执行 `CI_STRICT_NO_SKIP=1 bash tools/check-pi.sh` 返回 0，唯一已登记跳过项为 `charuco_board_image`（OpenCV 4.6 标定板造图限制）。

用 `tests/fixtures/qr_452.png` 和空白图模拟两轮，每轮 3 帧，第一轮全为码图，第二轮仅中间为码图。模拟采集时刻为 0、50、100 ms，截止 100 ms。开启失败复制连跑三次，均为 4/6 正确、1/2 轮通过、1 轮超时。单帧有失败，三次均如期返回 1。该结果仅验证统计逻辑，后盘相机可用距离、镜头参数和实机延迟仍待实测。

## V2 抓取/放环（2026-11-16）

- 抓取不再走 H：每帧用顶面 Φ30 反解 `Z=f·30/d_t`，横向 `X,Y=(u−cx)Z/f`；伺服目标 `u*=cx+f·bx/Z`、`v*=cy+f·by/Z`。
- `detect_block.py` 已输出 `r_px`；`grasp_geom.py` 的 `grasp_from_block()` 直接吃 `Block.u/v/r_px`，负责纯几何。
- 放环 P1 纯几何（`placement_geom.py`）：1 环 53mm 单边 1.5mm；块心/环心像素偏差、误差预算、两段式松爪步骤。未接执行器/抬升复查。
- `obs_client.py --source grasp` 已能发 `grasp <t> <x> <y> <z> <du> <dv> <conf>` 行；`vision_main --obs-port 6000` 已接 TCP 监听，主循环只记录 `ServoController` 状态（RUNNING/CONVERGED/TIMEOUT/DIVERGING），**不下发执行器**。
- 本机联调（C++ 端只记录，不动执行器）：

```bash
# 终端 1：vision_main 监听 6000（--device 用 sim_f407 PTY 或真 407 串口）
./build/vision_main --device /dev/ttyACM0 --mode idle --time 10 --obs-port 6000
# 终端 2：发 grasp 行
python3 obs_client.py --image tests/_blk1_six.png --source grasp --port 6000 \
  --allow-placeholder-extrinsic --grasp-bx 20 --grasp-by -10
```

- 未验证：相机↔夹爪偏移 b、f 的实际内参、顶面遮挡/同色多块、伺服收敛与松爪位移。

## 怎么跑（Windows，相机 python 必须在 ASCII 路径）

```powershell
# 相机用的解释器（路径含中文的 venv 打不开 UVC 相机，见 相机上手_DCXGW10.md 第 5 节）
$py = "$env:LOCALAPPDATA\camenv\Scripts\python.exe"

# 1) 量视场
& $py measure_fov.py --index 1

# 2) 标定（先画 200x150 mm 长方形，四角点选）
& $py calib_h.py --index 1

# 2.5) 内参（棋盘格 9x6 / 格边 25mm；先 --preview 确认每张都检到）
& $py calib_intr.py --capture out/intr_imgs --index 1 --board chessboard:9x6
& $py calib_intr.py --dir out/intr_imgs --board chessboard:9x6 --square 25 --preview
& $py calib_intr.py --dir out/intr_imgs --board chessboard:9x6 --square 25

# 3) 检测圆并输出毫米
& $py detect_circle.py --index 1 --live
```

## Pi 5 双相机（2026-11-13 起）

| 角色 | 位置 | 离地 / 俯角 | 任务 | 端口 |
|---|---|---|---|---|
| `top` | 升降机构上，垂直向下（抓取时不动） | 300 mm / 0° | 转盘盘心、物料、圆环 | **6000** |
| `rear` | 车后转盘 | 159 mm / 下倾 28° | 二维码、障碍物扫描、起点黄白地标 | **6001** |

**端口即角色**：观测行里没有相机字段，C++ 侧按端口区分来源（两个监听端口尚未实现）。

```bash
# Pi 上：先按实际设备改 config/cameras.yaml 的 by-id（查法见下）
python3 camera.py --list                 # /dev/video* + /dev/v4l/by-id/* + 配置里的角色
python3 camera.py --check --camera top   # 能打开 + 能读到一帧（0=通过）
python3 camera.py --check --camera rear

# 两路各起一个进程（systemd 模板：vision@top / vision@rear）
ROLE=top  bash scripts/run_vision.sh     # 6000: disk/ring/block
ROLE=rear bash scripts/run_vision.sh     # 6001: qr
ROLE=rear bash scripts/preflight.sh rear # 跑前自检
```

Windows 调试仍可用编号：`python3 camera.py --index 1`、`obs_client.py --index 1 --source all`。
Linux 上用编号会告警——编号随插拔跳，**开错一台不报错但毫米全错**，所以上车只认 by-id。

## 实测数据（2026-10-27）

| 项 | 值 | 条件 |
|---|---|---|
| 视场 | 415.6 × 233.8 mm | 1280×720，300 mm 高，0.3247 mm/px |
| 水平视角 | ≈69° | 由上反推 |
| 单应标定 holdout | 平均 2.00 mm，最大 3.63 mm（3 点） | 200×150 mm 纸，300 mm 高 |
| 圆检测数学 | 合成环板 6 环，圆心误差 < 0.01 mm，半径全对 | 合成图，非真机 |

## 内参（2026-11-11 起先做这个：组长定"先内参，H/外参后面再改"）

- 内参只跟**相机 + 焦距 + 分辨率**绑定，跟装车位姿、高度无关，所以现在就能在桌上标完。
- 流程：`--capture` 实拍（画面实时显示有没有检到板）→ `--preview` 逐张打勾 → 默认命令标定。
- 判据：**RMS < 1.0 px**（< 0.5 好）；产物 `config/camera_intrinsics.yaml`（K/D/分辨率/RMS）。
- 打印：**等比**（"实际大小"/100%），不要"适应页面"造成拉伸；`--square` 用卡尺量的实际值。
  等比缩放本身不影响内参（等价于换单位），**横竖比例被改**才会把 fx/fy 带偏。
  现成板子：`print/intr_chessboard_9x6_20mm_A4.pdf`（9x6 内角点、格边 20 mm、带 100 mm 标尺），
  打印后量标尺，实测 X mm 就把 `--square` 填 `20*X/100`。
- [!] 标完不是终点：管线要先 `undistort`、再**重做单应**。现在 `config/homography.yaml`
  是在原图上点的，直接拿它解去畸变后的图会整体偏小/偏大。

## 已知限制（重要）

1. **标定是临时的**：相机还没固定件，手摆在书堆上；H 只对那一刻的位姿有效，挪动相机就得重标（10 分钟）。
2. **外参没实测**：`config/extrinsics.yaml` 里 `measured: false`，`obs_client` 会**拒绝**发车系坐标
   （`--allow-placeholder-extrinsic` 只做链路调试）。到"激光点小车系"还差这一步。
3. **三类平面各一套 H 还没做**：H 只覆盖一个高度。转盘面高 80~100mm、物块顶面高 80mm，
   用地面那套 H 解算会**径向放大**（h=300 时 z=80 → ×1.36、z=100 → ×1.50）。
4. `h_calib=300` 是估的：H 反算的中心尺度 0.2787 mm/px，比尺子量的 0.3247 低 15%，说明实际高度约 260 mm。
5. 只用过一个相机、一种光照；颜色阈值是手调的（`config/colors.json` 还没生成）。

## 下一步

- [ ] **场地实测一轮（有实物后先做这个）**：拍 17 张带真值命名的图 → 在环那一层标 H → `tools/field_review.py` 看 scale/ids/count，判据与改法见 `../视觉_场地实测_2026-11-12.md`
- [ ] 装车后：外参 φ/t 实测（`extrinsics.yaml` 的 measured 改 true）+ 三类平面各自一套 H
- [ ] 去畸变：内参标定 → `config/camera_intrinsics.yaml`，管线加 undistort
- [ ] `landmark`（3 孔板）检测器，或从协议里删掉这一行
- [ ] 真图数据集与失败样本归档（`data/` 目前被 .gitignore 排除，注意备份）

## 2026-11-05 这批改动（P0-1/3/5 + 跨语言 fixture）

| 改动 | 文件 | 验收 |
|---|---|---|
| 分辨率守卫：帧尺寸 ≠ H 标定分辨率直接退出 | `geo.check_resolution` / `require_resolution` | `tests/test_geo.py` |
| 外参外置 + `measured` 闸门（没实测拒发车系） | `config/extrinsics.yaml`、`geo.load_extrinsics/require_extrinsics`、`obs_client --extrinsics` | `tests/test_geo.py`；`obs_client --image ...` 应被拦 |
| 环号按标称外径表（53/58/65/75/85/95）定号，漏检不串号 | `detect_ring._assign_ring_idx`、`--diameters/--diameters-tol` | `tests/test_ring_ladder.py` |
| 环号上限 1..6（不再丢 4~6 环） | `obs_client --max-ring-idx`（默认 6） | `tests/test_obs_lines.py` |
| 观测行格式跨语言锁定 | `tests/fixtures/obs_lines.txt` + `tests/test_obs_lines.py` | 全绿；C++ 侧配合见 `tests/fixtures/C++侧改动.md` |

跑全部自检（用 camenv 解释器）：

```powershell
$py = "$env:LOCALAPPDATA\camenv\Scripts\python.exe"
foreach ($t in Get-ChildItem tests\test_*.py) { & $py $t.FullName }
```

