# v2 底盘闭环仿真

在项目根目录用 Windows PowerShell 运行

```powershell
python pi4/sim/viewer.py --drive
```

Windows 负责 Open3D。启动器在 WSL 的 Ubuntu-24.04 构建 `sim_nav_v2`，加载场景后才让车出发。默认路线从场心朝图上方出发，向上 320 mm、左转、向左 320 mm，再转向图下方。青色线是仿真车中心轨迹。约 15 秒后保持末帧，按 Esc 退出。

- 开发机需要 Python、NumPy、Open3D 和可用的本机 UDP 回环。本机已验证 WSL 镜像网络。只有 WSL 端需要 CMake 和 C++17 编译器。
- 3D 依赖本地 `sw模型/仿真模型`，也可用环境变量 `SIM_STL_DIR` 指定。需要 `diff_body.STL`、`gimbal_root.STL`、`lift_root.STL`、`extend_root.STL`、`grip_root.STL` 和 `比赛物块1005.STL`。这些文件未入库。无模型也能跑下方无窗口闭环。
- `viewer.py --demo` 仍是独立的机构动画。联动模式只动整车，轮子仍在车体网格内。轮角已在 UDP 中提供，尚未拆分网格独立自转。实时视图用 1.5 mm 顶点聚类，并按总装 1005 的包围盒和面数排除示例盘和游离齿轮，原 STL 不变。

## 无窗口运行与自选目标

在 WSL Ubuntu 24.04 的项目根目录运行

```bash
cmake -S pi4/motion -B pi4/motion/build -DCMAKE_BUILD_TYPE=Release
cmake --build pi4/motion/build --target sim_nav_v2 --parallel 2
python3 pi4/sim/sim_main.py --demo --viewer-port 0
python3 pi4/sim/sim_main.py --nav 1.34,1.52,0 --nav 1.52,1.38,-1.570796327
```

每个 `--nav` 都是地图系**激光点**目标，单位 m、m、rad。可重复给多个目标，逐段到位后再切换。不规划避障，不检查地图可达性。需要观察自选目标时先在 Windows 执行 `python pi4/sim/viewer.py --tcp`，再在 WSL 启动带 `--nav` 的命令。这里的 `--tcp` 沿用旧命名，画面实际接收 UDP 9100。设置 `--viewer-port 0` 可关闭发送。

单独运行虚拟 407 可使用 `--pty /tmp/ttyV407` 或 `--tcp 9000`。PTY 模式只创建新链接，已有路径会保留。TCP 端点监听所有网卡，仅用于受控开发网络。自动闭环不使用这些外部端口。

## 闭环边界

```text
C++ NavController → mecanumIK → SerialNodeV2 → PTY 下行 v2 → Python SimF407
         ↑                                                       │
  车中心 → 激光点 ← 正交轮增量和陀螺积分 ← PTY 上行 ENCODER + IMU   │
                                                                 └→ UDP → Open3D
```

- 仿真进程创建 PTY，C++ 只能通过继承的 PTY master 取得对应 slave。入口不接受真实设备名。`motion_main` 仍只编码。虚拟 407 的 STATUS.wheel 只表示已接受目标，控制器不读取模型真值和 UDP。
- 按[接口契约](../../docs/接口契约.md)，地图原点在场地右下，x 向左，y 向上。C++ 初始车中心为 (1.2, 1.2, π/2)，激光点位于车头前向 0.14 m。SW 以场心为原点，x 右、y 上、z 上，车头初始沿 +y。地图车中心 (x,y,θ) 映射为 SW 的 (1000×(1.2−x), 1000×(y−1.2), 90°−θ×180°/π)。车体右移为正，地图正角速度对应 SW 航向减小。
- 轮序 FL/FR/RL/RR。直连模型取 3200 等效步/转、主动轮半径 0.04 m、轮位绝对值 0.12476 和 0.117 m。单轮上限 ±4000 步/s，同速直行上限约 0.314 m/s。v1 仍用 200×30 步/转。两者都不能据此确定实物驱动器配置（#51）。
- 理想编码器轴 1 向前、轴 2 向右，投影轴均过车中心。每计数 π×58/4096 ≈ 0.04449 mm，累计量取整误差至多半计数。陀螺 z 轴与车体系对齐，量化步长 1/65.5 °/s。模型按恒定车体速度积分圆弧，C++ 独立对角速度做梯形积分，用区间中点航向旋转编码器增量。无噪声、偏置、打滑和物理制动模型。
- 编码器和 IMU 的模型采样共用时间戳，标称 200 Hz。按采样时刻配对，跳过不匹配帧。积分使用 u32 微秒差和模 2³² 计数差，配对及积分每拍仅保留上一组样本。真实传感器独立采样，不能直接套用同戳条件（#50）。
- STATUS 标称 50 Hz，轮速下发标称 100 Hz。虚拟 407 在 READY 要求 100 ms 内的零速确认，ARMED 时 200 ms 未收到合法前进序号的指令会锁 FAULT。C++ 在运行中连续 300 ms 无匹配传感器或 STATUS 时结束会话，单段限时 35 s。正常到位后也发 DISARM，等待撤销确认。结束 JSON 中 `center` 是估计车中心，`truth` 是模型车中心，`final_state=0` 表示已撤销。

## 2026-12-13 验证记录

基于 `667bddd` 加本次 PR #64 的 v2 闭环改动。WSL Ubuntu 24.04 x86_64、Python 3.12.3、GCC 13.3、CMake 3.28.3。Windows Python 3.9、Open3D 0.19、NumPy 2.0.2。默认两段目标，无随机扰动，启动会话标识随机且不参与运动计算。以下是软件模型结果。

| 检查 | 结果 |
|---|---|
| 修复前复现 | PTY 设 1 s 却约 0.25 s 退出并遗留链接。原地转向轮速 (−1000,+1000,−1000,+1000) 步/s 时，偏航速度 0.650 rad/s、陀螺读数 42。修正后分别为 0.325 rad/s、1219 LSB |
| `CI_STRICT_NO_SKIP=1 bash tools/check-pi.sh` | 通过。10 项 CTest、9 项虚拟端点测试、4 项链路联测通过。视觉套件按已有白名单跳过 OpenCV 4.6 的 ChArUco 造图一项 |
| `bash tools/check-f407.sh` | 主机固件核心和字节流故障注入 2 项通过，见 `check-407.log` |
| `python3 pi4/sim/tests/test_link.py LinkTests.test_imu_dropout_ends_motion` | 首次发现撤销后自动重握手，状态回到 READY。修复后连续 5 次断流均未误报到位，最终 DISARMED、目标全零 |
| Windows `python pi4/sim/tests/test_viewer.py` | 10 项检查通过，含去除孤立网格和 90° 旋转平移。实时车体由 1711424 个顶点降至 67819 个。1280×800 隐藏窗口、12 次车体更新和绘制，完整网格均值约 80 ms，实时网格约 27 ms，未含录制开销 |
| `viewer.py --drive` 隐藏窗口录制 | 14.789 s 到位两段，收 ENCODER / IMU 各 2957 帧，2952 对同戳，739 帧 STATUS。CRC、拒绝、坏编码器帧计数全零，最终 DISARMED。视频 334 帧均可解码 |
| 终点判据 | 估计车中心到位阈值 5 mm、0.05 rad。独立模型真值测试上限 8 mm、0.06 rad，录制实得 4.89 mm、0.03287 rad。估计与模型真值相差 0.065 mm、0.00070 rad |
| `tools/audit/` | L0 自检和全量通过，L1 三个变异均捕获。L3 新增 C-14 已覆盖，原有 C-11 外参仍缺测试锚点 |

本机日志和截图在 `.local/sim-v2/`，包括 `check-pi.log`、`before-stop-fix.log`、`dropout.log`、`viewer-test.log`、`record.log`、`track.csv`、`drive0.png` 至 `drive2.png`、`chassis-v2.mp4` 和审计日志。均不入库。未接硬件，未验收真实编码器符号、安装杆臂、驱动器单位、整车停车和比赛任务。
