# 2027 工创赛智能搬运项目

当前阶段：Windows 编辑、WSL2 Ubuntu 22.04 软件仿真；尚无树莓派 5（由 Pi 4B 升级）。`407` 已替换上电转动例程，实现无执行器输出的安全链路台架固件、PD42封装和可选MPU6050驱动；电机接口已迁至 CAN2（PB12/PB13），PA11/PA12 走 USB OTG_FS 与 Pi 通信；未烧录、未完成物理验收。视觉按 2026-11-16 V2：抓取用顶面直径 + 图像伺服，放环用环心伺服，H 只留粗定位；`grasp` 观测行已接 `vision_main --obs-port`，主循环只记录伺服状态、不下发执行器；车后转盘相机 + 升降下视相机，障碍检测冻结（代码保留），超声波弃用。Pi 5 由 GPIO 5V 直供，相机统一插 USB 3.0 口，雷达（STL-19P）已选型但本轮不开发。

## 从这里开始

- [当前技术基线](docs/当前技术基线.md)：有效决策、实际完成度、下一阶段验收。
- [2026-10-15 项目审查](docs/项目审查-2026-10-15.md)：文档冲突、已修复缺陷、剩余问题及技术建议。
- [工作流](docs/工作流.md)：开发、测试、提交、联调和发布。
- [接口契约](docs/接口契约.md)：坐标、单位、串口版本和硬件资源。
- [时间线与文档索引](docs/时间线与文档索引.md)：如何阅读历史资料。
- [环境与验证记录](docs/环境与验证-2026-10-15.md)：本机配置、验证证据和限制。
- [F407安全与台架联调](docs/F407安全与台架联调.md)：状态机、厂家封装、IMU、裸编码器预留和真实板卡联调顺序。

## 打开隔离 VS Code

在项目根目录的 PowerShell 运行：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\start-vscode.ps1
```

此入口使用独立用户数据与扩展目录，位置为 `%LOCALAPPDATA%\Gongchuang2027\VSCode`。仅双击 workspace 文件不能保证扩展隔离。默认 VS Code 环境保持原样。

VS Code 中 `Ctrl+Shift+B` 执行 Pi 构建测试；“终端 → 运行任务”可选择 `407: 编译（不烧录）`。Codex 可用命令 `Codex: Open Codex Sidebar` 打开；若提示登录，请本人完成登录。Keil Assistant 的 F7 是编译，下载快捷键会操作硬件；断点调试目前在 Keil 内进行。

## 无硬件验证

```powershell
wsl -d Ubuntu-24.04 --cd D:\gongchuang -- bash tools/check-pi.sh
wsl -d Ubuntu-24.04 --cd D:\gongchuang -- bash tools/check-f407.sh
wsl -d Ubuntu-24.04 --cd D:\gongchuang -- python3 tools/smoke_sim.py --zone 1
wsl -d Ubuntu-24.04 --cd D:\gongchuang -- python3 tools/smoke_sim.py --zone 2
```

C++ 使用 Linux termios/pthread。Windows 原生 Python 3.9 不作为项目运行基线。仿真记录与构建输出位于 `.local/` 和 `build/`，不提交 Git。

## 目录与版本管理

| 路径 | 内容 |
|---|---|
| `pi4/Path Planning` | C++17 导航、融合、串口、模拟器、测试与可视化 |
| `pi4/tools` | Python 标定、颜色调参工具 |
| `pi4/vision` | 视觉设计与学习资料 |
| `407` | STM32F407VET6、标准库、Keil ARMCC5 工程；电机走 CAN2 |
| `docs` | 当前基线、接口、工作流、审查和验证记录 |
| `docs/学习笔记` | 视觉、Git、PCB 等学习资料 |
| `docs/f407vet6`、`docs/相关芯片数据手册` | 厂家参考代码与手册；作为资料保留，不当作本项目已完成模块 |
| 根目录 PDF / DOCX | 原始比赛材料、方案和历史笔记 |

统一 Git 仓库根目录是本目录，`pi4` 已不再是嵌套仓库。11 次旧提交保留原哈希；导入基线标签为 `archive/import-2026-10-15`。私有仓库：[richaryangz0/gongchuang-2027](https://github.com/richaryangz0/gongchuang-2027)。
