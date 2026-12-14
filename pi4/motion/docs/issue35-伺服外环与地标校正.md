# issue #35 净增量：伺服外环 + 地标校正

> 2026-12-09。基线：`e67e266`（队长完成 `Path Planning → motion` 目录改名、`vision → motion` 命名空间统一、实机入口骨架 `cmd_server`）。
> 本分支 `feat/servo-landmark-yangsen` 只做 **#35 里基线仍缺的纯逻辑**，不重复队长已实现的部分。

## 一、背景：为什么不 rebase 旧分支

队长 12-09 的改动是**目录级重构**：

| 变更 | 旧 | 新 |
|---|---|---|
| 目录 | `pi4/Path Planning/` | `pi4/motion/` |
| 头文件目录 | `include/vision/` | `include/motion/` |
| 命名空间 | `namespace vision` | `namespace motion` |
| 测试 target | `vision_test_*` | `motion_test_*` |
| 实机入口 | 无 | `src/motion_main.cpp` + `include/motion/cmd_server.h`（队长实现） |

旧分支 `feat/motion-solver-yangsen`（基于 `16f323e`）若 rebase，会因目录整体改名产生大量冲突，且其中 **#42 实机入口骨架（cmd_codec/cmd_listener/motion_main）与队长已实现版本重复**。故放弃旧分支，改在最新 main 上只移植 **#35 的两个净增量模块**。

## 二、本分支新增内容

| 文件 | 作用 |
|---|---|
| `include/motion/servo_drive.h` | **伺服外环**：grasp 像素偏差 `(du,dv)` → 车体系目标速度 `(vx,vy)`。夹爪偏移补偿 + 单应尺度 + P 环 + 限速（≤50mm/s，决策 #12）+ 死区 + 置信度/非有限值保护 |
| `include/motion/landmark_correct.h` | **地标校正**：单地标观测（车系 dx/dy）→ 世界系残差 → 增益 λ 修正位置，带误关联门控；θ 不改（单点无法定角，诚实留白） |
| `tests/test_motion.cpp` | 11 项单测（正常/死区/限幅/置信度/NaN/门控/θ 保持），期望值已用 Python 逐位复算 |
| `CMakeLists.txt` | 新增 target `motion_test_motion` + ctest `motion` |

## 三、边界（AGENTS.md 红线）

- 两个模块都是 **header-only 纯函数**：只输出速度/位姿，**不生成 CMD 帧、不打开串口、不驱动电机**。
- 接线到真实 nav 循环（把 `servoDrive` 的 `(vx,vy)` 送入 `PlannerNode`、把 `correctByLandmark` 插入 `FusionNode` 观测更新）属真机联调，需会话/安全链验收后另行接，**不在本分支**。

## 四、验证

```bash
cd "pi4/motion"
cmake -S . -B build && cmake --build build -j
ctest --test-dir build -R motion --output-on-failure
# 预期：motion 11 项全过；既有 motion_cmd / m1 / servo 等不受影响
```

## 五、#35 五条判据现状

| 判据 | 状态 |
|---|---|
| 目标位姿 → 四轮速度 → v2 帧 | 基线已有（`kinematics` + `protocol` + `cmd_server`） |
| 配置文件读坐标 | 基线已有（`config/map_field.yaml`） |
| 视觉伺服闭环驱动底盘 | **本分支补外环纯函数**（`servo_drive.h`）；接线待真机 |
| 地标校正漂移 | **本分支补观测更新入口**（`landmark_correct.h`）；接线待真机 |
| 决策层接口 | 队长已实现（`cmd_server`，监听 7000，指令行对齐 `fmt_cmd`） |
