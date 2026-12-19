cmake_minimum_required(VERSION 3.16)
# motion —— 运动解算 C++ 模块（Issue #42，2026-12-09 由 "Path Planning"/vision 改名：
# 视觉算法在 Python 侧 pi4/vision/detect，本模块只做目标位姿→四轮速度/舵机角度、
# 协议与 F407 链路；观测消费（obs_node/servo）是从视觉接收数据的接缝）
project(motion CXX)

# 移植纪律：只写 C++17（基线 Ubuntu 24.04 / GCC 13；旧 22.04 / GCC 11 也支持）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)
enable_testing()

# ================================================================
# 实机链路（真车运行的部分）
# ================================================================

# 公共库：协议/运动学/地图/遥测/观测消费/串口节点/融合/A*
add_library(motion_core STATIC
    src/protocol.cpp
    src/kinematics.cpp
    src/map.cpp
    src/telemetry.cpp
    src/obs_node.cpp
    src/serial_node.cpp
    src/serial_node_v2.cpp
    src/evlog.cpp
    src/fusion_node.cpp
    src/planner_node.cpp
    src/pathplanner.cpp)
target_include_directories(motion_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(motion_core PUBLIC Threads::Threads)
target_compile_options(motion_core PUBLIC -Wall -Wextra)

# 实机运动解算进程（运行时接缝见 docs/决策层状态机.md §6.1）：
#   监听 7000 收决策层指令行（pi4/decision/commands.py fmt_cmd 格式）
#   → 解析/运动学 → SESSION_CMD v2 帧编码（**不发送**：当前无执行器输出纪律）
#   → 同一连接回发状态行（arrived/f407，占位待接 serial STATUS 解析）
add_executable(motion_main src/motion_main.cpp)
target_link_libraries(motion_main PRIVATE motion_core)
target_compile_options(motion_main PRIVATE -Wall -Wextra)

# v2 握手最小验证工具（对着真 407 跑，全程零速）
add_executable(serial_v2_smoke src/serial_v2_smoke.cpp)
target_link_libraries(serial_v2_smoke PRIVATE motion_core)
target_compile_options(serial_v2_smoke PRIVATE -Wall -Wextra)

add_library(chassis_session STATIC src/chassis_session.cpp)
target_link_libraries(chassis_session PUBLIC motion_core)
target_compile_options(chassis_session PRIVATE -Wall -Wextra)
target_link_libraries(motion_main PRIVATE chassis_session)
add_executable(chassis_v2 src/chassis_v2.cpp)
target_link_libraries(chassis_v2 PRIVATE chassis_session)
target_compile_options(chassis_v2 PRIVATE -Wall -Wextra)

add_executable(ops9_replay src/ops9_replay.cpp)
target_link_libraries(ops9_replay PRIVATE motion_core)
target_compile_options(ops9_replay PRIVATE -Wall -Wextra)

# ================================================================
# 单元测试（判据层，risk.py gate 簇覆盖；用例数下限见 tools/audit/l0_guard.py）
# ================================================================

# 基础模块单元测试（协议/运动学/Mailbox/Node）
add_executable(motion_test tests/test_base.cpp)
target_link_libraries(motion_test PRIVATE motion_core)
target_compile_options(motion_test PRIVATE -Wall -Wextra)

# M1 模块单元测试（地图/PID/模型/ClockSync/遥测）
add_executable(motion_test_m1 tests/test_m1.cpp)
target_link_libraries(motion_test_m1 PRIVATE motion_core)
target_compile_options(motion_test_m1 PRIVATE -Wall -Wextra)

add_executable(motion_test_regressions tests/test_regressions.cpp)
target_link_libraries(motion_test_regressions PRIVATE motion_core util)
add_executable(motion_test_evlog tests/test_evlog.cpp)
target_link_libraries(motion_test_evlog PRIVATE motion_core)
add_executable(motion_test_servo tests/test_servo.cpp)
target_link_libraries(motion_test_servo PRIVATE motion_core)
add_executable(motion_test_obs_node tests/test_obs_node.cpp)
target_link_libraries(motion_test_obs_node PRIVATE motion_core)

# 实机入口指令行回环（决策层 fmt_cmd 格式解析 + nav 闭环 E2E + v2 编码 + 状态行）
add_executable(motion_test_cmd tests/test_motion_cmd.cpp)
target_link_libraries(motion_test_cmd PRIVATE motion_core)
target_compile_options(motion_test_cmd PRIVATE -Wall -Wextra)

# 伺服外环 + 地标校正（issue #35 纯逻辑缺口，纯函数无硬件）
add_executable(motion_test_motion tests/test_motion.cpp)
target_link_libraries(motion_test_motion PRIVATE motion_core)
target_compile_options(motion_test_motion PRIVATE -Wall -Wextra)

# nav 位姿闭环控制律（纯逻辑：三段式相位/斜坡/wrap/收敛，无 IO）
add_executable(motion_test_nav tests/test_nav_controller.cpp)
target_link_libraries(motion_test_nav PRIVATE motion_core)
target_compile_options(motion_test_nav PRIVATE -Wall -Wextra)

# Run from the source directory because map tests use config/map_field.yaml.
add_test(NAME base COMMAND motion_test)
add_test(NAME m1 COMMAND motion_test_m1)
add_test(NAME audit_regressions COMMAND motion_test_regressions)
add_test(NAME evlog COMMAND motion_test_evlog)
add_test(NAME servo COMMAND motion_test_servo)
add_test(NAME obs_node COMMAND motion_test_obs_node)
add_test(NAME motion_cmd COMMAND motion_test_cmd)
add_test(NAME motion COMMAND motion_test_motion)
add_test(NAME motion_nav COMMAND motion_test_nav)

# 观测行 fixture 的 C++ 侧：与 Python test_calib_intr/test_obs_lines 读同一份向量，
# 保证 grasp/turntable 的字段格式两端不漂（PR #38）
add_executable(motion_test_obs_fixture tests/test_obs_fixture.cpp)
target_link_libraries(motion_test_obs_fixture PRIVATE motion_core)
target_compile_options(motion_test_obs_fixture PRIVATE -Wall -Wextra)
target_compile_definitions(motion_test_obs_fixture PRIVATE
    OBS_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../vision/detect/tests/fixtures/obs_lines.txt")
add_test(NAME obs_fixture COMMAND motion_test_obs_fixture)
set_tests_properties(base m1 audit_regressions evlog servo obs_node motion_cmd motion motion_nav obs_fixture
    PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 60)

# ================================================================
# 仿真台架与离线工具（不进实车链路；本地/WSL 验证用）
# ================================================================

# v2 仿真专用，入口为 pi4/sim/sim_main.py --demo
add_library(pty_match STATIC sim/nav_v2.cpp)
target_link_libraries(pty_match PUBLIC motion_core)
target_compile_options(pty_match PRIVATE -Wall -Wextra)
target_link_libraries(motion_main PRIVATE pty_match)
add_executable(sim_nav_v2 sim/pty_main.cpp)
add_library(sim_raw_servo SHARED sim/raw_servo.cpp src/kinematics.cpp src/protocol.cpp)
target_include_directories(sim_raw_servo PRIVATE include)
target_compile_options(sim_raw_servo PRIVATE -Wall -Wextra)
set(F407_CORE "${CMAKE_CURRENT_SOURCE_DIR}/../../407/Core")
# Pi 运动库可独立部署。只有完整仓库的整场模拟器依赖 MCU 源码和 C 编译器。
if(IS_DIRECTORY "${F407_CORE}")
    enable_language(C)
    set(SIM_407_SOURCES sim/f407_host.c sim/wheel_bus.c
        ${F407_CORE}/wheel_group.c
        ${F407_CORE}/drive.c ${F407_CORE}/pd42.c
        ${F407_CORE}/axes.c ${F407_CORE}/wire.c ${F407_CORE}/safety.c
        ${F407_CORE}/encoder.c ${F407_CORE}/mpu6050.c)
    # 2026-12-20 起 407 只有一套速度上限（6400 步/s 包络，不再分 Chassis/ChassisFast），
    # 虚拟 407 也只编一份，避免仿真比实车更严或更松。
    foreach(core IN ITEMS sim_f407_core)
        add_library(${core} SHARED ${SIM_407_SOURCES})
        target_include_directories(${core} PRIVATE ${F407_CORE})
        target_compile_options(${core} PRIVATE -Wall -Wextra -fwrapv)
        add_dependencies(sim_nav_v2 ${core})
    endforeach()
else()
    message(STATUS "407/Core absent: building standalone motion without native 407 simulation")
endif()
add_executable(sim_replay_v2 sim/replay_v2.cpp)
target_link_libraries(sim_replay_v2 PRIVATE motion_core)
target_compile_options(sim_replay_v2 PRIVATE -Wall -Wextra)
add_dependencies(sim_nav_v2 sim_replay_v2)
target_link_libraries(sim_nav_v2 PRIVATE pty_match)
add_dependencies(sim_nav_v2 motion_main)
target_compile_options(sim_nav_v2 PRIVATE -Wall -Wextra)

# sim_f407：假 F407 模拟器（PTY 串口，配合 bench_main 或真链路测试）
add_executable(sim_f407 sim/sim_f407.cpp)
target_link_libraries(sim_f407 PRIVATE motion_core)
target_compile_options(sim_f407 PRIVATE -Wall -Wextra)

# bench_main：M1 台架全链路主程序（SerialNode+FusionNode+PlannerNode+遥测，
# 原名 vision_main，Issue #42 改名；与 sim_f407 配合做闭环仿真/台架验证）
add_executable(bench_main src/bench_main.cpp)
target_link_libraries(bench_main PRIVATE motion_core)
target_compile_options(bench_main PRIVATE -Wall -Wextra)

# motion_demo：M0 框架验证 demo（Mailbox 最新值语义 + 节点启停，约 2s 自动退出）
add_executable(motion_demo src/main.cpp)
target_link_libraries(motion_demo PRIVATE motion_core)
target_compile_options(motion_demo PRIVATE -Wall -Wextra)

# evlog_replay：关键事件日志回放（离线）：报告 + 喂回规划器 + 推 viewer
add_executable(evlog_replay src/evlog_replay.cpp)
target_link_libraries(evlog_replay PRIVATE motion_core)
target_compile_options(evlog_replay PRIVATE -Wall -Wextra)

# ---- LEGACY（历史资产，校赛基线不使用）----
# A* 平移方向代价对比实验（2026-12-05 时间代价实验 P0）。当前基线为
# "路径写死 + 配置文件参数、无动态避障"（docs/当前技术基线.md），A* 路径规划
# （pathplanner/planner_node/map + 本工具）属实验/历史资产：保留源码与测试
# （L0/L1 判据计数不回退），实机链路不经过它；后续若弃用再评估归档。
add_executable(astar_bench tools/astar_bench.cpp)
target_link_libraries(astar_bench PRIVATE motion_core)
target_compile_options(astar_bench PRIVATE -Wall -Wextra)

# 历史：M2 原计划用 C++ CameraNode/VisionNode 并 find_package(OpenCV)；
# 现视觉在 Python 侧（pi4/vision/detect），C++ 只做运动解算与协议，不 link OpenCV。
