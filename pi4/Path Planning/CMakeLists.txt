cmake_minimum_required(VERSION 3.16)
project(vision CXX)

# 移植纪律：只写 C++17（Ubuntu 22.04 GCC 11 / 24.04 GCC 13 都完整支持）
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

find_package(Threads REQUIRED)
enable_testing()

# ---- 公共库：协议/运动学/地图/遥测/三节点/A* 避障 ----
add_library(vision_core STATIC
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
target_include_directories(vision_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_link_libraries(vision_core PUBLIC Threads::Threads)
target_compile_options(vision_core PUBLIC -Wall -Wextra)

# M0：框架验证 demo（Mailbox 最新值语义 + 节点启停）
add_executable(vision_demo src/main.cpp)
target_link_libraries(vision_demo PRIVATE vision_core)
target_compile_options(vision_demo PRIVATE -Wall -Wextra)

# 基础模块单元测试（协议/运动学/Mailbox/Node）
add_executable(vision_test tests/test_base.cpp)
target_link_libraries(vision_test PRIVATE vision_core)
target_compile_options(vision_test PRIVATE -Wall -Wextra)

# M1 模块单元测试（地图/PID/模型/ClockSync/遥测）
add_executable(vision_test_m1 tests/test_m1.cpp)
target_link_libraries(vision_test_m1 PRIVATE vision_core)
target_compile_options(vision_test_m1 PRIVATE -Wall -Wextra)

# M1：sim_f407 模拟器（复用协议/运动学/模型函数）
add_executable(sim_f407 sim/sim_f407.cpp)
target_link_libraries(sim_f407 PRIVATE vision_core)
target_compile_options(sim_f407 PRIVATE -Wall -Wextra)

# M1：全链路主程序（SerialNode + FusionNode + PlannerNode + 遥测）
add_executable(vision_main src/vision_main.cpp)
target_link_libraries(vision_main PRIVATE vision_core)
target_compile_options(vision_main PRIVATE -Wall -Wextra)

# v2 握手最小验证工具（对着真 407 跑，全程零速）
add_executable(serial_v2_smoke src/serial_v2_smoke.cpp)
target_link_libraries(serial_v2_smoke PRIVATE vision_core)
target_compile_options(serial_v2_smoke PRIVATE -Wall -Wextra)

# 关键事件日志回放（离线）：报告 + 喂回规划器 + 推现有 viewer
add_executable(evlog_replay src/evlog_replay.cpp)
target_link_libraries(evlog_replay PRIVATE vision_core)
target_compile_options(evlog_replay PRIVATE -Wall -Wextra)

# A* 平移方向代价对比实验（2026-12-05 时间代价实验 P0；距离代价 vs 时间代价量化）
add_executable(astar_bench tools/astar_bench.cpp)
target_link_libraries(astar_bench PRIVATE vision_core)
target_compile_options(astar_bench PRIVATE -Wall -Wextra)

# Run from the source directory because map tests use config/map_field.yaml.
add_test(NAME base COMMAND vision_test)
add_test(NAME m1 COMMAND vision_test_m1)
add_executable(vision_test_regressions tests/test_regressions.cpp)
target_link_libraries(vision_test_regressions PRIVATE vision_core util)
add_test(NAME audit_regressions COMMAND vision_test_regressions)
add_executable(vision_test_evlog tests/test_evlog.cpp)
target_link_libraries(vision_test_evlog PRIVATE vision_core)
target_compile_options(vision_test_evlog PRIVATE -Wall -Wextra)
add_test(NAME evlog COMMAND vision_test_evlog)

# V2 观测行 + 抓取伺服状态机（纯逻辑，无硬件）
add_executable(vision_test_servo tests/test_servo.cpp)
target_link_libraries(vision_test_servo PRIVATE vision_core)
target_compile_options(vision_test_servo PRIVATE -Wall -Wextra)
add_test(NAME servo COMMAND vision_test_servo)

# V2 观测 TCP 监听（本地回环）
add_executable(vision_test_obs_node tests/test_obs_node.cpp)
target_link_libraries(vision_test_obs_node PRIVATE vision_core)
target_compile_options(vision_test_obs_node PRIVATE -Wall -Wextra)
add_test(NAME obs_node COMMAND vision_test_obs_node)

# 观测行 fixture 的 C++ 侧：与 Python test_obs_lines.py 读同一份向量，
# 保证 grasp/turntable 的字段格式两端不漂（#34）
add_executable(vision_test_obs_fixture tests/test_obs_fixture.cpp)
target_link_libraries(vision_test_obs_fixture PRIVATE vision_core)
target_compile_options(vision_test_obs_fixture PRIVATE -Wall -Wextra)
target_compile_definitions(vision_test_obs_fixture PRIVATE
    OBS_FIXTURE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../vision/detect/tests/fixtures/obs_lines.txt")
add_test(NAME obs_fixture COMMAND vision_test_obs_fixture)
set_tests_properties(base m1 audit_regressions evlog servo obs_node obs_fixture PROPERTIES WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} TIMEOUT 30)

# M2：CameraNode + VisionNode（需要 find_package(OpenCV 4.5.4 REQUIRED)）
