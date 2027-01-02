cmake_minimum_required(VERSION 3.16)
project(f407_core_tests C)
set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
option(ENABLE_SANITIZERS "Address and undefined behavior sanitizers" OFF)
add_library(f407_core
  ../Core/wire.c
  ../Core/safety.c
  ../Core/axes.c
  ../Core/drive.c
  ../Core/pd42.c
  ../Core/pd42_sched.c
  ../Core/wheel_group.c
  ../Core/imu660ra.c
  ../Core/encoder.c
  ../Core/servo.c
  ../Core/lcd_display.c
)
target_include_directories(f407_core PUBLIC ../Core)
add_compile_options(-Wall -Wextra -Werror -Wpedantic)
target_compile_options(f407_core PRIVATE -Wall -Wextra -Werror -Wpedantic)
if(ENABLE_SANITIZERS)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie)
  add_link_options(-fsanitize=address,undefined -no-pie)
  target_compile_options(f407_core PRIVATE -fsanitize=address,undefined -fno-omit-frame-pointer -fno-pie)
endif()
add_executable(core_tests core_tests.c)
target_link_libraries(core_tests PRIVATE f407_core)
add_executable(wheel_group_tests wheel_group_tests.c)
target_link_libraries(wheel_group_tests PRIVATE f407_core)
add_executable(lcd_tests lcd_tests.c)
target_link_libraries(lcd_tests PRIVATE f407_core)
add_executable(match_peripherals_tests match_peripherals_tests.c ../User/match_peripherals.c)
target_include_directories(match_peripherals_tests PRIVATE ../User ../Board)
target_link_libraries(match_peripherals_tests PRIVATE f407_core)
add_executable(bench_all_tests bench_all_tests.c ../User/bench_all.c ../User/can_probe.c)
target_include_directories(bench_all_tests PRIVATE ../User ../Board)
target_compile_definitions(bench_all_tests PRIVATE BOARD_USB_TEST=9 BOARD_SERVO_ENABLE=1)
target_link_libraries(bench_all_tests PRIVATE f407_core)
add_executable(bench_peer bench_peer.c)
add_executable(boot_mode_tests boot_mode_tests.c ../Board/boot_mode.c)
target_include_directories(boot_mode_tests PRIVATE ../Board ../Core)
target_compile_definitions(boot_mode_tests PRIVATE BOARD_DUAL_MODE=1 BOARD_CHASSIS_ENABLE=1 BOARD_SERVO_ENABLE=1)
target_link_libraries(bench_peer PRIVATE f407_core)
add_executable(uart_log_tests uart_log_tests.c)
target_link_libraries(uart_log_tests PRIVATE f407_core)
enable_testing()
add_test(NAME firmware_dual_chassis COMMAND boot_mode_tests chassis)
add_test(NAME firmware_dual_bench COMMAND boot_mode_tests bench)
add_test(NAME firmware_core COMMAND core_tests)
add_test(NAME firmware_wheel_group COMMAND wheel_group_tests)
add_test(NAME firmware_lcd COMMAND lcd_tests)
add_test(NAME firmware_match_peripherals COMMAND match_peripherals_tests)
add_test(NAME firmware_bench_all COMMAND bench_all_tests)
add_test(NAME firmware_uart_queue COMMAND uart_log_tests)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_test(NAME firmware_uart_pi COMMAND ${Python3_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/test_f407_uart_log.py $<TARGET_FILE:uart_log_tests>)
endif()
add_test(NAME firmware_stream COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_link.py $<TARGET_FILE:bench_peer>)
