// motion_main.cpp —— 实机运动解算进程（Issue #42 实机入口骨架）
//
// 运行时接缝（docs/决策层状态机.md §6.1，2026-12-09 定，独立进程拓扑）：
//   视觉(zch·Python) ──TCP 观测行──> 决策层(main.py) ──TCP 指令行──> 本进程 ──USB CDC v2帧──> F407
//
// 骨架能力（安全纪律：**无执行器输出**，不连串口、不发帧）：
//   1. 监听 --port（默认 7000）接受决策层连接；
//   2. 解析决策层指令行（唯一格式定义：pi4/decision/commands.py fmt_cmd）：
//        nav <t> <x> <y> <theta> | align <t> <du> <dv> | pick <t> <target>
//        place <t> <station> <ring> | show_stats <t> <task_code> <picked> <placed>
//   3. 收到 nav 后把 SESSION_CMD v2 帧（零速、token 占位 0）编码到内存缓冲，
//      只打印不发送——编码路径先打通，串口发送待会话/安全链验收后接 serial_node_v2；
//   4. 同一连接回发状态行（占位，待接真 407 STATUS 解析后替换）：
//        f407 DISARMED（连接建立时）
//        arrived 0   （每次收到 nav 后：位姿反馈未接，恒未到达）
//
// 服务逻辑实现：include/motion/cmd_server.h（与回环测试共用）
// 跑法：
//   ./build/motion_main --port 7000          # 等决策层来连
//   ./build/motion_main --port 0             # 系统分配端口（打印实际端口）
//
// 回环测试：tests/test_motion_cmd.cpp（ctest 条目 motion_cmd）
#include <motion/cmd_server.h>

#include <cstdio>
#include <cstring>
#include <cstdlib>

int main(int argc, char** argv) {
    int port = 7000;
    double seconds = 0;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--port") && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = std::atof(argv[++i]);
    }
    motion::MotionMain app(port);
    std::printf("=== motion_main 实机运动解算进程（骨架，无执行器输出）===\n");
    std::printf("监听端口: %d（等决策层连接）\n", app.port());
    app.run(seconds);
    std::printf("退出\n");
    return 0;
}
