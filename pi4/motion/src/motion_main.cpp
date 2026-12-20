// motion_main.cpp —— 实机运动解算进程（Issue #35 片 1：nav 位姿闭环）
//
// 运行时接缝（docs/决策层状态机.md §6.1，2026-12-09 定，独立进程拓扑）：
//   视觉(zch·Python) ──TCP 观测行──> 决策层(main.py) ──TCP 指令行──> 本进程 ──USB CDC v2帧──> F407
//
// --chassis-route 显式运行四轮底盘联调路线。
// --match-pty 只接继承的虚拟串口，用真实 v2 帧与整场 CompetitionIO 联调。
// 以下为保留的 TCP 骨架模式（无执行器输出，不连串口、不发帧）：
//   1. 监听 --port（默认 7000）接受决策层连接；
//   2. 解析决策层指令行（唯一格式定义：pi4/decision/commands.py fmt_cmd）：
//        nav <t> <x> <y> <theta> | align <t> <du> <dv> | pick <t> <target>
//        place <t> <station> <ring> | show_stats <t> <task_code> <picked> <placed>
//   3. nav → 三段式位姿闭环（nav_controller.h，50Hz tick）→ 麦轮 IK → 步进 →
//      SESSION_CMD mode=1 帧编码到内存缓冲（不发送）；到位边沿回发 "arrived 1"；
//   4. 位姿源 = 内置完美底盘模型（默认 --sim-pose 开）：发出的车体速度按激光点
//      杆臂口径积分回灌。验证层级 = 模型仿真，不是真机——真位姿源（407 编码器/
//      IMU 上报）待接口冻结后接入（Issue #35 后续片）；
//   5. 同一连接回发状态行：f407 DISARMED（占位）、arrived 0/1（真实闭环状态）。
//
// 跑法：
//   ./build/motion_main --port 7000                 # 等决策层来连
//   ./build/motion_main --port 0                    # 系统分配端口（打印实际端口）
//   ./build/motion_main --pose 0.14,0.28,1.5708     # 指定初始位姿（世界系 m/rad）
//   ./build/motion_main --no-sim                    # 关闭位姿模型（骨架行为：只编码帧）
//
// 回环测试：tests/test_motion_cmd.cpp（ctest 条目 motion_cmd）、
//           tests/test_nav_controller.cpp（ctest 条目 motion_nav，纯控制律）
#include <motion/cmd_server.h>
#include <motion/pty_match.h>
#include <motion/chassis_session.h>

#include <cstdio>
#include <cstring>
#include <cstdlib>

int main(int argc, char** argv) {
    if (argc > 1 && !std::strcmp(argv[1], "--match-pty"))
        return motion::runPtyMatch(argc - 1, argv + 1);
    if (argc > 1 && !std::strcmp(argv[1], "--chassis-route"))
        return motion::runChassisRoute(argc-1, argv+1);
    int port = 7000;
    double seconds = 0;
    bool simPose = true;
    motion::NavPose initPose;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--port") && i + 1 < argc) port = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--seconds") && i + 1 < argc) seconds = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--no-sim")) simPose = false;
        else if (!std::strcmp(argv[i], "--pose") && i + 1 < argc) {
            float x, y, th;
            if (std::sscanf(argv[++i], "%f,%f,%f", &x, &y, &th) != 3) {
                std::printf("--pose 需要 x,y,th 三个数\n");
                return 2;
            }
            initPose = motion::NavPose{x, y, th};
        }
    }
    motion::MotionMain app(port, initPose, simPose);
    std::printf("=== motion_main 实机运动解算进程（nav 闭环，无执行器输出）===\n");
    std::printf("监听端口: %d（等决策层连接）\n", app.port());
    std::printf("位姿源: %s（初始 %.3f, %.3f, %.3f）\n",
                simPose ? "内置完美底盘模型（模型仿真）" : "无（--no-sim，只编码帧）",
                initPose.x, initPose.y, initPose.theta);
    app.run(seconds);
    std::printf("退出\n");
    return 0;
}
