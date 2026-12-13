// pi4/sim/sim_main.py 启动的 PTY 专用闭环。只接受继承的 PTY master，
// 由内核给出对应 slave，无硬件设备路径选项。motion_main 的默认行为不变。
#include "odom_v2.h"
#include <motion/serial_node_v2.h>
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

namespace {
motion::CmdMsg wheelCmd(const motion::BodyVel& v) {
    // v2 理想模型：直连、3200 等效步/转。#51 未实测，不复用 v1 占位减速比。
    const auto w = motion::mecanumIK(v, {0.12476f, 0.117f, 0.04f});
    const float radps[] = {w.fl, w.fr, w.rl, w.rr};
    motion::CmdMsg cmd{};
    cmd.mode = 1;
    for (int i = 0; i < 4; ++i) {
        const float steps = motion::wheelToSteps(radps[i], 1, 3200);
        cmd.wheel[i] = int16_t(std::lround(std::clamp(
            steps, -motion::MAX_WHEEL_STEPS, motion::MAX_WHEEL_STEPS)));
    }
    return cmd;
}
} // namespace

int main(int argc, char** argv) {
    char dev[128];
    if (argc < 3 || ptsname_r(std::atoi(argv[1]), dev, sizeof dev) != 0) {
        std::fprintf(stderr, "请用 pi4/sim/sim_main.py --demo 启动，需要继承 PTY master\n");
        return 2;
    }
    std::vector<motion::NavPose> goals;
    for (int i = 2; i < argc; ++i) {
        motion::NavPose p{};
        char tail;
        if (std::sscanf(argv[i], "%f,%f,%f%c", &p.x, &p.y, &p.theta, &tail) != 3 ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) return 2;
        goals.push_back(p);
    }
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::Mailbox<motion::EncoderMsg> enc;
    motion::Mailbox<motion::ImuMsg> imu;
    motion::Mailbox<motion::StatusMsg> status;
    motion::SerialNodeV2 link(cmd, status, imu, dev, nullptr, &enc);
    motion::StatusMsg st{};
    motion::ImuMsg im{};
    motion::EncoderMsg en{};
    uint32_t ss = 0, is = 0, es = 0;
    sim_v2::Odom odom;
    motion::NavController nav;
    size_t arrived = 0;
    bool active = false;
    const char* error = nullptr;
    const auto start = Clock::now();
    auto last_pair = start, last_status = start, last_control = start, leg = start;
    link.start();
    while (arrived < goals.size()) {
        const bool got_imu = imu.consume(im, is, 5ms);
        const auto now = Clock::now();
        if (status.consume(st, ss, 0ms)) last_status = now;
        if (got_imu && enc.consume(en, es, 0ms) && odom.update(en, im))
            last_pair = now;
        if (st.faults || st.state == motion::STATE_FAULT ||
            (active && st.state != motion::STATE_ARMED)) {
            error = "虚拟会话故障或已撤销";
            break;
        }
        if (!active) {
            cmd.publish(wheelCmd({})); // READY 零确认由 SerialNodeV2 处理
            if (now - start > 3s) { error = "握手或传感器启动超时"; break; }
            if (st.state != motion::STATE_ARMED || !odom.pairs) continue;
            active = true;
            last_control = now;
        }
        if (now - last_status >= 300ms || now - last_pair >= 300ms) {
            error = "STATUS 或同拍 ENCODER/IMU 断流";
            break;
        }
        if (nav.phase() == motion::NavController::Phase::Idle || nav.arrived()) {
            const auto& p = goals[arrived];
            nav.setTarget(p.x, p.y, p.theta);
            leg = now;
            std::fprintf(stderr, "[nav] 目标 %zu 激光点 (%.3f, %.3f, %.3f)\n",
                         arrived + 1, p.x, p.y, p.theta);
        }
        if (now - leg > 35s) { error = "单段未收敛"; break; }
        if (now - last_control < 20ms) continue;
        const double dt = std::chrono::duration<double>(now - last_control).count();
        last_control = now;
        const auto v = nav.update(odom.laserPose(), dt);
        cmd.publish(nav.arrived() ? wheelCmd({}) : wheelCmd(v));
        if (nav.arrived()) {
            ++arrived;
            std::fprintf(stderr, "[nav] 到位 %zu 估计车中心 (%.5f, %.5f, %.5f)\n",
                         arrived, odom.x, odom.y, odom.theta);
        }
    }
    // 停止也走真实编码链路。等 STATUS 确认撤销再关闭串口线程。
    link.endSession();
    const auto until = Clock::now() + 250ms;
    bool stopped = false;
    while (Clock::now() < until) {
        if (status.consume(st, ss, 10ms) && st.state == motion::STATE_DISARMED &&
            st.token == 0 && !st.faults) {
            stopped = true;
            break;
        }
    }
    link.stop();
    const auto& stats = link.stats();
    std::printf("{\"center\":[%.9f,%.9f,%.9f],\"arrived\":%zu,\"pairs\":%u,"
                "\"encoder\":%u,\"imu\":%u,\"status\":%u,\"commands\":%u,"
                "\"crc_errors\":%u,\"bad_encoder\":%u,\"disarmed\":%s}\n",
                odom.x, odom.y, odom.theta, arrived, odom.pairs,
                stats.rx_encoder, stats.rx_imu, stats.rx_status, stats.tx_session,
                stats.crc_errors, stats.bad_encoder, stopped ? "true" : "false");
    if (error) std::fprintf(stderr, "[nav] %s\n", error);
    return error || !stopped || stats.crc_errors || stats.bad_encoder ? 1 : 0;
}
