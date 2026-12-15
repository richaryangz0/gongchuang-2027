// pi4/sim/sim_main.py 启动的 PTY 专用闭环。只接受继承的 PTY master，
// 由内核给出对应 slave，无硬件设备路径选项。motion_main 的默认行为不变。
#include "odom_options.h"
#include <motion/axes_bridge.h>
#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <thread>
#include <unistd.h>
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
    motion::odom_v2::Odom odom;
    if (!sim_v2::readPodArms(argc, argv, odom)) return 2;
    if (argc < 3) return 2;
    const bool with_axes = std::strcmp(argv[2], "--stream-axes") == 0;
    const bool stream = with_axes || std::strcmp(argv[2], "--stream") == 0;
    bool departing = std::strcmp(argv[2], "--depart-zone") == 0;
    bool wait_stow = stream;
    const bool has_start = stream || departing || std::strcmp(argv[2], "--start-center") == 0;
    const bool braking = stream && argc == 6 && std::strcmp(argv[5], "braking") == 0;
    if (braking) --argc;
    if ((has_start && argc < 4) || (!stream && has_start && argc < 5) ||
        (stream && (argc > 5 || fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK) < 0))) return 2;
    if (stream && argc == 5) {
        char* end = nullptr;
        const auto tolerance = std::strtoul(argv[4], &end, 10);
        if (end == argv[4] || *end || tolerance >= 2500) return 2;
        odom.tolerance_us = uint32_t(tolerance);
        --argc;
    }
    for (int i = has_start ? 3 : 2; i < argc; ++i) {
        motion::NavPose p{};
        char tail;
        if (std::sscanf(argv[i], "%f,%f,%f%c", &p.x, &p.y, &p.theta, &tail) != 3 ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) return 2;
        if (has_start && i == 3) {
            odom.x = p.x;
            odom.y = p.y;
            odom.theta = p.theta;
        } else {
            goals.push_back(p);
        }
    }
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::Mailbox<motion::EncoderMsg> enc;
    motion::Mailbox<motion::ImuMsg> imu;
    motion::Mailbox<motion::StatusMsg> status;
    motion::Mailbox<motion::DisplayMsg> display;
    motion::AxesBridge axes;
    motion::SerialNodeV2 link(cmd, status, imu, dev, nullptr, &enc, stream ? &display : nullptr,
                              with_axes ? &axes.channel : nullptr);
    motion::StatusMsg st{};
    motion::ImuMsg im{};
    motion::EncoderMsg en{};
    uint32_t ss = 0, is = 0, es = 0;
    motion::NavController nav(braking ? motion::NavLimits::matchProfile() : motion::NavLimits{});
    // 仅供两角出发演示。先按 PlannerNode::TRANSLATE 的车体系投影内收，
    // 避免 NavController 原地对准目标时车角扫出场地。单位 m、rad。
    const double exit_x = odom.x + .125;
    const double exit_y = odom.y + (odom.y > 1.2 ? -.125 : .125);
    const double start_heading = odom.theta;
    double exit_speed = 0;
    motion::BodyVel translation{};
    double park_x = 0, park_y = 0, park_heading = 0;
    bool parking = false;
    std::string input;
    size_t arrived = 0;
    uint32_t display_published = 0, display_sent = 0;
    bool active = false;
    const char* error = nullptr;
    const auto start = Clock::now();
    auto last_pair = start, last_status = start, last_control = start, leg = start;
    link.start();
    while (stream || arrived < goals.size()) {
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
            if (stream) {
                std::puts("ready");
                std::fflush(stdout);
            }
        }
        if (with_axes && !axes.poll(st, en.ts_us, now)) {
            error = "五轴未启用、反馈断流或会话异常";
            break;
        }
        if (now - last_status >= 300ms || now - last_pair >= 300ms) {
            error = "STATUS 或可配对的 ENCODER/IMU 断流";
            break;
        }
        if (departing || parking) {
            if (now - leg > 12s) {
                error = "启停区平移未收敛";
                break;
            }
            if (now - last_control < 20ms) continue;
            const double dt = std::chrono::duration<double>(now - last_control).count();
            last_control = now;
            const double dx = (parking ? park_x : exit_x) - odom.x;
            const double dy = (parking ? park_y : exit_y) - odom.y;
            const double dist = std::hypot(dx, dy);
            const auto& lim = nav.limits();
            if (braking)
                translation = motion::translationStep(lim, translation, dx, dy, odom.theta, dt);
            if (dist < lim.arrive_m && translation.vx == 0 && translation.vy == 0) {
                cmd.publish(wheelCmd({}));
                departing = false;
                if (parking) {
                    parking = false;
                    ++arrived;
                    std::puts("arrived");
                    std::fflush(stdout);
                }
                continue;
            }
            const double heading = parking ? park_heading : start_heading;
            const float w = std::clamp(motion::angleWrap(float(heading-odom.theta))*lim.kp_th,
                                       -lim.w_max, lim.w_max);
            if (braking) {
                cmd.publish(wheelCmd({translation.vx, translation.vy, w}));
            } else {
                const double c = std::cos(odom.theta), s = std::sin(odom.theta);
                exit_speed = std::min({double(lim.v_max), dist*lim.kp_xy, exit_speed+lim.acc_lin*dt});
                cmd.publish(wheelCmd({float(exit_speed*(dx*c+dy*s)/dist),
                                      float(exit_speed*(dy*c-dx*s)/dist), w}));
            }
            continue;
        }
        if (stream && arrived == goals.size()) {
            if (display_sent != display_published) {
                cmd.publish(wheelCmd({}));
                if (link.displayWritten() != display_published) continue;
                display_sent = display_published;
                std::puts("display_sent");
                std::fflush(stdout);
            }
            char buf[128];
            const auto n = read(STDIN_FILENO, buf, sizeof buf);
            if (n == 0) break;
            if (n < 0 && errno != EAGAIN && errno != EINTR) {
                error = "读取导航指令失败";
                break;
            }
            if (n > 0) input.append(buf, n);
            const auto end = input.find('\n');
            if (end == std::string::npos) {
                if (input.size() >= sizeof buf) { error = "导航指令过长"; break; }
                cmd.publish(wheelCmd({}));
                continue;
            }
            const auto line = input.substr(0, end);
            input.erase(0, end + 1);
            if (line == "quit") break;
            if (with_axes && line.rfind("axes ", 0) == 0) {
                if (!axes.issue(line, now)) { error = "五轴目标无效或上一组未完成"; break; }
                cmd.publish(wheelCmd({}));
                continue;
            }
            if (!wait_stow && line.rfind("display ", 0) == 0) {
                motion::DisplayMsg msg{};
                unsigned picked, placed;
                char extra;
                if (std::sscanf(line.c_str(), "display %15[0-9+] %u %u%c", msg.task_code,
                                &picked, &placed, &extra) != 3 || picked > 65535 || placed > 65535) {
                    error = "无效显示指令";
                    break;
                }
                msg.picked = uint16_t(picked);
                msg.placed = uint16_t(placed);
                display.publish(msg);
                ++display_published;
                continue;
            }
            if (with_axes && !axes.settled()) { error = "五轴尚未到位"; break; }
            // 流模式握手只表示链路就绪。五轴收车全部到位后，编排器才允许内收。
            if (wait_stow) {
                if (line != "depart") { error = "尚未收到收车完成信号"; break; }
                wait_stow = false;
                departing = true;
                last_control = leg = now;
                continue;
            }
            motion::NavPose p{};
            char mode[16], tail;
            if (std::sscanf(line.c_str(), "%15s %f %f %f %c", mode, &p.x, &p.y,
                            &p.theta, &tail) != 4 || !std::isfinite(p.x) ||
                !std::isfinite(p.y) || !std::isfinite(p.theta)) {
                error = "无效导航指令";
                break;
            }
            goals.push_back(p);
            // 上一条指令后可停在工位数十秒，不能把作业时间算作起步加速时间。
            if (braking) last_control = now;
            if (std::strcmp(mode, "park") == 0 || std::strcmp(mode, "translate") == 0) {
                park_x = p.x;
                park_y = p.y;
                park_heading = std::strcmp(mode, "park") == 0 ? p.theta : odom.theta;
                parking = true;
                leg = now;
                exit_speed = 0;
                continue;
            }
            if (std::strcmp(mode, "goal") != 0) { error = "未知导航指令"; break; }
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
            if (stream) {
                std::puts("arrived");
                std::fflush(stdout);
            }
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
    std::printf("{\"center\":[%.9f,%.9f,%.9f],\"arrived\":%zu,\"pairs\":%u,\"max_skew_us\":%u,"
                "\"encoder\":%u,\"imu\":%u,\"status\":%u,\"commands\":%u,"
                "\"axes_targets\":%u,\"axes_states\":%u,\"display_frames\":%u,\"crc_errors\":%u,\"bad_encoder\":%u,\"disarmed\":%s}\n",
                odom.x, odom.y, odom.theta, arrived, odom.pairs, odom.max_skew_us,
                stats.rx_encoder, stats.rx_imu, stats.rx_status, stats.tx_session,
                stats.tx_axes, stats.rx_axes, stats.tx_display, stats.crc_errors, stats.bad_encoder, stopped ? "true" : "false");
    if (error) std::fprintf(stderr, "[nav] %s\n", error);
    return error || !stopped || stats.crc_errors || stats.bad_encoder ? 1 : 0;
}
