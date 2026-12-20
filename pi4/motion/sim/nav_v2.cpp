// pi4/sim/sim_main.py 启动的 PTY 专用闭环。只接受继承的 PTY master，
// 由内核给出对应 slave，无硬件设备路径选项。motion_main 的默认行为不变。
#include "odom_options.h"
#include <motion/near_bridge.h>
#include <motion/pty_match.h>
#include <motion/evlog.h>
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

#include <motion/drive_v2.h>

int motion::runPtyMatch(int argc, char** argv) {
    char dev[128];
    if (argc < 3 || ptsname_r(std::atoi(argv[1]), dev, sizeof dev) != 0) {
        std::fprintf(stderr, "请用 pi4/sim/sim_main.py --demo 启动，需要继承 PTY master\n");
        return 2;
    }
    std::vector<motion::NavPose> goals;
    motion::odom_v2::Odom odom;
    constexpr char log_key[] = "--pty-log=";
    const char* log_path = nullptr;
    if (!std::strncmp(argv[argc-1], log_key, sizeof(log_key)-1))
        log_path = argv[--argc] + sizeof(log_key)-1;
    sim_v2::FieldCalibration field;
    if (!field.read(argc, argv, odom)) return 2;
    if (!sim_v2::readPodArms(argc, argv, odom)) return 2;
    if (argc < 3) return 2;
    const bool linear_only = std::strcmp(argv[2], "--stream-linear") == 0;
    const bool with_axes = linear_only || std::strcmp(argv[2], "--stream-axes") == 0;
    if (field.enabled && !with_axes) return 2;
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
    axes.channel.linear_only = linear_only;
    EventLog log;
    if (log_path && (!with_axes || access(log_path, F_OK) == 0 || !log.open(log_path, "match-pty"))) {
        std::fprintf(stderr, "PTY 整场日志需要新文件\n");
        return 2;
    }
    log.setMinIntervalUs(0, 0, 0, 0, 0);
    motion::SerialNodeV2 link(cmd, status, imu, dev, log_path ? &log : nullptr, &enc, stream ? &display : nullptr,
                              with_axes ? &axes.channel : nullptr);
    motion::StatusMsg st{};
    motion::ImuMsg im{};
    motion::EncoderMsg en{};
    uint32_t ss = 0, is = 0, es = 0, boot = 0;
    auto limits = braking ? motion::NavLimits::matchProfile() : motion::NavLimits{};
    if (field.enabled) {
        limits.v_max = .20f;
        limits.w_max = .349066f;
        limits.arrive_th = .005f;  // 与场地版原地转向控制死区一致
    }
    motion::NavController nav(limits);
    const auto wheels = [&](BodyVel velocity) {
        return field.enabled ? installedWheels(velocity, field.sign, 2600) : wheelCmd(velocity);
    };
    motion::NearBridge servo;
    ChassisSamples::Batch batch{};
    if (with_axes) link.pairBeforeHello();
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
        if (with_axes && !link.chassis_samples.take(batch, 5ms)) {
            error = "传感器队列溢出";
            break;
        }
        const bool got_imu = !with_axes && imu.consume(im, is, 5ms);
        const auto now = Clock::now();
        const double seconds = std::chrono::duration<double>(now.time_since_epoch()).count();
        if (status.consume(st, ss, 0ms)) {
            last_status = now;
            if (with_axes && (!st.boot_id || (boot && st.boot_id != boot))) {
                error = "虚拟 407 启动号异常";
                break;
            }
            boot = st.boot_id;
        }
        for (unsigned i=0; i<batch.size; ++i) {
            const auto& p = batch.data[i];
            en = p.enc;
            if (!field.sample(odom, en, p.imu, p.zero_target)) {
                error = "静置校零或编码器/IMU 配对失败";
                break;
            }
            last_pair = p.received;
            if (servo.active()) {
                // PTY 采样戳为相同单调时钟低 32 位，按本次接收时间展开。
                const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                    now.time_since_epoch()).count();
                const auto age = uint32_t(us) - en.ts_us;
                if (age > 300000u) { error = "伺服位姿过期"; break; }
                std::printf("near_pose %.6f %.9f %.9f %.9f\n",
                            (us-age)*1e-6, odom.x, odom.y, odom.theta);
            }
        }
        if (error) break;
        if (servo.active() && batch.size) std::fflush(stdout);
        if (got_imu && enc.consume(en, es, 0ms) && odom.update(en, im))
            last_pair = now;
        if (st.faults || st.state == motion::STATE_FAULT ||
            (active && st.state != motion::STATE_ARMED)) {
            error = "虚拟会话故障或已撤销";
            break;
        }
        if (!active) {
            if (with_axes && odom.pairs) link.chassisSensorsReady();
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
        if (servo.active() && (!axes.settled() || !servo.withinBounds(odom, seconds))) {
            error = "对中超时、偏航、越界或五轴未保持";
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
            const double heading = parking ? park_heading : start_heading;
            const auto yaw_error = motion::angleWrap(float(heading-odom.theta));
            if (braking)
                translation = fixedHeadingStep(lim, translation, dx, dy, odom.theta, yaw_error, dt, false);
            if (dist < lim.arrive_m && translation.vx == 0 && translation.vy == 0 &&
                (!braking || (std::abs(yaw_error) <= lim.arrive_th && !translation.w))) {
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
            if (braking) {
                cmd.publish(wheels(translation));
            } else {
                const float w = std::clamp(yaw_error*lim.kp_th, -lim.w_max, lim.w_max);
                const double c = std::cos(odom.theta), s = std::sin(odom.theta);
                exit_speed = std::min({double(lim.v_max), dist*lim.kp_xy, exit_speed+lim.acc_lin*dt});
                cmd.publish(wheels({float(exit_speed*(dx*c+dy*s)/dist),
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
                cmd.publish(wheels(servo.output(seconds)));
                continue;
            }
            const auto line = input.substr(0, end);
            input.erase(0, end + 1);
            if (line == "quit") break;
            if (servo.active()) {
                if (!servo.input(line, seconds)) { error = "伺服期间收到无效指令"; break; }
                cmd.publish(wheels(servo.output(seconds)));
                if (!servo.active()) { std::puts("near_done"); std::fflush(stdout); }
                continue;
            }
            if (with_axes && !wait_stow && line.rfind("near_begin ", 0) == 0) {
                if (!axes.settled() || !servo.begin(line, seconds, odom)) {
                    error = "未满足近点伺服条件";
                    break;
                }
                cmd.publish(wheelCmd({}));
                continue;
            }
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
        cmd.publish(nav.arrived() ? wheelCmd({}) : wheels(v));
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
    const bool wait_wheels = st.capabilities & motion::CAP_MOTION;
    link.endSession();
    const auto until = Clock::now() + 800ms;
    bool stopped = false;
    while (Clock::now() < until) {
        if (status.consume(st, ss, 10ms) && st.state == motion::STATE_DISARMED &&
            st.token == 0 && !st.faults && (!wait_wheels || (st.capabilities & motion::CAP_MOTION))) {
            stopped = true;
            break;
        }
    }
    link.stop();
    if (log.enabled())
        log.event(evlogNowUs(), "pi:link", "MATCH_END",
                  "boot="+std::to_string(boot)+";disarmed="+std::to_string(stopped)+
                  ";arrived="+std::to_string(arrived)+";error="+std::to_string(error != nullptr));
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
