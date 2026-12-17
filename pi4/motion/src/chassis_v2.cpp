// Pi 与 PTY 共用的短程底盘验收。只允许逐轮辨向，或单轴定距/定角。
#include <motion/drive_v2.h>
#include <motion/evlog.h>
#include <motion/chassis_odom.h>
#include <motion/serial_node_v2.h>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using motion::odom_v2::Odom;

namespace {
constexpr double radians_per_degree = 3.141592653589793 / 180.;
constexpr double short_yaw_limit = 15. * radians_per_degree;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }

struct Trial {
    Odom odom;
    int sign[4]{};
    int jog = 0;
    bool fast_forward = false;
    double x = 0, y = 0, yaw = 0;
};

bool parse(int argc, char** argv, Trial& t) {
    if (argc != 4 && argc != 5) return false;
    auto& o = t.odom;
    o.x = o.y = o.theta = 0.;
    o.tolerance_us = 2400;
    std::string action = argv[2];
    if (argc == 4 && action == "--jog") {
        if (!argv[3][0] || argv[3][1] || argv[3][0] < '1' || argv[3][0] > '4') return false;
        t.jog = argv[3][0] - '0';
        return true;
    }
    if (argc != 5 || !motion::odom_v2::loadCalibration(argv[4], o, t.sign)) return false;
    double value;
    char extra;
    if (std::sscanf(argv[3], "%lf%c", &value, &extra) != 1 || !std::isfinite(value))
        return false;
    if (action == "--yaw-deg") {
        t.yaw = value * radians_per_degree;
        return std::abs(value) >= 5 && std::abs(value) <= 360;
    }
    t.fast_forward = action == "--fast-forward-mm";
    if (std::abs(value) < 20 || value < (t.fast_forward ? 20 : -100)) return false;
    if (value > (t.fast_forward || action == "--forward-mm" ? 2400 : 100)) return false;
    if (t.fast_forward || action == "--forward-mm") t.x = value * .001;
    else if (action == "--right-mm") t.y = value * .001;
    else return false;
    return true;
}

int run(const char* device, Trial& t, const char* log_path) {
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::Mailbox<motion::StatusMsg> status;
    motion::Mailbox<motion::EncoderMsg> enc;
    motion::Mailbox<motion::ImuMsg> imu;
    motion::EventLog log;
    if (log_path && !log.open(log_path, "chassis")) {
        std::fprintf(stderr, "无法打开联调日志\n");
        return 2;
    }
    log.setMinIntervalUs(0, 0, 0, 0, 0);
    motion::SerialNodeV2 link(cmd, status, imu, device, log_path ? &log : nullptr, &enc, nullptr, nullptr, true);
    using motion::odom_v2::StillStart;
    StillStart startup;
    bool calibrated = t.jog != 0;
    motion::ChassisSamples::Batch samples{};
    motion::StatusMsg st{};
    auto& o = t.odom;
    motion::NavLimits lim = motion::NavLimits::matchProfile();
    const bool spin = std::abs(t.yaw) > short_yaw_limit;
    const bool long_forward = t.x > .50;
    lim.v_max = t.fast_forward ? .20f : (long_forward ? .08f : .05f);
    const int wheel_limit = t.fast_forward ? 2600 : 1066;
    lim.w_max = spin ? float(20. * radians_per_degree) : .20f;
    lim.arrive_th = .025f;
    const double nominal_seconds = std::max(t.x / lim.v_max, std::abs(t.yaw) / lim.w_max);
    const auto trial_timeout = std::chrono::duration<double>(std::max(6., nominal_seconds + 4.));
    double peak_yaw_dps = 0., peak_lateral_m = 0., last_progress_x = 0.;
    motion::BodyVel velocity{};
    uint32_t ss = 0, token = 0, boot = 0;
    const auto start = Clock::now();
    auto last_pair = start, last_status = start, last_output = start, settled = start, begin = start;
    auto last_progress = start;
    const char* error = nullptr;
    bool reached = false, requested = false;
    cmd.publish(motion::wheelCmd({}));
    link.start();
    while (!interrupted && !reached) {
        if (!link.chassis_samples.take(samples, 5ms)) {
            error = "底盘采样队列溢出";
            break;
        }
        auto now = Clock::now();
        if (status.consume(st, ss, 0ms)) last_status = now;
        for (unsigned k = 0; k < samples.size; ++k) {
            const auto& p = samples.data[k];
            if (now-p.received > 80ms || (o.pairs && p.enc.ts_us-o.prev.ts_us > 80000u)) {
                error = "底盘采样超时";
                break;
            }
            if (!calibrated) {
                const auto state = startup.feed(o, p.enc, p.imu);
                if (state == StillStart::State::invalid) {
                    error = "启动静置检查失败，请核对测量轮、IMU 固定和零偏";
                    break;
                }
                if (state == StillStart::State::collecting) continue;
                calibrated = true;
            }
            if (!o.update(p.enc, p.imu)) {
                error = "底盘时戳错位或重复";
                break;
            }
            last_pair = p.received;
            if (token) peak_yaw_dps = std::max(peak_yaw_dps, std::abs(o.prev_w) / radians_per_degree);
            if (token && t.x) peak_lateral_m = std::max(peak_lateral_m, std::abs(o.y));
        }
        if (error) break;
        if (st.faults || st.state == motion::STATE_FAULT ||
            (token && (st.state != motion::STATE_ARMED || st.token != token || st.boot_id != boot ||
                       !(st.capabilities & motion::CAP_MOTION) || !(st.capabilities & motion::CAP_IMU)))) {
            error = "底盘会话、能力位或固件故障";
            break;
        }
        if (!token) {
            cmd.publish(motion::wheelCmd({}));
            if (now - start > 3s) { error = "握手或传感器启动超时"; break; }
            if (!requested) {
                if (!ss || o.pairs < 30 || now-last_pair > 20ms || now-last_status > 50ms) continue;
                if (st.state != motion::STATE_DISARMED || st.token || !st.boot_id ||
                    !(st.capabilities & motion::CAP_MOTION) || !(st.capabilities & motion::CAP_IMU) ||
                    (st.capabilities & motion::CAP_AXES)) {
                    error = "需要空闲的底盘联调固件";
                    break;
                }
                boot = st.boot_id;
                requested = true;
                link.chassisSensorsReady();
                continue;
            }
            if (now-last_pair > 80ms || now-last_status > 100ms || boot != st.boot_id) {
                error = "握手时反馈丢失或 407 重启";
                break;
            }
            if (st.state != motion::STATE_ARMED || !st.token) continue;
            token = st.token;
            begin = last_output = settled = now;
            last_progress = now;
            last_progress_x = o.x;
        }
        if (now-last_pair > 80ms || now-last_status > 100ms || now-last_output > 100ms ||
            st.age_us >= 100000u) {
            error = "反馈、指令或控制节拍超时";
            break;
        }
        if (now-last_output < 20ms) continue;
        const double dt = std::chrono::duration<double>(now-last_output).count();
        last_output = now;
        auto target = motion::wheelCmd({});
        if (t.jog) {
            reached = now-begin >= 400ms;
            if (!reached) target.wheel[t.jog-1] = 640; // +12 RPM
        } else {
            double dx = t.x-o.x, dy = t.y-o.y, angle = t.yaw-o.theta;
            double distance = std::hypot(dx, dy);
            double original = std::hypot(t.x, t.y);
            if (now-begin > trial_timeout) {
                error = "试跑超时";
                break;
            }
            if (distance > (spin ? .10 : original+.012) || std::abs(angle) > std::abs(t.yaw)+.08 ||
                (t.x > .10 && std::abs(o.y) > .03) ||
                (now-begin > 500ms && (original ? distance > original-.003 :
                                        std::abs(angle) > std::abs(t.yaw)-.015))) {
                error = "未沿目标方向收敛，请复核轮序和传感器标定";
                break;
            }
            if (long_forward && now-last_progress >= 1s) {
                if (dx > .03 && o.x-last_progress_x < .01) {
                    error = "长直行没有持续向前进展";
                    break;
                }
                last_progress = now;
                last_progress_x = o.x;
            }
            const float yaw_rate = std::abs(angle) > lim.arrive_th
                ? std::clamp(float(lim.kp_th*angle), -lim.w_max, lim.w_max) : 0.f;
            if (spin) {
                // 长转向只给差速轮速。OPS9 补偿仍用来估计平移偏离，不参与平移控制。
                const float max_change = float(lim.acc_ang * dt);
                velocity.w += std::clamp(yaw_rate - velocity.w, -max_change, max_change);
            } else {
                const float w = original > 0.
                    ? motion::translationYaw(lim, velocity.w, angle, distance, dt) : yaw_rate;
                const double ahead = long_forward ? motion::forwardLookahead(lim, dx) : dx;
                velocity = motion::translationStep(lim, velocity, ahead, dy, o.theta, dt);
                velocity.w = w;
            }
            if ((!spin && distance >= lim.arrive_m) || std::abs(angle) > lim.arrive_th ||
                velocity.vx != 0 || velocity.vy != 0 || velocity.w != 0)
                settled = now;
            reached = now-settled >= 200ms;
            target = motion::wheelCmd(velocity);
            int peak = wheel_limit;
            for (int speed : target.wheel) peak = std::max(peak, std::abs(speed));
            for (int i = 0; i < 4; ++i)
                target.wheel[i] = int16_t(t.sign[i] * target.wheel[i] * wheel_limit / peak);
        }
        if (log.enabled()) {
            const auto now_us = motion::evlogNowUs();
            char sample[256];
            std::snprintf(sample, sizeof sample,
                          "x_m=%.5f;y_m=%.5f;yaw_rad=%.5f;gyro_z_rad_s=%.5f;vx_cmd=%.4f;vy_cmd=%.4f;w_cmd=%.4f",
                          o.x, o.y, o.theta, o.prev_w, velocity.vx, velocity.vy, velocity.w);
            log.event(now_us, "pi:chassis", "CHASSIS_SAMPLE", sample);
            log.cmd(now_us, "pi:chassis", o.pairs, target.mode, target.wheel);
        }
        cmd.publish(target);
    }
    const double active_seconds = token ? std::chrono::duration<double>(Clock::now()-begin).count() : 0.;
    link.endSession();
    const auto until = Clock::now()+1s;
    bool stopped = false;
    while (requested && Clock::now() < until) {
        if (status.consume(st, ss, 10ms) && st.boot_id == boot && st.state == motion::STATE_DISARMED &&
            !st.faults && !st.token && (st.capabilities & motion::CAP_MOTION)) {
            stopped = true;
            break;
        }
    }
    link.stop();
    const auto& stats = link.stats();
    if (log.enabled()) {
        // STATUS 的 DISARMED 早于轮组复查完成。记录会话实际判定，供断尾检查。
        char end[192];
        std::snprintf(end, sizeof end,
                      "boot=%u;reached=%d;stopped=%d;faults=%u;crc_errors=%u;max_skew_us=%u",
                      boot, reached, stopped, unsigned(st.faults), stats.crc_errors, o.max_skew_us);
        log.event(motion::evlogNowUs(), "pi:chassis", "CHASSIS_END", end);
    }
    std::printf("{\"center_m_rad\":[%.6f,%.6f,%.6f],\"pairs\":%u,\"max_skew_us\":%u,"
                "\"gyro_bias_dps\":%.6f,\"vertical_z\":%.6f,"
                "\"crc_errors\":%u,\"faults\":%u,\"active_seconds\":%.3f,\"peak_yaw_dps\":%.2f,"
                "\"peak_lateral_m\":%.6f,"
                "\"reached\":%s,\"stopped\":%s}\n",
                o.x, o.y, o.theta, o.pairs, o.max_skew_us, o.gyro_bias_dps, o.vertical[2],
                stats.crc_errors, st.faults, active_seconds, peak_yaw_dps,
                peak_lateral_m,
                reached ? "true" : "false", stopped ? "true" : "false");
    if (error) std::fprintf(stderr, "%s\n", error);
    if (stats.wheel_fault[0]) std::fprintf(stderr, "WHEEL_FAULT %s\n", stats.wheel_fault);
    if (requested && !stopped) std::fprintf(stderr, "未确认四轮停车，现场切断电机供电\n");
    return reached && stopped && !stats.crc_errors && !stats.bad_encoder ? 0 : 1;
}
} // namespace

int main(int argc, char** argv) {
    Trial trial;
    const char* log_path = nullptr;
    if (argc >= 6 && std::string(argv[argc-2]) == "--log") {
        log_path = argv[argc-1];
        argc -= 2;
    }
    if (!parse(argc, argv, trial)) {
        std::fprintf(stderr, "chassis_v2 PORT --jog 1..4 | "
                     "PORT (--forward-mm|--fast-forward-mm|--right-mm|--yaw-deg) SIGNED_VALUE CALIBRATION"
                     " [--log FILE]\n");
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    return run(argv[1], trial, log_path);
}
