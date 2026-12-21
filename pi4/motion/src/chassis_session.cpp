// 单动作联调与多段路线共用这套底盘会话和保护。
#include <motion/chassis_session.h>
#include <motion/drive_v2.h>
#include <motion/evlog.h>
#include <motion/chassis_odom.h>
#include <motion/serial_node_v2.h>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <string>
#include <vector>
#include <filesystem>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using motion::odom_v2::Odom;

namespace {
constexpr double radians_per_degree = 3.141592653589793 / 180.;
constexpr double short_yaw_limit = 15. * radians_per_degree;
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }

struct Leg {
    int jog = 0;
    bool fast_forward = false;
    float speed_mps = 0;   // --speed-mmps：本段任意速度，0 = 按段类型默认档
    double x = 0, y = 0, yaw = 0;
    bool zero = false;
};

struct Trial {
    Odom odom;
    int sign[4]{};
    std::vector<Leg> legs;
    bool clear_fault = false;   // 启动时向 407 发一次 CLEAR（#92 的 Pi 侧）
};

bool parseLeg(const std::string& action, const char* arg, Leg& t);

bool parse(int argc, char** argv, Trial& t) {
    if (argc != 4 && argc != 5) return false;
    auto& o = t.odom;
    o.x = o.y = o.theta = 0.;
    o.tolerance_us = 2400;
    const std::string action = argv[2];
    auto& leg = t.legs.emplace_back();
    if (argc == 4 && action == "--jog") {
        if (!argv[3][0] || argv[3][1] || argv[3][0] < '1' || argv[3][0] > '4') return false;
        leg.jog = argv[3][0] - '0';
        return true;
    }
    if (argc != 5 || !motion::odom_v2::loadCalibration(argv[4], o, t.sign)) return false;
    return parseLeg(action, argv[3], leg);
}

bool parseLeg(const std::string& action, const char* arg, Leg& t) {
    double value;
    char extra;
    if (std::sscanf(arg, "%lf%c", &value, &extra) != 1 || !std::isfinite(value))
        return false;
    if (action == "--yaw-deg") {
        t.yaw = value * radians_per_degree;
        return std::abs(value) >= 5 && std::abs(value) <= 360;
    }
    t.fast_forward = action == "--fast-forward-mm";
    // 平移段下限 5 mm：视觉伺服的微步（5/10/20 mm）要在同一入口验，
    // 快档不做微步，保持 20 mm 下限。
    const double floor_mm = t.fast_forward ? 20. : 5.;
    if (std::abs(value) < floor_mm || value < (t.fast_forward ? 20 : -100)) return false;
    if (value > (t.fast_forward || action == "--forward-mm" ? 2400 : 100)) return false;
    if (t.fast_forward || action == "--forward-mm") t.x = value * .001;
    else if (action == "--right-mm") t.y = value * .001;
    else return false;
    return true;
}

// 把 --clear-fault 从参数里摘出来（位置随意），其余参数顺序保持不变。
int stripFaultClear(int argc, char** argv, Trial& t) {
    int out = 0;
    for (int i = 0; i < argc; ++i) {
        if (i > 0 && std::string(argv[i]) == "--clear-fault") {
            t.clear_fault = true;
            continue;
        }
        argv[out++] = argv[i];
    }
    return out;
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
    if (log.enabled()) {
        // 路线回执：把本次要跑的段数写进日志，事后不用靠命令行回忆发了几段。
        std::string route = "legs=" + std::to_string(t.legs.size());
        char leg[96];
        for (size_t i = 0; i < t.legs.size(); ++i) {
            const auto& l = t.legs[i];
            // 段格式 x/y/yaw 后接自选速度（mm/s），未指定记 0。
            std::snprintf(leg, sizeof leg, ";%zu=%.0f/%.0f/%.0f/%.0f", i+1,
                          l.x*1000., l.y*1000., l.yaw/radians_per_degree, l.speed_mps*1000.);
            route += leg;
        }
        log.event(motion::evlogNowUs(), "pi:chassis", "ROUTE_BEGIN", route);
    }
    motion::SerialNodeV2 link(cmd, status, imu, device, log_path ? &log : nullptr, &enc, nullptr, nullptr, true);
    if (t.clear_fault) link.enableFaultClear();
    using motion::odom_v2::StillStart;
    StillStart startup;
    bool calibrated = t.legs.front().jog != 0;
    motion::ChassisSamples::Batch samples{};
    motion::StatusMsg st{};
    auto& o = t.odom;
    motion::NavLimits lim = motion::NavLimits::matchProfile();
    bool spin = false, long_forward = false;
    int wheel_limit = 1066;
    std::chrono::duration<double> trial_timeout{};
    double origin_x = 0., origin_y = 0., heading = 0.;
    size_t leg_index = 0;
    double peak_yaw_dps = 0., peak_lateral_m = 0., last_progress_x = 0., last_progress_y = 0.;
    motion::BodyVel velocity{};
    uint32_t ss = 0, token = 0, boot = 0;
    const auto start = Clock::now();
    auto last_pair = start, last_status = start, last_output = start, settled = start, begin = start;
    auto last_progress = start, leg_started = start;
    const char* error = nullptr;
    bool reached = false, requested = false;
    const auto beginLeg = [&](Clock::time_point now) {
        const auto& leg = t.legs[leg_index];
        spin = std::abs(leg.yaw) > short_yaw_limit;
        long_forward = leg.x > .50;
        // 无级速度：--speed-mmps 直接当本段 v_max，不再受三档默认值限制；
        // 不指定时沿用段类型默认档（短程 0.05、长直 0.08、快档 0.20）。
        lim.v_max = leg.speed_mps > 0 ? leg.speed_mps
                                      : (leg.fast_forward ? .20f : (long_forward ? .08f : .05f));
        // 自选速度段不再额外压缩四轮幅值，直接放到 v2 包络上限（≈0.50 m/s），
        // 由 v_max、角速度上限和加减速斜坡约束实际指令。
        wheel_limit = leg.speed_mps > 0 ? int(motion::MAX_WHEEL_STEPS)
                                        : (leg.fast_forward ? 2600 : 1066);
        lim.w_max = spin ? float(20. * radians_per_degree) : .20f;
        // 转角与平移分开到位门限（Issue #96）：平移沿用 1.43°，原地转收到 0.29°，
        // 否则控制器在"自认为还差 1.43°"时就判 settled，系统性少转。
        lim.arrive_th = spin ? .005f : .025f;
        // 平移段按斜边长度估时（斜行时 x、y 都有分量，只看 x 会把预算算少一半）。
        const double nominal = std::max(std::hypot(leg.x, leg.y)/lim.v_max,
                                        std::abs(leg.yaw)/lim.w_max);
        trial_timeout = std::chrono::duration<double>(std::max(6., nominal+4.));
        settled = last_progress = leg_started = now;
        last_progress_x = (o.x-origin_x)*std::cos(heading)+(o.y-origin_y)*std::sin(heading);
        last_progress_y = -(o.x-origin_x)*std::sin(heading)+(o.y-origin_y)*std::cos(heading);
        velocity = {};
        if (log.enabled())
            log.event(motion::evlogNowUs(), "pi:chassis", "LEG_BEGIN",
                      "index="+std::to_string(leg_index+1));
    };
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
            if (token && t.legs[leg_index].x) {
                const double side = -(o.x-origin_x)*std::sin(heading)+(o.y-origin_y)*std::cos(heading);
                peak_lateral_m = std::max(peak_lateral_m, std::abs(side));
            }
        }
        if (error) break;
        const bool clearing = t.clear_fault && !token;   // 清锁存期间容忍 FAULT 上报
        if ((!clearing && (st.faults || st.state == motion::STATE_FAULT)) ||
            (token && (st.state != motion::STATE_ARMED || st.token != token || st.boot_id != boot ||
                       !(st.capabilities & motion::CAP_MOTION) || !(st.capabilities & motion::CAP_IMU)))) {
            error = "底盘会话、能力位或固件故障";
            break;
        }
        if (!token) {
            cmd.publish(motion::wheelCmd({}));
            if (now - start > 3s) { error = t.clear_fault ? "清故障或握手超时" : "握手或传感器启动超时"; break; }
            if (!requested) {
                if (!ss || o.pairs < 30 || now-last_pair > 20ms || now-last_status > 50ms) continue;
                const bool wait_clear = t.clear_fault && st.state == motion::STATE_FAULT && !st.token;
                if (!wait_clear &&
                    (st.state != motion::STATE_DISARMED || st.token || !st.boot_id ||
                     !(st.capabilities & motion::CAP_MOTION) || !(st.capabilities & motion::CAP_IMU) ||
                     (st.capabilities & motion::CAP_AXES))) {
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
            beginLeg(now);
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
        const auto& leg = t.legs[leg_index];
        bool leg_reached = false;
        if (leg.zero || leg.jog) {
            leg_reached = now-leg_started >= 400ms;
            if (!leg_reached && leg.jog) target.wheel[leg.jog-1] = 640; // +12 RPM
        } else {
            const double c = std::cos(heading), s = std::sin(heading);
            const double x = (o.x-origin_x)*c+(o.y-origin_y)*s;
            const double y = -(o.x-origin_x)*s+(o.y-origin_y)*c;
            const double dx = leg.x-x, dy = leg.y-y, angle = leg.yaw-(o.theta-heading);
            double distance = std::hypot(dx, dy);
            const double original = std::hypot(leg.x, leg.y);
            if (now-leg_started > trial_timeout) {
                error = "试跑超时";
                break;
            }
            if (distance > (spin ? .10 : original+.012) || std::abs(angle) > std::abs(leg.yaw)+.08 ||
                (leg.x > .10 && std::abs(y) > .03) ||
                (now-leg_started > 500ms && (original ? distance > original-.003 :
                                        std::abs(angle) > std::abs(leg.yaw)-.015))) {
                error = "未沿目标方向收敛，请复核轮序和传感器标定";
                break;
            }
            if (long_forward && now-last_progress >= 1s) {
                if (dx > .03 && x-last_progress_x < .01) {
                    error = "长直行没有持续向前进展";
                    break;
                }
            }
            // 末段停滞快失败：平移有速度给定、车体估计却几乎不动时 1 s 就报错，
            // 不必拖到整段超时（Issue #98 的实车末段 24 s 空转）。
            if (!spin && now-leg_started >= 1s && now-last_progress >= 1s) {
                const double speed = std::hypot(double(velocity.vx), double(velocity.vy));
                if (speed > .015 && std::hypot(x-last_progress_x, y-last_progress_y) < .001) {
                    error = "平移给出速度但车体没有移动，请复核接地与四轮出力";
                    break;
                }
            }
            if (now-last_progress >= 1s) {
                last_progress = now;
                last_progress_x = x;
                last_progress_y = y;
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
                // 末段限比：剩余十几毫米且两轴接近相等时，把较小轴压到 1/4，
                // 避开近 45° 对角指令（实车对角只剩两只轮出力，会停滞）。
                double aim_x = dx, aim_y = dy;
                motion::endgameAxisBias(aim_x, aim_y);
                const double ahead = long_forward ? motion::forwardLookahead(lim, aim_x) : aim_x;
                velocity = motion::translationStep(lim, velocity, ahead, aim_y,
                                                   o.theta-heading, dt);
                velocity.w = w;
            }
            // 到站只看位姿误差：末段航向残余会给出远低于起步门槛的角速度指令，
            // 若要求速度严格为 0 就永远到不了站（Issue #98 实车 6.4 mm 超时）。
            // 转角另加迟滞：控制死区 0.005 rad 与到站判据取同一个数时，车实际停在
            // 死区外侧一丁点（实测 0.00507），永远判不到（Issue #96）。
            const double settle_th = spin ? .007 : lim.arrive_th;
            if ((!spin && distance >= lim.arrive_m) || std::abs(angle) > settle_th)
                settled = now;
            leg_reached = now-settled >= 200ms;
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
        if (leg_reached) {
            ++leg_index;
            if (log.enabled()) {
                char record[160];
                std::snprintf(record, sizeof record, "index=%zu;x_m=%.6f;y_m=%.6f;yaw_rad=%.6f",
                              leg_index, o.x, o.y, o.theta);
                log.event(motion::evlogNowUs(), "pi:chassis", "LEG_END", record);
            }
            reached = leg_index == t.legs.size();
            if (!reached) {
                const double c = std::cos(heading), s = std::sin(heading);
                origin_x += c*leg.x-s*leg.y;
                origin_y += s*leg.x+c*leg.y;
                heading += leg.yaw;
                beginLeg(now);
            }
        }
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

int motion::runChassisTrial(int argc, char** argv) {
    Trial trial;
    const char* log_path = nullptr;
    if (argc >= 6 && std::string(argv[argc-2]) == "--log") {
        log_path = argv[argc-1];
        argc -= 2;
    }
    argc = stripFaultClear(argc, argv, trial);
    if (!parse(argc, argv, trial)) {
        std::fprintf(stderr, "chassis_v2 [--clear-fault] PORT --jog 1..4 | "
                     "PORT (--forward-mm|--fast-forward-mm|--right-mm|--yaw-deg) SIGNED_VALUE CALIBRATION"
                     " [--log FILE]\n");
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    return run(argv[1], trial, log_path);
}

int motion::runChassisRoute(int argc, char** argv) {
    Trial trial;
    trial.odom.x = trial.odom.y = trial.odom.theta = 0.;
    trial.odom.tolerance_us = 2400;
    argc = stripFaultClear(argc, argv, trial);
    const bool zero = argc == 5 && std::string(argv[4]) == "--zero";
    std::error_code log_error;
    if (argc < 5 || argc > 20 || (!zero && argc % 2) ||
        !motion::odom_v2::loadCalibration(argv[2], trial.odom, trial.sign) ||
        std::filesystem::exists(argv[3], log_error) || log_error) {
        std::fprintf(stderr, "motion_main --chassis-route PORT CONFIG NEW_LOG [--clear-fault] "
                             "(--zero | [--forward-mm|--right-mm|--yaw-deg] VALUE "
                             "[--speed-mmps VALUE] [--also-right-mm VALUE] ...)\n");
        return 2;
    }
    if (zero) trial.legs.emplace_back().zero = true;
    else for (int i = 4; i < argc; i += 2) {
        // 两个修饰项都作用在上一段，本身不新开一段。
        if (std::string(argv[i]) == "--speed-mmps") {
            double mmps;
            char extra;
            if (trial.legs.empty() || trial.legs.back().yaw != 0. ||
                std::sscanf(argv[i+1], "%lf%c", &mmps, &extra) != 1 || !std::isfinite(mmps) ||
                mmps < 20 || mmps > 500) {
                std::fprintf(stderr, "无效的 --speed-mmps：须在平移段之后，20–500 mm/s\n");
                return 2;
            }
            trial.legs.back().speed_mps = float(mmps * .001);
            continue;
        }
        // 斜行：给上一段补一个横向分量，与已有的纵向分量合成一条斜线。
        // 只允许作用在纯纵向平移段（x 非零、y 与角度为 0），避免把转角改坏。
        if (std::string(argv[i]) == "--also-right-mm") {
            double mm;
            char extra;
            if (trial.legs.empty()) return 2;
            auto& last = trial.legs.back();
            if (last.yaw != 0. || last.y != 0. || !last.x ||
                std::sscanf(argv[i+1], "%lf%c", &mm, &extra) != 1 || !std::isfinite(mm) ||
                std::abs(mm) < 5 || std::abs(mm) > 100) {
                std::fprintf(stderr, "无效的 --also-right-mm：须跟在纵向平移段后，5–100 mm\n");
                return 2;
            }
            last.y = mm * .001;
            continue;
        }
        // 连续路线首轮沿用低速档，所有段在打开设备前校验。
        if (std::string(argv[i]) == "--fast-forward-mm" ||
            !parseLeg(argv[i], argv[i+1], trial.legs.emplace_back())) {
            std::fprintf(stderr, "无效的底盘路线段\n");
            return 2;
        }
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    return run(argv[1], trial, argv[3]);
}
