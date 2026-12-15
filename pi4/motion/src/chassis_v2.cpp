// Pi 与 PTY 共用的短程底盘验收。只允许逐轮辨向，或单轴定距/定角。
#include <motion/drive_v2.h>
#include <motion/odom_v2.h>
#include <motion/serial_node_v2.h>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <fstream>
#include <string>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using motion::odom_v2::Odom;

namespace {
volatile std::sig_atomic_t interrupted = 0;
void onSignal(int) { interrupted = 1; }

struct Trial {
    Odom odom;
    int sign[4]{};
    int jog = 0;
    double x = 0, y = 0, yaw = 0;
};

bool calibration(const char* path, Trial& t) {
    auto& o = t.odom;
    std::ifstream f(path);
    std::string version, tail;
    if (!(f >> version >> o.forward_channel >> o.forward_scale >> o.right_scale
          >> o.forward_arm_m >> o.right_arm_m >> o.gyro_bias_dps >> o.gyro_gain)
        || version != "chassis-v1" || o.forward_channel > 1) return false;
    for (int& direction : t.sign)
        if (!(f >> direction) || (direction != -1 && direction != 1)) return false;
    for (double scale : {o.forward_scale, o.right_scale})
        if (!(std::abs(scale) >= .00002 && std::abs(scale) <= .00008)) return false;
    return !(f >> tail) && std::abs(o.forward_arm_m) <= .25 && std::abs(o.right_arm_m) <= .25
        && std::abs(o.gyro_bias_dps) <= 10. && std::abs(o.gyro_gain) >= .8
        && std::abs(o.gyro_gain) <= 1.2;
}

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
    if (argc != 5 || !calibration(argv[4], t)) return false;
    double value;
    char extra;
    if (std::sscanf(argv[3], "%lf%c", &value, &extra) != 1 || !std::isfinite(value))
        return false;
    if (action == "--yaw-deg") {
        t.yaw = value * 3.141592653589793 / 180.;
        return std::abs(value) >= 5 && std::abs(value) <= 15;
    }
    if (std::abs(value) < 20 || std::abs(value) > 100) return false;
    if (action == "--forward-mm") t.x = value * .001;
    else if (action == "--right-mm") t.y = value * .001;
    else return false;
    return true;
}

int run(const char* device, Trial& t) {
    motion::Mailbox<motion::CmdMsg> cmd;
    motion::Mailbox<motion::StatusMsg> status;
    motion::Mailbox<motion::EncoderMsg> enc;
    motion::Mailbox<motion::ImuMsg> imu;
    motion::SerialNodeV2 link(cmd, status, imu, device, nullptr, &enc, nullptr, nullptr, true);
    motion::EncoderMsg en{};
    motion::ImuMsg im{};
    motion::StatusMsg st{};
    auto& o = t.odom;
    motion::NavLimits lim = motion::NavLimits::matchProfile();
    lim.v_max = .05f;
    lim.w_max = .20f;
    lim.arrive_th = .025f;
    motion::BodyVel velocity{};
    uint32_t es = 0, is = 0, ss = 0, token = 0, boot = 0;
    const auto start = Clock::now();
    auto last_pair = start, last_status = start, last_output = start, settled = start, begin = start;
    const char* error = nullptr;
    bool reached = false, requested = false;
    cmd.publish(motion::wheelCmd({}));
    link.start();
    while (!interrupted && !reached) {
        const bool got_imu = imu.consume(im, is, 5ms);
        auto now = Clock::now();
        if (status.consume(st, ss, 0ms)) last_status = now;
        if (got_imu && enc.consume(en, es, 0ms) && o.update(en, im)) last_pair = now;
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
            if (now-begin > 6s || distance > original+.012 || std::abs(angle) > std::abs(t.yaw)+.08 ||
                (now-begin > 500ms && (original ? distance > original-.003 :
                                        std::abs(angle) > std::abs(t.yaw)-.015))) {
                error = "未沿目标方向收敛，请复核轮序和传感器标定";
                break;
            }
            velocity = motion::translationStep(lim, velocity, dx, dy, o.theta, dt);
            if (std::abs(angle) > lim.arrive_th)
                velocity.w = std::clamp(float(lim.kp_th*angle), -lim.w_max, lim.w_max);
            if (distance >= lim.arrive_m || std::abs(angle) > lim.arrive_th ||
                velocity.vx != 0 || velocity.vy != 0)
                settled = now;
            reached = now-settled >= 200ms;
            target = motion::wheelCmd(velocity);
            int peak = 1066;
            for (int speed : target.wheel) peak = std::max(peak, std::abs(speed));
            for (int i = 0; i < 4; ++i)
                target.wheel[i] = int16_t(t.sign[i] * target.wheel[i] * 1066 / peak);
        }
        cmd.publish(target);
    }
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
    std::printf("{\"center_m_rad\":[%.6f,%.6f,%.6f],\"pairs\":%u,\"max_skew_us\":%u,"
                "\"crc_errors\":%u,\"faults\":%u,\"reached\":%s,\"stopped\":%s}\n",
                o.x, o.y, o.theta, o.pairs, o.max_skew_us, stats.crc_errors, st.faults,
                reached ? "true" : "false", stopped ? "true" : "false");
    if (error) std::fprintf(stderr, "%s\n", error);
    if (requested && !stopped) std::fprintf(stderr, "未确认四轮停车，现场切断电机供电\n");
    return reached && stopped && !stats.crc_errors && !stats.bad_encoder ? 0 : 1;
}
} // namespace

int main(int argc, char** argv) {
    Trial trial;
    if (!parse(argc, argv, trial)) {
        std::fprintf(stderr, "chassis_v2 PORT --jog 1..4 | "
                     "PORT (--forward-mm|--right-mm|--yaw-deg) SIGNED_VALUE CALIBRATION\n");
        return 2;
    }
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    return run(argv[1], trial);
}
