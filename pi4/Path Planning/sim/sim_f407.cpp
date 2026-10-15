// sim_f407.cpp —— 假 F407 模拟器（docs/sim-f407-plan.md 是唯一设计依据）
//
// 用法：
//   ./build/sim_f407 --duration 12 --truth-file t1.csv --pty-file pty.txt
//   ./build/sim_f407 --pose 0.14,0.28,1.5708   （M1.5b：初始真值位姿 = 启停区出发点）
//   首行输出 "PTY: /dev/pts/N"，vision_main 用 --device /dev/pts/N 连接
//
// 模拟三层：协议（复用 protocol.cpp + 200Hz SENSOR + 200ms 看门狗）
//           运动（一阶惯性 τ=50ms → 麦轮FK → 位姿积分 = 真值）
//           故障（--drop/--corrupt/--freeze-after/--late-max/--noise/--watchdog-off）
#include <vision/config.h>
#include <vision/kinematics.h>
#include <vision/messages.h>
#include <vision/protocol.h>
#include <vision/sim_model.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

using clock_ = std::chrono::steady_clock;
using namespace vision;

namespace {

volatile std::sig_atomic_t g_run = 1;
void onSig(int) { g_run = 0; }

int16_t sat16(double v) {
    if (v >  32767) return  32767;
    if (v < -32768) return -32768;
    // nearbyint（默认舍入模式 = 半值到偶）：量化无偏。
    // 旧版 lround 半值远离零是单向偏置（|raw| ≥ |真值|恒成立）：w 扫过小 raw 区间
    // （起步/减速爬行，raw=±1~5 时偏置 5~25%）→ 每次转身 est 系统性多转 1.3~1.5%
    // （178° 转身虚高 2.6°，方向永远与转身同号）——d-T8 归因，record 有完整证据链。
    // 真实 ADC 是 round-to-nearest，无此偏置。
    return int16_t(std::nearbyint(v));
}

struct Args {
    std::string device;          // --device：直连已有 pty（socat 备选），空=自建
    std::string truth_file;      // --truth-file：真值 CSV
    std::string pty_file;        // --pty-file：从端路径写到该文件（脚本取用）
    double duration = 0;         // --duration 秒，0=直到 Ctrl+C
    double drop = 0;             // --drop P：上行帧丢包百分比
    double corrupt = 0;          // --corrupt P：上行帧翻 1 字节百分比
    double freeze_after = -1;    // --freeze-after S：S 秒后停发上行
    double late_max = 0;         // --late-max MS：发送时刻抖动 ±MS
    int    noise = 0;            // --noise LVL：0/1/2
    bool   watchdog_off = false; // --watchdog-off
    double tau = 0.05;           // --tau MS：一阶惯性时间常数
    double cmd_delay = 0;        // --cmd-delay MS：指令生效延迟（近似纯滞后）
    uint32_t seed = 42;          // --seed：可复现
    double pose[3] = {0, 0, 0};  // --pose X,Y,TH：初始真值位姿（M1.5b 两出发点验证用）
    bool   quiet = false;
};

Args parseArgs(int argc, char** argv) {
    Args a;
    auto need = [&](int& i) { return (i + 1 < argc) ? argv[++i] : ""; };
    for (int i = 1; i < argc; ++i) {
        const std::string s = argv[i];
        if      (s == "--device")        a.device = need(i);
        else if (s == "--truth-file")    a.truth_file = need(i);
        else if (s == "--pty-file")      a.pty_file = need(i);
        else if (s == "--duration")      a.duration = std::atof(need(i));
        else if (s == "--drop")          a.drop = std::atof(need(i));
        else if (s == "--corrupt")       a.corrupt = std::atof(need(i));
        else if (s == "--freeze-after")  a.freeze_after = std::atof(need(i));
        else if (s == "--late-max")      a.late_max = std::atof(need(i));
        else if (s == "--noise")         a.noise = std::atoi(need(i));
        else if (s == "--watchdog-off")  a.watchdog_off = true;
        else if (s == "--tau")           a.tau = std::atof(need(i)) / 1000.0;
        else if (s == "--cmd-delay")     a.cmd_delay = std::atof(need(i)) / 1000.0;
        else if (s == "--seed")          a.seed = uint32_t(std::atoi(need(i)));
        else if (s == "--pose") {       // 逗号分隔 x,y,th（米 / 弧度）
            if (std::sscanf(need(i), "%lf,%lf,%lf", &a.pose[0], &a.pose[1], &a.pose[2]) != 3) {
                std::fprintf(stderr, "--pose 需要 x,y,th 三个数\n");
                std::exit(2);
            }
        }
        else if (s == "--quiet")        a.quiet = true;
        else { std::fprintf(stderr, "未知参数: %s\n", s.c_str()); std::exit(2); }
    }
    return a;
}

struct Stats {
    uint32_t rx_cmd = 0, rx_bad = 0, wd_triggers = 0;
    uint32_t sent = 0, dropped = 0, corrupted = 0, overruns = 0;
};

} // namespace

int main(int argc, char** argv) {
    const Args a = parseArgs(argc, argv);
    std::signal(SIGINT, onSig);
    std::signal(SIGTERM, onSig);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);   // 行缓冲：管道里也能及时看到路径

    // ---- 设备：自建 pty 或直连 ----
    int mfd = -1;
    if (a.device.empty()) {
        mfd = ::posix_openpt(O_RDWR | O_NOCTTY);
        if (mfd < 0 || ::grantpt(mfd) != 0 || ::unlockpt(mfd) != 0) {
            std::perror("posix_openpt");
            return 1;
        }
        char slave[128] = {};
        if (char* p = ::ptsname(mfd)) {
            std::strncpy(slave, p, sizeof slave - 1);
        } else {
            std::perror("ptsname");
            return 1;
        }
        std::printf("PTY: %s\n", slave);
        if (!a.pty_file.empty()) {
            std::FILE* pf = std::fopen(a.pty_file.c_str(), "w");
            if (pf) { std::fprintf(pf, "%s\n", slave); std::fclose(pf); }
        }
        // raw 化 pty：termios 属于整个主从对，这里关掉行律的翻译/流控，二进制帧才能原样通过
        termios tio{};
        if (::tcgetattr(mfd, &tio) == 0) {
            ::cfmakeraw(&tio);
            ::tcsetattr(mfd, TCSANOW, &tio);
        }
    } else {
        mfd = ::open(a.device.c_str(), O_RDWR | O_NOCTTY);
        if (mfd < 0) { std::perror("open device"); return 1; }
        std::printf("DEV: %s\n", a.device.c_str());
    }

    std::FILE* tf = a.truth_file.empty() ? nullptr : std::fopen(a.truth_file.c_str(), "w");
    if (tf) std::fprintf(tf, "t_us,x,y,theta,vx,vy,w,wd\n");

    // ---- 状态 ----
    Stats st;
    std::mt19937 rng(a.seed);
    std::uniform_real_distribution<double> U01(0.0, 1.0);
    std::normal_distribution<double> gauss(0.0, 1.0);

    const MecanumParams mp{float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)};
    double wheel_target[4] = {0, 0, 0, 0};
    double wheel_actual[4] = {0, 0, 0, 0};
    double x = a.pose[0], y = a.pose[1], th = a.pose[2], last_vx = 0;
    double last_tick_t = -1;   // 上一 tick 的挂钟时刻（真值积分用实际帧间隔，见下）

    FrameParser parser;
    std::deque<std::pair<double, CmdMsg>> delay_q;   // --cmd-delay 生效队列
    CmdMsg pending{};

    bool cmd_seen = false, wd_active = false;
    double last_cmd_t = -1e9;
    bool frozen = false;
    uint16_t sensor_seq = 0;
    constexpr double DT = 1.0 / SENSOR_HZ;           // 5ms

    const auto t0 = clock_::now();
    auto next_tick = t0 + std::chrono::microseconds(int64_t(DT * 1e6));

    while (g_run) {
        std::this_thread::sleep_until(next_tick);
        const auto now = clock_::now();
        if (now > next_tick + std::chrono::milliseconds(2)) {   // 迟到太多不补帧
            ++st.overruns;
            next_tick = now + std::chrono::microseconds(int64_t(DT * 1e6));
        }
        const double t = std::chrono::duration<double>(now - t0).count();

        // ---- 1) 收 CMD（非阻塞读尽）----
        for (;;) {
            pollfd p{mfd, POLLIN, 0};
            if (::poll(&p, 1, 0) <= 0) break;
            uint8_t buf[256];
            const ssize_t n = ::read(mfd, buf, sizeof buf);
            if (n <= 0) { if (n < 0 && errno == EAGAIN) break; break; }
            for (ssize_t i = 0; i < n; ++i) {
                if (parser.feed(&buf[i], 1) > 0 && parser.lastType == TYPE_CMD &&
                    parser.lastLen == CMD_PAYLOAD_LEN) {
                    CmdMsg c{};
                    unpackCmd(parser.lastPayload, c);
                    delay_q.emplace_back(t + a.cmd_delay, c);
                    ++st.rx_cmd;
                    last_cmd_t = t;      // 喂狗：tick 粒度（5ms 误差 << 200ms 阈值）
                    cmd_seen = true;
                }
            }
        }
        st.rx_bad = parser.crcErrors();

        // ---- 2) 看门狗（首条 CMD 之前不判狗：上电初始态轮速本就是 0，安全等价）----
        const bool link_alive = cmd_seen && (t - last_cmd_t) * 1000.0 < WATCHDOG_MS;
        const bool wd_now = cmd_seen && !a.watchdog_off && !link_alive;
        if (wd_now && !wd_active && !a.quiet)
            std::printf("[EVENT] t=%.3f watchdog_trigger\n", t);
        if (wd_now && !wd_active) ++st.wd_triggers;
        wd_active = wd_now;

        // ---- 3) 指令生效（延迟队列 → 看门狗/mode 裁决）----
        while (!delay_q.empty() && delay_q.front().first <= t) {
            pending = delay_q.front().second;
            delay_q.pop_front();
        }
        const bool drive = link_alive && pending.mode != 0x00;
        for (int i = 0; i < 4; ++i) {
            wheel_target[i] = drive ? std::clamp(double(pending.wheel[i]),
                                                 -double(MAX_WHEEL_STEPS), double(MAX_WHEEL_STEPS)) : 0.0;
            // 看门狗/急停是"硬清零"（步进电机停发脉冲即停转），不走速度环的一阶惯性缓动；
            // τ=50ms 只模拟速度环跟踪"指令变化"，不模拟急停过程
            if (!drive && wheel_actual[i] != 0.0) wheel_actual[i] = 0.0;
        }

        // ---- 4) 运动模型：一阶惯性 → FK → 位姿积分（真值）----
        for (int i = 0; i < 4; ++i)
            wheel_actual[i] = firstOrderStep(wheel_target[i], wheel_actual[i], a.tau, DT);
        const WheelSpeeds wms{
            float(stepsToWheel(float(wheel_actual[0]), GEAR_RATIO, STEPS_PER_REV)),
            float(stepsToWheel(float(wheel_actual[1]), GEAR_RATIO, STEPS_PER_REV)),
            float(stepsToWheel(float(wheel_actual[2]), GEAR_RATIO, STEPS_PER_REV)),
            float(stepsToWheel(float(wheel_actual[3]), GEAR_RATIO, STEPS_PER_REV)),
        };
        const BodyVel b = mecanumFK(wms, mp);
        // 真值积分用实际帧间隔（挂钟 t 差分），不用恒定 DT：overrun 时帧的 ts 仍按
        // 挂钟打戳，est 侧按 ts 差分积分——若真值只积 DT，每个 overrun 帧 est 都会
        // 比 truth 多积 (dt_real−DT)×w，转身段 w≈1.44 rad/s 时几十个 overrun 累出
        // 几度的 est 系统性领先（d-T8 终局归因；真车 F407 硬件定时打戳无此问题）。
        const double dt_real = (last_tick_t < 0) ? DT : std::clamp(t - last_tick_t, 1e-4, 0.05);
        last_tick_t = t;
        // 真值 (x,y) = 红点激光位姿；旋转绕车中心 → 车体系激光点速度 = (vx, vy + 0.14·ω)。
        // 与 fusion_node.cpp 的 kLaserOffset 同值同义（杆臂修复 2026-09-20，见 record d-T5）。
        const float vyl = b.vy + 0.14f * b.w;
        const float c = std::cos(th), s = std::sin(th);
        x  += (b.vx * c - vyl * s) * dt_real;
        y  += (b.vx * s + vyl * c) * dt_real;
        th  = angleWrap(th + b.w * dt_real);

        // ---- 5) SENSOR 帧构造（ts 在采样时刻打戳，决策 #21）----
        const uint64_t t_us = uint64_t(std::chrono::duration_cast<std::chrono::microseconds>(now - t0).count());
        SensorMsg sm{};
        sm.seq = sensor_seq++;
        sm.ts_us = uint32_t(t_us & 0xFFFFFFFF);
        const double gyro_noise = (a.noise >= 1 ? (a.noise >= 2 ? 3.0 : 0.5) : 0.0);
        const double gyro_bias  = (a.noise >= 2 ? 3.0 : 0.0);
        sm.gyro[2] = sat16(b.w * GYRO_LSB_PER_RADPS + gyro_bias + gauss(rng) * gyro_noise);
        sm.accel[0] = sat16((b.vx - last_vx) / DT / GRAVITY_MPS2 * ACCEL_LSB_PER_G);
        sm.accel[2] = sat16(1.0 * ACCEL_LSB_PER_G);            // 静置 Z 轴 1g
        last_vx = b.vx;
        const double wheel_noise = (a.noise >= 1 ? (a.noise >= 2 ? 6.0 : 2.0) : 0.0);
        for (int i = 0; i < 4; ++i)
            sm.wheel[i] = sat16(wheel_actual[i] + gauss(rng) * wheel_noise);
        sm.temp = 250;                                          // 25.0℃（占位）

        uint8_t payload[SENSOR_PAYLOAD_LEN];
        packSensor(sm, payload);
        uint8_t frame[FRAME_MAX];
        const size_t len = buildFrame(TYPE_SENSOR, sm.seq, payload, sizeof(payload), frame);

        // ---- 6) 发送（冻结/丢包/坏帧注入）----
        if (a.freeze_after >= 0 && t > a.freeze_after) frozen = true;
        if (!frozen) {
            if (U01(rng) * 100.0 < a.drop) {
                ++st.dropped;                                   // 整帧不发
            } else {
                if (U01(rng) * 100.0 < a.corrupt) {
                    frame[std::uniform_int_distribution<size_t>(0, len - 1)(rng)] ^= 0x01;
                    ++st.corrupted;
                }
                if (a.late_max > 0) {
                    const double j = (U01(rng) * 2.0 - 1.0) * a.late_max;
                    if (j > 0) std::this_thread::sleep_for(std::chrono::microseconds(int64_t(j * 1000)));
                }
                size_t off = 0;
                while (off < len && g_run) {
                    const ssize_t w = ::write(mfd, frame + off, len - off);
                    if (w > 0) { off += size_t(w); continue; }
                    if (w < 0 && (errno == EINTR || errno == EAGAIN)) continue;
                    break;
                }
                ++st.sent;
            }
        }

        // ---- 7) 真值落盘（无论注入什么故障，真值都是真值）----
        // 定期 flush：对端可能在 sim 结束前就读文件对拍，块缓冲会晚 ~0.3s
        if (tf) {
            static uint32_t flush_cnt = 0;
            std::fprintf(tf, "%llu,%.6f,%.6f,%.6f,%.4f,%.4f,%.4f,%d\n",
                         (unsigned long long)t_us, x, y, th, b.vx, b.vy, b.w,
                         wd_active ? 1 : 0);
            if (++flush_cnt % 20 == 0) std::fflush(tf);   // 100ms 一刷
        }

        next_tick += std::chrono::microseconds(int64_t(DT * 1e6));
        if (a.duration > 0 && t >= a.duration) break;
    }

    if (tf) std::fclose(tf);
    std::printf("SUMMARY rx_cmd=%u crc_err=%u wd=%u sent=%u dropped=%u corrupted=%u overruns=%u\n",
                st.rx_cmd, st.rx_bad, st.wd_triggers, st.sent, st.dropped, st.corrupted, st.overruns);
    ::close(mfd);
    return 0;
}
