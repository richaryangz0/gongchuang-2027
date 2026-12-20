#pragma once
#include <motion/chassis_odom.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace sim_v2 {
// 场地 PTY 和录制回放共用。连续静止窗口只细化 Z 零偏，不重写历史航向。
// 只依赖上行数据。零给定本身不证明静止，故另查计数、采样间隔和惯性读数。
struct StillBias {
    double anchor = 0., sum = 0.;
    uint32_t start = 0;
    unsigned n = 0, accepted = 0;

    void feed(motion::odom_v2::Odom& o, const motion::EncoderMsg& e,
              const motion::ImuMsg& m, bool zero) {
        if (!o.pairs) { anchor = o.gyro_bias_dps; return; }
        const auto gap = e.ts_us - o.prev.ts_us;
        bool quiet = zero && gap && gap <= 20000 && e.tot[0] == o.prev.tot[0] &&
                     e.tot[1] == o.prev.tot[1];
        const double z = m.gyro[2] / double(motion::GYRO_LSB_PER_DEGPS);
        for (int i=0; i<3; ++i) {
            const double a = m.accel[i] / double(motion::ACCEL_LSB_PER_G);
            const double g = m.gyro[i] / double(motion::GYRO_LSB_PER_DEGPS);
            const double b = i==2 ? anchor : o.gyro_xy_bias_dps[i];
            if (std::abs(a-o.vertical[i]) > .03 || std::abs(g-b) > .25) quiet = false;
        }
        if (!quiet) { n = 0; sum = 0.; return; }
        if (!n) start = e.ts_us;
        sum += z;
        ++n;
        if (e.ts_us-start < 1000000u) return;
        if (n >= 150 && std::abs(sum/n-anchor) <= .02) {
            // 起动静置均值按 200 Hz 的一秒作先验。拒绝不一致窗口，防慢转污染。
            o.gyro_bias_dps += (sum - n*o.gyro_bias_dps) / (200. + accepted + n);
            accepted += n;
        }
        n = 0;
        sum = 0.;
    }
};

// 场地档与录像复算必须用同一配置、同一秒静置数据。无该参数保持旧版。
struct FieldCalibration {
    int sign[4] = {1,1,1,1};
    bool enabled = false, ready = true;
    motion::odom_v2::StillStart still;
    StillBias bias;
    bool refine = false;

    bool read(int& argc, char** argv, motion::odom_v2::Odom& o) {
        constexpr char key[] = "--field-config=";
        if (argc >= 2 && !std::strcmp(argv[argc-1], "--refine-still")) {
            refine = true;
            --argc;
        }
        if (argc < 2 || std::strncmp(argv[argc-1], key, sizeof(key)-1)) return !refine;
        enabled = true;
        ready = false;
        return motion::odom_v2::loadCalibration(argv[--argc] + sizeof(key)-1, o, sign);
    }

    bool sample(motion::odom_v2::Odom& o, const motion::EncoderMsg& e, const motion::ImuMsg& m,
                bool zero_target = false) {
        if (!ready) {
            using State = motion::odom_v2::StillStart::State;
            const auto state = still.feed(o, e, m);
            if (state == State::invalid) return false;
            if (state == State::collecting) return true;
            ready = true;
        }
        if (refine) bias.feed(o, e, m, zero_target);
        return o.update(e, m);
    }
};

// 只消费尾部可选标定项。没有该项的旧命令仍用零杆臂。
inline bool readPodArms(int& argc, char** argv, motion::odom_v2::Odom& odom) {
    constexpr char key[] = "--pod-yaw-mm=";
    if (argc < 2 || std::strncmp(argv[argc-1], key, sizeof(key)-1)) return true;
    double f, r;
    char tail;
    if (std::sscanf(argv[argc-1] + sizeof(key)-1, "%lf,%lf%c", &f, &r, &tail) != 2 ||
        !std::isfinite(f) || !std::isfinite(r) || std::abs(f) > 500 || std::abs(r) > 500)
        return false;
    odom.forward_arm_m = f / 1000.;
    odom.right_arm_m = r / 1000.;
    --argc;
    return true;
}
} // namespace sim_v2
