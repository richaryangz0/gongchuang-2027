#pragma once
#include <motion/chassis_odom.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace sim_v2 {
// 场地档与录像复算必须用同一配置、同一秒静置数据。无该参数保持旧版。
struct FieldCalibration {
    int sign[4] = {1,1,1,1};
    bool enabled = false, ready = true;
    motion::odom_v2::StillStart still;

    bool read(int& argc, char** argv, motion::odom_v2::Odom& o) {
        constexpr char key[] = "--field-config=";
        if (argc < 2 || std::strncmp(argv[argc-1], key, sizeof(key)-1)) return true;
        enabled = true;
        ready = false;
        return motion::odom_v2::loadCalibration(argv[--argc] + sizeof(key)-1, o, sign);
    }

    bool sample(motion::odom_v2::Odom& o, const motion::EncoderMsg& e, const motion::ImuMsg& m) {
        if (!ready) {
            using State = motion::odom_v2::StillStart::State;
            const auto state = still.feed(o, e, m);
            if (state == State::invalid) return false;
            if (state == State::collecting) return true;
            ready = true;
        }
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
