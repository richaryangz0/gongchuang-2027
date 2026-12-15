#pragma once
#include <motion/odom_v2.h>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace sim_v2 {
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
