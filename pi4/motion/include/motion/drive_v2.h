#pragma once
#include <motion/kinematics.h>
#include <motion/messages.h>
#include <motion/config.h>
#include <algorithm>

namespace motion {
inline CmdMsg wheelCmd(const motion::BodyVel& v) {
    // v2 直连，3200 等效步/转。四轮顺序 FL/FR/RL/RR。
    // 场地系右/顺时针为正，基础 IK 使用左/逆时针为正。
    const auto w = motion::mecanumIK({v.vx, -v.vy, -v.w}, {0.12476f, 0.117f, 0.04f});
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

// 同一车体逆解，按安装极性输出。等比限幅保持轮间比例。
inline CmdMsg installedWheels(const BodyVel& v, const int (&sign)[4], int limit) {
    auto cmd = wheelCmd(v);
    int peak = limit;
    for (int speed : cmd.wheel) peak = std::max(peak, std::abs(speed));
    for (int i = 0; i < 4; ++i)
        cmd.wheel[i] = int16_t(sign[i] * cmd.wheel[i] * limit / peak);
    return cmd;
}
} // namespace
