#include <motion/kinematics.h>
#include <cmath>

namespace motion {

WheelSpeeds mecanumIK(const BodyVel& v, const MecanumParams& p) {
    const float k = (p.lx + p.ly) * v.w;
    return {
        (v.vx - v.vy - k) / p.r,   // FL
        (v.vx + v.vy + k) / p.r,   // FR
        (v.vx + v.vy - k) / p.r,   // RL
        (v.vx - v.vy + k) / p.r,   // RR
    };
}

BodyVel mecanumFK(const WheelSpeeds& w, const MecanumParams& p) {
    return {
        ( w.fl + w.fr + w.rl + w.rr) * p.r / 4.0f,              // vx
        (-w.fl + w.fr + w.rl - w.rr) * p.r / 4.0f,              // vy
        (-w.fl + w.fr - w.rl + w.rr) * p.r / (4.0f * (p.lx + p.ly)),  // w
    };
}

float wheelToSteps(float wheel_radps, float gear_ratio, uint32_t steps_per_rev) {
    // rev/s = ω/(2π)；步/秒 = rev/s × 每转步数 × 减速比
    const float two_pi = 6.28318530717958647692f;
    return wheel_radps / two_pi * float(steps_per_rev) * gear_ratio;
}

} // namespace motion
