#pragma once
// kinematics.h —— 麦轮正逆运动学 + 步进换算（公式见 docs/technical-route.md §5.3）
// 纯函数：结构体进出，无状态，可单元测试
// 注意：以下为标准 X 构型公式，符号以实车"前进/横移/原地转"三组实测校验后回填（待定项 #3）
#include <cmath>
#include <cstdint>

namespace motion {

struct MecanumParams {
    float lx;   // 半轮距 (m)
    float ly;   // 半轴距 (m)
    float r;    // 轮半径 (m)
};

struct BodyVel {
    float vx;   // 前进方向 (m/s)
    float vy;   // 左侧方向 (m/s)
    float w;    // 逆时针角速度 (rad/s)
};

struct WheelSpeeds {
    float fl, fr, rl, rr;   // 轮角速度 (rad/s)，轮序：前左/前右/后左/后右
                            // 注意：IK/FK 公式（technical-route §5.3）天生以角速度为变量，
                            // 轮线速度 = 角速度 × r，需要时自行乘
};

// 车体速度 → 四轮角速度（PlannerNode 用）
WheelSpeeds mecanumIK(const BodyVel& v, const MecanumParams& p);

// 四轮角速度 → 车体速度（FusionNode 里程计正解用）
BodyVel mecanumFK(const WheelSpeeds& w, const MecanumParams& p);

// 轮角速度 (rad/s) → 步进电机目标 (步/秒)
// steps_per_rev = 每转整步数（200×细分数）；gear_ratio = 减速比（输出轴转一圈电机转 gear 圈则 >1）
float wheelToSteps(float wheel_radps, float gear_ratio, uint32_t steps_per_rev);

// 步/秒 → 轮角速度 (rad/s)，wheelToSteps 的逆（FusionNode 解析 wheel_meas 用）
inline float stepsToWheel(float steps_per_s, float gear_ratio, uint32_t steps_per_rev) {
    const float two_pi = 6.28318530717958647692f;
    return steps_per_s * two_pi / (float(steps_per_rev) * gear_ratio);
}

// 角度归一化到 [-π, π]（航向误差计算必须先归一化，否则 359°−1° 会转一整圈）
inline float angleWrap(float th) {
    const float two_pi = 6.28318530717958647692f;
    float f = th + 3.14159265358979323846f;
    f = f - two_pi * std::floor(f / two_pi);   // 归到 [0, 2π)
    return f - 3.14159265358979323846f;        // 归到 [-π, π)
}

} // namespace motion
