#pragma once
// 仅匹配 pi4/sim 的理想正交轮模型。实车需要独立的符号、杆臂、时间配对标定。
#include <motion/messages.h>
#include <motion/nav_controller.h>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace sim_v2 {

// 两累计量的实际步差必须小于半圈计数空间。先做无符号模减，避免 i32 溢出。
inline int32_t countDelta(int32_t cur, int32_t prev) {
    const uint32_t d = uint32_t(cur) - uint32_t(prev);
    return d <= INT32_MAX ? int32_t(d) : -1 - int32_t(~d);
}

// 32 位微秒时钟可跨回绕。容差小于 200 Hz 半周期，不允许对齐相邻整拍。
inline uint32_t skewUs(uint32_t a, uint32_t b) {
    const uint32_t d = a - b;
    return std::min(d, uint32_t(0) - d);
}

struct Odom {
    // 起点在场地中心，车头指向图上方。内部一直用地图系车中心 (m, rad)。
    double x = 1.2, y = 1.2, theta = 1.5707963267948966;
    uint32_t pairs = 0, tolerance_us = 0, max_skew_us = 0;
    motion::EncoderMsg prev{};
    double prev_w = 0;

    bool update(const motion::EncoderMsg& enc, const motion::ImuMsg& imu) {
        // 按编码器采样时刻积分，窗口内用最近陀螺读数近似，不改原始时间戳。
        const uint32_t skew = skewUs(enc.ts_us, imu.ts_us);
        if (tolerance_us >= 2500 || skew > tolerance_us) return false;
        const double w = imu.gyro[2] / double(motion::GYRO_LSB_PER_RADPS);
        if (pairs) {
            const uint32_t us = enc.ts_us - prev.ts_us;
            if (!us || us >= 300000) return false;
            constexpr double m_per_count = 3.141592653589793 * 0.058 / 4096;
            const double dx = countDelta(enc.tot[0], prev.tot[0]) * m_per_count;
            const double dy = countDelta(enc.tot[1], prev.tot[1]) * m_per_count;
            const double dth = (prev_w + w) * 0.5 * us * 1e-6;
            const double mid = theta + 0.5 * dth;
            x += dx * std::cos(mid) - dy * std::sin(mid);
            y += dx * std::sin(mid) + dy * std::cos(mid);
            theta += dth;
        }
        max_skew_us = std::max(max_skew_us, skew);
        prev = enc;
        prev_w = w;
        ++pairs;
        return true;
    }

    motion::NavPose laserPose() const {
        return {float(x + motion::kLaserOffset * std::cos(theta)),
                float(y + motion::kLaserOffset * std::sin(theta)),
                motion::angleWrap(float(theta))};
    }
};
} // namespace sim_v2
