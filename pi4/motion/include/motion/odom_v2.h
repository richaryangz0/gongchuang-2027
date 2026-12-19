#pragma once
// 两路正交测量轮 + IMU 里程计。输入为 v2 报文，车中心位姿为 m、rad。
// 约定正计数分别向前、向右。实车需独立验证方向、轮径、杆臂、同步误差。
#include <motion/messages.h>
#include <motion/nav_controller.h>
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace motion::odom_v2 {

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
    // 每 rad 地图正向偏航时的有符号滚动增量 (m/rad)，默认兼容过中心的旧模型。
    double forward_arm_m = 0, right_arm_m = 0;
    static constexpr double nominal_m_per_count = 3.141592653589793 * .058 / 4096;
    double forward_scale = nominal_m_per_count, right_scale = nominal_m_per_count;
    double gyro_bias_dps = 0., gyro_gain = 1.;
    // 静置重力方向，取与传感器 +Z 同向的半球。正负号由有符号增益定义。
    double vertical[3] = {0., 0., 1.};
    double gyro_xy_bias_dps[2] = {};
    unsigned forward_channel = 0;

    bool update(const motion::EncoderMsg& enc, const motion::ImuMsg& imu) {
        // 按编码器采样时刻积分，窗口内用最近陀螺读数近似，不改原始时间戳。
        const uint32_t skew = skewUs(enc.ts_us, imu.ts_us);
        if (forward_channel > 1 || tolerance_us >= 2500 || skew > tolerance_us) return false;
        double rate = vertical[2] * (imu.gyro[2] - gyro_bias_dps * GYRO_LSB_PER_DEGPS);
        for (unsigned i = 0; i < 2; ++i)
            rate += vertical[i] * (imu.gyro[i] - gyro_xy_bias_dps[i] * GYRO_LSB_PER_DEGPS);
        const double w = rate * gyro_gain / double(motion::GYRO_LSB_PER_RADPS);
        if (pairs) {
            const uint32_t us = enc.ts_us - prev.ts_us;
            if (!us || us >= 300000) return false;
            const double dth = (prev_w + w) * 0.5 * us * 1e-6;
            // 从两个接地点的行程减去刚体转动分量，再将车中心增量旋到地图系。
            const unsigned f = forward_channel, r = 1u - f;
            const double dx = countDelta(enc.tot[f], prev.tot[f]) * forward_scale - forward_arm_m*dth;
            const double dy = countDelta(enc.tot[r], prev.tot[r]) * right_scale - right_arm_m*dth;
            // SE(2) 常体速度指数映射。中间航向乘弦长/弧长，零角处用极限。
            const double half = 0.5 * dth, mid = theta + half;
            const double chord = std::abs(half) < 1e-4 ? 1. - half*half/6. : std::sin(half)/half;
            const double c = chord * std::cos(mid), s = chord * std::sin(mid);
            x += dx * c - dy * s;
            y += dx * s + dy * c;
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
} // namespace motion::odom_v2
