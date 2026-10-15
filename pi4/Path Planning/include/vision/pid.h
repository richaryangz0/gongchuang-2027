#pragma once
// pid.h —— 通用 PID（含抗积分饱和 / 输出限幅）
// 纪律：位置环 kp/ki 调用方设 kd=0（决策 #13：位置环不加微分，视觉 30Hz 噪声会倍增）
#include <algorithm>

namespace vision {

struct PidConfig {
    float kp = 0, ki = 0, kd = 0;
    float out_min = 0, out_max = 0;   // 输出限幅（必须设置成对称非零）
    float i_max = 0;                  // 积分项限幅（抗饱和第一道闸）
};

class Pid {
public:
    Pid() = default;
    explicit Pid(const PidConfig& c) : c_(c) {}

    void reset() { i_ = 0; prev_e_ = 0; }

    // 一步：e=误差，dt=周期秒。输出已限幅。
    float step(float e, float dt) {
        i_ = std::clamp(i_ + c_.ki * e * dt, -c_.i_max, c_.i_max);
        const float d = (dt > 0) ? (e - prev_e_) / dt : 0.0f;
        prev_e_ = e;
        const float out = c_.kp * e + i_ + c_.kd * d;
        return std::clamp(out, c_.out_min, c_.out_max);
    }

    float integral() const { return i_; }

private:
    PidConfig c_{};
    float i_ = 0, prev_e_ = 0;
};

} // namespace vision
