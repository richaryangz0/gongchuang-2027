#pragma once
#include <motion/odom_v2.h>
#include <fstream>
#include <string>

namespace motion::odom_v2 {

inline bool loadCalibration(const char* path, Odom& o, int (&sign)[4]) {
    std::ifstream f(path);
    std::string version, tail;
    if (!(f >> version >> o.forward_channel >> o.forward_scale >> o.right_scale
          >> o.forward_arm_m >> o.right_arm_m >> o.gyro_bias_dps >> o.gyro_gain)
        || version != "chassis-v1" || o.forward_channel > 1) return false;
    for (int& direction : sign)
        if (!(f >> direction) || (direction != -1 && direction != 1)) return false;
    for (double scale : {o.forward_scale, o.right_scale})
        if (!(std::abs(scale) >= .00002 && std::abs(scale) <= .00008)) return false;
    return !(f >> tail) && std::abs(o.forward_arm_m) <= .25 && std::abs(o.right_arm_m) <= .25
        && std::abs(o.gyro_bias_dps) <= 10. && std::abs(o.gyro_gain) >= .8
        && std::abs(o.gyro_gain) <= 1.2;
}

// 静止的一秒内估计三轴零偏与竖直方向。只能在握手前、车体已独立确认静止时使用。
// 运动中冻结参数，防止把起步加速度当倾角，或把慢速转动吸收到零偏中。
class StillStart {
    struct Mean {
        double sum = 0., square = 0.;
        void add(double x) { sum += x; square += x*x; }
        double variance(unsigned n) const { return square/n - (sum/n)*(sum/n); }
    };
    Mean accel_[3], gyro_[3];
    EncoderMsg first_{};
    uint32_t last_ = 0;
    unsigned n_ = 0;
public:
    enum class State { collecting, ready, invalid };

    State feed(Odom& o, const EncoderMsg& en, const ImuMsg& im) {
        if (!n_) first_ = en;
        if (n_ && (en.ts_us == last_ || en.ts_us-last_ > 30000u)) return State::invalid;
        if (skewUs(en.ts_us, im.ts_us) > o.tolerance_us) return State::invalid;
        for (unsigned i = 0; i < 2; ++i) {
            const int32_t d = countDelta(en.tot[i], first_.tot[i]);
            if (d < -3 || d > 3) return State::invalid;
        }
        for (unsigned i = 0; i < 3; ++i) {
            accel_[i].add(im.accel[i] / double(ACCEL_LSB_PER_G));
            gyro_[i].add(im.gyro[i] / double(GYRO_LSB_PER_DEGPS));
        }
        ++n_;
        last_ = en.ts_us;
        if (en.ts_us-first_.ts_us < 1000000u) return State::collecting;
        const double g = std::hypot(accel_[0].sum, accel_[1].sum, accel_[2].sum) / n_;
        if (n_ < 150 || g < .9 || g > 1.1 || std::abs(accel_[2].sum/n_) < .96*g ||
            std::abs(gyro_[2].sum/n_ - o.gyro_bias_dps) > .5) return State::invalid;
        for (unsigned i = 0; i < 3; ++i) {
            if (accel_[i].variance(n_) > .015*.015 || gyro_[i].variance(n_) > .25*.25 ||
                std::abs(gyro_[i].sum/n_) > 10.) return State::invalid;
        }
        for (unsigned i = 0; i < 3; ++i)
            o.vertical[i] = accel_[i].sum / std::copysign(n_*g, accel_[2].sum);
        o.gyro_xy_bias_dps[0] = gyro_[0].sum/n_;
        o.gyro_xy_bias_dps[1] = gyro_[1].sum/n_;
        o.gyro_bias_dps = gyro_[2].sum/n_;
        return State::ready;
    }
};
} // namespace motion::odom_v2
