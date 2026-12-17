// 纯离线复算。标准输入每行是同戳 ENCODER、IMU 的原始整数，不打开串口。
#include <motion/chassis_odom.h>
#include <cstdio>
#include <iostream>
#include <sstream>

using namespace motion::odom_v2;

int main(int argc, char** argv) {
    int sign[4]{};
    Odom o;
    if (argc != 2 || !loadCalibration(argv[1], o, sign)) {
        std::cerr << "需要 chassis-v1 标定文件\n";
        return 2;
    }
    o.x = o.y = o.theta = 0.;
    StillStart init;
    Odom z_only, no_forward, no_right;
    double peak = 0.;
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        motion::EncoderMsg en{};
        motion::ImuMsg im{};
        std::string extra;
        if (!(in >> en.ts_us >> en.tot[0] >> en.tot[1]
                 >> im.accel[0] >> im.accel[1] >> im.accel[2]
                 >> im.gyro[0] >> im.gyro[1] >> im.gyro[2]) || in >> extra) {
            std::cerr << "样本字段不完整或越界\n";
            return 2;
        }
        im.ts_us = en.ts_us;
        if (!o.pairs) {
            auto state = init.feed(o, en, im);
            if (state == StillStart::State::invalid) {
                std::cerr << "首秒静置或 IMU 基线不合格\n";
                return 1;
            }
            if (state == StillStart::State::collecting) continue;
            z_only = no_forward = no_right = o;
            z_only.vertical[0] = z_only.vertical[1] = 0.;
            z_only.vertical[2] = 1.;
            // 保留两路杆臂与同一航向。分别置零一个比例，分离该轴的线性贡献。
            no_forward.forward_scale = no_right.right_scale = 0.;
        }
        if ((o.pairs && en.ts_us - o.prev.ts_us > 30000u) ||
            !o.update(en, im) || !z_only.update(en, im) ||
            !no_forward.update(en, im) || !no_right.update(en, im)) {
            std::cerr << "运动数据不连续\n";
            return 1;
        }
        peak = std::max(peak, std::abs(o.theta));
    }
    if (o.pairs < 2) return 1;
    constexpr double deg = 180. / 3.141592653589793;
    std::printf(R"({"center_mm":[%.6f,%.6f],"z_only_mm":[%.6f,%.6f],"yaw_deg":%.6f,)"
                R"("z_only_deg":%.6f,"peak_deg":%.6f,"tilt_deg":%.6f,"bias_dps":%.6f,)"
                R"("base_mm":[%.6f,%.6f],"projected_counts":[%.6f,%.6f],"pairs":%u})" "\n",
                o.x*1000, o.y*1000, z_only.x*1000, z_only.y*1000, o.theta*deg,
                z_only.theta*deg, peak*deg, std::acos(std::clamp(o.vertical[2], 0., 1.))*deg,
                o.gyro_bias_dps, no_forward.x*1000, no_right.y*1000,
                (o.x-no_forward.x)/o.forward_scale, (o.y-no_right.y)/o.right_scale, o.pairs);
}
