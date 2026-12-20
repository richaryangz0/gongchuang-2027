#pragma once
#include <motion/odom_v2.h>
#include <motion/servo_drive.h>
#include <cmath>
#include <cstdio>
#include <string>

namespace motion {
// 只接收已对齐至 Pi 单调时钟的观测和里程计。设备适配层负责对时及停车回读。
struct NearBridge {
    double started = 0, scale = 0, last_image = -1;
    double start_x = 0, start_y = 0, start_theta = 0;
    motion::BodyVel demand{};

    bool active() const { return scale > 0.; }
    bool begin(const std::string& line, double now, const motion::odom_v2::Odom& o) {
        double value;
        char extra;
        if (active() || !std::isfinite(now) ||
            std::sscanf(line.c_str(), "near_begin %lf%c", &value, &extra) != 1 ||
            !(value >= .03 && value <= 1.6)) return false;
        scale = value;
        started = now;
        last_image = -1;
        start_x = o.x;
        start_y = o.y;
        start_theta = o.theta;
        demand = {};
        return true;
    }

    bool input(const std::string& line, double now) {
        demand = {};
        if (!active() || !std::isfinite(now) || now < started) return false;
        if (line == "near_end") {
            scale = 0;
            return true;
        }
        if (line == "near_stop") return true;
        motion::GraspObs obs{};
        if (!motion::parseGraspLine(line, obs)) return false;
        if (obs.t <= last_image || obs.t < started || obs.t > now+.0005 || now-obs.t >= .1)
            return true;
        last_image = obs.t;
        demand = motion::nearServo(obs, scale);
        return true;
    }

    bool withinBounds(const motion::odom_v2::Odom& o, double now) const {
        return active() && now >= started && now-started < 15. &&
               std::hypot(o.x-start_x, o.y-start_y) <= .060 &&
               std::abs(o.theta-start_theta) < .08;
    }

    motion::BodyVel output(double now) const {
        return active() && now >= last_image && now-last_image < .1 && now-started < 15.
            ? demand : motion::BodyVel{};
    }
};
} // namespace motion
