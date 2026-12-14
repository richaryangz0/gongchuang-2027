#pragma once
// landmark_correct.h -- 地标观测校正位姿漂移（纯函数，EKF 观测更新的最小实现）
//
// 定位（issue #35「地标校正：路过固定地标时用视觉观测矫正里程计+IMU 累计漂移」）：
//   FusionNode::predict() 只做运动学积分（轮速+陀螺），注释里写「EKF 观测更新
//   将来插在 publish 前即可」。本模块就是那个观测更新入口——一个纯函数：
//   当前估计位姿 + 一次地标观测（视觉测出的地标在车系的 dx/dy）→ 校正位姿。
//
// 输入口径（docs/接口契约.md + obs_client.py fmt_landmark）：
//   landmark <t> <id> <dx> <dy> <conf>；dx/dy = 地标在车体系的观测偏移
//   车体系 +x 前、+y 左（与 kinematics / planner 一致）。
//   地标的**世界坐标**由地图配置给出（固定地标，见 competition-map / map_field）。
//
// 方法：把观测到的地标（车系 dx/dy）转到世界系，与地标已知世界坐标比对，
//   位置残差按增益 λ 修正 est.x/est.y，航向不动（单点地标不足以定角，见下）。
//   这是最保守的一阶校正：不碰速度、不碰 θ，绝不引入比里程计更大的误差。
//
// 纪律：所有量必须有限；conf < conf_min、残差超过 gate → 拒绝（返回原样）；
//   航向校正需两个及以上地标，本模块只做位置，接口预留 yaw 供将来扩展。
#include <motion/kinematics.h>   // angleWrap

#include <algorithm>
#include <cmath>

namespace motion {

struct LandmarkObs {
    float dx = 0.0f;      // 地标在车体系的观测偏移，+x 前（m）
    float dy = 0.0f;      // +y 左（m）
    float conf = 0.0f;    // 0..1
};

struct LandmarkCorrectConfig {
    float gain = 0.3f;        // 位置校正增益 λ∈[0,1]：0=不校正，1=全信观测
    float conf_min = 0.5f;    // 低于此置信度拒绝
    float gate_m = 0.30f;     // 残差门限(m)，超限判为误关联，拒绝
};

struct CorrectedPose {
    float x = 0.0f;
    float y = 0.0f;
    float theta = 0.0f;
    bool  applied = false;    // 是否真正应用了校正
    float residual_m = 0.0f;  // 位置残差模（调试/门控用）
};

// 单点地标位置校正：车系观测 → 世界系估计点 → 与地标世界真值比对 → 增益修正。
// est_theta 用来把车系偏移转到世界系；θ 本身不改（单点无法定角，诚实留白）。
inline CorrectedPose correctByLandmark(float est_x, float est_y, float est_theta,
                                       float lm_world_x, float lm_world_y,
                                       const LandmarkObs& obs,
                                       const LandmarkCorrectConfig& cfg) {
    CorrectedPose out{est_x, est_y, est_theta, false, 0.0f};
    if (!std::isfinite(est_x) || !std::isfinite(est_y) || !std::isfinite(est_theta) ||
        !std::isfinite(lm_world_x) || !std::isfinite(lm_world_y) ||
        !std::isfinite(obs.dx) || !std::isfinite(obs.dy) || !std::isfinite(obs.conf)) {
        return out;
    }
    if (obs.conf < cfg.conf_min) return out;

    // 车系 (dx 前, dy 左) → 世界系：世界系 +x 与车 θ=0 的前向一致
    //   wx = est_x + dx*cos(θ) − dy*sin(θ)
    //   wy = est_y + dx*sin(θ) + dy*cos(θ)
    const float c = std::cos(est_theta), s = std::sin(est_theta);
    const float obs_wx = est_x + obs.dx * c - obs.dy * s;
    const float obs_wy = est_y + obs.dx * s + obs.dy * c;

    const float ex = lm_world_x - obs_wx;
    const float ey = lm_world_y - obs_wy;
    const float residual = std::hypot(ex, ey);
    out.residual_m = residual;
    if (residual > cfg.gate_m) return out;  // 误关联/坏观测，拒绝

    const float g = std::clamp(cfg.gain, 0.0f, 1.0f);
    out.x = est_x + g * ex;
    out.y = est_y + g * ey;
    out.applied = true;
    return out;
}

} // namespace motion
