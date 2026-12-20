#pragma once
// servo_drive.h -- V2 抓取伺服外环：像素偏差 → 车体系目标速度（纯函数，不碰执行器）
//
// 定位（issue #35「视觉伺服闭环：消费 grasp 行，驱动底盘使偏差收敛」）：
//   servo.h 的 ServoController 只做状态判定（Running/Converged/Timeout...），
//   明确「不生成轮速指令」。本模块补上缺的那一环——把 grasp 行的像素偏差
//   (du,dv) 翻译成车体系目标速度 (vx,vy)，供调用方决定是否送 PlannerNode。
//   本模块只输出速度，不生成 CMD 帧、不碰串口/电机，符合 AGENTS.md 红线。
//
// 口径（docs/接口契约.md §视觉观测行 + important-notes 决策 #50/#52）：
//   * grasp 行 du/dv = 目标像素 − 当前像素（单位 px）；z_mm 为物块顶面相机系深度。
//   * 像素→地面用单应 H 在工作高度的局部尺度 mm_per_px（真机标定后填入），
//     **不用** f·30/d（那是 V2 抓取几何反解距离用的，不是这里的 plt 换算）。
//   * 相机系 x 右、y 下；车体系 vx 前、vy 左。相机安装朝向用 cam_yaw_rad 映射，
//     默认 0（相机 x 轴对齐车体系 +x），真机装好后回填，不猜。
//   * 抓取对准主路径是机械臂（决策 #50）；移车对准只用于原料区圆盘对心，
//     限速 ≤50mm/s（决策 #12）→ v_max 默认 0.05 m/s。
//
// 纪律：所有输入必须有限；z_mm<=0 / conf 过低 → 不驱动（active=false，调用方停车）。
#include <motion/obs.h>
#include <motion/kinematics.h>

#include <algorithm>
#include <cmath>

namespace motion {

struct ServoDriveConfig {
    float mm_per_px = 1.0f;      // 单应 H 在工作高度的局部尺度 mm/px（真机标定）
    float claw_bx_mm = 0.0f;     // 夹爪中心相对光轴落点的横向偏移 mm（+右）
    float claw_by_mm = 0.0f;     // 纵向偏移 mm（+下/前）
    float cam_yaw_rad = 0.0f;    // 相机 x 轴相对车体系 +x(前) 的夹角，逆时针为正；真机回填
    float kp = 2.0f;             // 位置环增益 1/s（误差 10mm → 0.02m/s）
    float v_max_mps = 0.05f;     // 限速 m/s（对齐 #12 圆盘对心 ≤50mm/s）
    float deadzone_mm = 2.0f;    // 地面偏移死区 mm（防终点极限环）
    float conf_min = 0.5f;       // 低于此置信度不驱动
};

struct DriveCmd {
    float vx = 0.0f;      // 车体系前进速度 m/s
    float vy = 0.0f;      // 车体系左向速度 m/s
    bool  active = false; // true=有有效驱动；false=调用方应停车
};

// 像素偏差 → 相机系地面位移需求(mm) → 车体系速度(m/s)。
// 夹爪偏移补偿：夹爪在光轴右方 bx 时，光轴需移到「目标 − b」，故减 b。
inline DriveCmd servoDrive(const GraspObs& obs, const ServoDriveConfig& cfg) {
    DriveCmd out;  // 默认 active=false, vx=vy=0（安全侧）
    if (!std::isfinite(obs.du_px) || !std::isfinite(obs.dv_px) ||
        !std::isfinite(obs.conf) || !std::isfinite(obs.z_mm)) {
        return out;
    }
    if (!(obs.z_mm > 0.0f) || obs.conf < cfg.conf_min) return out;

    // 地面偏移需求（相机系，mm）：du*尺度 − 夹爪偏移
    const float dx_cam = obs.du_px * cfg.mm_per_px - cfg.claw_bx_mm;
    const float dy_cam = obs.dv_px * cfg.mm_per_px - cfg.claw_by_mm;

    // 死区：两轴都在死区内 → 视为到位，不驱动
    if (std::fabs(dx_cam) <= cfg.deadzone_mm &&
        std::fabs(dy_cam) <= cfg.deadzone_mm) {
        return out;
    }

    // 相机系 → 车体系旋转
    const float c = std::cos(cfg.cam_yaw_rad), s = std::sin(cfg.cam_yaw_rad);
    const float dx_car = dx_cam * c - dy_cam * s;
    const float dy_car = dx_cam * s + dy_cam * c;

    // P 环 + 限幅（mm → m）
    const auto clamp_v = [&](float mm) {
        return std::clamp(cfg.kp * mm * 1e-3f, -cfg.v_max_mps, cfg.v_max_mps);
    };
    out.vx = clamp_v(dx_car);
    out.vy = clamp_v(dy_car);
    out.active = true;
    return out;
}

// 工位高位下视。图像右/下，车体系前/右。偏差为目标像素减实测像素。
// 先调前后，进入容差后才调左右。每帧重判两轴，不追旧目标或叠加转向。
inline BodyVel nearServo(GraspObs obs, float mm_per_px) {
    if (!std::isfinite(mm_per_px) || mm_per_px <= 0.f) return {};
    std::swap(obs.du_px, obs.dv_px);
    ServoDriveConfig cfg;
    cfg.mm_per_px = mm_per_px;
    const auto d = servoDrive(obs, cfg);
    if (!d.active) return {};
    // 若横向还在容差外，先把前后收至半个死区。否则两轴各余 2 mm
    // 时合成偏差可达 2.83 mm，已超台架的 2.5 mm。最终锁定仍看原始观测。
    if (std::fabs(obs.du_px * mm_per_px) > cfg.deadzone_mm * .5f)
        return {d.vx, 0.f, 0.f};
    return {0.f, -d.vy, 0.f};
}

} // namespace motion
