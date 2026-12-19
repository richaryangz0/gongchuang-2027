#pragma once
// nav_controller.h —— 单目标位姿闭环控制器（纯逻辑，无线程/IO/地图）
//
// 用途：motion_main 消费决策层 nav <t> <x> <y> <theta> 指令（docs/决策层状态机.md §6.1）
// 后的三段式位姿闭环。控制律与到位判据和 PlannerNode 的 AUTO 分支同口径
// （src/planner_node.cpp step()：P 控制、加速度斜坡、死区、到位阈值 + 持续时间），
// 但去掉 Mailbox/地图/A*——决策层路径写死无避障，运动解算只做"单目标直达"。
//
// 参考点口径（docs/接口契约.md，显式声明）：
//   位姿输入/输出 = 世界系**激光点**（θ=0 沿 x+、正角朝 y+，即**俯视顺时针**；
//   y+ = 车头右侧，与决策层 nav 指令、FusionNode、地图同口径；接口契约"坐标系"表
//   第 11–12 行）。速度 = 车中心系 BodyVel（IK 基础系 y+ 为左侧，drive_v2 换算）。
//   位置误差与到位判据用**车中心**：原地转身绕车中心，激光点沿 0.14m 杆臂画弧
//   ——若用激光点距离判到位，段3 转身弧移（θ 差 90° 时 ~20cm）会虚报"未到位"
//   甚至产生极限环；车中心在纯转身时不动，判据稳定。角度误差与参考点无关。
//   换算：laser = center + R(θ)·(k, 0)，即下方 laserToCenter（k = kLaserOffset，
//   fusion_node.h 同口径；激光点在车体系 x+ 前向 0.14m）。
//
// 三段式（与 PlannerNode::Phase::TURN_TO_BEARING/DRIVE/TURN_TO_THETA 一致）：
//   段1 车头对准目标方位（ebear = atan2(Δy,Δx) − θ，最短路径）
//       —— 目标就在脚下（dist < arrive_m）直接跳段3；
//   段2 沿方位直行（方位实时重算，被打偏自动弯回），dist 进 5mm 圈停轮计时；
//   段3 转到目标朝向（只看角度，位置已在段2保证——与 planner 语义一致），
//       |Δθ| < arrive_th 持续 hold_s → Arrived（输出零速，供上层保持/喂看门狗）。
//
// 安全：段间切换要求角度/距离连续 hold_s 成立，防"路过瞬间误判到位"；
//       输出永远经 v/w 上限 + 加速度斜坡双限幅；无目标（Idle）输出零速。
#include <motion/config.h>
#include <motion/kinematics.h>
#include <motion/fusion_node.h>   // kLaserOffset（激光点杆臂常量）

#include <algorithm>
#include <cmath>

namespace motion {

// 与 PlannerLimits（planner_node.h）同口径；motion_main 可按现场回填覆盖
struct NavLimits {
    float v_max      = V_MAX_MPS;   // 0.30 m/s
    float w_max      = W_MAX_RADPS; // 1.50 rad/s
    float kp_xy      = 1.0f;        // 位置 P 增益（1/s）
    float kp_th      = 2.0f;        // 航向 P 增益
    float deadzone_m = 0.002f;      // 速度死区 2mm（防终点极限环）
    float arrive_m   = 0.005f;      // 到位距离阈值 5mm
    float arrive_th  = 0.05f;       // 到位角度阈值 ~3°
    float hold_s     = 0.2f;        // 到位需持续时长
    float acc_lin    = 0.35f;       // 线加速度限幅 m/s²
    float acc_ang    = 2.0f;        // 角加速度限幅 rad/s²
    float brake_delay_s = 0.0f;     // 0 保留原 P 控制，正值预留采样到执行的延迟

    // 初赛仿真候选，实机未标定。motion_main 和其余调用者仍用原默认值。
    static NavLimits matchProfile() {
        NavLimits lim;
        lim.kp_xy = 4.0f;
        lim.brake_delay_s = 0.060f;
        return lim;
    }

    // 车中心到目标的剩余距离 d ≥ 0 (m)。求 v·延迟 + v²/(2a) ≤ d 的正根，
    // 与 P 控制、巡航上限取小。调用侧仍需按实际 dt 施加加减速斜坡。
    float approachSpeed(float d) const {
        const float target = std::min(v_max, kp_xy * d);
        if (brake_delay_s <= 0) return target;
        const float reserve = acc_lin * brake_delay_s;
        return std::min(target, std::sqrt(reserve * reserve + 2 * acc_lin * d) - reserve);
    }
};

// 定向平移。误差输入为地图系车中心差 (m)，速度输出为车体系 (m/s)。
// 按二维速度差的模长限幅，进到位圈后继续降到零。角速度由航向控制器提供。
inline BodyVel translationStep(const NavLimits& lim, BodyVel prev, double dx, double dy,
                               double heading, double dt) {
    const double dist = std::hypot(dx, dy);
    const double scale = dist < lim.arrive_m ? 0. : lim.approachSpeed(float(dist)) / dist;
    const double c = std::cos(heading), s = std::sin(heading);
    const double dvx = scale*(dx*c+dy*s) - prev.vx;
    const double dvy = scale*(dy*c-dx*s) - prev.vy;
    const double delta = std::hypot(dvx, dvy);
    const double max_delta = lim.acc_lin * dt;
    const double gain = delta > max_delta ? max_delta/delta : 1.;
    return {float(prev.vx + gain*dvx), float(prev.vy + gain*dvy), 0};
}

// 末段限比（Issue #98）。实车剩余十几毫米、且前后与左右误差接近相等时，麦轮逆解
// 只剩两只对角轮出力，近 45° 平移会停滞。这里把较小轴压到较大轴的 1/4：5:4 的残差
// 变成约 14°，既避开 45°，也不会像"把另一轴置 0"那样造出小于到位圈的纯单轴子目标。
inline void endgameAxisBias(double& dx, double& dy) {
    const double len = std::hypot(dx, dy);
    if (len > .04 || std::abs(dx) < .002 || std::abs(dy) < .002) return;
    double bx = dx, by = dy;
    const double limit = .25 * std::max(std::abs(dx), std::abs(dy));
    if (std::abs(dx) > std::abs(dy))
        by = std::copysign(std::min(std::abs(dy), limit), by);
    else
        bx = std::copysign(std::min(std::abs(dx), limit), bx);
    // 只改方向，不改长度：压轴会把矢长压到到位圈以内，translationStep 便当作
    // 已到位输出零速，车停在 5~6 mm 不动（100/100 斜行在仿真里复现）。
    const double biased = std::hypot(bx, by);
    if (biased > 0) {
        dx = bx * len / biased;
        dy = by * len / biased;
    }
}

// 长直行用约 1 s 巡航距离作前视点，近终点恢复实际距离。
// 只改用于计算平移速度的纵向距离，进度、越界和到位始终按真实目标检查。
inline double forwardLookahead(const NavLimits& lim, double dx) {
    return std::min(dx, double(lim.v_max) * 1.0);
}

// chassis_v2 定向平移专用。航向误差单位 rad，输出 rad/s。
// 到位容差用于停车；巡航只给容差内侧 1/5 留静区，再连续接回原比例律。
inline float translationYaw(const NavLimits& lim, float previous, double error,
                            double distance, double dt) {
    const double e = std::abs(error), quiet = lim.arrive_th * .2;
    double rate = 0.;
    if (e > lim.arrive_th)
        rate = lim.kp_th * e;
    else if (distance >= lim.arrive_m && e > quiet)
        rate = lim.kp_th * lim.arrive_th * (e - quiet) / (lim.arrive_th - quiet);
    const float target = std::copysign(std::min(float(rate), lim.w_max), float(error));
    // 限制横摆修正，20 ms 一拍最多 0.01 rad/s。紧急撤销在外层直接执行。
    const float step = std::min(lim.acc_ang, .5f) * float(dt);
    return std::clamp(target, previous - step, previous + step);
}

// 世界系位姿（激光点口径）
struct NavPose {
    float x = 0, y = 0, theta = 0;
};

// 激光点位姿 → 车中心位置。激光点在车体系 (k, 0)（车头前向 0.14m——fusion_node.h
// 的激光点速度公式 (vx, vy + k·ω) 即 ω×(k,0) 的结果）：
//   laser = center + R(θ)·(k, 0)  ⇒  center = laser − (k·cosθ, k·sinθ)
inline void laserToCenter(const NavPose& p, float& cx, float& cy) {
    cx = p.x - kLaserOffset * std::cos(p.theta);
    cy = p.y - kLaserOffset * std::sin(p.theta);
}

class NavController {
public:
    enum class Phase : uint8_t { Idle, TurnToBearing, Drive, TurnToTheta, Arrived };
    // Holonomic：位置与航向同时闭环，不再"先转到方位"。麦轮可以直接横移，
    // 省掉整段转身时间；默认仍是 ThreePhase，调用方显式选择（Issue #106 片 2）。
    enum class Mode : uint8_t { ThreePhase, Holonomic };

    explicit NavController(NavLimits lim = NavLimits()) : lim_(lim) {}

    // 模式只在 Idle/Arrived 时切换，避免跑到一半换控制律。
    bool setMode(Mode m) {
        if (phase_ != Phase::Idle && phase_ != Phase::Arrived) return false;
        mode_ = m;
        return true;
    }
    Mode mode() const { return mode_; }

    // 下发新目标（世界系）：重置相位与斜坡状态。重复同一目标 = 幂等重走。
    void setTarget(float x, float y, float theta) {
        tgt_ = NavPose{x, y, theta};
        phase_ = Phase::TurnToBearing;
        hold_t_ = 0;
        prev_vx_ = prev_vy_ = prev_w_ = 0;
        arrived_ = false;
    }

    // 每 tick 喂当前位姿与 dt（秒，>0）。返回本轮车体系速度指令（已双限幅）。
    BodyVel update(const NavPose& p, double dt) {
        // 位置误差用车中心口径（见文件头）：原地转身不产生虚假位移误差
        float px, py, tx, ty;
        laserToCenter(p, px, py);
        laserToCenter(tgt_, tx, ty);
        const float ex = tx - px, ey = ty - py;
        const float dist = std::sqrt(ex * ex + ey * ey);
        const float eth = angleWrap(tgt_.theta - p.theta);
        const float ebear = angleWrap(std::atan2(ey, ex) - p.theta);

        if (mode_ == Mode::Holonomic) return holonomicStep(ex, ey, dist, eth, p.theta, dt);

        float vx = 0, vy = 0, w = 0;   // vy 恒 0：三段式只在车头方向直行
        switch (phase_) {
        case Phase::Idle:
            break;
        case Phase::TurnToBearing:
            if (dist < lim_.arrive_m) {          // 目标在脚下：直接对朝向
                phase_ = Phase::TurnToTheta;
                break;
            }
            w = clampW(lim_.kp_th * ebear);
            if (std::fabs(ebear) < lim_.arrive_th) {
                hold_t_ += dt;
                if (hold_t_ >= lim_.hold_s) { hold_t_ = 0; phase_ = Phase::Drive; }
            } else {
                hold_t_ = 0;
            }
            break;
        case Phase::Drive:
            if (dist >= lim_.arrive_m) {
                w = clampW(lim_.kp_th * ebear);  // 方位实时重算：被打偏自动弯回
                vx = dist >= lim_.deadzone_m ? lim_.approachSpeed(dist) : 0.0f;
                hold_t_ = 0;
            } else {                             // 进到位圈：停轮计时（防路过误判）
                hold_t_ += dt;
                if (hold_t_ >= lim_.hold_s) { hold_t_ = 0; phase_ = Phase::TurnToTheta; }
            }
            break;
        case Phase::TurnToTheta:
            w = clampW(lim_.kp_th * eth);
            if (std::fabs(eth) < lim_.arrive_th) {
                hold_t_ += dt;
                if (hold_t_ >= lim_.hold_s) {
                    hold_t_ = 0;
                    phase_ = Phase::Arrived;
                    arrived_ = true;
                }
            } else {
                hold_t_ = 0;
            }
            break;
        case Phase::Arrived:                     // 保持零速（喂 407 看门狗的语义在上层）
            break;
        }
        // 加速度斜坡（决策 #43 口径）：本 tick 指令 clamp 在 ±a·dt 内
        const float dv = lim_.acc_lin * float(dt), dw = lim_.acc_ang * float(dt);
        vx = std::clamp(vx, prev_vx_ - dv, prev_vx_ + dv);
        vy = std::clamp(vy, prev_vy_ - dv, prev_vy_ + dv);
        w  = std::clamp(w,  prev_w_  - dw, prev_w_  + dw);
        prev_vx_ = vx; prev_vy_ = vy; prev_w_ = w;
        return BodyVel{vx, vy, w};
    }

    bool arrived() const { return arrived_; }    // 本次目标是否已判定到位（边沿由调用方管）
    Phase phase() const { return phase_; }
    const NavPose& target() const { return tgt_; }
    const NavLimits& limits() const { return lim_; }

private:
    // 全向一步：位置误差直接按二维平移闭环（含末段限比保长），航向走同一套 P + 斜坡。
    // 到位要求位置与航向**同时**进容差并保持 hold_s，避免"路过朝向"就判到位。
    // 没有目标（Idle）或已到位（Arrived）时输出零速，与三段式一致。
    BodyVel holonomicStep(double ex, double ey, double dist, double eth,
                          double heading, double dt) {
        if (phase_ == Phase::Idle || phase_ == Phase::Arrived) return BodyVel{};
        double aim_x = ex, aim_y = ey;
        endgameAxisBias(aim_x, aim_y);
        BodyVel v = translationStep(lim_, BodyVel{prev_vx_, prev_vy_, 0.f}, aim_x, aim_y,
                                    heading, dt);
        v.w = translationYaw(lim_, prev_w_, eth, dist, dt);
        prev_vx_ = v.vx; prev_vy_ = v.vy; prev_w_ = v.w;
        if (dist < lim_.arrive_m && std::fabs(eth) < lim_.arrive_th) {
            hold_t_ += dt;
            if (hold_t_ >= lim_.hold_s) { phase_ = Phase::Arrived; arrived_ = true; }
        } else {
            hold_t_ = 0;
        }
        return v;
    }

    float clampW(float w) const { return std::clamp(w, -lim_.w_max, lim_.w_max); }

    NavLimits lim_;
    NavPose tgt_{};
    Phase phase_ = Phase::Idle;
    Mode mode_ = Mode::ThreePhase;
    float hold_t_ = 0;
    float prev_vx_ = 0, prev_vy_ = 0, prev_w_ = 0;
    bool arrived_ = false;
};

} // namespace motion
