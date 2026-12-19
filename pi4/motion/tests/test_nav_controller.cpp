// test_nav_controller.cpp —— 单目标位姿闭环控制律自检（纯逻辑，无 IO）
//
// 覆盖（Issue #35 片 1 判据）：
//   1. 三段式相位顺序与推进条件（含"目标在脚下跳段3"）
//   2. 加速度斜坡：起步首 tick 速度 ≤ a·dt（阶跃被摊平）
//   3. 角度 wrap：±170° 邻域走最短路径
//   4. 收敛 E2E：直线/斜角目标在模型积分下到达 arrive 判据，arrived 边沿一次
//   5. 到位后输出零速（保持语义）
//   6. 幂等重置：重复 setTarget 同一目标重走相位
//
// 模型积分与 cmd_server.h 的 simStep 同口径（车中心 BodyVel → 激光点位姿，
// kLaserOffset 杆臂）；这里独立实现一份，防止两处悄悄漂移——若改口径需同步。
#include <motion/nav_controller.h>
#include <motion/fusion_node.h>   // kLaserOffset（与 cmd_server simStep 同口径）

#include <cmath>
#include <cstdio>
#include <string>

namespace {

int g_pass = 0, g_fail = 0;

void check(bool ok, const char* name, const std::string& detail = "") {
    std::printf("[%s] %s %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
    if (ok) ++g_pass; else ++g_fail;
}

// 与 cmd_server.h simStep 同口径的完美底盘模型（激光点积分）
void simStep(motion::NavPose& p, const motion::BodyVel& v, double dt) {
    const double c = std::cos(double(p.theta)), s = std::sin(double(p.theta));
    const double vlx = double(v.vx);
    const double vly = double(v.vy) + double(motion::kLaserOffset) * double(v.w);
    p.x += float((c * vlx - s * vly) * dt);
    p.y += float((s * vlx + c * vly) * dt);
    p.theta = motion::angleWrap(p.theta + float(v.w * dt));
}

constexpr double kDt = 0.02;   // 与 motion_main 50Hz tick 一致

} // namespace

int main() {
    using namespace motion;

    {
        auto lim = NavLimits::matchProfile();
        lim.arrive_th = .025f;
        const auto yaw = [&](float w, double e, double d=1.) {
            return translationYaw(lim, w, e, d, .02);
        };
        check(yaw(0, .0049) == 0 && yaw(0, -.0049) == 0, "平移静区无输出");
        check(std::abs(yaw(.05f, .02499) - yaw(.05f, .02501)) < .0001,
              "跨原死区边界不跳变");
        check(std::abs(yaw(.025f, .015) - .025f) < 1e-6 &&
              std::abs(yaw(-.025f, -.015) + .025f) < 1e-6, "小角度纠偏正反对称");
        check(yaw(0, 1.) <= .01f && yaw(.05f, -1.) >= .04f, "平移角加速度有限");
        check(yaw(.005f, .024, .004) == 0 && yaw(0, .03, .004) > 0,
              "进入距离圈后按原角容差收敛");
        for (float speed : {.08f, .20f}) {
            lim.v_max = speed;
            for (double dy : {-.01, .01}) {
                auto v = translationStep(lim, {speed, 0, 0},
                                         forwardLookahead(lim, 2.4), dy, 0., .05);
                check(std::abs(v.vy - dy) < .0001 && std::hypot(v.vx, v.vy) <= speed + 1e-6,
                      "长直行提前纠正横偏，保持矢量限速");
            }
            check(forwardLookahead(lim, .04) == .04 && forwardLookahead(lim, -.01) == -.01,
                  "近终点及越过目标保留实际误差");
        }
    }

    // ---- 末段限比（Issue #98）：近 45° 的剩余量不能让两轴等权 ----
    {
        double dx = .20, dy = .20;
        endgameAxisBias(dx, dy);
        check(dx == .20 && dy == .20, "远距离不限比");

        dx = -.0092; dy = .0097;
        const double len0 = std::hypot(dx, dy);
        endgameAxisBias(dx, dy);
        // 只改方向不改长度：压轴若把矢长压进到位圈，translationStep 会当已到位输出零速。
        check(std::abs(std::hypot(dx, dy) - len0) < 1e-12, "限比保持矢量长度");
        check(std::abs(std::abs(dy / dx) - 4.) < 1e-9, "45° 末段压成 1:4");

        // 四象限回归（PR #104 审查补充）：门外必须继续给速度、门内必须停。
        // 4+4 mm 的欧氏距离 5.657 mm > arrive_m，限比后仍须非零给定。
        const auto lim4 = NavLimits::matchProfile();
        for (double a : {-.004, .004})
            for (double b : {-.004, .004}) {
                double bx = a, by = b;
                endgameAxisBias(bx, by);
                const auto v = translationStep(lim4, BodyVel{}, bx, by, 0., .020);
                check(v.vx * a > 0 && v.vy * b > 0,
                      "4+4 mm 在到位圈外，必须继续给速度");
                bx = a * .75; by = b * .75;
                endgameAxisBias(bx, by);
                const auto stop = translationStep(lim4, BodyVel{}, bx, by, 0., .020);
                check(stop.vx == 0 && stop.vy == 0, "3+3 mm 已在到位圈内，输出零速");
            }

        dx = .0130; dy = .0010;
        endgameAxisBias(dx, dy);
        check(dx == .0130 && dy == .0010, "接近单轴时不限比");

        dx = .0010; dy = .0010;
        endgameAxisBias(dx, dy);
        check(dx == .0010 && dy == .0010, "两轴都进到位圈不限比");
    }

    // ---- 1. 直线目标收敛 E2E：(0,0,0) → (0.4, 0, 0) ----
    {
        NavController c;
        NavPose p{0, 0, 0};
        c.setTarget(0.4f, 0.0f, 0.0f);
        check(c.phase() == NavController::Phase::TurnToBearing, "初始相位=段1");

        // 斜坡起步：首 tick |vx| ≤ acc_lin·dt（段1 w 也被斜坡限制）
        BodyVel v0 = c.update(p, kDt);
        check(std::fabs(v0.w) <= 2.0f * float(kDt) + 1e-6f,
              "段1 首 tick 角速度 ≤ acc_ang·dt",
              "w=" + std::to_string(v0.w));
        simStep(p, v0, kDt);

        bool sawDrive = false, sawTurnTheta = false, arrivedEdge = false;
        double t = kDt;
        while (t < 30.0 && !c.arrived()) {
            BodyVel v = c.update(p, kDt);
            if (c.phase() == NavController::Phase::Drive) sawDrive = true;
            if (c.phase() == NavController::Phase::TurnToTheta) sawTurnTheta = true;
            if (c.arrived()) { arrivedEdge = true; break; }
            simStep(p, v, kDt);
            t += kDt;
        }
        check(sawDrive && sawTurnTheta, "相位顺序 段1→段2→段3");
        check(c.arrived(), "直线目标收敛（<30s）", "t=" + std::to_string(t) + "s");
        const float dist = std::hypot(0.4f - p.x, 0.0f - p.y);
        const float eth = std::fabs(angleWrap(0.0f - p.theta));
        check(dist <= 0.005f && eth <= 0.05f, "到位误差进阈值",
              "dist=" + std::to_string(dist) + " eth=" + std::to_string(eth));
        // 到位后输出零速：段3→Arrived 边沿后斜坡可能残留微小分量，两个 tick 内归零
        c.update(p, kDt);
        BodyVel vEnd2 = c.update(p, kDt);
        check(std::fabs(vEnd2.vx) < 1e-4f && std::fabs(vEnd2.w) < 1e-4f,
              "到位后零速输出",
              "vx=" + std::to_string(vEnd2.vx) + " w=" + std::to_string(vEnd2.w));
        check(arrivedEdge || c.arrived(), "arrived 标志置位");
    }

    // ---- 2. 斜角目标：(0,0,0) → (0.3, 0.3, 90°) 三段式 + wrap 最短路径 ----
    {
        NavController c;
        NavPose p{0, 0, float(170.0 * M_PI / 180.0)};   // 朝向 170°
        c.setTarget(0.3f, 0.3f, float(90.0 * M_PI / 180.0));
        // bearing = atan2(0.3,0.3)=45°；ebear = 45−170 = −125°（wrap 后最短路径），
        // 若不 wrap 会算出 +235° 往反方向转一整圈——检查首 tick w 的符号
        BodyVel v = c.update(p, kDt);
        check(v.w < 0.0f, "±170° 邻域 wrap 最短路径（w<0 朝 −125° 转）",
              "w=" + std::to_string(v.w));

        double t = kDt;
        while (t < 30.0 && !c.arrived()) {
            simStep(p, c.update(p, kDt), kDt);
            t += kDt;
        }
        check(c.arrived(), "斜角+90°目标收敛（<30s）", "t=" + std::to_string(t) + "s");
        const float dist = std::hypot(0.3f - p.x, 0.3f - p.y);
        const float eth = std::fabs(angleWrap(float(90.0 * M_PI / 180.0) - p.theta));
        check(dist <= 0.005f && eth <= 0.05f, "斜角目标到位误差进阈值",
              "dist=" + std::to_string(dist) + " eth=" + std::to_string(eth));
    }

    // ---- 3. 目标在脚下（车中心重合）：段1 直接跳段3 ----
    {
        NavController c;
        NavPose p{1.0f, 1.0f, 0.0f};
        c.setTarget(1.0f, 1.0f, 0.0f);   // 完全同位姿：dist=0 < arrive_m
        check(c.phase() == NavController::Phase::TurnToBearing, "脚下列定前置相位");
        c.update(p, kDt);
        check(c.phase() == NavController::Phase::TurnToTheta,
              "dist<arrive_m 时段1 直跳段3（不转 bearing）");
    }

    // ---- 3b. 杆臂语义回归：激光点同位、朝向差 90° → 车中心差 0.198m，必须移动 ----
    // 防止把位置判据改回激光点口径（那样会原地转 90° 报 arrived，实际车没到位）
    {
        NavController c;
        NavPose p{1.0f, 1.0f, 0.0f};
        c.setTarget(1.0f, 1.0f, float(M_PI / 2));   // 激光点相同，中心差 √2·0.14
        c.update(p, kDt);
        check(c.phase() == NavController::Phase::TurnToBearing ||
              c.phase() == NavController::Phase::Drive,
              "激光点同位但中心差 0.198m：先走车（不误判脚下）");
        double t = kDt;
        while (t < 30.0 && !c.arrived()) { simStep(p, c.update(p, kDt), kDt); t += kDt; }
        check(c.arrived(), "杆臂修正后收敛（<30s）", "t=" + std::to_string(t) + "s");
        const float dist = std::hypot(1.0f - p.x, 1.0f - p.y);
        const float eth = std::fabs(angleWrap(float(M_PI / 2) - p.theta));
        // 激光点误差上界 = 中心到位阈值 + 杆臂×角度阈值（θ 残差把激光点甩出弧线）：
        // 5mm + 0.14m × 0.05rad ≈ 12mm；到位判据（中心口径）本身 ≤5mm 已单独断言
        const float laserTol = 0.005f + 0.14f * 0.05f + 0.002f;
        check(dist <= laserTol && eth <= 0.05f,
              "杆臂场景到位：激光点误差进推导上界且朝向 90°",
              "dist=" + std::to_string(dist) + " eth=" + std::to_string(eth));
    }

    // ---- 4. 幂等重置：Arrived 后重复 setTarget 重走相位 ----
    {
        NavController c;
        NavPose p{0, 0, 0};
        c.setTarget(0.05f, 0.0f, 0.0f);
        double t = 0;
        while (t < 15.0 && !c.arrived()) { simStep(p, c.update(p, kDt), kDt); t += kDt; }
        check(c.arrived(), "近目标先收敛");
        c.setTarget(0.05f, 0.0f, 0.0f);
        check(!c.arrived() && c.phase() == NavController::Phase::TurnToBearing,
              "重复 setTarget 重置 arrived 与相位");
    }

    // ---- 5. 未设目标（Idle）：输出零速、不发相位 ----
    {
        NavController c;
        BodyVel v = c.update(NavPose{0, 0, 0}, kDt);
        check(c.phase() == NavController::Phase::Idle &&
              std::fabs(v.vx) + std::fabs(v.vy) + std::fabs(v.w) == 0.0f,
              "Idle 零速零相位");
    }

    // ---- 6. 候选平移曲线，默认参数不变。量纲 m、s，按 20 ms 步长验证。 ----
    {
        const auto lim = NavLimits::matchProfile();
        check(NavLimits{}.approachSpeed(0.1f) == 0.1f && NavLimits{}.brake_delay_s == 0,
              "默认运动控制保留原始比例");
        bool bounded = true;
        for (int mm = 0; mm <= 2000; ++mm) {
            const float d = mm / 1000.f;
            const float v = lim.approachSpeed(d);
            bounded &= v >= 0 && v <= lim.v_max && v <= lim.kp_xy*d &&
                       v*lim.brake_delay_s + v*v/(2*lim.acc_lin) <= d + 1e-6f;
        }
        check(bounded && lim.approachSpeed(.5f) == lim.v_max,
              "预留延迟后的刹停距离不大于剩余距离，长段可巡航");

        // 目标距 0.85 m。测量滞后两拍，检查实际积分轨迹和每拍命令。
        NavController nav(lim);
        nav.setTarget(.85f, 0, 0);
        NavPose pose{}, history[2]{};
        BodyVel prev{};
        bool smooth = true;
        int tick = 0;
        for (; tick < 300 && !nav.arrived(); ++tick) {
            const auto v = nav.update(history[tick%2], kDt);
            history[tick%2] = pose;
            smooth &= v.vx >= 0 && v.vx <= lim.v_max &&
                      std::abs(v.vx-prev.vx) <= lim.acc_lin*kDt+1e-6;
            simStep(pose, v, kDt);
            prev = v;
        }
        check(smooth && nav.arrived() && prev.vx == 0 && std::abs(pose.x-.85f) < lim.arrive_m,
              "带 40 ms 测量延迟，限加速度且在 5 mm 内停稳", "t="+std::to_string(tick*kDt));

        // 航向 +90°，地图 (+x,+y) 对应车体 (+x,-y)，两轴共用加速度预算。
        double dx = .125, dy = .125;
        prev = {};
        bool diagonal = true;
        for (int i = 0; i < 150; ++i) {
            const auto v = translationStep(lim, prev, dx, dy, M_PI/2, kDt);
            diagonal &= v.vx >= 0 && v.vy <= 0 && std::hypot(v.vx, v.vy) <= lim.v_max &&
                        std::hypot(v.vx-prev.vx, v.vy-prev.vy) <= lim.acc_lin*kDt+1e-6;
            dx += v.vy*kDt;
            dy -= v.vx*kDt;
            prev = v;
        }
        check(diagonal && std::hypot(dx,dy) < lim.arrive_m && prev.vx == 0 && prev.vy == 0,
              "斜向出库分量投影、合加速度和到站降速");
    }

    // ---- 7. 全向模式（Issue #106 片 2）：不转身直接斜行到位 ----
    {
        NavController c;
        check(c.mode() == NavController::Mode::ThreePhase, "默认仍是三段式");
        check(c.setMode(NavController::Mode::Holonomic), "Idle 允许切全向");
        NavPose p{0, 0, 0};
        c.setTarget(0.30f, 0.30f, 0.0f);   // 目标在左前方 45°，朝向不变
        double t = 0, peak_w = 0;
        while (t < 20.0 && !c.arrived()) {
            const BodyVel v = c.update(p, kDt);
            simStep(p, v, kDt);
            peak_w = std::max(peak_w, double(std::fabs(v.w)));
            t += kDt;
        }
        check(c.arrived(), "全向模式收敛（<20s）", "t=" + std::to_string(t) + "s");
        // 全程不该出现"先转到方位"的大角速度：航向本来就没变，w 只做微调
        check(peak_w < 0.15, "全向模式不转身直接走", "peak_w=" + std::to_string(peak_w));
        check(std::hypot(0.30f - p.x, 0.30f - p.y) < 0.006f &&
              std::fabs(angleWrap(-p.theta)) < 0.05f,
              "全向模式位置与航向同时到位");
        // 到位后输出零速
        const BodyVel stop = c.update(p, kDt);
        check(stop.vx == 0 && stop.vy == 0 && stop.w == 0, "全向模式到位后零速");
        // 跑动中不允许换模式
        NavController d;
        d.setTarget(.5f, 0, 0);
        d.update(NavPose{0, 0, 0}, kDt);
        check(!d.setMode(NavController::Mode::Holonomic), "运动中拒绝换模式");
    }

    // ---- 8. 全向模式：带航向变化（边走边转），三个量同时收敛 ----
    {
        NavController c;
        c.setMode(NavController::Mode::Holonomic);
        NavPose p{0, 0, 0};
        c.setTarget(0.20f, -0.20f, 1.0f);   // 到右前方并把朝向转 1 rad
        double t = 0;
        while (t < 25.0 && !c.arrived()) { simStep(p, c.update(p, kDt), kDt); t += kDt; }
        check(c.arrived(), "边走边转收敛（<25s）", "t=" + std::to_string(t) + "s");
        // 位姿是激光点口径：中心到位 5 mm + 杆臂 0.14 m × 角度残差 0.05 rad ≈ 12 mm，
        // 与 3b 的上界推导同口径（中心判据本身仍由控制器保证）。
        const float laser_d = std::hypot(0.20f - p.x, -0.20f - p.y);
        const float laser_eth = std::fabs(angleWrap(1.0f - p.theta));
        check(laser_d < 0.014f && laser_eth < 0.05f, "边走边转位置与朝向同时到位",
              "d=" + std::to_string(laser_d) + " eth=" + std::to_string(laser_eth));
    }

    std::printf("\n=== motion_nav: %d 通过 / %d 失败 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
