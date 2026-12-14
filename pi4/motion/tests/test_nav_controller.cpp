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

    std::printf("\n=== motion_nav: %d 通过 / %d 失败 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
