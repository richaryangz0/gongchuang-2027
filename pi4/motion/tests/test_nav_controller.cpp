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
#include <motion/drive_v2.h>
#include <motion/near_bridge.h>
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
        endgameAxisBias(dx, dy);
        check(dy > 0 && std::abs(dx/dy + .25) < 1e-9 &&
              std::abs(std::hypot(dx,dy) - std::hypot(.0092,.0097)) < 1e-12,
              "45° 末段把较小轴压到 1/4");

        const auto limits = NavLimits::matchProfile();
        for (double a : {-.004, .004}) for (double b : {-.004, .004}) {
            dx = a; dy = b;
            endgameAxisBias(dx, dy);
            const auto v = translationStep(limits, {}, dx, dy, 0., .020);
            check(v.vx*a > 0 && v.vy*b > 0, "4+4 mm 仍在到位圈外，需继续移动");
            dx = a*.75; dy = b*.75;
            endgameAxisBias(dx, dy);
            const auto stop = translationStep(limits, {}, dx, dy, 0., .020);
            check(stop.vx == 0 && stop.vy == 0, "3+3 mm 已在到位圈内");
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

    {
        motion::NearBridge s;
        odom_v2::Odom pose;
        check(!s.input("grasp 1 30 0 107 -100 0 1", 1.) &&
              s.begin("near_begin 0.3", .9, pose), "伺服必须先进入高位观察");
        const std::string line = "grasp 1 30 -30 107 -100 100 1";
        check(s.input(line, 1.01), "解析高位图像误差");
        check(!s.output(.99).vx && !s.withinBounds(pose, .8), "单调时钟回退不放行");
        const auto v = s.output(1.099);
        check(v.vx > 0 && v.vy == 0 && v.w == 0 && v.vx <= .050001,
              "右上目标先直行，限速 50 mm/s");
        check(!s.output(1.101).vx && s.input(line, 1.11) && !s.output(1.11).vx,
              "相机断流与重复帧不续动");
        s.input("grasp 1.16 10 -1.5 107 -33 5 1", 1.17);
        check(s.output(1.17).vx > 0 && !s.output(1.17).vy, "换轴前给平面残差留余量");
        s.input("grasp 1.2 10 -0.6 107 -33 2 1", 1.21);
        const auto side = s.output(1.21);
        check(side.vx == 0 && side.vy > 0 && side.w == 0, "前后到位后只向右移");
        check(s.input("near_stop", 1.22) && !s.output(1.22).vy,
              "盘转立即要求零速");
        s.input("grasp 1.3 -10 3 107 33 -10 1", 1.31);
        check(s.output(1.31).vx < 0 && !s.output(1.31).vy, "前后超差时重新退车");
        s.input("grasp 1.4 -10 0 107 33 0 1", 1.41);
        check(!s.output(1.41).vx && s.output(1.41).vy < 0, "纵向恢复后单独向左移");
        s.input("grasp 1.5 -1 1 107 3 -3 1", 1.51);
        check(!s.output(1.51).vx && !s.output(1.51).vy, "两轴到位给零");
        pose.theta += .081;
        check(!s.withinBounds(pose, 1.52), "异常偏航中止伺服");
        const int signs[] = {1,-1,1,-1};
        // 1005 的 Pi 安装极性只能应用一次。表内偏差是实测减基准，右、下为正。
        const struct { int x, y, fl, fr, rl, rr; } directions[] = {
            {0, -10, 1, -1, 1, -1}, {0, 10, -1, 1, -1, 1},
            {10, 0, 1, 1, -1, -1}, {-10, 0, -1, -1, 1, 1},
        };
        for (const auto& d : directions) {
            GraspObs obs{};
            obs.z_mm = 107.f;
            obs.conf = 1.f;
            obs.du_px = -d.x * 4.f;
            obs.dv_px = -d.y * 4.f;
            const auto cmd = installedWheels(nearServo(obs, .25f), signs, 2600);
            check(cmd.wheel[0] * d.fl > 0 && cmd.wheel[1] * d.fr > 0 &&
                  cmd.wheel[2] * d.rl > 0 && cmd.wheel[3] * d.rr > 0,
                  "高位图像前后左右分别映射到 1005 装配轮序");
        }
        auto lim = NavLimits::matchProfile();
        lim.v_max = .2f;
        const auto step = fixedHeadingStep(lim, {}, 1.6, .01, 0., -.03, .02, true);
        const auto wheels = installedWheels(step, signs, 2600);
        check(step.vy > 0 && std::abs(step.w+.01) < 1e-6 && wheels.wheel[0] > 0 &&
              wheels.wheel[1] < 0 && wheels.wheel[2] > 0 && wheels.wheel[3] < 0,
              "定向行驶同时做横偏和偏航修正，应用实测轮极性");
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

    std::printf("\n=== motion_nav: %d 通过 / %d 失败 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
