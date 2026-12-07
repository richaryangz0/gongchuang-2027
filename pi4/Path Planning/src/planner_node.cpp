#include <vision/planner_node.h>
#include <vision/evlog.h>
#include <vision/telemetry.h>
#include <cmath>
#include <cstdio>

namespace vision {

using clock_ = std::chrono::steady_clock;
static constexpr auto TICK = std::chrono::milliseconds(1000 / CMD_HZ);   // 10ms
static constexpr double POSE_STALE_S = 0.3;   // 位姿断流急停阈值
static constexpr int kHoldRetryTicks = 20;    // A* 无路保持期重规划节流：20 tick = 0.2s 一次
                                              // （d-T17 教训：全网格 A* 搜索不得进 100Hz 临界区）

PlannerNode::PlannerNode(Mailbox<PoseMsg>& pose_in, Mailbox<CmdMsg>& cmd_out,
                         MapData map, const PlannerLimits& lim, Telemetry* tele,
                         EventLog* evlog)
    : mb_pose_(pose_in), mb_cmd_(cmd_out), map_(std::move(map)), lim_(lim),
      pp_(map_), tele_(tele), evlog_(evlog) {
    {
        PidConfig c;
        c.kp = lim_.kp_xy;                    // 位置环：纯 P（决策 #13）
        c.out_min = -lim_.v_max; c.out_max = lim_.v_max;
        c.i_max = 0;
        pid_v_ = Pid(c);
    }
    PidConfig cw;
    cw.kp = lim_.kp_th;
    cw.out_min = -lim_.w_max; cw.out_max = lim_.w_max;
    cw.i_max = 0;
    pid_w_ = Pid(cw);
    done_ = map_.waypoints.empty();
    if (!done_) initPhaseFor(map_.waypoints.front());
    next_tick_ = clock_::now() + TICK;
}

void PlannerNode::logEvent(const char* code, const std::string& params) {
    if (!evlog_) return;
    evlog_->event(evlogNowUs(), "pi:planner", code, params);
}

void PlannerNode::initPhaseFor(const Waypoint& wp) {
    switch (wp.motion) {
    case Motion::SPIN:      phase_ = Phase::TURN_TO_THETA;   break;
    case Motion::TRANSLATE: phase_ = Phase::TRANSLATE_ALIGN; break;
    case Motion::AUTO:      phase_ = Phase::TURN_TO_BEARING; break;
    }
    hold_t_ = 0;
    align_warned_ = false;
    decel_logged_ = false;
    leg_planned_ = false;   // M1.7：新腿懒规划（腿首 tick 用最新位姿+物块集跑 A*）
    leg_hold_ = false;      // 决策 #48：保持状态随腿复位
    hold_retry_ = 0;
    leg_path_.clear();
    leg_i_ = 0;
    char p[160];
    std::snprintf(p, sizeof p, "wp=%zu;x=%.4f;y=%.4f;th=%.4f", idx_, wp.x, wp.y, wp.theta);
    logEvent("PLAN_TARGET", p);
}

void PlannerNode::setBlocks(const std::vector<BlockObstacle>& blocks) {
    pp_.setBlocks(blocks);
    leg_planned_ = false;   // 当前腿用新块集重规划（下一 tick 生效）
    std::printf("[PLANNER] 物块注入 %zu 块（世界系），当前腿将重规划\n", blocks.size());
    char q[64];
    std::snprintf(q, sizeof q, "blocks=%zu", blocks.size());
    logEvent("PLAN_REPLAN", q);
}

void PlannerNode::setBlocksCarFrame(const std::vector<std::pair<float, float>>& fwd_side,
                                    const PoseMsg& p) {
    std::vector<BlockObstacle> world;
    world.reserve(fwd_side.size());
    for (const auto& v : fwd_side)
        world.push_back(PathPlanner::carFrameToWorld(v.first, v.second, p.x, p.y, p.theta));
    setBlocks(world);
}

void PlannerNode::ensureLegPlanned(const PoseMsg& p) {
    if (leg_planned_) return;
    if (leg_hold_) {   // 保持期重试节流：A* 每次全网格穷尽很重，不进 100Hz 临界区（d-T17 教训）
        if (++hold_retry_ < kHoldRetryTicks) return;
        hold_retry_ = 0;
    }
    const Waypoint& wp = map_.waypoints[idx_];
    auto path = pp_.planLeg(p.x, p.y, wp.x, wp.y, wp.theta, !wp.rect_exempt);
    if (path.empty()) {
        // 决策 #48（用户拍板）：A* 无路 = 物块封死 → 原地保持 + 周期重规划。
        // 旧行为"兜底直连"会把车直接开进块里（d-T20 用户多种子实测抓到）。
        // est 恢复可行（或块集变化腾出路）即续走；真被封则保持到任务超时。
        if (!leg_hold_) {   // 首次失败：打印 + 事件各一次（防刷屏）
            leg_hold_ = true;
            hold_retry_ = 0;
            std::printf("[PLANNER] 航点 %zu A* 无路（物块封死路径？），原地保持，每 0.2s 重规划"
                        "（est=%.4f,%.4f th=%.4f → wp=%.3f,%.3f th=%.4f rects=%d）\n",
                        idx_, p.x, p.y, p.theta, wp.x, wp.y, wp.theta, int(!wp.rect_exempt));
            if (tele_) {
                const double t = std::chrono::duration<double>(clock_::now().time_since_epoch()).count();
                tele_->event(t, "astar_fail");   // 真实时钟秒（与 path 行同时基，勿硬编码 0.0）
            }
            char q[128];
            std::snprintf(q, sizeof q, "wp=%zu;x=%.4f;y=%.4f", idx_, p.x, p.y);
            logEvent("PLAN_ASTAR_FAIL", q);
        }
        leg_path_.clear();   // 清残留：中途改块集致失败时，旧子路径不能继续直驱
        leg_i_ = 0;
        leg_planned_ = false;   // 保持"未规划"状态，按节流周期重试
        return;
    }
    if (leg_hold_) {   // 保持中恢复
        leg_hold_ = false;
        std::printf("[PLANNER] 航点 %zu 重规划成功，恢复行驶\n", idx_);
        char q[128];
        std::snprintf(q, sizeof q, "wp=%zu;x=%.4f;y=%.4f", idx_, p.x, p.y);
        logEvent("PLAN_REPLAN", q);
    }
    if (path.size() > 1) {
        astar_legs_++;
        std::printf("[PLANNER] 航点 %zu A* 绕障：%zu 个子航点（起点 %.3f,%.3f → 终点 %.3f,%.3f θ=%.0f°）\n",
                    idx_, path.size() - 1, p.x, p.y, wp.x, wp.y, wp.theta * 180.0f / 3.14159265f);
        if (tele_) {
            std::vector<float> flat;
            flat.reserve(path.size() * 2);
            for (const auto& q : path) { flat.push_back(q.first); flat.push_back(q.second); }
            const double t = std::chrono::duration<double>(clock_::now().time_since_epoch()).count();
            tele_->path(t, flat.data(), path.size());
        }
    }
    leg_path_ = std::move(path);
    leg_i_ = 0;
    leg_planned_ = true;   // 成功才置位：失败保持"未规划"，按节流周期重试
}

void PlannerNode::publishCmd(uint8_t mode, float vx, float vy, float w) {
    // 指令加速度限幅（决策 #43，用户拍板"加速度不能突变"）：对车体系 vx/vy/w 做
    // slew-rate 限制——每 tick 变化量 ≤ a·dt，起步/到位的速度阶跃被摊成斜坡。
    // P 环输出形状（v=kp·dist 线性降）天然满足刹车包络 v≤√(2·a·d)，减速段不需要额外
    // 逻辑；限幅只补齐梯形的"头"（起步）和"尾"（到位 pid.reset 后的收尾）。
    // 急停（mode=0x00）不过限幅——安全语义立即清零，同时复位斜坡状态。
    if (mode == 0x00) {
        prev_vx_ = prev_vy_ = prev_w_ = 0;
    } else {
        // 加速度限幅值来自 PlannerLimits（默认与决策 #41/#43 原值一致；CLI --acc-lin/--acc-ang 可调）
        constexpr float DT_S = 0.01f;      // = TICK（100Hz），publishCmd 只被 step() 调用
        const float dv = lim_.acc_lin * DT_S, dw = lim_.acc_ang * DT_S;
        vx = std::clamp(vx, prev_vx_ - dv, prev_vx_ + dv);
        vy = std::clamp(vy, prev_vy_ - dv, prev_vy_ + dv);
        w  = std::clamp(w,  prev_w_  - dw, prev_w_  + dw);
        prev_vx_ = vx; prev_vy_ = vy; prev_w_ = w;
    }
    CmdMsg c{};
    c.mode = mode;
    const BodyVel bv{vx, vy, w};
    const WheelSpeeds ws = mecanumIK(bv, MecanumParams{
        float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)});
    const float steps[4] = {
        wheelToSteps(ws.fl, GEAR_RATIO, STEPS_PER_REV),
        wheelToSteps(ws.fr, GEAR_RATIO, STEPS_PER_REV),
        wheelToSteps(ws.rl, GEAR_RATIO, STEPS_PER_REV),
        wheelToSteps(ws.rr, GEAR_RATIO, STEPS_PER_REV),
    };
    for (int i = 0; i < 4; ++i)
        c.wheel[i] = int16_t(std::clamp(steps[i], -MAX_WHEEL_STEPS, MAX_WHEEL_STEPS));
    // 舵机当前未实装：0 = 不动/脱力。旧值 1500 是"0.1° 单位的中位 150°"，
    // 不是 PWM 脉宽，F407 台架对非零 servo 整帧拒绝；v2 发送端也已强制置 0。
    for (int i = 0; i < 3; ++i) c.servo[i] = 0;
    mb_cmd_.publish(c);

    if (last_mode_ != 0xFF && last_mode_ != mode) {
        char q[64];
        std::snprintf(q, sizeof q, "from=%u;to=%u", unsigned(last_mode_), unsigned(mode));
        logEvent("MODE_CHANGE", q);
    }
    last_mode_ = mode;
    if (evlog_)
        evlog_->cmd(evlogNowUs(), "pi:planner", ++cmd_seq_, mode, c.wheel);
}

void PlannerNode::step() {
    std::this_thread::sleep_until(next_tick_);
    next_tick_ += TICK;
    if (next_tick_ < clock_::now()) next_tick_ = clock_::now() + TICK;

    // 收最新位姿（非阻塞；无位姿/断流 → 急停保安全）
    PoseMsg p{};
    const bool got = mb_pose_.consume(p, pose_seq_, std::chrono::milliseconds(0));
    if (got) { last_pose_ = p; last_pose_t_ = p.t; have_pose_ = true; }
    else { p = last_pose_; }
    const bool stale = !have_pose_ ||
        std::chrono::duration<double>(clock_::now().time_since_epoch()).count() - last_pose_t_ > POSE_STALE_S;
    if (stale) {
        if (done_) return;                    // 已完成：不再刷急停帧
        if (!stale_logged_ && have_pose_) {   // 启动尚未收到首帧位姿不算故障
            stale_logged_ = true;
            char q[160];
            std::snprintf(q, sizeof q, "age_ms=%.0f;x=%.4f;y=%.4f",
                          1e3 * (std::chrono::duration<double>(
                                     clock_::now().time_since_epoch()).count() - last_pose_t_),
                          last_pose_.x, last_pose_.y);
            logEvent("PLAN_FAILSAFE", q);
        }
        ++failsafe_;
        publishCmd(0x00, 0, 0, 0);
        return;
    }
    stale_logged_ = false;
    if (done_) { publishCmd(0x00, 0, 0, 0); return; }

    // ---- 解耦位置环（决策 #34）：用户系目标 → 三段状态机 ----
    const Waypoint& wp = map_.waypoints[idx_];
    // M1.7：TRANSLATE 腿首 tick 懒规划 A*；追踪目标 = 当前子航点（无绕障时 = 腿终点）
    if (wp.motion == Motion::TRANSLATE) ensureLegPlanned(p);
    // A* 无路保持期（决策 #48）：发零速指令继续喂 F407 看门狗（200ms 无指令停轮约束），
    // 相位停在腿首；规划恢复后状态机从当前位置自然续走。
    if (wp.motion == Motion::TRANSLATE && leg_hold_) {
        publishCmd(0x01, 0, 0, 0);
        return;
    }
    float tx = wp.x, ty = wp.y;
    bool final_tgt = true;
    if (wp.motion == Motion::TRANSLATE && !leg_path_.empty()) {
        tx = leg_path_[leg_i_].first;
        ty = leg_path_[leg_i_].second;
        final_tgt = (leg_i_ + 1 >= leg_path_.size());
    }
    const float ex = tx - p.x, ey = ty - p.y;   // 用户系位置增量 Δx/Δy
    const float dist = std::sqrt(ex * ex + ey * ey);
    const float eth = angleWrap(wp.theta - p.theta);   // 到航点朝向的角度增量 Δθ
    // 目标朝向 = atan2(Δy,Δx)：θ=0 在 x+ 轴、正角朝 y+ 的约定下直接可用。
    // 倒车腿（M1.5b-r1，wp.reverse）：车尾对目标 → 车头目标方位 = 方位角+π，DRIVE 段 vx 取负；
    // TURN_TO_THETA（段3 最终朝向）与倒车无关，不动。
    const float bear = std::atan2(ey, ex) + (wp.reverse ? 3.14159265f : 0.0f);
    const float ebear = angleWrap(bear - p.theta);

    float vx = 0, vy = 0, w = 0;
    // 航点推进：到位计数 + 切下一腿的初始相位（按 motion 类型分派）
    const auto advance = [&]() {
        ++reached_;
        {
            char q[160];
            std::snprintf(q, sizeof q, "wp=%zu;n=%zu;err_m=%.4f", idx_, reached_, dist);
            logEvent("PLAN_ARRIVE", q);
        }
        if (++idx_ >= map_.waypoints.size()) {
            done_ = true;
            char q[96];
            std::snprintf(q, sizeof q, "n=%zu", reached_);
            logEvent("PLAN_DONE", q);
        } else {
            initPhaseFor(map_.waypoints[idx_]);
        }
    };
    switch (phase_) {
    case Phase::TURN_TO_BEARING:          // [AUTO] 段1：车头对准目标方位（倒车腿=车尾对准）
        if (dist < lim_.arrive_m) {       // 目标就在脚下：无需转向/直行，直接对朝向
            phase_ = Phase::TURN_TO_THETA;
            break;
        }
        w = pid_w_.step(ebear, 0.01f);
        if (std::fabs(ebear) < lim_.arrive_th) {
            hold_t_ += 0.01f;
            if (hold_t_ >= lim_.hold_s) {
                hold_t_ = 0; pid_w_.reset();
                phase_ = Phase::DRIVE;
            }
        } else {
            hold_t_ = 0;
        }
        break;

    case Phase::DRIVE:                    // [AUTO] 段2：沿方位直行（vy 恒 0），航向锁定
        if (dist >= lim_.arrive_m) {
            // 方位实时重算：被打偏会自动弯回目标（仍是"转头对准"的连续形式）
            w = pid_w_.step(ebear, 0.01f);
            vx = dist >= lim_.deadzone_m
                     ? (wp.reverse ? -pid_v_.step(dist, 0.01f) : pid_v_.step(dist, 0.01f))
                     : 0.0f;
            hold_t_ = 0;
        } else {                          // 进入到位圈：停轮计时（防路过误判）
            if (!decel_logged_) {
                decel_logged_ = true;
                char q[128];
                std::snprintf(q, sizeof q, "wp=%zu;dist_m=%.4f;x=%.4f;y=%.4f",
                              idx_, dist, p.x, p.y);
                logEvent("PLAN_DECEL", q);
            }
            pid_v_.reset(); pid_w_.reset();
            hold_t_ += 0.01f;
            if (hold_t_ >= lim_.hold_s) {
                hold_t_ = 0;
                phase_ = Phase::TURN_TO_THETA;
            }
        }
        break;

    case Phase::TURN_TO_THETA:            // [AUTO 段3 / SPIN] 转到航点要求朝向
        w = pid_w_.step(eth, 0.01f);
        if (std::fabs(eth) < lim_.arrive_th) {
            hold_t_ += 0.01f;
            if (hold_t_ >= lim_.hold_s) {
                hold_t_ = 0; pid_w_.reset();
                advance();
            }
        } else {
            hold_t_ = 0;
        }
        break;

    case Phase::TRANSLATE_ALIGN:          // [TRANSLATE] 段0：原地对准腿朝向（骨架不应触发）
        if (std::fabs(eth) < lim_.arrive_th) {   // 已对齐：零开销直通
            pid_w_.reset();
            phase_ = Phase::TRANSLATE;
            break;
        }
        if (!align_warned_) {
            align_warned_ = true;
            std::printf("[PLANNER] 航点 %zu 平移腿起始朝向偏差 %.1f°，先原地对准"
                        "（骨架设计上不应发生：平移腿前必须有 SPIN 枢轴）\n",
                        idx_, eth * 180.0f / 3.14159265f);
        }
        w = pid_w_.step(eth, 0.01f);
        if (std::fabs(eth) < lim_.arrive_th) {
            pid_w_.reset(); hold_t_ = 0;
            phase_ = Phase::TRANSLATE;
        }
        break;

    case Phase::TRANSLATE:                // [TRANSLATE] 航向保持 + 用户系位置 P 平移（耦合）
        // 车体系速度 v_b = R(−θ)·v_u：v_u 方向 = 位置误差单位矢量（用户系），
        // 大小 = P(dist)。θ 实时取当前值——航向被 w 环保持，横移/斜移由麦轮承担。
        w = pid_w_.step(eth, 0.01f);
        if (dist >= (final_tgt ? lim_.arrive_m : lim_.via_arrive_m)) {
            if (dist >= lim_.deadzone_m) {
                const float v = pid_v_.step(dist, 0.01f);
                const float ux = ex / dist, uy = ey / dist;
                const float c = std::cos(p.theta), s = std::sin(p.theta);
                vx = v * (ux * c + uy * s);
                vy = v * (uy * c - ux * s);
            }
            hold_t_ = 0;
        } else if (!final_tgt) {
            ++leg_i_;                     // A* 中间子点：15mm 内切换下一段，不停车（决策 #36 连续性）
        } else {                          // 腿终点到位圈：停移计时（航向保持不动）
            if (final_tgt && !decel_logged_) {
                decel_logged_ = true;
                char q[128];
                std::snprintf(q, sizeof q, "wp=%zu;dist_m=%.4f;x=%.4f;y=%.4f",
                              idx_, dist, p.x, p.y);
                logEvent("PLAN_DECEL", q);
            }
            pid_v_.reset(); pid_w_.reset();
            hold_t_ += 0.01f;
            if (hold_t_ >= lim_.hold_s) {
                hold_t_ = 0;
                advance();
            }
        }
        break;
    }
    publishCmd(0x01, vx, vy, w);
}

} // namespace vision
