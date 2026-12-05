#pragma once
// planner_node.h —— 位置环（100Hz）：关键点序列 → 车体速度 → 麦轮逆解 → CMD
// 纪律：位置环无微分（决策 #13）；到位判据显式（误差阈值 + 持续时间）；
//       传感器断流 300ms → 急停（Pi 侧安全兜底，与 F407 看门狗互补）
//
// M1.5b 解耦导航（决策 #31/#34）：逐航点"转向→直行→转向"三段状态机（Waypoint::AUTO）。
// 目标与误差全部用用户系表达（θ=0 在 x+ 轴、正角朝 y+，目标朝向 = atan2(Δy,Δx)），
// 旋转方向由 angleWrap 最短路径给出（正误差 = 朝 θ+ 方向转），
// 不存在"左转/右转"字样——唯一的用户系→车体系变换隐含在"先转头再前向直行"里，
// 麦轮逆解（publishCmd）保持车体系不动。
// M1.5b-r1 倒车腿（wp.reverse）：段1/段2 车尾对目标（车头目标方位 = 方位角+π、vx 为负），
// 段3 最终朝向不变——zone1 出发段保持 +90° 直接后退扫 QR，全程零掉头、不扫出边界。
//
// M1.6 路线B 耦合平移（决策 #36，用户规则"车廓扫掠不得压禁区/出界"）：
//   SPIN       原地转到 wp.theta（只出现在安全枢轴，决策 #35 扫过面积约束）
//   TRANSLATE  航向保持 wp.theta + 用户系位置 P 环：v_user = kp·|e|·ê，
//              经 R(−θ) 映射成车体系 (vx,vy) → 麦轮横移/斜移；
//              起始朝向偏差超阈则先原地对准（骨架设计不应触发，触发即告警）。
//   全程转身只发生在枢轴点（旧骨架 ~1400° → ~360°），贴边走廊零转身。
//
// M1.7 分段 A* 避障（2026-09-21 用户指令）：每条 TRANSLATE 腿**开始时**用最新物块集
//   懒规划（PathPlanner::planLeg，等航向激光点路径）——直线可行零改动，有块则插入
//   绕障子航点（不停车逐点切换）；中途 setBlocks 注入新块会重规划当前腿。
//   无路兜底（决策 #48，2026-09-22 用户拍板）：原地保持 + 0.2s 周期重规划——est 恢复
//   可行即续走，真被封则保持到任务超时（旧"兜底直连"会物理穿块，d-T20 实测废除）。
#include <vision/config.h>
#include <vision/kinematics.h>
#include <vision/mailbox.h>
#include <vision/map.h>
#include <vision/messages.h>
#include <vision/node.h>
#include <vision/pathplanner.h>
#include <vision/pid.h>
#include <chrono>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace vision {

class Telemetry;   // 可选遥测（规划路径行），只存指针
class EventLog;    // 可选关键事件日志（docs/关键事件日志格式.md），只存指针

struct PlannerLimits {
    float v_max        = V_MAX_MPS;   // GLOBAL_NAV 限速
    float w_max        = W_MAX_RADPS;
    float kp_xy        = 1.0f;        // 直行速度 P 增益（1/s：误差 0.2m → 0.2m/s）
    float kp_th        = 2.0f;        // 航向 P 增益
    float deadzone_m   = 0.002f;      // 速度死区 2mm（技术路线 §6.2，防终点极限环）
    float arrive_m     = 0.005f;      // 到位距离阈值 5mm
    float via_arrive_m = 0.015f;      // A* 中间子点切换半径 15mm（不停车；≤物块裕量 20mm）
    float arrive_th    = 0.05f;       // 到位角度阈值 ~3°
    float hold_s       = 0.2f;        // 到位需持续时长
    // 指令加速度限幅（决策 #43；原 publishCmd 内 constexpr，2026-12-06 CLI 化——
    // 真机调参不重编译。默认值与原 constexpr 逐位一致，零回归）
    float acc_lin      = 0.35f;       // 车体系线加速度限幅 m/s²（决策 #41 口径 0.3~0.5 中值）
    float acc_ang      = 2.0f;        // 角加速度限幅 rad/s²（w_max 级角速度 ~0.5s 爬满）
};

class PlannerNode : public NodeBase {
public:
    PlannerNode(Mailbox<PoseMsg>& pose_in, Mailbox<CmdMsg>& cmd_out,
                MapData map, const PlannerLimits& lim, Telemetry* tele = nullptr,
                EventLog* evlog = nullptr);
    ~PlannerNode() override { stop(); }

    bool   done() const { return done_; }             // 航点全部走完
    size_t currentWp() const { return idx_; }         // 当前目标航点下标
    size_t reachedCount() const { return reached_; }  // 已到位航点数
    uint32_t failSafeStops() const { return failsafe_; }  // 断流急停次数
    size_t aStarLegs() const { return astar_legs_; }  // 触发过 A* 绕障的腿数（0=全程直连）

    // 物块注入（世界系块心）：重建避障网格 + 当前腿重规划
    void setBlocks(const std::vector<BlockObstacle>& blocks);
    // 静态矩形障碍（转盘包络等）：构造后注入一次，透传 PathPlanner
    void setRects(const std::vector<RectObstacle>& rects) { pp_.setRects(rects); }
    // 车系(前向,侧向)块向量注入便捷封装（决策 #26：黑块位置向量以车坐标系观测）
    void setBlocksCarFrame(const std::vector<std::pair<float, float>>& fwd_side,
                           const PoseMsg& p);

protected:
    void step() override;   // 100Hz

private:
    void publishCmd(uint8_t mode, float vx, float vy, float w);
    void initPhaseFor(const Waypoint& wp);   // 航点切换时按 motion 类型置初始相位
    void logEvent(const char* code, const std::string& params);  // 事件日志（无日志时零开销）
    void ensureLegPlanned(const PoseMsg& p); // TRANSLATE 腿懒规划；无路→原地保持周期重试（决策 #48）

    // 相位：AUTO=旧三段；SPIN=原地转身；TRANSLATE_ALIGN/TRANSLATE=耦合平移两段
    enum class Phase : uint8_t {
        TURN_TO_BEARING, DRIVE, TURN_TO_THETA,   // AUTO（M1.5b 解耦）
        TRANSLATE_ALIGN, TRANSLATE,              // 路线B（M1.6 决策 #36）
    };

    Mailbox<PoseMsg>& mb_pose_;
    Mailbox<CmdMsg>&  mb_cmd_;
    MapData        map_;
    PlannerLimits  lim_;
    Pid            pid_v_, pid_w_;   // 直行速度 P / 航向 P（纯 P，决策 #13）
    PathPlanner    pp_;              // 分段 A*（M1.7）
    Telemetry*     tele_ = nullptr;  // 可选：规划出绕障路径时发 path 行
    EventLog*      evlog_ = nullptr; // 可选：关键事件日志

    Phase    phase_ = Phase::TURN_TO_BEARING;
    size_t   idx_ = 0;
    bool     done_ = false;
    bool     align_warned_ = false;   // TRANSLATE_ALIGN 告警每腿只打一次
    bool     decel_logged_ = false;   // 进减速圈事件每腿只记一次
    bool     stale_logged_ = false;   // 断流急停每段只记一次
    uint8_t  last_mode_ = 0xFF;       // MODE_CHANGE 检测
    uint32_t cmd_seq_ = 0;            // 指令日志序号
    size_t   reached_ = 0;
    float    hold_t_ = 0;
    uint32_t failsafe_ = 0;
    uint32_t pose_seq_ = 0;
    double   last_pose_t_ = 0;
    PoseMsg  last_pose_{};
    bool     have_pose_ = false;

    // 当前腿 A* 子航点（空 = 直连；末元素恒为腿终点）
    std::vector<std::pair<float, float>> leg_path_;
    size_t   leg_i_ = 0;              // 当前子目标下标（leg_path_ 内）
    bool     leg_planned_ = false;    // 本腿已规划标记（懒规划每腿一次）
    bool     leg_hold_ = false;       // A* 无路保持中（决策 #48：零速原地 + 周期重规划）
    int      hold_retry_ = 0;         // 保持期重试节流计数（每 kHoldRetryTicks tick 试一次）
    size_t   astar_legs_ = 0;
    // 指令加速度限幅状态（决策 #43 梯形规划执行层：上一 tick 实际下发的车体系速度，
    // 本 tick 指令被 clamp 在 ±a_max·dt 内——起步/到位的速度阶跃被摊成斜坡防打滑）
    float    prev_vx_ = 0, prev_vy_ = 0, prev_w_ = 0;
    std::chrono::steady_clock::time_point next_tick_;
};

} // namespace vision
