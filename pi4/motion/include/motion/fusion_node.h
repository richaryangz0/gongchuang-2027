#pragma once
// fusion_node.h —— 位姿融合（technical-route §5）
// M1 基线：位置=轮速正解积分，θ=陀螺积分（决策 #5：加计绝不积位置）
// 结构上预测步已独立成 predict()，EKF 观测更新（§5.2）将来插在 publish 前即可
#include <motion/config.h>
#include <motion/kinematics.h>
#include <motion/mailbox.h>
#include <motion/messages.h>
#include <motion/node.h>
#include <cstdint>

namespace motion {

// 双钟对齐（决策 #21）：F407 ts_us → Pi 单调时钟
// 原理：到达时刻 − 打戳时刻 ≥ 真实链路偏移（到达只会更晚），
//       故用滑动最小值估计 offset；jitter 记录估计值上方的抖动幅度
class ClockSync {
public:
    void onSample(double pi_now_s, uint32_t ts_us) {
        const double sample = pi_now_s - ts_us * 1e-6;
        if (!init_ || sample < offset_) { offset_ = sample; init_ = true; }
        const double j = sample - offset_;
        jitter_ = j > jitter_ ? j : jitter_ * 0.999;   // 衰减的上包络
    }
    double toPi(uint32_t ts_us) const { return ts_us * 1e-6 + offset_; }
    double offset() const { return offset_; }
    double jitter() const { return jitter_; }
    bool   ready()  const { return init_; }

private:
    bool   init_ = false;
    double offset_ = 0, jitter_ = 0;
};

struct FusionStats {
    uint32_t frames = 0;     // 收到的 SENSOR 帧
    uint32_t dt_skips = 0;   // dt 异常被丢弃的帧（乱序/断流恢复）
};

// 车中心 → 红点激光的杆臂（车体系 +x 朝车头，激光在车头凹槽，0.28m 车宽的一半）。
// 位姿参考点 = 激光点，旋转绕车中心 → 车体系激光点速度 = (vx, vy + kLaserOffset·ω)。
// 真实车尺寸确认后若变化：本常量 + sim_f407.cpp 同名常量 + tools/map_render.py car_outline 三处同步。
inline constexpr float kLaserOffset = 0.14f;

// 轮速差动 ω → θ 的互补拉回增益（1/s，τ≈1s）。只在陀螺量化死区内生效（见 predict 注释）。
inline constexpr float kThetaWheelFuse = 1.0f;

class FusionNode : public NodeBase {
public:
    // 初值：EKF 状态 [x,y,θ] 的起始位姿（M1.5b：来自地图 initial_pose，
    // 用户系出发点如 (0.14,0.28,+90°)；缺省 0,0,0 兼容旧 T5 航点图）
    FusionNode(Mailbox<SensorMsg>& in, Mailbox<PoseMsg>& out,
               float x0 = 0, float y0 = 0, float th0 = 0);
    ~FusionNode() override { stop(); }

    const FusionStats& stats() const { return st_; }
    const ClockSync&   clockSync() const { return clk_; }
    PoseMsg  lastPose() const { return last_; }          // 节点停止后取
    uint32_t poseCount() const { return pose_seq_; }

protected:
    void step() override;

private:
    // 预测步（M1 基线 = 运动学积分；EKF 化时改为协方差传播 + 观测更新）
    // wheel_w = 轮速差动 ω（mecanumFK 的 w 分量），供陀螺死区补偿（决策 #37）
    void predict(double dt, float vx, float vy, float gyro_z, float wheel_w);

    Mailbox<SensorMsg>& mb_in_;
    Mailbox<PoseMsg>&   mb_out_;
    MecanumParams mp_{float(HALF_TRACK_M), float(HALF_WHEELBASE_M), float(WHEEL_RADIUS_M)};
    ClockSync     clk_;
    FusionStats   st_;

    // 状态量 [x, y, θ]（构造时从初值起算）；θ_wheel_ = 轮速差动 ω 独立积分的航向（死区补偿基准）
    float x_, y_, th_;
    double th_wheel_;
    bool   dbg_ = false;   // FUSION_DEBUG 环境变量开关的调试打印
    uint32_t last_ts_us_ = 0;
    bool     have_ts_ = false;
    uint32_t pose_seq_ = 0;
    PoseMsg  last_{};
    uint32_t mb_seq_ = 0;   // Mailbox 消费序号（本节点线程私有）
};

} // namespace motion
