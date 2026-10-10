#include <vision/fusion_node.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace vision {

using clock_ = std::chrono::steady_clock;

static double piNow() {
    return std::chrono::duration<double>(clock_::now().time_since_epoch()).count();
}

FusionNode::FusionNode(Mailbox<SensorMsg>& in, Mailbox<PoseMsg>& out,
                       float x0, float y0, float th0)
    : mb_in_(in), mb_out_(out), x_(x0), y_(y0), th_(th0), th_wheel_(th0) {
    dbg_ = std::getenv("FUSION_DEBUG") != nullptr;
}

void FusionNode::predict(double dt, float vx, float vy, float gyro_z, float wheel_w) {
    // 位姿参考点 = 红点激光（工位/摆车语义），但旋转绕车中心（轮系几何中心）：
    // 激光点在车头前方 kLaserOffset 处，原地转身时激光点绕车中心画弧。
    // 车体系激光点速度 = 车中心速度 + ω×(0.14,0) = (vx, vy + 0.14·ω)。
    // 2026-09-20 修复：旧版缺杆臂项，转 90° 激光点位置模型误差 ≈0.2m（sim 内 est/真值
    // 同错自洽发现不了，真车首日即暴露）。
    const float vyl = vy + kLaserOffset * gyro_z;
    const float c = std::cos(th_), s = std::sin(th_);
    x_  += (vx * c - vyl * s) * float(dt);
    y_  += (vx * s + vyl * c) * float(dt);
    th_  = angleWrap(th_ + gyro_z * float(dt));

    // 陀螺 int16 量化死区补偿（决策 #37，路线B 长稳态平移暴露，record d-T8）：
    // 陀螺 1 LSB = 1/65.5 rad/s = 0.875°/s。航向保持环的细小 w 修正（~0.4 LSB）逐样本
    // 落在死区内被吞掉——EKF 看不见、真车却真的在慢转（实测 −0.386°/s 匀速漂移，
    // est θ 冻结 → 平移腿越长位置偏得越多，RMS 0.23m）。
    // 对策（roadmap ② / EKF §5.2 最小实现）：轮速差动 ω 量化 0.0026°/s（细 ~300×），
    // 独立积分成 θ_wheel_；陀螺读数为 0（死区）时一阶互补拉回 θ（τ≈1/kThetaWheelFuse），
    // 死区外以陀螺为准（轮打滑/悬空时轮速差动不可信，不拉——test_m1 纯滑转用例锁定）。
    th_wheel_ += wheel_w * dt;
    th_wheel_ = th_ + angleWrap(float(th_wheel_ - th_));          // 扇区同步
    if (std::fabs(gyro_z) < 0.5f / GYRO_LSB_PER_RADPS)
        th_ = angleWrap(th_ + kThetaWheelFuse *
                        angleWrap(float(th_wheel_ - th_)) * float(dt));
}

void FusionNode::step() {
    SensorMsg m{};
    // 带超时阻塞：20ms < 帧周期 5ms 的 4 倍，正常永远等得到；断流时让出 CPU 且 stop() 能退出
    if (!mb_in_.consume(m, mb_seq_, std::chrono::milliseconds(20))) return;
    ++st_.frames;

    const double now = piNow();
    clk_.onSample(now, m.ts_us);

    if (!have_ts_) { last_ts_us_ = m.ts_us; have_ts_ = true; return; }

    // dt 一律用 F407 采样时间戳差分（决策 #21），u32 差值转 i32 天然处理回绕
    const double dt = double(int32_t(m.ts_us - last_ts_us_)) * 1e-6;
    last_ts_us_ = m.ts_us;
    if (dt <= 0 || dt > 0.05) { ++st_.dt_skips; return; }   // 乱序/断流恢复帧：跳过不积

    // wheel_meas（步/秒）→ 轮角速度 → 车体速度
    const WheelSpeeds w{
        stepsToWheel(float(m.wheel[0]), GEAR_RATIO, STEPS_PER_REV),
        stepsToWheel(float(m.wheel[1]), GEAR_RATIO, STEPS_PER_REV),
        stepsToWheel(float(m.wheel[2]), GEAR_RATIO, STEPS_PER_REV),
        stepsToWheel(float(m.wheel[3]), GEAR_RATIO, STEPS_PER_REV),
    };
    const BodyVel b = mecanumFK(w, mp_);
    const float gyro_z = float(m.gyro[2]) / GYRO_LSB_PER_RADPS;   // rad/s，Z 轴逆时针为正

    predict(dt, b.vx, b.vy, gyro_z, b.w);

    // FUSION_DEBUG=1 时每 100 帧打印死区补偿内部状态（d-T8 现场归因用，平时零开销）
    if (dbg_ && pose_seq_ % 100 == 0)
        std::fprintf(stderr, "[FUSION] raw=%d gyro_z=%+.5f th=%+.3f th_wheel=%+.3f gap=%+.3f deg skips=%u\n",
                     (int)m.gyro[2], gyro_z, th_ * 57.2958, th_wheel_ * 57.2958,
                     (th_wheel_ - th_) * 57.2958, st_.dt_skips);

    PoseMsg p{};
    p.seq = ++pose_seq_;
    p.t   = now;
    p.x = x_; p.y = y_; p.theta = th_;
    p.vx = b.vx; p.vy = b.vy; p.w = gyro_z;
    last_ = p;
    mb_out_.publish(p);
}

} // namespace vision
