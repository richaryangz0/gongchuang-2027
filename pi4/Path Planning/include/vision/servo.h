#pragma once
// servo.h -- V2 抓取图像伺服的状态机（纯逻辑，不碰硬件/线程/串口）
//
// 输入：obs.h 的 GraspObs（du/dv = 目标像素 - 当前像素；相机系 XYZ 只用于记录）。
// 输出：状态 + 当前径向误差 + 连续到位/变差计数。调用方据此决定：
//   Running   -> 继续朝目标像素移动（外环/逆解不在本文件）
//   Converged -> 停住并保持，等待抓取动作
//   Timeout   -> 观测断流或总时长超限，必须停车/退出
//   Diverging -> 误差连续变大，判定振荡/方向错，必须停车/退出
//   Aborted   -> 上层主动撤销
//
// 本文件不做：
//   * 不生成关节/轮速指令（机械臂 IK 未实现）；
//   * 不判断“抓到了没有”（没有夹爪/力传感器）；
//   * 不把 Converged 当物理到位（没有编码器/限位反馈）。

#include <cmath>
#include <cstddef>

#include <vision/obs.h>

namespace vision {

enum class ServoState {
    Idle = 0,
    Running,
    Converged,
    Timeout,
    Diverging,
    Aborted,
};

inline const char* servoStateName(ServoState s) {
    switch (s) {
        case ServoState::Idle:      return "IDLE";
        case ServoState::Running:   return "RUNNING";
        case ServoState::Converged: return "CONVERGED";
        case ServoState::Timeout:   return "TIMEOUT";
        case ServoState::Diverging: return "DIVERGING";
        case ServoState::Aborted:   return "ABORTED";
    }
    return "?";
}

struct ServoConfig {
    double tol_px = 1.0;          // 径向误差 <= tol 视为到位
    int    settle_frames = 3;     // 连续 N 帧在 tol 内 -> Converged
    double timeout_s = 0.5;       // 超过这么久没有新观测 -> Timeout
    double max_duration_s = 5.0;  // 从 start 起的总时长上限
    int    worse_frames = 5;      // 连续 N 帧误差变大 -> Diverging
    double worse_margin_px = 0.2; // “变大”的判定余量，滤掉像素抖动
};

struct ServoStatus {
    ServoState state = ServoState::Idle;
    double err_px = 0.0;
    double elapsed_s = 0.0;
    int settle_count = 0;
    int worse_count = 0;
    bool newly_converged = false;
    const char* reason = "idle";
};

class ServoController {
public:
    explicit ServoController(ServoConfig cfg = ServoConfig()) : cfg_(cfg) {}

    void start(double now_s) {
        state_ = ServoState::Running;
        start_s_ = now_s;
        last_obs_s_ = now_s;
        last_obs_t_ = 0.0;
        prev_err_ = 0.0;
        err_ = 0.0;
        settle_count_ = 0;
        worse_count_ = 0;
        have_obs_ = false;
        have_err_ = false;
    }

    void abort() {
        state_ = ServoState::Aborted;
        settle_count_ = 0;
        worse_count_ = 0;
    }

    ServoState state() const { return state_; }
    const ServoConfig& config() const { return cfg_; }

    // 收到一帧 grasp；now_s 是本地接收时刻（用于超时），obs.t 是发送端时刻（用于排序）。
    ServoStatus update(const GraspObs& obs, double now_s) {
        ServoStatus st = snapshot(now_s);
        if (state_ == ServoState::Idle || state_ == ServoState::Aborted ||
            state_ == ServoState::Timeout) {
            return st;
        }
        if (!std::isfinite(now_s) || !std::isfinite(obs.t) ||
            !std::isfinite(obs.du_px) || !std::isfinite(obs.dv_px) ||
            !std::isfinite(obs.conf)) {
            st.reason = "non-finite";
            return st;
        }
        if (now_s - start_s_ > cfg_.max_duration_s) {
            state_ = ServoState::Timeout;
            st.state = state_;
            st.reason = "max duration";
            return st;
        }
        if (have_obs_ && obs.t + 1e-9 < last_obs_t_) {
            st.reason = "out of order";
            return st;
        }

        const bool was_converged = (state_ == ServoState::Converged);
        const double err = std::hypot(double(obs.du_px), double(obs.dv_px));
        err_ = err;
        last_obs_s_ = now_s;
        last_obs_t_ = obs.t;
        have_obs_ = true;

        if (err <= cfg_.tol_px) {
            ++settle_count_;
            worse_count_ = 0;
            if (settle_count_ >= cfg_.settle_frames) {
                state_ = ServoState::Converged;
                st.newly_converged = !was_converged;
                st.reason = "within tolerance";
            } else {
                state_ = ServoState::Running;
                st.reason = "settling";
            }
        } else {
            settle_count_ = 0;
            if (was_converged) state_ = ServoState::Running;
            if (!have_err_) {
                have_err_ = true;
                worse_count_ = 0;
            } else if (err > prev_err_ + cfg_.worse_margin_px) {
                ++worse_count_;
            } else {
                worse_count_ = 0;
            }
            prev_err_ = err;
            if (worse_count_ >= cfg_.worse_frames) {
                state_ = ServoState::Diverging;
                st.reason = "error increasing";
            } else {
                state_ = ServoState::Running;
                st.reason = "running";
            }
        }
        st.state = state_;
        st.settle_count = settle_count_;
        st.worse_count = worse_count_;
        st.err_px = err_;
        return st;
    }

    // 没有新观测时调用；只对 Running 检查超时（Converged 视为保持，不超时）。
    ServoStatus tick(double now_s) {
        ServoStatus st = snapshot(now_s);
        if (state_ != ServoState::Running) return st;
        if (!std::isfinite(now_s)) {
            st.reason = "non-finite";
            return st;
        }
        const bool no_obs = !have_obs_;
        if (now_s - start_s_ > cfg_.max_duration_s) {
            state_ = ServoState::Timeout;
            st.reason = "max duration";
        } else if (now_s - start_s_ > cfg_.timeout_s &&
                   (no_obs || now_s - last_obs_s_ > cfg_.timeout_s)) {
            state_ = ServoState::Timeout;
            st.reason = "observation timeout";
        }
        st.state = state_;
        return st;
    }

private:
    ServoStatus snapshot(double now_s) const {
        ServoStatus st;
        st.state = state_;
        st.err_px = err_;
        st.elapsed_s = (state_ == ServoState::Idle) ? 0.0 : (now_s - start_s_);
        st.settle_count = settle_count_;
        st.worse_count = worse_count_;
        switch (state_) {
            case ServoState::Idle:      st.reason = "idle"; break;
            case ServoState::Running:   st.reason = "running"; break;
            case ServoState::Converged: st.reason = "within tolerance"; break;
            case ServoState::Timeout:   st.reason = "timeout"; break;
            case ServoState::Diverging: st.reason = "error increasing"; break;
            case ServoState::Aborted:   st.reason = "aborted"; break;
        }
        return st;
    }

    ServoConfig cfg_{};
    ServoState state_ = ServoState::Idle;
    double start_s_ = 0.0;
    double last_obs_s_ = 0.0;
    double last_obs_t_ = 0.0;
    double prev_err_ = 0.0;
    double err_ = 0.0;
    int settle_count_ = 0;
    int worse_count_ = 0;
    bool have_obs_ = false;
    bool have_err_ = false;
};

} // namespace vision
