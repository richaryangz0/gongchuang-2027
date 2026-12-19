#pragma once
#include <motion/messages.h>
#include <motion/protocol.h>
#include <array>
#include <chrono>
#include <condition_variable>
#include <mutex>

namespace motion {

// 使用串口接收顺序关联 STATUS 和采样，不依赖批处理唤醒时间。
// STATUS 无采样戳，保守地从最近一次编码器采样计算新鲜度。
struct ZeroTarget {
    uint32_t last_enc = 0, status_at = 0;
    bool have_enc = false, zero = false;
    void status(const StatusMsg& s) {
        status_at = last_enc;
        zero = have_enc && s.state == STATE_ARMED && s.token && !s.faults &&
               (s.capabilities & CAP_IMU) && s.age_us < 100000;
        for (auto w : s.wheel) if (w) zero = false;
    }
    bool encoder(uint32_t stamp) {
        have_enc = true;
        last_enc = stamp;
        return zero && stamp - status_at <= 40000;
    }
};

// 底盘固件每拍先发 ENCODER，再按 DRDY 决定是否发 IMU。仅串口线程写入。
// 配对前不跨越下一帧 ENCODER，时间容差由 Odom 检查。非底盘消费者仍用最新值邮箱。
class ChassisSamples {
public:
    using Clock = std::chrono::steady_clock;
    struct Pair {
        EncoderMsg enc;
        ImuMsg imu;
        Clock::time_point received;
        bool zero_target;
    };
    struct Batch {
        std::array<Pair, 16> data;
        unsigned size = 0;
    };

    void encoder(const EncoderMsg& enc) {
        pending_ = enc;
        pending_zero_ = targets_.encoder(enc.ts_us);
        have_encoder_ = true;
    }

    void status(const StatusMsg& s) { targets_.status(s); }

    void imu(const ImuMsg& imu) {
        if (!have_encoder_) return;
        have_encoder_ = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (batch_.size == batch_.data.size()) overflow_ = true;
            else batch_.data[batch_.size++] = {pending_, imu, Clock::now(), pending_zero_};
        }
        ready_.notify_one();
    }

    // 一次取出当前积压的整批样本。队列溢出锁止，禁止悄悄覆盖历史或补发旧命令。
    bool take(Batch& out, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        ready_.wait_for(lock, timeout, [this] { return batch_.size || overflow_; });
        if (overflow_) return false;
        out.size = batch_.size;
        for (unsigned i = 0; i < batch_.size; ++i) out.data[i] = batch_.data[i];
        batch_.size = 0;
        return true;
    }

private:
    EncoderMsg pending_{};
    ZeroTarget targets_{};
    bool pending_zero_ = false;
    bool have_encoder_ = false, overflow_ = false;
    Batch batch_{};
    std::mutex mutex_;
    std::condition_variable ready_;
};
} // namespace motion
