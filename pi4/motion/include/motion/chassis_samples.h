#pragma once
#include <motion/messages.h>
#include <array>
#include <chrono>
#include <condition_variable>
#include <mutex>

namespace motion {

// 底盘固件每拍先发 ENCODER，再按 DRDY 决定是否发 IMU。仅串口线程写入。
// 配对前不跨越下一帧 ENCODER，时间容差由 Odom 检查。非底盘消费者仍用最新值邮箱。
class ChassisSamples {
public:
    using Clock = std::chrono::steady_clock;
    struct Pair {
        EncoderMsg enc;
        ImuMsg imu;
        Clock::time_point received;
    };
    struct Batch {
        std::array<Pair, 16> data;
        unsigned size = 0;
    };

    void encoder(const EncoderMsg& enc) {
        pending_ = enc;
        have_encoder_ = true;
    }

    void imu(const ImuMsg& imu) {
        if (!have_encoder_) return;
        have_encoder_ = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (batch_.size == batch_.data.size()) overflow_ = true;
            else batch_.data[batch_.size++] = {pending_, imu, Clock::now()};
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
    bool have_encoder_ = false, overflow_ = false;
    Batch batch_{};
    std::mutex mutex_;
    std::condition_variable ready_;
};
} // namespace motion
