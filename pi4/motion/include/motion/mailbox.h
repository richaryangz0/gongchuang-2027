#pragma once
// mailbox.h —— 节点间"话题"：最新值信箱（等价 ROS depth=1 best_effort 话题）
// 语义：随时可写；读方只关心"有没有比我上次拿的更新"的数据
// 详细论述见 docs/plan-A-node-architecture.md 第 3 节
#include <condition_variable>
#include <chrono>
#include <mutex>

namespace motion {

template <typename T>
class Mailbox {
public:
    void publish(const T& v) {
        {
            std::lock_guard<std::mutex> lk(m_);
            slot_ = v;
            ++seq_;                 // 序号自增 = "有新货"
        }
        cv_.notify_all();
    }

    // last_seq 由读方持有：第一次用 0（0 = 从没拿过，愿意等第一条）
    // timeout: -1 = 无限等新数据；0 = 不等直接看一眼；>0 = 最多等这么久
    // 返回 false = 超时没等到新数据（out 内容无意义）
    // 注意：节点内调用必须带有限超时，否则 stop() 会卡死在 join 上（见纪律清单 B4）
    bool consume(T& out, uint32_t& last_seq,
                 std::chrono::milliseconds timeout = std::chrono::milliseconds{-1}) {
        std::unique_lock<std::mutex> lk(m_);
        auto has_new = [&] { return seq_ != last_seq; };
        if (timeout.count() < 0) {
            cv_.wait(lk, has_new);
        } else if (!cv_.wait_for(lk, timeout, has_new)) {
            return false;
        }
        out      = slot_;
        last_seq = seq_;
        return true;
    }

private:
    std::mutex              m_;
    std::condition_variable cv_;
    T        slot_{};
    uint32_t seq_ = 0;
};

} // namespace motion
