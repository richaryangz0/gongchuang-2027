#pragma once
// node.h —— "节点"基类：一个类 + 一个专属线程（等价 ROS node + executor）
// 子类只实现 step()（一个循环周期），启停/线程生命周期由基类管理
#include <atomic>
#include <thread>

namespace motion {

class NodeBase {
public:
    void start() {
        running_ = true;
        th_ = std::thread([this] { while (running_) step(); });
    }
    void stop() {
        running_ = false;
        if (th_.joinable()) th_.join();
    }
    virtual ~NodeBase() { stop(); }

protected:
    virtual void step() = 0;          // 子类实现一个循环周期
    std::atomic<bool> running_{false};
    std::thread       th_;
};

} // namespace motion
