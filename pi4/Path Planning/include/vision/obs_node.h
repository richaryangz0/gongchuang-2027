#pragma once
// obs_node.h -- 视觉观测 TCP 监听（一行一条 obs 行；当前只认 grasp）
//
// 只做“收纸条”：accept 一个客户端、按行切分、parseGraspLine、投递到 Mailbox。
// 不解析其它 obs 行，不发串口，不下发执行器；坏行只计数/告警。
//
// 默认端口 0 = 关闭；vision_main 用 --obs-port 6000 显式打开（top 相机）。
// 一个客户端：新连接进来时旧连接被关闭（比赛只有一个 top 视觉进程）。

#include <atomic>
#include <cstdint>
#include <string>

#include <vision/mailbox.h>
#include <vision/node.h>
#include <vision/obs.h>

namespace vision {

class ObsNode : public NodeBase {
public:
    ObsNode(Mailbox<GraspObs>& out, uint16_t port);
    ~ObsNode() override;

    uint32_t goodLines() const { return good_.load(); }
    uint32_t badLines() const { return bad_.load(); }
    uint32_t ignoredLines() const { return ignored_.load(); }
    bool listening() const { return listening_.load(); }

protected:
    void step() override;

private:
    bool ensureListen();
    void closeClient();
    void handleLine(const std::string& line);

    Mailbox<GraspObs>& out_;
    uint16_t port_;
    int srv_ = -1;
    int cli_ = -1;
    std::string buf_;
    std::atomic<bool> listening_{false};
    std::atomic<uint32_t> good_{0};
    std::atomic<uint32_t> bad_{0};
    std::atomic<uint32_t> ignored_{0};
    bool listen_warned_ = false;
};

} // namespace vision
