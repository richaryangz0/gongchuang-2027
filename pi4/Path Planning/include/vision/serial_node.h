#pragma once
// serial_node.h —— 串口节点：termios raw 收发，代码路径与真机完全一致（sim-f407-plan §7.3）
// 单线程职责：100Hz 下行 CMD（带新鲜度检查）+ 事件驱动上行 SENSOR 解析 + 统计
#include <vision/mailbox.h>
#include <vision/messages.h>
#include <vision/node.h>
#include <vision/protocol.h>
#include <chrono>
#include <cstdint>
#include <string>

namespace vision {

class SerialNode : public NodeBase {
public:
    SerialNode(Mailbox<CmdMsg>& cmd_in, Mailbox<SensorMsg>& sensor_out, std::string device);
    ~SerialNode() override;   // 先 stop() 线程再关 fd

    struct Stats {
        uint32_t rx_frames    = 0;  // 合法 SENSOR 帧
        uint32_t crc_errors   = 0;  // FrameParser 坏帧计数
        uint32_t seq_drops    = 0;  // 由 SEQ 跳变推断的丢帧
        uint32_t seq_dup      = 0;  // 重复 SEQ（正常应为 0）
        uint32_t tx_frames    = 0;  // 实际发出的 CMD 帧
        uint32_t tx_stale     = 0;  // 上游断供后改发的 mode=0 安全帧
        uint32_t reconnects   = 0;  // 打开/重开设备次数
    };
    const Stats& stats() const { return st_; }

    // 距最后一帧到达的秒数（主线程在节点停止后调用）
    double lastRxAgeSec() const;

    // 完全停止发送（T2 模拟 Pi 死机：连 mode=0 都不发，让对端看门狗真触发）
    void setTxEnabled(bool on) { tx_on_ = on; }

protected:
    void step() override;

private:
    bool tryOpen();
    void closeFd();
    void sendCmdTick();
    void handleSensorFrame();

    Mailbox<CmdMsg>&    mb_cmd_;
    Mailbox<SensorMsg>& mb_sensor_;
    std::string dev_;
    int  fd_ = -1;

    FrameParser parser_;
    Stats       st_;
    bool        tx_on_ = true;

    // 上游 CMD 新鲜度：超过 150ms 没新指令 → 改发 mode=0（Pi 侧看门狗补位）
    CmdMsg                  last_cmd_{};
    uint32_t                cmd_seq_ = 0;
    std::chrono::steady_clock::time_point last_cmd_time_;
    std::chrono::steady_clock::time_point next_tx_;
    std::chrono::steady_clock::time_point last_rx_;
    uint16_t last_sensor_seq_ = 0;
    bool     have_seq_ = false;
};

} // namespace vision
