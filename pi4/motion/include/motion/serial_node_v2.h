#pragma once
// serial_node_v2.h —— v2 会话串口节点（真机 USB CDC）
// 与 F407 台架新协议（docs/接口契约.md）对接；v1 SerialNode 保留给纯仿真冒烟。
//
// 握手流程：CONTROL HELLO(0x10,op=1) → STATUS READY(token) → SESSION_CMD 零速确认
//           → CONTROL ARM(op=2,带token) → STATUS ARMED → 100Hz SESSION_CMD
// 上行：STATUS(0x11) + IMU(0x13) + ENCODER(0x14)；下行：CONTROL + SESSION_CMD
#include <motion/mailbox.h>
#include <motion/chassis_samples.h>
#include <motion/messages.h>
#include <motion/node.h>
#include <motion/protocol.h>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <string>

namespace motion {

class EventLog;   // 可选关键事件日志（docs/关键事件日志格式.md）

// 默认无五轴通道。只有 PTY 比赛入口接入，且对端必须声明 CAP_AXES。
struct AxesChannel {
    bool linear_only = false; // PTY 启动前显式选择，仅接收两直线轴位置
    Mailbox<AxesTarget> goals;
    Mailbox<AxesState> feedback;
    std::atomic<bool> failed{false};
};

class SerialNodeV2 : public NodeBase {
public:
    SerialNodeV2(Mailbox<CmdMsg>& cmd_in, Mailbox<StatusMsg>& status_out,
                 Mailbox<ImuMsg>& imu_out, std::string device,
                 EventLog* evlog = nullptr, Mailbox<EncoderMsg>* encoder_out = nullptr,
                 Mailbox<DisplayMsg>* display_in = nullptr, AxesChannel* axes = nullptr,
                 bool chassis = false);
    ~SerialNodeV2() override;   // 先 stop() 线程再关 fd

    struct Stats {
        uint32_t rx_status  = 0;  // 合法 STATUS 帧
        uint32_t rx_imu     = 0;  // 合法 IMU 帧
        uint32_t rx_encoder = 0;
        uint32_t bad_encoder = 0; // 长度或保留字段不符合契约
        char wheel_fault[256]{}; // 本进程第一次诊断，只在 stop() 后读取
        uint32_t crc_errors = 0;  // FrameParser 坏帧计数
        uint32_t tx_session = 0;  // 发出的 SESSION_CMD 帧
        uint32_t tx_control = 0;  // 发出的 CONTROL 帧
        uint32_t tx_display = 0;
        uint32_t tx_axes = 0, rx_axes = 0;
        uint32_t reconnects = 0;  // 打开/重开设备次数
    };
    const Stats& stats() const { return st_; }

    // 只确认 writeAll 完成。该数值可以跨线程读，不表示 LCD 已显示。
    uint32_t displayWritten() const { return display_written_.load(); }

    double lastRxAgeSec() const;

    // 结束本节点的会话。串口线程发 DISARM 后只收反馈，调用方等确认再 stop()。
    // 单向操作，避免对端撤销成功后与自动重握手竞争。
    void endSession() { ending_ = true; }
    // 实车底盘在主线程收到足量且新鲜的编码器/IMU 配对前不发 HELLO。
    void chassisSensorsReady() { chassis_ready_ = true; }
    // 仅在线程启动前选择。PTY 整场同样逐拍配对，保留实车底盘拒绝逻辑。
    void pairBeforeHello() { pair_before_hello_ = true; }
    // 显式解锁存：只有操作者要求时调用。只在武装之前尝试，能否清由 407 判
    // （协议要求当前 FAULT 且 live_faults=0），Pi 负责发起并记录 SESSION_CLEAR。
    void enableFaultClear() { clear_fault_ = true; }
    ChassisSamples chassis_samples;

    // 会话状态快照（主线程查询）
    uint8_t  state() const { return state_; }
    uint32_t token() const { return token_; }
    bool     armed() const { return state_ == STATE_ARMED; }

protected:
    void step() override;

private:
    enum class Hs : uint8_t { HELLO, READY, ARM, ARMED, FAULT, STOPPING };

    bool tryOpen();
    void closeFd();
    bool writeAll(const uint8_t* data, size_t len);   // 失败已关 fd 返回 false
    void sendControl(uint8_t op, uint32_t token);
    void sendSessionCmdTick();                         // ARMED 阶段 100Hz
    void sendZeroConfirm();                            // READY 阶段零速确认
    void handleStatusFrame();
    void handleWheelFault();
    void handleImuFrame();
    // Issue #94：407 的诊断文本（wfault/imutrace）与二进制帧共用 USB CDC，
    // 接收端按行收进 evlog。只做记录，不计 crc、不影响超时、不参与控制。
    void handleTextByte(uint8_t b);

    Mailbox<CmdMsg>&    mb_cmd_;
    Mailbox<StatusMsg>& mb_status_;
    Mailbox<ImuMsg>&    mb_imu_;
    Mailbox<EncoderMsg>* mb_encoder_;
    Mailbox<DisplayMsg>* mb_display_;
    AxesChannel* axes_;
    bool chassis_;
    bool pair_before_hello_ = false;
    std::atomic<bool> chassis_ready_{false};
    uint32_t boot_id_ = 0;
    uint32_t axes_seq_ = 0;
    bool axes_enabled_ = false;
    uint32_t display_seq_ = 0;
    std::atomic<uint32_t> display_written_{0};
    std::string dev_;
    EventLog*   evlog_ = nullptr;
    int  fd_ = -1;

    FrameParser parser_;
    Stats       st_;
    char     text_[160]{};     // 诊断文本累积：跨 read 保留，帧完成或遇二进制噪声即清空
    unsigned text_len_ = 0;

    Hs       hs_    = Hs::HELLO;
    std::atomic<bool> ending_{false};
    uint8_t  state_ = STATE_DISARMED;
    uint32_t token_ = 0;
    bool     hello_logged_ = false;   // 每次重连只记一条 HELLO
    bool     arm_logged_   = false;   // 每次 READY 只记一条 ARM
    bool     rx_stale_logged_ = false;
    bool     clear_fault_ = false;    // 操作者要求启动时清一次锁存
    bool     clear_done_  = false;    // 已经清过（或本来就没有锁存）
    unsigned clear_tries_ = 0;
    std::chrono::steady_clock::time_point last_clear_{};

    CmdMsg                  last_cmd_{};
    uint32_t                cmd_seq_ = 0;
    std::chrono::steady_clock::time_point last_cmd_time_;
    std::chrono::steady_clock::time_point next_tx_;
    std::chrono::steady_clock::time_point next_ctrl_;
    std::chrono::steady_clock::time_point last_rx_;
};

} // namespace motion
