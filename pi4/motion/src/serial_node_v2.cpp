#include <motion/serial_node_v2.h>
#include <motion/config.h>
#include <motion/evlog.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace motion {

using clock_ = std::chrono::steady_clock;
static constexpr auto TX_PERIOD    = std::chrono::milliseconds(1000 / CMD_HZ);       // 10ms
static constexpr auto CTRL_PERIOD  = std::chrono::milliseconds(100);                 // 握手重发节拍
static constexpr auto STALE_LIMIT  = std::chrono::milliseconds(WATCHDOG_MS * 3 / 4); // 150ms
static constexpr int  RX_TIMEOUT_MS = 5;

SerialNodeV2::SerialNodeV2(Mailbox<CmdMsg>& cmd_in, Mailbox<StatusMsg>& status_out,
                           Mailbox<ImuMsg>& imu_out, std::string device,
                           EventLog* evlog, Mailbox<EncoderMsg>* encoder_out,
                           Mailbox<DisplayMsg>* display_in, AxesChannel* axes, bool chassis)
    : mb_cmd_(cmd_in), mb_status_(status_out), mb_imu_(imu_out), mb_encoder_(encoder_out),
      mb_display_(display_in), axes_(axes), chassis_(chassis), dev_(std::move(device)), evlog_(evlog) {
    last_cmd_time_ = clock_::now();
    next_tx_   = last_cmd_time_ + TX_PERIOD;
    next_ctrl_ = last_cmd_time_;
    last_rx_   = last_cmd_time_;
}

SerialNodeV2::~SerialNodeV2() {
    stop();          // NodeBase::stop 幂等
    closeFd();
}

void SerialNodeV2::closeFd() {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

double SerialNodeV2::lastRxAgeSec() const {
    return std::chrono::duration<double>(clock_::now() - last_rx_).count();
}

bool SerialNodeV2::tryOpen() {
    fd_ = ::open(dev_.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) return false;

    termios tio{};
    if (::tcgetattr(fd_, &tio) != 0) { closeFd(); return false; }
    ::cfmakeraw(&tio);                       // 二进制帧必须 raw
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN]  = 0;                     // 配合 poll：读永不阻塞
    tio.c_cc[VTIME] = 0;
    // USB CDC（ttyACM）无波特率概念，不设 cfsetispeed/cfsetospeed
    if (::tcsetattr(fd_, TCSANOW, &tio) != 0) { closeFd(); return false; }
    ::tcflush(fd_, TCIOFLUSH);               // 丢弃打开前残留字节
    ++st_.reconnects;
    return true;
}

bool SerialNodeV2::writeAll(const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        const ssize_t w = ::write(fd_, data + off, len - off);
        if (w > 0) { off += size_t(w); continue; }
        if (w < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        closeFd();
        return false;
    }
    return true;
}

void SerialNodeV2::sendControl(uint8_t op, uint32_t token) {
    ControlMsg c{};
    c.op       = op;
    c.version  = PROTO_V2_VERSION;
    c.reserved = 0;
    c.token    = token;

    uint8_t payload[CONTROL_PAYLOAD_LEN];
    packControl(c, payload);
    uint8_t frame[FRAME_MAX];
    const size_t len = buildFrame(TYPE_CONTROL, uint16_t(st_.tx_control & 0xFFFF),
                                  payload, sizeof(payload), frame);
    if (writeAll(frame, len)) ++st_.tx_control;
}

void SerialNodeV2::sendZeroConfirm() {
    SessionCmd sc{};
    sc.token = token_;
    // mode=1 才是"会话内正常指令（此处四轮全零）"。mode=0 在固件里是显式停止/撤销会话，
    // 用来做 READY 的零确认会让 ARM 永远进不去（safety 要求 SAFE_READY 才接受 ARM）。
    sc.mode  = 1;
    uint8_t payload[SESSION_CMD_PAYLOAD_LEN];
    packSessionCmd(sc, payload);
    uint8_t frame[FRAME_MAX];
    const size_t len = buildFrame(TYPE_SESSION_CMD, uint16_t(st_.tx_session & 0xFFFF),
                                  payload, sizeof(payload), frame);
    if (writeAll(frame, len)) ++st_.tx_session;
}

void SerialNodeV2::sendSessionCmdTick() {
    CmdMsg c{};
    if (mb_cmd_.consume(c, cmd_seq_, std::chrono::milliseconds(0))) {
        last_cmd_ = c;
        last_cmd_time_ = clock_::now();
    }
    CmdMsg out = last_cmd_;
    if (clock_::now() - last_cmd_time_ > STALE_LIMIT) {
        out = CmdMsg{};                       // 上游断供：零速撤销会话内目标
        out.mode = 0;
    }

    SessionCmd sc{};
    sc.token = token_;
    sc.mode  = out.mode;
    sc.flags = 0;
    for (int i = 0; i < 4; ++i) sc.wheel[i] = out.wheel[i];
    for (int i = 0; i < 3; ++i) sc.servo[i] = 0;   // 保留，当前不执行

    uint8_t payload[SESSION_CMD_PAYLOAD_LEN];
    packSessionCmd(sc, payload);
    uint8_t frame[FRAME_MAX];
    const size_t len = buildFrame(TYPE_SESSION_CMD, uint16_t(st_.tx_session & 0xFFFF),
                                  payload, sizeof(payload), frame);
    if (writeAll(frame, len)) {
        if ((chassis_ || pair_before_hello_) && evlog_)
            evlog_->cmd(evlogNowUs(), "pi:link", uint16_t(st_.tx_session), sc.mode, sc.wheel);
        ++st_.tx_session;
    }
}

void SerialNodeV2::handleWheelFault() {
    const auto* p = parser_.lastPayload;
    if (st_.wheel_fault[0] || parser_.lastLen != WHEEL_FAULT_PAYLOAD_LEN ||
        p[0] != PROTO_V2_VERSION || p[1] > 10 || !p[2] || p[2] > 7 ||
        p[3] > 4 || p[22] > 8 || p[23] || (boot_id_ && getU32(p+4) != boot_id_))
        return;
    char raw[17]{};
    for (unsigned i=0; i<p[22]; ++i)
        std::snprintf(raw+2*i, 3, "%02X", unsigned(p[28+i]));
    const uint32_t esr = getU32(p+16);
    std::snprintf(st_.wheel_fault, sizeof st_.wheel_fault,
                  "boot=%u;at_us=%u;stage=%u;cause=%u;addr=%u;fn=%02X;pass=%u;elapsed_us=%u;"
                  "rpm_valid=%u;rpm=%d;esr=%08X;tec=%u;rec=%u;lec=%u;limit=%u;rx_id=%X;rx=%s",
                  getU32(p+4), getU32(p+8), unsigned(p[1]), unsigned(p[2]), unsigned(p[3]),
                  unsigned(p[20]), unsigned(p[21]), getU32(p+12), unsigned(p[2]==5),
                  int(getI16(p+24)), esr, (esr>>16)&255u, esr>>24, (esr>>4)&7u,
                  unsigned(getU16(p+26)), getU32(p+36), p[22] ? raw : "none");
    if (evlog_) evlog_->event(evlogNowUs(), "pi:link", "WHEEL_FAULT", st_.wheel_fault);
}

void SerialNodeV2::handleTextByte(uint8_t b) {
    // Issue #94：407 的诊断文本（首错 wfault、每秒 imutrace）和二进制帧走同一条
    // USB CDC。帧之外的字节按行凑齐，写进 evlog 再转一份 stderr 方便现场看。
    // 这里只记录：不计 crc_errors、不影响 80/100 ms 反馈超时、不参与控制。
    if (b == '\r') return;
    if (b == '\n') {
        if (text_len_ >= 4) {
            text_[text_len_] = '\0';
            if (evlog_) evlog_->event(evlogNowUs(), "pi:f407", "F407_TEXT", text_);
            std::fprintf(stderr, "[f407] %s\n", text_);
            std::fflush(stderr);
        }
        text_len_ = 0;
        return;
    }
    if (b < 0x20 || b > 0x7e) {   // 二进制噪声：丢掉半行，重新等行首
        text_len_ = 0;
        return;
    }
    if (text_len_ + 1 < sizeof text_) text_[text_len_++] = char(b);
}

void SerialNodeV2::handleStatusFrame() {
    StatusMsg s{};
    unpackStatus(parser_.lastPayload, s);
    if (pair_before_hello_) chassis_samples.status(s);
    state_ = s.state;
    axes_enabled_ = axes_ && s.state == STATE_ARMED && s.token && s.token == token_ &&
                    !s.faults && (s.capabilities & CAP_AXES);
    ++st_.rx_status;
    mb_status_.publish(s);

    if (evlog_) {
        evlog_->feedback(evlogNowUs(), "pi:link", s.last_seq, s.state, s.faults,
                         s.age_us / 1000, s.wheel);
    }

    if (hs_ == Hs::STOPPING) {
        token_ = s.token;
        return;
    }
    const bool chassis_peer = (s.capabilities & CAP_MOTION) && !(s.capabilities & CAP_AXES);
    if (chassis_) {
        if (!boot_id_ && (s.state != STATE_DISARMED || s.token) &&
            !(clear_fault_ && s.state == STATE_FAULT && !s.token)) {
            ending_ = true;
            return;
        }
        if (!boot_id_) boot_id_ = s.boot_id;
        // 显式解锁存（#92 的 Pi 侧）。只在武装之前尝试；协议要求 407 当前 FAULT 且
        // live_faults=0，这个门槛在 407 内部，Pi 每 100 ms 发起一次，最多 5 次。
        if (clear_fault_ && !clear_done_ && hs_ == Hs::HELLO && !token_) {
            if (s.faults || s.state == STATE_FAULT) {
                const auto now = clock_::now();
                if (clear_tries_ >= 5) {
                    if (evlog_) evlog_->event(evlogNowUs(), "pi:link", "SESSION_CLEAR", "ok=0");
                    ending_ = true;
                } else if (now - last_clear_ > std::chrono::milliseconds(100)) {
                    last_clear_ = now;
                    sendControl(CTRL_CLEAR, 0);
                    ++clear_tries_;
                }
                return;   // 等 407 处理完再看状态
            }
            clear_done_ = true;
            if (clear_tries_ && evlog_)
                evlog_->event(evlogNowUs(), "pi:link", "SESSION_CLEAR", "ok=1");
        }
        if (!chassis_peer || !(s.capabilities & CAP_IMU) || !boot_id_ || s.boot_id != boot_id_ ||
            s.version != PROTO_V2_VERSION || s.reserved || s.faults ||
            (token_ && s.token != token_) ||
            (hs_ == Hs::ARMED && s.state != STATE_ARMED) ||
            (s.state == STATE_ARMED && (!token_ || !arm_logged_))) {
            ending_ = true;
            return;
        }
    } else if (chassis_peer) {
        // 旧零速工具不会自动武装可输出的实车底盘。
        hs_ = Hs::FAULT;
        return;
    }
    if (hs_ == Hs::FAULT) return;
    switch (s.state) {
    case STATE_READY:
        if (s.token != 0 && hs_ == Hs::HELLO) {
            token_ = s.token;
            hs_ = Hs::READY;
            arm_logged_ = false;
            if (evlog_) {
                char q[48];
                std::snprintf(q, sizeof q, "token=%u", s.token);
                evlog_->event(evlogNowUs(), "pi:link", "SESSION_READY", q);
            }
        }
        break;
    case STATE_ARMED:
        if (hs_ != Hs::ARMED) {
            hs_ = Hs::ARMED;
            if (evlog_) {
                char q[48];
                std::snprintf(q, sizeof q, "token=%u", s.token);
                evlog_->event(evlogNowUs(), "pi:link", "SESSION_ARMED", q);
            }
        }
        break;
    case STATE_FAULT:
        if (hs_ != Hs::FAULT && evlog_) {
            char q[48];
            std::snprintf(q, sizeof q, "faults=%u", unsigned(s.faults));
            evlog_->event(evlogNowUs(), "pi:link", "SESSION_FAULT", q);
        }
        hs_ = Hs::FAULT;
        break;
    case STATE_DISARMED:
    default:
        if (hs_ == Hs::ARMED) {   // 会话丢失重握手
            hs_ = Hs::HELLO;
            token_ = 0;
            hello_logged_ = false;
            if (evlog_)
                evlog_->event(evlogNowUs(), "pi:link", "SESSION_DISARM", "reason=peer");
        }
        break;
    }
}

void SerialNodeV2::handleImuFrame() {
    ImuMsg m{};
    unpackImu(parser_.lastPayload, m);
    m.seq = parser_.lastSeq;                 // SEQ 在帧头，不在载荷
    ++st_.rx_imu;
    if (chassis_ || pair_before_hello_) chassis_samples.imu(m);
    mb_imu_.publish(m);
}

void SerialNodeV2::step() {
    if (fd_ < 0) {
        if (chassis_ && st_.reconnects) {
            // 原连接断开后，必须由操作者重新启动，不能重发缓存目标。
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            return;
        }
        if (!tryOpen()) {
            auto until = clock_::now() + std::chrono::milliseconds(300);
            while (running_ && clock_::now() < until)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            return;
        }
        axes_enabled_ = false;
        hs_     = Hs::HELLO;
        state_  = STATE_DISARMED;
        token_  = 0;
        hello_logged_ = false;
        arm_logged_   = false;
        rx_stale_logged_ = false;
        next_ctrl_ = clock_::now();
        next_tx_   = clock_::now() + TX_PERIOD;
    }

    const auto now = clock_::now();

    // 上行断流（只记一次，恢复后重新武装）
    const double age = lastRxAgeSec();
    if (!rx_stale_logged_ && age > 0.5) {
        rx_stale_logged_ = true;
        if (evlog_) {
            char q[48];
            std::snprintf(q, sizeof q, "age_ms=%.0f", age * 1e3);
            evlog_->event(evlogNowUs(), "pi:link", "SYS_RX_STALE", q);
        }
    } else if (rx_stale_logged_ && age < 0.2) {
        rx_stale_logged_ = false;
    }

    // ---- 会话控制 / 下行节拍 ----
    if (ending_ && hs_ != Hs::STOPPING) {
        hs_ = Hs::STOPPING;
        if (!chassis_ || token_) sendControl(CTRL_DISARM, 0);
    }
    switch (hs_) {
    case Hs::STOPPING:
        break;
    case Hs::HELLO:
        if (chassis_ && (!boot_id_ || !chassis_ready_)) break;
        if (pair_before_hello_ && !chassis_ready_) break;
        if (now >= next_ctrl_) {
            next_ctrl_ = now + CTRL_PERIOD;
            sendControl(CTRL_HELLO, 0);
            if (!hello_logged_) {
                hello_logged_ = true;
                if (evlog_) evlog_->event(evlogNowUs(), "pi:link", "SESSION_HELLO", "");
            }
        }
        break;
    case Hs::READY:
        if (now >= next_ctrl_) {
            next_ctrl_ = now + CTRL_PERIOD;
            sendZeroConfirm();
            sendControl(CTRL_ARM, token_);
            if (!arm_logged_) {
                arm_logged_ = true;
                if (evlog_) {
                    char q[48];
                    std::snprintf(q, sizeof q, "token=%u", token_);
                    evlog_->event(evlogNowUs(), "pi:link", "SESSION_ARM", q);
                }
            }
        }
        break;
    case Hs::ARM:
        if (now >= next_ctrl_) { next_ctrl_ = now + CTRL_PERIOD; sendControl(CTRL_ARM, token_); }
        break;
    case Hs::ARMED:
        if (now >= next_tx_) {
            next_tx_ += TX_PERIOD;
            if (next_tx_ < now) next_tx_ = now + TX_PERIOD;
            sendSessionCmdTick();
            AxesTarget goal{};
            if (fd_ >= 0 && axes_enabled_ && !axes_->failed &&
                axes_->goals.consume(goal, axes_seq_, std::chrono::milliseconds(0))) {
                // 目标绑定发布当时的会话，重连后不能改用新 token 重发。
                if (goal.token != token_) {
                    axes_->failed = true;
                } else {
                    uint8_t payload[AXES_TARGET_LEN], frame[FRAME_MAX];
                    packAxesTarget(goal, payload);
                    const size_t len = buildFrame(TYPE_AXES_TARGET, uint16_t(st_.tx_axes),
                                                  payload, sizeof payload, frame);
                    if (writeAll(frame, len)) ++st_.tx_axes;
                }
            }
            // 仅接入显示邮箱时发送。串口线程独占 fd，轮速优先。
            DisplayMsg msg{};
            if (fd_ >= 0 && mb_display_ &&
                mb_display_->consume(msg, display_seq_, std::chrono::milliseconds(0))) {
                uint8_t payload[DISPLAY_PAYLOAD_LEN], frame[DISPLAY_PAYLOAD_LEN + 8];
                packDisplay(msg, payload);
                const size_t len = buildFrame(TYPE_DISPLAY, uint16_t(st_.tx_display),
                                              payload, sizeof payload, frame);
                if (writeAll(frame, len)) {
                    ++st_.tx_display;
                    display_written_.store(display_seq_);
                }
            }
        }
        break;
    case Hs::FAULT:
        // 故障：会话已失效、执行器断电，禁止自动恢复。
        // Pi 不发指令也不重握手，仅持续收 STATUS 观察（状态由 mb_status_ 上抛）。
        break;
    }

    // ---- RX：poll 事件驱动 ----
    pollfd p{fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, RX_TIMEOUT_MS);
    if (r <= 0) return;   // 超时/被信号打断：回 step 重进

    uint8_t buf[512];
    const ssize_t n = ::read(fd_, buf, sizeof buf);
    if (n > 0) {
        last_rx_ = clock_::now();
        for (ssize_t i = 0; i < n; ++i) {
            if (parser_.feed(&buf[i], 1) > 0) {
                text_len_ = 0;   // 帧完成：先前累积的可打印字节属于该帧，不能当文本
                if (parser_.lastType == TYPE_STATUS && parser_.lastLen == STATUS_PAYLOAD_LEN)
                    handleStatusFrame();
                else if (parser_.lastType == TYPE_WHEEL_FAULT && chassis_)
                    handleWheelFault();
                else if (parser_.lastType == TYPE_IMU && parser_.lastLen == IMU_PAYLOAD_LEN)
                    handleImuFrame();
                else if (parser_.lastType == TYPE_AXES_STATE && axes_enabled_) {
                    AxesState m{};
                    if (!unpackAxesState(parser_.lastPayload, parser_.lastLen, m) ||
                        m.token != token_ || !m.healthy(axes_->linear_only)) {
                        // 即使下一帧覆盖邮箱，也不能丢失故障。
                        axes_->failed = true;
                    } else {
                        ++st_.rx_axes;
                        axes_->feedback.publish(m);
                    }
                }
                else if (parser_.lastType == TYPE_ENCODER) {
                    EncoderMsg m{};
                    if (unpackEncoder(parser_.lastPayload, parser_.lastLen, m)) {
                        m.seq = parser_.lastSeq;
                        ++st_.rx_encoder;
                        if (chassis_ || pair_before_hello_) chassis_samples.encoder(m);
                        if (mb_encoder_) mb_encoder_->publish(m);
                    } else {
                        ++st_.bad_encoder;
                    }
                }
            } else if (parser_.inFrame()) {
                text_len_ = 0;   // 帧内：payload 里的 0x0A 不能当换行
            } else {
                handleTextByte(buf[i]);   // 帧外字节：只按文本记录（Issue #94）
            }
        }
        st_.crc_errors = parser_.crcErrors();
    } else if (n == 0) {
        closeFd();                              // 对端关闭
    } else if (errno != EINTR && errno != EAGAIN) {
        closeFd();
    }
}

} // namespace motion
