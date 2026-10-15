#include <vision/serial_node.h>
#include <vision/config.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace vision {

using clock_ = std::chrono::steady_clock;
static constexpr auto TX_PERIOD = std::chrono::milliseconds(1000 / CMD_HZ);       // 10ms
static constexpr auto STALE_LIMIT = std::chrono::milliseconds(WATCHDOG_MS * 3 / 4); // 150ms

SerialNode::SerialNode(Mailbox<CmdMsg>& cmd_in, Mailbox<SensorMsg>& sensor_out,
                       std::string device)
    : mb_cmd_(cmd_in), mb_sensor_(sensor_out), dev_(std::move(device)) {
    last_cmd_time_ = clock_::now();
    next_tx_ = clock_::now() + TX_PERIOD;
    last_rx_ = last_cmd_time_;
}

SerialNode::~SerialNode() {
    stop();          // 先停线程（NodeBase::stop 幂等），再关 fd
    closeFd();
}

void SerialNode::closeFd() {
    if (fd_ >= 0) { ::close(fd_); fd_ = -1; }
}

double SerialNode::lastRxAgeSec() const {
    return std::chrono::duration<double>(clock_::now() - last_rx_).count();
}

bool SerialNode::tryOpen() {
    fd_ = ::open(dev_.c_str(), O_RDWR | O_NOCTTY);
    if (fd_ < 0) return false;

    termios tio{};
    if (::tcgetattr(fd_, &tio) != 0) { closeFd(); return false; }
    ::cfmakeraw(&tio);                       // raw：不缓冲/不回显/不转控制字符（二进制帧必须）
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cc[VMIN] = 0;                      // 配合 poll：读永不阻塞
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, B921600);            // pty 上只被记录；真机上是真波特率
    ::cfsetospeed(&tio, B921600);
    if (::tcsetattr(fd_, TCSANOW, &tio) != 0) { closeFd(); return false; }
    ::tcflush(fd_, TCIOFLUSH);               // 丢弃打开前的残留字节
    ++st_.reconnects;
    return true;
}

void SerialNode::handleSensorFrame() {
    SensorMsg s{};
    unpackSensor(parser_.lastPayload, s);
    s.seq = parser_.lastSeq;          // SEQ 在帧头，不在载荷里（载荷 ts 是采样时间戳）
    ++st_.rx_frames;

    const uint16_t d = uint16_t(s.seq - last_sensor_seq_);   // u16 回绕安全
    if (have_seq_) {
        if (d > 1)      st_.seq_drops += d - 1;
        else if (d == 0) ++st_.seq_dup;
    }
    last_sensor_seq_ = s.seq;
    have_seq_ = true;

    mb_sensor_.publish(s);
}

void SerialNode::sendCmdTick() {
    // 取上游最新指令（非阻塞）
    CmdMsg c{};
    if (mb_cmd_.consume(c, cmd_seq_, std::chrono::milliseconds(0))) {
        last_cmd_ = c;
        last_cmd_time_ = clock_::now();
    }
    if (!tx_on_) return;   // T2：彻底哑火

    CmdMsg out = last_cmd_;
    if (clock_::now() - last_cmd_time_ > STALE_LIMIT) {
        out = CmdMsg{};     // 上游断供：改发急停，别替死人喂对端看门狗
        out.mode = 0;
        ++st_.tx_stale;
    }

    uint8_t payload[CMD_PAYLOAD_LEN];
    packCmd(out, payload);
    uint8_t frame[FRAME_MAX];
    const size_t len = buildFrame(TYPE_CMD, uint16_t(st_.tx_frames & 0xFFFF), payload, sizeof(payload), frame);

    size_t off = 0;
    while (off < len) {                       // 处理部分写
        const ssize_t w = ::write(fd_, frame + off, len - off);
        if (w > 0) { off += size_t(w); continue; }
        if (w < 0 && (errno == EINTR || errno == EAGAIN)) continue;
        closeFd();                            // 写失败 → 下轮重连
        return;
    }
    ++st_.tx_frames;
}

void SerialNode::step() {
    if (fd_ < 0) {
        if (!tryOpen()) {
            // 带超时的等待，保证 stop() 能退出（纪律：阻塞必带超时）
            auto until = clock_::now() + std::chrono::milliseconds(300);
            while (running_ && clock_::now() < until)
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            return;
        }
        next_tx_ = clock_::now() + TX_PERIOD;
    }

    // ---- TX 节拍 100Hz ----
    const auto now = clock_::now();
    if (now >= next_tx_) {
        next_tx_ += TX_PERIOD;
        if (next_tx_ < now) next_tx_ = now + TX_PERIOD;   // 落后太多就重置，不连环补发
        sendCmdTick();
    }

    // ---- RX：poll 剩余时间，事件驱动 ----
    auto till_tx = std::chrono::duration_cast<std::chrono::milliseconds>(next_tx_ - clock_::now());
    int timeout_ms = int(till_tx.count());
    if (timeout_ms < 0) timeout_ms = 0;
    if (timeout_ms > 10) timeout_ms = 10;

    pollfd p{fd_, POLLIN, 0};
    const int r = ::poll(&p, 1, timeout_ms);
    if (r <= 0) return;   // 超时/被信号打断：回 step 重进

    uint8_t buf[512];
    const ssize_t n = ::read(fd_, buf, sizeof buf);
    if (n > 0) {
        last_rx_ = clock_::now();
        // 逐字节喂：保证一读多帧时每帧都能被处理（帧率 8KB/s，开销可忽略）
        for (ssize_t i = 0; i < n; ++i)
            if (parser_.feed(&buf[i], 1) > 0) {
                if (parser_.lastType == TYPE_SENSOR && parser_.lastLen == SENSOR_PAYLOAD_LEN)
                    handleSensorFrame();
            }
        st_.crc_errors = parser_.crcErrors();
    } else if (n == 0) {
        // pty/串口：poll 报可读但读出 0 → 对端关闭，重连
        closeFd();
    } else if (errno != EINTR && errno != EAGAIN) {
        closeFd();
    }
}

} // namespace vision
