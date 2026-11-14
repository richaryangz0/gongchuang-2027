#include <vision/telemetry.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

namespace vision {

namespace {

// 追加 "[x,y],..." 点序列（行内小体量：骨架 8 点、底图少量点，string 足够）
void appendPointList(std::string& s, const float* xy, size_t n) {
    char item[64];
    for (size_t i = 0; i < n; ++i) {
        std::snprintf(item, sizeof item, "%s[%.4f,%.4f]", i ? "," : "", xy[2 * i], xy[2 * i + 1]);
        s += item;
    }
}

} // namespace

bool Telemetry::open(const std::string& path) {
    close();
    f_ = std::fopen(path.c_str(), "w");
    any_sink_ = f_ != nullptr;
    return f_ != nullptr;
}

bool Telemetry::listenTcp(uint16_t port) {
    if (srv_fd_ >= 0) return true;
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    int one = 1;
    ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);   // sim 阶段 localhost 连；真机时 PC 连 Pi 的 IP
    addr.sin_port = htons(port);
    if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof addr) < 0 ||
        ::listen(fd, 1) < 0) {
        ::close(fd);
        return false;
    }
    srv_fd_ = fd;
    acc_run_ = true;
    acc_thr_ = std::thread([this] { acceptLoop(); });
    any_sink_ = true;
    return true;
}

void Telemetry::acceptLoop() {
    while (acc_run_) {
        sockaddr_in cli{};
        socklen_t len = sizeof cli;
        const int c = ::accept(srv_fd_, reinterpret_cast<sockaddr*>(&cli), &len);
        if (c < 0) {
            if (!acc_run_) break;               // close() shutdown 唤醒后退出
            continue;                            // 瞬时错误（如 ECONNABORTED）继续等
        }
        {   // 只保留最新客户端：PC 重连说明旧链路已死
            std::lock_guard<std::mutex> lk(tx_mu_);
            if (cli_fd_ >= 0) ::close(cli_fd_);
            cli_fd_ = c;
            // 新客户端补发当前状态（TCP 无重放，viewer 随时接入都要能直接画）：
            // 顺序固定 map → path → target，先底图后动态
            if (!replay_map_.empty())    sendLocked(replay_map_.c_str());
            if (!replay_path_.empty())   sendLocked(replay_path_.c_str());
            if (!replay_target_.empty()) sendLocked(replay_target_.c_str());
        }
    }
}

void Telemetry::close() {
    if (acc_run_) {
        acc_run_ = false;
        if (srv_fd_ >= 0) ::shutdown(srv_fd_, SHUT_RDWR);   // 让 accept 返回 -1
        if (acc_thr_.joinable()) acc_thr_.join();
    }
    if (cli_fd_ >= 0) { ::close(cli_fd_); cli_fd_ = -1; }
    if (srv_fd_ >= 0) { ::close(srv_fd_); srv_fd_ = -1; }
    if (f_) { std::fclose(f_); f_ = nullptr; }
    any_sink_ = false;
}

int Telemetry::clients() const { return cli_fd_ >= 0 ? 1 : 0; }

void Telemetry::sendLocked(const char* s) {
    if (cli_fd_ < 0) return;
    const char* p = s;
    size_t left = std::strlen(s);
    while (left > 0) {
        const ssize_t k = ::send(cli_fd_, p, left, MSG_NOSIGNAL);   // 对端断开不杀进程
        if (k <= 0) {
            ::close(cli_fd_);                       // 断链：丢弃并等重连，不影响车端
            cli_fd_ = -1;
            break;
        }
        p += k;
        left -= static_cast<size_t>(k);
    }
}

void Telemetry::raw(const std::string& s, std::string* memo) {
    if (!any_sink_) return;
    std::lock_guard<std::mutex> lk(tx_mu_);
    if (memo) *memo = s;                            // 记住最新状态行（新客户端补发用）
    if (f_) std::fputs(s.c_str(), f_);
    sendLocked(s.c_str());
    ++lines_;
}

void Telemetry::mapPoints(const float* xy, size_t n) {
    if (!any_sink_) return;
    std::string s = "{\"type\":\"map\",\"points\":[";
    appendPointList(s, xy, n);
    s += "]}\n";
    raw(s, &replay_map_);
}

void Telemetry::path(double t, const float* xy, size_t n) {
    if (!any_sink_) return;
    char head[48];
    std::snprintf(head, sizeof head, "{\"type\":\"path\",\"t\":%.4f,\"pts\":[", t);
    std::string s = head;
    appendPointList(s, xy, n);
    s += "]}\n";
    raw(s, &replay_path_);
}

void Telemetry::target(double t, float x, float y, float th) {
    if (!any_sink_) return;
    char buf[160];
    std::snprintf(buf, sizeof buf,
                  "{\"type\":\"target\",\"t\":%.4f,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f}\n",
                  t, x, y, th);
    raw(buf, &replay_target_);
}

void Telemetry::pose(double t, double ts_sim, float x, float y, float th,
                     float vx, float vy, float w) {
    if (!any_sink_) return;
    char buf[224];
    std::snprintf(buf, sizeof buf,
        "{\"type\":\"pose\",\"t\":%.4f,\"ts\":%.4f,\"x\":%.4f,\"y\":%.4f,"
        "\"th\":%.4f,\"vx\":%.4f,\"vy\":%.4f,\"w\":%.4f}\n",
        t, ts_sim, x, y, th, vx, vy, w);
    raw(buf);
}

void Telemetry::truth(double t, float x, float y, float th) {
    if (!any_sink_) return;
    char buf[128];
    std::snprintf(buf, sizeof buf,
        "{\"type\":\"truth\",\"t\":%.4f,\"x\":%.4f,\"y\":%.4f,\"th\":%.4f}\n", t, x, y, th);
    raw(buf);
}

void Telemetry::cmd(double t, uint8_t mode, const int16_t wheel[4]) {
    if (!any_sink_) return;
    char buf[128];
    std::snprintf(buf, sizeof buf, "{\"type\":\"cmd\",\"t\":%.4f,\"mode\":%u,\"w\":[%d,%d,%d,%d]}\n",
                  t, unsigned(mode), wheel[0], wheel[1], wheel[2], wheel[3]);
    raw(buf);
}

void Telemetry::sensor(double t, const int16_t wheel_meas[4]) {
    if (!any_sink_) return;
    char buf[128];
    std::snprintf(buf, sizeof buf, "{\"type\":\"sensor\",\"t\":%.4f,\"wm\":[%d,%d,%d,%d]}\n",
                  t, wheel_meas[0], wheel_meas[1], wheel_meas[2], wheel_meas[3]);
    raw(buf);
}

void Telemetry::event(double t, const std::string& name) {
    if (!any_sink_) return;
    // 行格式约定 name 为固定 ASCII 标识（"tx_off" 等），无转义需求
    char buf[128];
    std::snprintf(buf, sizeof buf, "{\"type\":\"event\",\"t\":%.4f,\"name\":\"%s\"}\n",
                  t, name.c_str());
    raw(buf);
}

void Telemetry::eventAt(double t, const std::string& name, float x, float y) {
    if (!any_sink_) return;
    // name 为固定 ASCII 标识，无转义需求
    char buf[192];
    std::snprintf(buf, sizeof buf,
        "{\"type\":\"event\",\"t\":%.4f,\"name\":\"%s\",\"x\":%.4f,\"y\":%.4f}\n",
        t, name.c_str(), x, y);
    raw(buf);
}

} // namespace vision
