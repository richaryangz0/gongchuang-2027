#pragma once
// cmd_server.h —— 实机运动解算进程的指令服务（header-only，motion_main 与
// 回环测试 test_motion_cmd 共用；逻辑说明见 src/motion_main.cpp 文件头）
//
// 无执行器输出纪律：只解析指令行 + 编码 v2 帧（零速占位）+ 回发状态行占位，
// 不连串口、不发送任何帧。真串口链路待会话/安全验收后接 serial_node_v2（Issue #35）。
#include <motion/messages.h>
#include <motion/protocol.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace motion {

// 解析计数与最近一次状态（测试断言用）
struct CmdStats {
    std::atomic<int> nav{0};
    std::atomic<int> align{0};
    std::atomic<int> pick{0};
    std::atomic<int> place{0};
    std::atomic<int> showStats{0};
    std::atomic<int> badLines{0};
    std::atomic<int> encodedFrames{0};

    // 最近一次 nav 目标（世界系 m/rad）
    std::atomic<double> navX{0.0};
    std::atomic<double> navY{0.0};
    std::atomic<double> navTheta{0.0};
};

// 把决策层 nav 目标编码成 SESSION_CMD v2 帧（零速占位）。
// 真正的"目标位姿→四轮速度"解算待位姿反馈接入后实现（Issue #35）；
// 现在只打通"指令行→v2 帧编码"路径，token=0、mode=0（撤销/停止语义）、零速零舵机。
inline size_t encodeStopFrame(uint16_t seq, uint8_t* out) {
    SessionCmd c{};
    c.token = 0;          // 占位：真会话 token 待 CONTROL 握手接入
    c.mode = 0;           // 撤销/停止（无执行器输出纪律下的唯一合法目标）
    c.flags = 0;
    for (int i = 0; i < 4; ++i) c.wheel[i] = 0;
    for (int i = 0; i < 3; ++i) c.servo[i] = 0;
    uint8_t payload[SESSION_CMD_PAYLOAD_LEN];
    packSessionCmd(c, payload);
    return buildFrame(TYPE_SESSION_CMD, seq, payload, SESSION_CMD_PAYLOAD_LEN, out);
}

class MotionMain {
public:
    explicit MotionMain(int port) {
        listen_ = socket(AF_INET, SOCK_STREAM, 0);
        int one = 1;
        setsockopt(listen_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        addr.sin_port = htons(uint16_t(port));
        if (bind(listen_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0 ||
            listen(listen_, 1) != 0) {
            std::perror("bind/listen");
            std::exit(1);
        }
        socklen_t len = sizeof(addr);
        getsockname(listen_, reinterpret_cast<sockaddr*>(&addr), &len);
        port_ = ntohs(addr.sin_port);
    }

    int port() const { return port_; }
    const CmdStats& stats() const { return stats_; }
    const std::vector<uint8_t>& lastFrame() const { return lastFrame_; }

    void stop() { running_ = false; }

    // 阻塞主循环；seconds<=0 不限时
    void run(double seconds) {
        const double deadline = seconds <= 0 ? 0.0 : nowSec() + seconds;
        while (running_) {
            if (deadline > 0 && nowSec() >= deadline) break;
            if (conn_ < 0) {
                acceptOnce();
                continue;
            }
            pollConn();
        }
        if (conn_ >= 0) close(conn_);
        close(listen_);
    }

private:
    static double nowSec() {
        using namespace std::chrono;
        return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
    }

    void acceptOnce() {
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(listen_, &rs);
        timeval tv{0, 100 * 1000};   // 100ms
        if (select(listen_ + 1, &rs, nullptr, nullptr, &tv) <= 0) return;
        sockaddr_in peer{};
        socklen_t plen = sizeof(peer);
        conn_ = accept(listen_, reinterpret_cast<sockaddr*>(&peer), &plen);
        if (conn_ < 0) return;
        int one = 1;
        setsockopt(conn_, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        std::printf("[motion] 决策层已连接\n");
        sendLine("f407 DISARMED");   // 占位：待接真 407 STATUS 解析
    }

    void pollConn() {
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(conn_, &rs);
        timeval tv{0, 100 * 1000};
        if (select(conn_ + 1, &rs, nullptr, nullptr, &tv) <= 0) return;
        uint8_t buf[512];
        ssize_t n = recv(conn_, buf, sizeof(buf), 0);
        if (n <= 0) {
            std::printf("[motion] 决策层断开，等待重连\n");
            close(conn_);
            conn_ = -1;
            return;
        }
        buf_.append(reinterpret_cast<char*>(buf), size_t(n));
        size_t pos;
        while ((pos = buf_.find('\n')) != std::string::npos) {
            std::string line = buf_.substr(0, pos);
            buf_.erase(0, pos + 1);
            handleLine(line);
        }
    }

    // ---------- 指令行解析（唯一格式定义：pi4/decision/commands.py fmt_cmd）----------
    void handleLine(const std::string& line) {
        double t = 0, a = 0, b = 0, c = 0;
        // nav <t> <x> <y> <theta>
        if (std::sscanf(line.c_str(), "nav %lf %lf %lf %lf", &t, &a, &b, &c) == 4) {
            stats_.nav.fetch_add(1);
            stats_.navX.store(a);
            stats_.navY.store(b);
            stats_.navTheta.store(c);
            std::printf("[motion] nav: 目标(%.3f, %.3f, %.3f)\n", a, b, c);
            // 编码 SESSION_CMD 零速帧——只入缓冲不发送（无执行器输出纪律）
            uint8_t frame[FRAME_MAX];
            size_t n = encodeStopFrame(uint16_t(stats_.encodedFrames.load() + 1), frame);
            if (n > 0) {
                lastFrame_.assign(frame, frame + n);
                stats_.encodedFrames.fetch_add(1);
                std::printf("[motion] 已编码 v2 帧 %zu B（占位零速，不发送）\n", n);
            }
            sendLine("arrived 0");   // 占位：位姿反馈未接，恒未到达
            return;
        }
        // align <t> <du> <dv>
        if (std::sscanf(line.c_str(), "align %lf %lf %lf", &t, &a, &b) == 3) {
            stats_.align.fetch_add(1);
            std::printf("[motion] align: du=%.2f dv=%.2f（伺服外环待实现）\n", a, b);
            return;
        }
        // pick <t> <target>
        char target[64] = {};
        if (std::sscanf(line.c_str(), "pick %lf %63s", &t, target) == 2) {
            stats_.pick.fetch_add(1);
            std::printf("[motion] pick: target=%s（抓取动作序列待实现）\n", target);
            return;
        }
        // place <t> <station> <ring>
        char station[16] = {};
        if (std::sscanf(line.c_str(), "place %lf %15s %lf", &t, station, &a) == 3) {
            stats_.place.fetch_add(1);
            std::printf("[motion] place: station=%s ring=%.0f（放置动作待实现）\n",
                        station, a);
            return;
        }
        // show_stats <t> <task_code> <picked> <placed>
        char code[64] = {};
        int picked = 0, placed = 0;
        if (std::sscanf(line.c_str(), "show_stats %lf %63s %d %d",
                        &t, code, &picked, &placed) == 4) {
            stats_.showStats.fetch_add(1);
            std::printf("[motion] show_stats: %s 抓%d 放%d\n", code, picked, placed);
            // 编码 DISPLAY 帧——只入缓冲不发送（与 nav 零速帧同纪律，真串口待接）
            DisplayMsg d{};
            std::memset(d.task_code, 0, sizeof(d.task_code));
            std::strncpy(d.task_code, code, sizeof(d.task_code) - 1);
            d.picked = uint16_t(picked);
            d.placed = uint16_t(placed);
            uint8_t payload[DISPLAY_PAYLOAD_LEN];
            packDisplay(d, payload);
            uint8_t frame[FRAME_MAX];
            size_t n = buildFrame(TYPE_DISPLAY, uint16_t(stats_.encodedFrames.load() + 1),
                                 payload, DISPLAY_PAYLOAD_LEN, frame);
            if (n > 0) {
                lastFrame_.assign(frame, frame + n);
                stats_.encodedFrames.fetch_add(1);
                std::printf("[motion] 已编码 DISPLAY 帧 %zu B（不发送）\n", n);
            }
            return;
        }
        stats_.badLines.fetch_add(1);
        std::printf("[motion] 未知/坏指令行，忽略: %s\n", line.c_str());
    }

    void sendLine(const std::string& line) {
        if (conn_ < 0) return;
        std::string out = line + "\n";
        ssize_t n = send(conn_, out.data(), out.size(), 0);
        (void)n;
    }

    int listen_ = -1;
    int conn_ = -1;
    int port_ = 0;
    std::string buf_;
    std::vector<uint8_t> lastFrame_;
    CmdStats stats_;
    std::atomic<bool> running_{true};
};

} // namespace motion
