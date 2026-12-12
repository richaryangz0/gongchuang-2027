// test_motion_cmd.cpp —— motion_main 实机入口回环测试（纯 localhost，无硬件）
//
// 覆盖（Issue #42 判据第 4 条）：
//   1. 指令行解析：决策层 fmt_cmd 五种格式 + 坏行拒绝
//   2. v2 编码路径：nav 触发 SESSION_CMD 零速帧编码（不发送），帧结构逐字节校验
//   3. 状态行回发：连接后 f407 DISARMED、nav 后 arrived 0
#include <motion/cmd_server.h>
#include <motion/protocol.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const char* name, const std::string& detail = "") {
    std::printf("[%s] %s %s\n", ok ? "PASS" : "FAIL", name, detail.c_str());
    if (ok) ++g_pass; else ++g_fail;
}

double nowSec() {
    using namespace std::chrono;
    return duration_cast<duration<double>>(steady_clock::now().time_since_epoch()).count();
}

// 带超时地从 socket 读一行
bool readLine(int fd, std::string& out, double timeoutSec) {
    static thread_local std::string buf;
    double deadline = nowSec() + timeoutSec;
    while (true) {
        size_t pos = buf.find('\n');
        if (pos != std::string::npos) {
            out = buf.substr(0, pos);
            buf.erase(0, pos + 1);
            return true;
        }
        if (nowSec() > deadline) return false;
        fd_set rs;
        FD_ZERO(&rs);
        FD_SET(fd, &rs);
        timeval tv{0, 50 * 1000};
        if (select(fd + 1, &rs, nullptr, nullptr, &tv) <= 0) continue;
        char tmp[256];
        ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n <= 0) return false;
        buf.append(tmp, size_t(n));
    }
}

} // namespace

int main() {
    motion::MotionMain app(0);   // 端口 0 = 系统分配
    std::thread server([&] { app.run(20.0); });

    // 等服务起来
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(uint16_t(app.port()));
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    int rc = connect(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    check(rc == 0, "连接 motion_main");

    // 1. 连接后收到占位状态行
    std::string line;
    bool gotF407 = readLine(fd, line, 2.0) && line == "f407 DISARMED";
    check(gotF407, "状态行 f407 DISARMED", line);

    // 2. 发五种指令 + 一条坏行
    auto send = [&](const std::string& s) {
        std::string out = s + "\n";
        ::send(fd, out.data(), out.size(), 0);
    };
    send("nav 1.0 1.5 2.5 0.7");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 3. nav 后收到 arrived 0
    bool gotArrived = false;
    double deadline = nowSec() + 2.0;
    while (nowSec() < deadline) {
        if (readLine(fd, line, 0.5) && line == "arrived 0") { gotArrived = true; break; }
    }
    check(gotArrived, "nav 后状态行 arrived 0");

    // 4. nav 触发 SESSION_CMD 零速帧（不发送）：逐字节校验
    {
        const auto& f = app.lastFrame();
        check(app.stats().encodedFrames.load() == 1, "nav 编码 1 帧");
        check(f.size() == 2 + 1 + 1 + 2 + motion::SESSION_CMD_PAYLOAD_LEN + 2,
              "帧总长 28B", std::to_string(f.size()));
        check(f[0] == motion::FRAME_HEAD0 && f[1] == motion::FRAME_HEAD1, "帧头 AA 55");
        check(f[2] == motion::TYPE_SESSION_CMD, "TYPE=0x12");
        check(f[3] == motion::SESSION_CMD_PAYLOAD_LEN, "LEN=20");
        uint16_t crc = motion::crc16_ccitt(&f[2], 1 + 1 + 2 + motion::SESSION_CMD_PAYLOAD_LEN);
        uint16_t crcIn = uint16_t(f[f.size() - 2] | (f[f.size() - 1] << 8));
        check(crc == crcIn, "CRC16 自洽");
        const uint8_t* p = &f[6];           // 跳过 AA 55 TYPE LEN SEQ
        bool zeros = true;
        for (int i = 0; i < 20; ++i) zeros = zeros && p[i] == 0;
        check(zeros, "SESSION_CMD 零速占位（token=0/mode=0/轮速=0/舵机=0）");
    }

    send("align 2.0 -3.0 4.0");
    send("pick 3.0 4");
    send("place 4.0 rough 2");
    send("show_stats 5.0 452+321+254+312 5 4");
    send("bogus line here");

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    // 5. 解析计数
    check(app.stats().nav.load() == 1, "nav 解析 1 条");
    check(app.stats().align.load() == 1, "align 解析 1 条");
    check(app.stats().pick.load() == 1, "pick 解析 1 条");
    check(app.stats().place.load() == 1, "place 解析 1 条");
    check(app.stats().showStats.load() == 1, "show_stats 解析 1 条");
    check(app.stats().badLines.load() == 1, "坏行拒绝 1 条");
    check(app.stats().navX.load() == 1.5 && app.stats().navY.load() == 2.5 &&
          app.stats().navTheta.load() == 0.7, "nav 目标值正确");

    // 6. show_stats 触发 DISPLAY 帧（不发送）：逐字节校验
    {
        const auto& f = app.lastFrame();
        check(app.stats().encodedFrames.load() == 2, "编码 2 帧");
        check(f.size() == 2 + 1 + 1 + 2 + motion::DISPLAY_PAYLOAD_LEN + 2,
              "DISPLAY 帧总长", std::to_string(f.size()));
        check(f[2] == motion::TYPE_DISPLAY, "TYPE=0x15");
        check(f[3] == motion::DISPLAY_PAYLOAD_LEN, "LEN=20");
        uint16_t crc = motion::crc16_ccitt(&f[2], 1 + 1 + 2 + motion::DISPLAY_PAYLOAD_LEN);
        uint16_t crcIn = uint16_t(f[f.size() - 2] | (f[f.size() - 1] << 8));
        check(crc == crcIn, "DISPLAY CRC16 自洽");
        const uint8_t* p = &f[6];           // 跳过 AA 55 TYPE LEN SEQ
        check(std::string(reinterpret_cast<const char*>(p), 15) == "452+321+254+312",
              "task_code 正确");
        check(motion::getU16(p + 16) == 5, "picked=5");
        check(motion::getU16(p + 18) == 4, "placed=4");
    }

    // 6. 断开后服务端不崩，能等重连
    ::close(fd);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    int fd2 = socket(AF_INET, SOCK_STREAM, 0);
    addr.sin_port = htons(uint16_t(app.port()));
    rc = connect(fd2, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    check(rc == 0, "断线后重连");
    bool gotF407Again = readLine(fd2, line, 2.0) && line == "f407 DISARMED";
    check(gotF407Again, "重连后再收 f407 DISARMED");
    ::close(fd2);

    app.stop();
    server.join();

    std::printf("\n=== motion_cmd: %d 通过 / %d 失败 ===\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
