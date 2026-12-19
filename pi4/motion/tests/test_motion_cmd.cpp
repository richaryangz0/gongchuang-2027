// test_motion_cmd.cpp —— motion_main 实机入口回环测试（纯 localhost，无硬件）
//
// 覆盖（Issue #35 片 1 判据 + DISPLAY 链路 #56 断言）：
//   1. 指令行解析：决策层 fmt_cmd 五种格式 + 坏行拒绝
//   2. DISPLAY 帧：show_stats 编码 task_code/picked/placed（Idle 相位下无竞态校验）
//   3. nav 闭环：三段式控制器在完美底盘模型下收敛，到位边沿回发 arrived 1
//   4. v2 编码路径：nav 触发 SESSION_CMD mode=1 帧编码（不发送），50Hz 持续，逐字节校验
//   5. 状态行回发：连接后 f407 DISARMED、nav 后 arrived 0（重置）→ arrived 1（到位）
//
// 竞态说明：nav 启动后 50Hz tick 持续覆盖 lastFrame，所以 DISPLAY 帧必须在任何
// nav 之前校验（Idle 相位 controlTick 不编码）；nav 之后再校验 lastFrame 时它必为
// 最新一拍 SESSION_CMD。这是 #47（nav 闭环）与 #56（DISPLAY 链路）合并后的联合语义。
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
    motion::MotionMain app(0);   // 端口 0 = 系统分配；sim 位姿模型默认开
    std::thread server([&] { app.run(30.0); });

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

    // 2a. show_stats 先行（nav 未启动，tick 处于 Idle 不编码，DISPLAY 帧无竞态）
    send("show_stats 5.0 452+321+254+312 5 4");
    std::this_thread::sleep_for(std::chrono::milliseconds(150));

    // 2b. DISPLAY 帧（不发送）：逐字节校验（#56 断言）
    {
        const auto& f = app.lastFrame();
        check(app.stats().encodedFrames.load() == 1, "show_stats 编码 1 帧");
        check(f.size() == 2 + 1 + 1 + 2 + motion::DISPLAY_PAYLOAD_LEN + 2,
              "DISPLAY 帧总长", std::to_string(f.size()));
        check(f[0] == motion::FRAME_HEAD0 && f[1] == motion::FRAME_HEAD1, "帧头 AA 55");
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

    // 2c. nav 远目标（全程闭环跑，10s 内到不了）+ 其余指令 + 坏行
    send("nav 1.0 1.5 2.5 0.7");
    send("align 2.0 -3.0 4.0");
    send("pick 3.0 4");
    send("place 4.0 rough 2");
    send("bogus line here");

    // 3. nav 后收到 arrived 0（重置语义）
    bool gotArrived0 = false;
    double deadline = nowSec() + 2.0;
    while (nowSec() < deadline) {
        if (readLine(fd, line, 0.5) && line == "arrived 0") { gotArrived0 = true; break; }
    }
    check(gotArrived0, "nav 后状态行 arrived 0");

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    // 4. 解析计数
    check(app.stats().nav.load() == 1, "nav 解析 1 条");
    check(app.stats().align.load() == 1, "align 解析 1 条");
    check(app.stats().pick.load() == 1, "pick 解析 1 条");
    check(app.stats().place.load() == 1, "place 解析 1 条");
    check(app.stats().showStats.load() == 1, "show_stats 解析 1 条");
    check(app.stats().badLines.load() == 1, "坏行拒绝 1 条");
    check(app.stats().navX.load() == 1.5 && app.stats().navY.load() == 2.5 &&
          app.stats().navTheta.load() == 0.7, "nav 目标值正确");

    // 5. v2 帧编码（不发送）：50Hz 闭环持续编码，帧结构逐字节校验
    //    （encodedFrames 含前面 DISPLAY 的 1 帧，此处只要求闭环已持续编码多帧；
    //      lastFrame 被 tick 持续覆盖，此刻必为最新一拍 SESSION_CMD）
    const int frames = app.stats().encodedFrames.load();
    check(frames >= 6, "闭环 50Hz 持续编码（300ms ≥ 5 帧 + DISPLAY 1 帧）",
          std::to_string(frames));
    const auto& f = app.lastFrame();
    check(f.size() == 2 + 1 + 1 + 2 + motion::SESSION_CMD_PAYLOAD_LEN + 2,
          "帧总长 28B", std::to_string(f.size()));
    check(f[0] == motion::FRAME_HEAD0 && f[1] == motion::FRAME_HEAD1, "帧头 AA 55");
    check(f[2] == motion::TYPE_SESSION_CMD, "TYPE=0x12");
    check(f[3] == motion::SESSION_CMD_PAYLOAD_LEN, "LEN=20");
    // CRC 自洽：CRC 覆盖 TYPE..PAYLOAD，最后两字节小端
    uint16_t crc = motion::crc16_ccitt(&f[2], 1 + 1 + 2 + motion::SESSION_CMD_PAYLOAD_LEN);
    uint16_t crcIn = uint16_t(f[f.size() - 2] | (f[f.size() - 1] << 8));
    check(crc == crcIn, "CRC16 自洽");
    // CMD16：token=0、mode=1（目标）、flags=0、轮速非零且 ±4000 内、servo 全 0
    const uint8_t* p = &f[6];           // 跳过 AA 55 TYPE LEN SEQ
    bool token0 = p[0] == 0 && p[1] == 0 && p[2] == 0 && p[3] == 0;
    check(token0, "token=0 占位");
    check(p[4] == 1, "mode=1（导航目标）");
    check(p[5] == 0, "flags=0");
    auto rd16 = [&](int off) {
        return int16_t(uint16_t(p[off]) | (uint16_t(p[off + 1]) << 8));
    };
    bool wheelOk = false;
    int wheelMax = 0;
    for (int i = 0; i < 4; ++i) {
        const int w = std::abs(int(rd16(6 + 2 * i)));
        if (w != 0) wheelOk = true;
        if (w > wheelMax) wheelMax = w;
    }
    check(wheelOk, "轮速非零（闭环驱动中）");
    check(wheelMax <= int(motion::MAX_WHEEL_STEPS), "轮速在包络内（当前 ±6400）",
          std::to_string(wheelMax));
    bool servo0 = true;
    for (int i = 14; i < 20; ++i) servo0 = servo0 && p[i] == 0;
    check(servo0, "servo 全 0（v2 契约）");

    // 6. 近目标 E2E：nav → 三段式收敛 → 到位边沿 arrived 1（模型仿真层级）
    send("nav 2.0 0.05 0.0 0.0");
    bool gotArrived1 = false;
    deadline = nowSec() + 10.0;
    while (nowSec() < deadline) {
        if (readLine(fd, line, 1.0) && line == "arrived 1") { gotArrived1 = true; break; }
        // 期间可能混入上一目标的 arrived（不会：远目标 10s 内到不了）
    }
    check(gotArrived1, "近目标收敛回发 arrived 1（模型仿真）");
    check(app.stats().arrivedSent.load() >= 1, "arrived 1 计数");
    check(app.stats().nav.load() == 2, "第二条 nav 解析");

    // 7. 断开后服务端不崩，能等重连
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
