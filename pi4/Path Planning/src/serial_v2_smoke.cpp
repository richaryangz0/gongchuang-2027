// serial_v2_smoke.cpp —— v2 握手最小验证工具（对着真 407 跑，全程零速，不碰电机）
//
// 用法：
//   ./serial_v2_smoke --device /dev/ttyACM0            # 直到 Ctrl-C
//   ./serial_v2_smoke --device /dev/ttyACM0 --duration 10
//
// 只做 HELLO → READY(token) → 零速确认 → ARM → 100Hz 零速 SESSION_CMD。
// 从不发任何非零轮速；打印握手状态、token、收到的 STATUS/IMU 与统计。
#include <vision/serial_node_v2.h>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>

static volatile std::sig_atomic_t g_stop = 0;
static void on_sigint(int) { g_stop = 1; }

static const char* stateName(uint8_t s) {
    switch (s) {
    case vision::STATE_DISARMED: return "DISARMED";
    case vision::STATE_READY:    return "READY";
    case vision::STATE_ARMED:    return "ARMED";
    case vision::STATE_FAULT:    return "FAULT";
    default:                     return "?";
    }
}

int main(int argc, char** argv) {
    std::string dev = "/dev/ttyACM0";
    int duration = 0;   // 0 = 直到 Ctrl-C
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--device") && i + 1 < argc) dev = argv[++i];
        else if (!std::strcmp(argv[i], "--duration") && i + 1 < argc) duration = std::atoi(argv[++i]);
        else { std::fprintf(stderr, "未知参数: %s\n", argv[i]); return 2; }
    }

    vision::Mailbox<vision::CmdMsg>    cmd;
    vision::Mailbox<vision::StatusMsg> status;
    vision::Mailbox<vision::ImuMsg>    imu;

    vision::SerialNodeV2 node(cmd, status, imu, dev);
    node.start();

    std::signal(SIGINT, on_sigint);
    std::printf("=== v2 握手测试：device=%s，全程零速，Ctrl-C 退出 ===\n", dev.c_str());

    uint8_t last_state = 0xFF;
    const auto t0 = std::chrono::steady_clock::now();
    while (!g_stop) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));

        const uint8_t s = node.state();
        if (s != last_state) {
            std::printf("[状态切换] -> %s (token=%08x)\n", stateName(s), node.token());
            last_state = s;
        }

        vision::StatusMsg st{}; uint32_t ss = 0;
        const bool have_st = status.consume(st, ss, std::chrono::milliseconds(0));
        vision::ImuMsg im{}; uint32_t is = 0;
        const bool have_im = imu.consume(im, is, std::chrono::milliseconds(0));

        const auto& a = node.stats();
        std::printf("[%.0fs] state=%s token=%08x rx(status=%u imu=%u crc=%u) tx(sess=%u ctrl=%u)",
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(),
                    stateName(s), node.token(), a.rx_status, a.rx_imu, a.crc_errors,
                    a.tx_session, a.tx_control);
        if (have_st) std::printf(" faults=%04x last_seq=%u", st.faults, st.last_seq);
        if (have_im) std::printf(" gyro=(%d,%d,%d) accel=(%d,%d,%d)",
                                 im.gyro[0], im.gyro[1], im.gyro[2],
                                 im.accel[0], im.accel[1], im.accel[2]);
        std::printf("\n");

        if (duration > 0 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() >= duration)
            break;
    }

    node.stop();
    std::printf("=== 结束 ===\n");
    return 0;
}
