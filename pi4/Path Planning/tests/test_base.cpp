// test_base.cpp —— 基础模块单元测试（零依赖，自带极简框架）
// 覆盖：Mailbox 语义 / Node 启停 / CRC16 已知向量 / 协议编解码+坏帧 / 麦轮正逆解 / 步进换算
// 运行：./build/vision_test ；全部通过返回 0
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <vision/mailbox.h>
#include <vision/node.h>
#include <vision/messages.h>
#include <vision/protocol.h>
#include <vision/kinematics.h>
#include <vision/config.h>

// ---- 极简测试框架 ----
static int g_checks = 0;
static int g_fails  = 0;

#define CHECK(cond) do {                                                    \
    ++g_checks;                                                             \
    if (!(cond)) {                                                          \
        ++g_fails;                                                          \
        std::printf("    [FAIL] %s:%d  %s\n", __FILE__, __LINE__, #cond);   \
    }                                                                       \
} while (0)

#define CHECK_NEAR(a, b, eps) do {                                          \
    ++g_checks;                                                             \
    if (std::fabs((a) - (b)) > (eps)) {                                     \
        ++g_fails;                                                          \
        std::printf("    [FAIL] %s:%d  %s=%.6f vs %s=%.6f (eps=%g)\n",      \
                    __FILE__, __LINE__, #a, double(a), #b, double(b),       \
                    double(eps));                                           \
    }                                                                       \
} while (0)

struct TestCase { const char* name; void (*fn)(); };
static std::vector<TestCase>& tests() { static std::vector<TestCase> t; return t; }
#define TEST(name)                                       \
    static void test_##name();                           \
    static const bool reg_##name =                       \
        (tests().push_back({#name, test_##name}), true); \
    static void test_##name()

using ms = std::chrono::milliseconds;

// ================= Mailbox =================

TEST(mailbox_latest_wins) {
    vision::Mailbox<int> mb;
    uint32_t ls = 0;
    int out = 0;
    mb.publish(1);
    mb.publish(2);
    mb.publish(3);                       // 连发三条，读方只应拿到最新
    CHECK(mb.consume(out, ls, ms(0)));
    CHECK(out == 3);
    CHECK(!mb.consume(out, ls, ms(0)));  // 没有新数据：立即返回 false
    mb.publish(4);
    CHECK(mb.consume(out, ls, ms(0)));
    CHECK(out == 4);
}

TEST(mailbox_timeout_blocks) {
    vision::Mailbox<int> mb;
    uint32_t ls = 0;
    int out = 0;
    const auto t0 = std::chrono::steady_clock::now();
    CHECK(!mb.consume(out, ls, ms(50))); // 空信箱等 50ms 应超时
    const double el = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t0).count();
    CHECK(el >= 0.045 && el < 0.5);
}

// ================= Node =================

namespace {
class CounterNode : public vision::NodeBase {
public:
    int count = 0;
protected:
    void step() override {
        ++count;
        std::this_thread::sleep_for(ms(5));
    }
};
} // namespace

TEST(node_start_stop_clean) {
    CounterNode n;
    n.start();
    std::this_thread::sleep_for(ms(120));
    n.stop();                            // 必须在合理时间内 join 返回
    CHECK(n.count > 5 && n.count < 100);
}

TEST(node_stop_when_idle) {              // 无数据可处理时 stop 也必须能退出
    vision::Mailbox<int> mb;
    struct IdleNode : vision::NodeBase {
        vision::Mailbox<int>& in;
        explicit IdleNode(vision::Mailbox<int>& m) : in(m) {}
    protected:
        void step() override {
            int v; uint32_t ls = 0;
            in.consume(v, ls, ms(2));    // 永远没数据，纯等待
        }
    } n{mb};
    n.start();
    std::this_thread::sleep_for(ms(50));
    const auto t0 = std::chrono::steady_clock::now();
    n.stop();
    const double el = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t0).count();
    CHECK(el < 0.5);                     // 不能卡死在 join
}

// ================= CRC16 =================

TEST(crc_known_vector) {
    // CRC-16/CCITT-FALSE 标准校验向量
    CHECK(vision::crc16_ccitt(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1);
    CHECK(vision::crc16_ccitt(nullptr, 0) == 0xFFFF);
}

// ================= 协议帧 =================

TEST(cmd_frame_roundtrip) {
    vision::CmdMsg in{};
    in.seq = 7; in.mode = 2; in.flags = 1;
    const int16_t wheels[] = {100, -200, 300, -400};
    const uint16_t servos[] = {900, 1500, 2500};
    for (int i = 0; i < 4; ++i) in.wheel[i] = wheels[i];
    for (int i = 0; i < 3; ++i) in.servo[i] = servos[i];

    uint8_t payload[vision::CMD_PAYLOAD_LEN];
    CHECK(vision::packCmd(in, payload) == vision::CMD_PAYLOAD_LEN);

    uint8_t frame[vision::FRAME_MAX];
    const size_t flen = vision::buildFrame(vision::TYPE_CMD, 7, payload,
                                           vision::CMD_PAYLOAD_LEN, frame);
    CHECK(flen == 6 + vision::CMD_PAYLOAD_LEN + 2);

    vision::FrameParser p;
    CHECK(p.feed(frame, flen) == 1);
    CHECK(p.lastType == vision::TYPE_CMD);
    CHECK(p.lastSeq == 7);
    CHECK(p.lastLen == vision::CMD_PAYLOAD_LEN);

    vision::CmdMsg out{};
    vision::unpackCmd(p.lastPayload, out);
    CHECK(out.mode == in.mode && out.flags == in.flags);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);   // 含负数
    for (int i = 0; i < 3; ++i) CHECK(out.servo[i] == in.servo[i]);
    CHECK(p.crcErrors() == 0);
}

TEST(sensor_frame_roundtrip) {
    vision::SensorMsg in{};
    in.seq = 0xBEEF; in.ts_us = 123456789u;
    const int16_t g[3] = {-321, 0, 12345};
    const int16_t a[3] = {100, -20000, 300};
    const int16_t m[3] = {-1, -2, -3};
    const int16_t w[4] = {1, -2, 3, -4};
    for (int i = 0; i < 3; ++i) in.gyro[i]  = g[i];
    for (int i = 0; i < 3; ++i) in.accel[i] = a[i];
    for (int i = 0; i < 3; ++i) in.mag[i]   = m[i];
    for (int i = 0; i < 4; ++i) in.wheel[i] = w[i];
    in.temp  = 255;

    uint8_t payload[vision::SENSOR_PAYLOAD_LEN];
    CHECK(vision::packSensor(in, payload) == vision::SENSOR_PAYLOAD_LEN);

    uint8_t frame[vision::FRAME_MAX];
    const size_t flen = vision::buildFrame(vision::TYPE_SENSOR, 0xBEEF, payload,
                                           vision::SENSOR_PAYLOAD_LEN, frame);
    CHECK(flen == 6 + vision::SENSOR_PAYLOAD_LEN + 2);

    vision::FrameParser p;
    CHECK(p.feed(frame, flen) == 1);
    CHECK(p.lastType == vision::TYPE_SENSOR && p.lastSeq == 0xBEEF);

    vision::SensorMsg out{};
    vision::unpackSensor(p.lastPayload, out);
    CHECK(out.ts_us == in.ts_us);
    for (int i = 0; i < 3; ++i) CHECK(out.gyro[i] == in.gyro[i]);
    for (int i = 0; i < 3; ++i) CHECK(out.accel[i] == in.accel[i]);
    for (int i = 0; i < 3; ++i) CHECK(out.mag[i] == in.mag[i]);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
    CHECK(out.temp == in.temp);
}

TEST(frame_broken_into_pieces) {         // 断包：分两次 feed，最终拼出一帧
    uint8_t payload[vision::CMD_PAYLOAD_LEN] = {};
    payload[0] = 1;
    uint8_t frame[vision::FRAME_MAX];
    const size_t flen = vision::buildFrame(vision::TYPE_CMD, 42, payload,
                                           vision::CMD_PAYLOAD_LEN, frame);
    vision::FrameParser p;
    CHECK(p.feed(frame, flen / 2) == 0);
    CHECK(p.feed(frame + flen / 2, flen - flen / 2) == 1);
    CHECK(p.lastSeq == 42);
}

TEST(frame_sticky_packets) {             // 粘包：两帧一次 feed
    uint8_t payload[vision::CMD_PAYLOAD_LEN] = {};
    uint8_t f1[vision::FRAME_MAX], f2[vision::FRAME_MAX];
    const size_t l1 = vision::buildFrame(vision::TYPE_CMD, 1, payload,
                                         vision::CMD_PAYLOAD_LEN, f1);
    const size_t l2 = vision::buildFrame(vision::TYPE_SENSOR, 2, payload, 0, f2);
    uint8_t both[vision::FRAME_MAX * 2];
    std::memcpy(both, f1, l1);
    std::memcpy(both + l1, f2, l2);

    vision::FrameParser p;
    CHECK(p.feed(both, l1 + l2) == 2);
    CHECK(p.lastType == vision::TYPE_SENSOR && p.lastSeq == 2);
}

TEST(frame_crc_corruption_detected) {
    uint8_t payload[vision::CMD_PAYLOAD_LEN] = {};
    uint8_t frame[vision::FRAME_MAX];
    const size_t flen = vision::buildFrame(vision::TYPE_CMD, 9, payload,
                                           vision::CMD_PAYLOAD_LEN, frame);
    frame[10] ^= 0xFF;                   // 翻转载荷一个字节

    vision::FrameParser p;
    CHECK(p.feed(frame, flen) == 0);     // 坏帧不产出
    CHECK(p.crcErrors() == 1);
}

TEST(frame_resync_after_garbage) {       // 垃圾前缀（含假帧头）后仍能恢复
    uint8_t payload[vision::CMD_PAYLOAD_LEN] = {};
    uint8_t frame[vision::FRAME_MAX];
    const size_t flen = vision::buildFrame(vision::TYPE_CMD, 77, payload,
                                           vision::CMD_PAYLOAD_LEN, frame);
    const uint8_t junk[] = {0x00, 0xAA, 0x12, 0xAA, 0x55, 0x99, 0xAA, 0x55, 0xFF};

    vision::FrameParser p;
    uint8_t buf[64];
    std::memcpy(buf, junk, sizeof(junk));
    std::memcpy(buf + sizeof(junk), frame, flen);
    CHECK(p.feed(buf, sizeof(junk) + flen) == 1);
    CHECK(p.lastSeq == 77);
    CHECK(p.crcErrors() == 0);
}

TEST(frame_reject_oversize_len) {
    uint8_t junk[] = {0xAA, 0x55, vision::TYPE_CMD, 0x7F, 0, 0, 1, 2, 3};
    vision::FrameParser p;
    CHECK(p.feed(junk, sizeof(junk)) == 0);   // LEN 非法：不产出、不崩溃
    CHECK(p.crcErrors() == 0);
}

// ================= 运动学 =================

TEST(kinematics_roundtrip) {
    const vision::MecanumParams p{0.20f, 0.15f, 0.05f};   // lx, ly, r
    const vision::BodyVel cases[] = {
        {0.0f, 0.0f, 0.0f},
        {0.5f, 0.0f, 0.0f},     // 纯前进
        {0.0f, 0.3f, 0.0f},     // 纯横移
        {0.0f, 0.0f, 1.0f},     // 纯自转
        {0.2f, 0.2f, 1.0f},     // 复合
        {-0.4f, 0.1f, -2.0f},   // 反向复合
    };
    for (const auto& v : cases) {
        const auto w = vision::mecanumIK(v, p);
        const auto b = vision::mecanumFK(w, p);
        CHECK_NEAR(b.vx, v.vx, 1e-5);
        CHECK_NEAR(b.vy, v.vy, 1e-5);
        CHECK_NEAR(b.w,  v.w,  1e-4);
    }
}

TEST(kinematics_pure_translation_no_rotation) {   // 纯平移时四轮同号约束合理
    const vision::MecanumParams p{0.20f, 0.15f, 0.05f};
    const auto w = vision::mecanumIK({0.0f, 0.0f, 0.0f}, p);
    CHECK_NEAR(w.fl, 0.f, 1e-6);
    CHECK_NEAR(w.fr, 0.f, 1e-6);
    CHECK_NEAR(w.rl, 0.f, 1e-6);
    CHECK_NEAR(w.rr, 0.f, 1e-6);
}

TEST(steps_conversion_sane) {
    // ω=1 rad/s → 1/(2π)=0.15915 rev/s；×3200 步/转 ×30 减速比
    const float s = vision::wheelToSteps(1.0f, 30.0f, 200u * 16u);
    CHECK_NEAR(s, 0.1591549f * 3200.f * 30.f, 1.0f);
    CHECK_NEAR(vision::wheelToSteps(0.0f, 30.0f, 3200u), 0.f, 1e-6);
    // 逆换算回代
    CHECK_NEAR(vision::stepsToWheel(s, 30.0f, 200u * 16u), 1.0f, 1e-4);
}

TEST(kinematics_uses_config_wheel_radius) {
    // 期望值按物理定义手算，不走常量表达式：
    // 纯前进 0.2 m/s，四轮接触点线速度同为 0.2 m/s，角速度 = 0.2 / 0.04 = 5.0 rad/s。
    // 这里刻意写死 5.0；若改成 0.2f / WHEEL_RADIUS_M 现算，常量被改错时这条就测不出来了。
    const vision::MecanumParams p{float(vision::HALF_TRACK_M),
                                  float(vision::HALF_WHEELBASE_M),
                                  float(vision::WHEEL_RADIUS_M)};
    const auto w = vision::mecanumIK({0.2f, 0.0f, 0.0f}, p);
    CHECK_NEAR(w.fl, 5.0f, 1e-3);
    CHECK_NEAR(w.fr, 5.0f, 1e-3);
    CHECK_NEAR(w.rl, 5.0f, 1e-3);
    CHECK_NEAR(w.rr, 5.0f, 1e-3);
    // 同一组参数正解回代，线速度必须回到 0.2 m/s（量纲自洽）
    const auto b = vision::mecanumFK(w, p);
    CHECK_NEAR(b.vx, 0.2f, 1e-5);
    CHECK_NEAR(b.vy, 0.0f, 1e-5);
    CHECK_NEAR(b.w,  0.0f, 1e-5);
}

TEST(wheel_step_envelope_matches_firmware) {
    // F407 safety.c 对单轮 |steps/s| > CMD_LIMIT_STEPS_S 的帧整帧拒绝，
    // 连续拒绝会走 200ms 超时，所以 Pi 的发送侧上限必须与之相等（当前 4000）。
    CHECK(vision::MAX_WHEEL_STEPS == 4000.0f);
    // 记录一个已知落差：r=0.04、6000 步/圈时 0.30 m/s 需要 ≈7162 步/s，
    // 超出固件包络。规划输出会被钳到 4000（≈0.167 m/s），V_MAX 只是期望值。
    const float steps_at_vmax = vision::wheelToSteps(
        float(vision::V_MAX_MPS / vision::WHEEL_RADIUS_M), vision::GEAR_RATIO,
        vision::STEPS_PER_REV);
    CHECK(steps_at_vmax > vision::MAX_WHEEL_STEPS);
}

// ================= v2 协议编解码（F407 台架新 TYPE） =================

TEST(v2_control_layout_and_roundtrip) {
    vision::ControlMsg in{};
    in.op = vision::CTRL_ARM; in.version = 2; in.reserved = 0; in.token = 0xDEADBEEFu;
    uint8_t payload[vision::CONTROL_PAYLOAD_LEN];
    CHECK(vision::packControl(in, payload) == vision::CONTROL_PAYLOAD_LEN);
    CHECK(payload[0] == 2);                                  // op
    CHECK(payload[1] == 2);                                  // version
    CHECK(payload[2] == 0 && payload[3] == 0);               // reserved u16
    CHECK(payload[4] == 0xEF && payload[5] == 0xBE && payload[6] == 0xAD && payload[7] == 0xDE); // token LE

    uint8_t frame[vision::FRAME_MAX];
    const size_t l = vision::buildFrame(vision::TYPE_CONTROL, 3, payload, sizeof(payload), frame);
    CHECK(l == 6 + vision::CONTROL_PAYLOAD_LEN + 2);
    vision::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == vision::TYPE_CONTROL);
    vision::ControlMsg out{};
    vision::unpackControl(p.lastPayload, out);
    CHECK(out.op == in.op && out.version == in.version && out.token == in.token);
}

TEST(v2_session_cmd_layout_and_roundtrip) {
    vision::SessionCmd in{};
    in.token = 0x01020304u; in.mode = 1; in.flags = 0;
    in.wheel[0] = 100; in.wheel[1] = -200; in.wheel[2] = 300; in.wheel[3] = -400;
    uint8_t payload[vision::SESSION_CMD_PAYLOAD_LEN];
    CHECK(vision::packSessionCmd(in, payload) == vision::SESSION_CMD_PAYLOAD_LEN);
    CHECK(payload[0] == 0x04 && payload[1] == 0x03 && payload[2] == 0x02 && payload[3] == 0x01); // token LE
    CHECK(payload[4] == 1);                                  // mode
    CHECK(payload[5] == 0);                                  // flags
    CHECK(payload[6] == 0x64 && payload[7] == 0x00);         // wheel[0]=100 → 0x0064 LE
    CHECK(payload[8] == 0x38 && payload[9] == 0xFF);         // wheel[1]=-200 → 0xFF38 LE
    for (int i = 14; i < 20; ++i) CHECK(payload[i] == 0);    // servo[3] 全 0

    uint8_t frame[vision::FRAME_MAX];
    const size_t l = vision::buildFrame(vision::TYPE_SESSION_CMD, 5, payload, sizeof(payload), frame);
    CHECK(l == 6 + vision::SESSION_CMD_PAYLOAD_LEN + 2);
    vision::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    vision::SessionCmd out{};
    vision::unpackSessionCmd(p.lastPayload, out);
    CHECK(out.token == in.token && out.mode == in.mode && out.flags == in.flags);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
}

TEST(v2_imu_accel_before_gyro) {
    vision::ImuMsg in{};
    in.ts_us = 0x11223344u;
    in.accel[0] = 1; in.accel[1] = 2; in.accel[2] = 3;
    in.gyro[0] = 4; in.gyro[1] = 5; in.gyro[2] = 6;
    in.temp = 7; in.sample_seq = 0x89AB;
    uint8_t payload[vision::IMU_PAYLOAD_LEN];
    CHECK(vision::packImu(in, payload) == vision::IMU_PAYLOAD_LEN);
    CHECK(payload[0] == 0x44 && payload[1] == 0x33 && payload[2] == 0x22 && payload[3] == 0x11); // ts LE
    CHECK(payload[4] == 1 && payload[5] == 0);   // accel[0] 在 4..5（accel 在 gyro 之前）
    CHECK(payload[6] == 2 && payload[7] == 0);   // accel[1]
    CHECK(payload[8] == 3 && payload[9] == 0);   // accel[2]
    CHECK(payload[10] == 4 && payload[11] == 0); // gyro[0] 在 10..11
    CHECK(payload[16] == 7 && payload[17] == 0); // temp
    CHECK(payload[18] == 0xAB && payload[19] == 0x89); // sample_seq LE

    uint8_t frame[vision::FRAME_MAX];
    const size_t l = vision::buildFrame(vision::TYPE_IMU, 7, payload, sizeof(payload), frame);
    vision::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == vision::TYPE_IMU);
    vision::ImuMsg out{};
    vision::unpackImu(p.lastPayload, out);
    CHECK(out.ts_us == in.ts_us && out.temp == in.temp && out.sample_seq == in.sample_seq);
    for (int i = 0; i < 3; ++i) { CHECK(out.accel[i] == in.accel[i]); CHECK(out.gyro[i] == in.gyro[i]); }
}

TEST(v2_status_layout_and_roundtrip) {
    vision::StatusMsg in{};
    in.version = 2; in.state = vision::STATE_ARMED; in.faults = 0x0001;
    in.token = 0x0A0B0C0Du; in.boot_id = 0xDEADBEEFu; in.age_us = 0x00011111u;
    in.last_seq = 0x1234; in.capabilities = 0x07; in.reserved = 0;
    in.rejected = 0; in.rx_errors = 0; in.stop_epoch = 1;
    in.wheel[0] = 50; in.wheel[1] = -50; in.wheel[2] = 0; in.wheel[3] = 0;
    uint8_t payload[vision::STATUS_PAYLOAD_LEN];
    CHECK(vision::packStatus(in, payload) == vision::STATUS_PAYLOAD_LEN);
    CHECK(payload[0] == 2);                                  // version
    CHECK(payload[1] == vision::STATE_ARMED);                // state
    CHECK(payload[2] == 0x01 && payload[3] == 0x00);         // faults LE
    CHECK(payload[4] == 0x0D && payload[5] == 0x0C && payload[6] == 0x0B && payload[7] == 0x0A); // token LE
    CHECK(payload[32] == 50 && payload[33] == 0);            // wheel[0]=50
    CHECK(payload[34] == 0xCE && payload[35] == 0xFF);       // wheel[1]=-50 → 0xFFCE LE

    uint8_t frame[vision::FRAME_MAX];
    const size_t l = vision::buildFrame(vision::TYPE_STATUS, 9, payload, sizeof(payload), frame);
    vision::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == vision::TYPE_STATUS);
    vision::StatusMsg out{};
    vision::unpackStatus(p.lastPayload, out);
    CHECK(out.state == in.state && out.token == in.token && out.faults == in.faults);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
}

// ================= 主入口 =================

int main() {
    std::printf("=== vision_test：基础模块单元测试 ===\n");
    int passed = 0;
    for (const auto& t : tests()) {
        const int fail0 = g_fails;
        t.fn();
        const bool ok = (g_fails == fail0);
        if (ok) ++passed;
        std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", t.name);
    }
    std::printf("=== 汇总: %zu 项测试, %d 通过, %d 失败, %d 断言 ===\n",
                tests().size(), passed, g_fails, g_checks);
    return g_fails == 0 ? 0 : 1;
}
