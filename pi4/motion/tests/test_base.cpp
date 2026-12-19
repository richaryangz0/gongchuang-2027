// test_base.cpp —— 基础模块单元测试（零依赖，自带极简框架）
// 覆盖：Mailbox 语义 / Node 启停 / CRC16 已知向量 / 协议编解码+坏帧 / 麦轮正逆解 / 步进换算
// 运行：./build/motion_test ；全部通过返回 0
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <motion/mailbox.h>
#include <motion/node.h>
#include <motion/messages.h>
#include <motion/protocol.h>
#include <motion/kinematics.h>
#include <motion/config.h>
#include <motion/odom_v2.h>
#include <motion/chassis_odom.h>
#include <motion/chassis_samples.h>
#include "../sim/odom_options.h"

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
    motion::Mailbox<int> mb;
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
    motion::Mailbox<int> mb;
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
class CounterNode : public motion::NodeBase {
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
    motion::Mailbox<int> mb;
    struct IdleNode : motion::NodeBase {
        motion::Mailbox<int>& in;
        explicit IdleNode(motion::Mailbox<int>& m) : in(m) {}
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
    CHECK(motion::crc16_ccitt(reinterpret_cast<const uint8_t*>("123456789"), 9) == 0x29B1);
    CHECK(motion::crc16_ccitt(nullptr, 0) == 0xFFFF);
}

// ================= 协议帧 =================

TEST(cmd_frame_roundtrip) {
    motion::CmdMsg in{};
    in.seq = 7; in.mode = 2; in.flags = 1;
    const int16_t wheels[] = {100, -200, 300, -400};
    const uint16_t servos[] = {900, 1500, 2500};
    for (int i = 0; i < 4; ++i) in.wheel[i] = wheels[i];
    for (int i = 0; i < 3; ++i) in.servo[i] = servos[i];

    uint8_t payload[motion::CMD_PAYLOAD_LEN];
    CHECK(motion::packCmd(in, payload) == motion::CMD_PAYLOAD_LEN);

    uint8_t frame[motion::FRAME_MAX];
    const size_t flen = motion::buildFrame(motion::TYPE_CMD, 7, payload,
                                           motion::CMD_PAYLOAD_LEN, frame);
    CHECK(flen == 6 + motion::CMD_PAYLOAD_LEN + 2);

    motion::FrameParser p;
    CHECK(p.feed(frame, flen) == 1);
    CHECK(p.lastType == motion::TYPE_CMD);
    CHECK(p.lastSeq == 7);
    CHECK(p.lastLen == motion::CMD_PAYLOAD_LEN);

    motion::CmdMsg out{};
    motion::unpackCmd(p.lastPayload, out);
    CHECK(out.mode == in.mode && out.flags == in.flags);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);   // 含负数
    for (int i = 0; i < 3; ++i) CHECK(out.servo[i] == in.servo[i]);
    CHECK(p.crcErrors() == 0);
}

TEST(sensor_frame_roundtrip) {
    motion::SensorMsg in{};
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

    uint8_t payload[motion::SENSOR_PAYLOAD_LEN];
    CHECK(motion::packSensor(in, payload) == motion::SENSOR_PAYLOAD_LEN);

    uint8_t frame[motion::FRAME_MAX];
    const size_t flen = motion::buildFrame(motion::TYPE_SENSOR, 0xBEEF, payload,
                                           motion::SENSOR_PAYLOAD_LEN, frame);
    CHECK(flen == 6 + motion::SENSOR_PAYLOAD_LEN + 2);

    motion::FrameParser p;
    CHECK(p.feed(frame, flen) == 1);
    CHECK(p.lastType == motion::TYPE_SENSOR && p.lastSeq == 0xBEEF);

    motion::SensorMsg out{};
    motion::unpackSensor(p.lastPayload, out);
    CHECK(out.ts_us == in.ts_us);
    for (int i = 0; i < 3; ++i) CHECK(out.gyro[i] == in.gyro[i]);
    for (int i = 0; i < 3; ++i) CHECK(out.accel[i] == in.accel[i]);
    for (int i = 0; i < 3; ++i) CHECK(out.mag[i] == in.mag[i]);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
    CHECK(out.temp == in.temp);
}

TEST(frame_broken_into_pieces) {         // 断包：分两次 feed，最终拼出一帧
    uint8_t payload[motion::CMD_PAYLOAD_LEN] = {};
    payload[0] = 1;
    uint8_t frame[motion::FRAME_MAX];
    const size_t flen = motion::buildFrame(motion::TYPE_CMD, 42, payload,
                                           motion::CMD_PAYLOAD_LEN, frame);
    motion::FrameParser p;
    CHECK(p.feed(frame, flen / 2) == 0);
    CHECK(p.feed(frame + flen / 2, flen - flen / 2) == 1);
    CHECK(p.lastSeq == 42);
}

TEST(frame_sticky_packets) {             // 粘包：两帧一次 feed
    uint8_t payload[motion::CMD_PAYLOAD_LEN] = {};
    uint8_t f1[motion::FRAME_MAX], f2[motion::FRAME_MAX];
    const size_t l1 = motion::buildFrame(motion::TYPE_CMD, 1, payload,
                                         motion::CMD_PAYLOAD_LEN, f1);
    const size_t l2 = motion::buildFrame(motion::TYPE_SENSOR, 2, payload, 0, f2);
    uint8_t both[motion::FRAME_MAX * 2];
    std::memcpy(both, f1, l1);
    std::memcpy(both + l1, f2, l2);

    motion::FrameParser p;
    CHECK(p.feed(both, l1 + l2) == 2);
    CHECK(p.lastType == motion::TYPE_SENSOR && p.lastSeq == 2);
}

TEST(frame_crc_corruption_detected) {
    uint8_t payload[motion::CMD_PAYLOAD_LEN] = {};
    uint8_t frame[motion::FRAME_MAX];
    const size_t flen = motion::buildFrame(motion::TYPE_CMD, 9, payload,
                                           motion::CMD_PAYLOAD_LEN, frame);
    frame[10] ^= 0xFF;                   // 翻转载荷一个字节

    motion::FrameParser p;
    CHECK(p.feed(frame, flen) == 0);     // 坏帧不产出
    CHECK(p.crcErrors() == 1);
}

TEST(frame_resync_after_garbage) {       // 垃圾前缀（含假帧头）后仍能恢复
    uint8_t payload[motion::CMD_PAYLOAD_LEN] = {};
    uint8_t frame[motion::FRAME_MAX];
    const size_t flen = motion::buildFrame(motion::TYPE_CMD, 77, payload,
                                           motion::CMD_PAYLOAD_LEN, frame);
    const uint8_t junk[] = {0x00, 0xAA, 0x12, 0xAA, 0x55, 0x99, 0xAA, 0x55, 0xFF};

    motion::FrameParser p;
    uint8_t buf[64];
    std::memcpy(buf, junk, sizeof(junk));
    std::memcpy(buf + sizeof(junk), frame, flen);
    CHECK(p.feed(buf, sizeof(junk) + flen) == 1);
    CHECK(p.lastSeq == 77);
    CHECK(p.crcErrors() == 0);
}

TEST(frame_reject_oversize_len) {
    uint8_t junk[] = {0xAA, 0x55, motion::TYPE_CMD, 0x7F, 0, 0, 1, 2, 3};
    motion::FrameParser p;
    CHECK(p.feed(junk, sizeof(junk)) == 0);   // LEN 非法：不产出、不崩溃
    CHECK(p.crcErrors() == 0);
}

// ================= 运动学 =================

TEST(kinematics_roundtrip) {
    const motion::MecanumParams p{0.20f, 0.15f, 0.05f};   // lx, ly, r
    const motion::BodyVel cases[] = {
        {0.0f, 0.0f, 0.0f},
        {0.5f, 0.0f, 0.0f},     // 纯前进
        {0.0f, 0.3f, 0.0f},     // 纯横移
        {0.0f, 0.0f, 1.0f},     // 纯自转
        {0.2f, 0.2f, 1.0f},     // 复合
        {-0.4f, 0.1f, -2.0f},   // 反向复合
    };
    for (const auto& v : cases) {
        const auto w = motion::mecanumIK(v, p);
        const auto b = motion::mecanumFK(w, p);
        CHECK_NEAR(b.vx, v.vx, 1e-5);
        CHECK_NEAR(b.vy, v.vy, 1e-5);
        CHECK_NEAR(b.w,  v.w,  1e-4);
    }
}

TEST(kinematics_pure_translation_no_rotation) {   // 纯平移时四轮同号约束合理
    const motion::MecanumParams p{0.20f, 0.15f, 0.05f};
    const auto w = motion::mecanumIK({0.0f, 0.0f, 0.0f}, p);
    CHECK_NEAR(w.fl, 0.f, 1e-6);
    CHECK_NEAR(w.fr, 0.f, 1e-6);
    CHECK_NEAR(w.rl, 0.f, 1e-6);
    CHECK_NEAR(w.rr, 0.f, 1e-6);
}

TEST(steps_conversion_sane) {
    // ω=1 rad/s → 1/(2π)=0.15915 rev/s；×3200 步/转 ×30 减速比
    const float s = motion::wheelToSteps(1.0f, 30.0f, 200u * 16u);
    CHECK_NEAR(s, 0.1591549f * 3200.f * 30.f, 1.0f);
    CHECK_NEAR(motion::wheelToSteps(0.0f, 30.0f, 3200u), 0.f, 1e-6);
    // 逆换算回代
    CHECK_NEAR(motion::stepsToWheel(s, 30.0f, 200u * 16u), 1.0f, 1e-4);
}

TEST(kinematics_uses_config_wheel_radius) {
    // 期望值按物理定义手算，不走常量表达式：
    // 纯前进 0.2 m/s，四轮接触点线速度同为 0.2 m/s，角速度 = 0.2 / 0.04 = 5.0 rad/s。
    // 这里刻意写死 5.0；若改成 0.2f / WHEEL_RADIUS_M 现算，常量被改错时这条就测不出来了。
    const motion::MecanumParams p{float(motion::HALF_TRACK_M),
                                  float(motion::HALF_WHEELBASE_M),
                                  float(motion::WHEEL_RADIUS_M)};
    const auto w = motion::mecanumIK({0.2f, 0.0f, 0.0f}, p);
    CHECK_NEAR(w.fl, 5.0f, 1e-3);
    CHECK_NEAR(w.fr, 5.0f, 1e-3);
    CHECK_NEAR(w.rl, 5.0f, 1e-3);
    CHECK_NEAR(w.rr, 5.0f, 1e-3);
    // 同一组参数正解回代，线速度必须回到 0.2 m/s（量纲自洽）
    const auto b = motion::mecanumFK(w, p);
    CHECK_NEAR(b.vx, 0.2f, 1e-5);
    CHECK_NEAR(b.vy, 0.0f, 1e-5);
    CHECK_NEAR(b.w,  0.0f, 1e-5);
}

TEST(wheel_step_envelope_matches_firmware) {
    // F407 safety.c 对单轮 |steps/s| > CMD_LIMIT_STEPS_S 的帧整帧拒绝，
    // 连续拒绝会走 200ms 超时，所以 Pi 的发送侧上限必须与之相等（当前 6400，
    // 3200 步/转、Φ80 mm 轮 → 12733 步/m，6400 步/s ≈ 0.50 m/s）。
    CHECK(motion::MAX_WHEEL_STEPS == 6400.0f);
    // 记录一个已知落差：r=0.04、6000 步/圈时 0.30 m/s 需要 ≈7162 步/s，
    // 超出固件包络。规划输出会被钳到 6400（≈0.268 m/s），V_MAX 只是期望值。
    const float steps_at_vmax = motion::wheelToSteps(
        float(motion::V_MAX_MPS / motion::WHEEL_RADIUS_M), motion::GEAR_RATIO,
        motion::STEPS_PER_REV);
    CHECK(steps_at_vmax > motion::MAX_WHEEL_STEPS);
}

// ================= v2 协议编解码（F407 台架新 TYPE） =================

TEST(v2_control_layout_and_roundtrip) {
    motion::ControlMsg in{};
    in.op = motion::CTRL_ARM; in.version = 2; in.reserved = 0; in.token = 0xDEADBEEFu;
    uint8_t payload[motion::CONTROL_PAYLOAD_LEN];
    CHECK(motion::packControl(in, payload) == motion::CONTROL_PAYLOAD_LEN);
    CHECK(payload[0] == 2);                                  // op
    CHECK(payload[1] == 2);                                  // version
    CHECK(payload[2] == 0 && payload[3] == 0);               // reserved u16
    CHECK(payload[4] == 0xEF && payload[5] == 0xBE && payload[6] == 0xAD && payload[7] == 0xDE); // token LE

    uint8_t frame[motion::FRAME_MAX];
    const size_t l = motion::buildFrame(motion::TYPE_CONTROL, 3, payload, sizeof(payload), frame);
    CHECK(l == 6 + motion::CONTROL_PAYLOAD_LEN + 2);
    motion::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == motion::TYPE_CONTROL);
    motion::ControlMsg out{};
    motion::unpackControl(p.lastPayload, out);
    CHECK(out.op == in.op && out.version == in.version && out.token == in.token);
}

TEST(v2_session_cmd_layout_and_roundtrip) {
    motion::SessionCmd in{};
    in.token = 0x01020304u; in.mode = 1; in.flags = 0;
    in.wheel[0] = 100; in.wheel[1] = -200; in.wheel[2] = 300; in.wheel[3] = -400;
    uint8_t payload[motion::SESSION_CMD_PAYLOAD_LEN];
    CHECK(motion::packSessionCmd(in, payload) == motion::SESSION_CMD_PAYLOAD_LEN);
    CHECK(payload[0] == 0x04 && payload[1] == 0x03 && payload[2] == 0x02 && payload[3] == 0x01); // token LE
    CHECK(payload[4] == 1);                                  // mode
    CHECK(payload[5] == 0);                                  // flags
    CHECK(payload[6] == 0x64 && payload[7] == 0x00);         // wheel[0]=100 → 0x0064 LE
    CHECK(payload[8] == 0x38 && payload[9] == 0xFF);         // wheel[1]=-200 → 0xFF38 LE
    for (int i = 14; i < 20; ++i) CHECK(payload[i] == 0);    // servo[3] 全 0

    uint8_t frame[motion::FRAME_MAX];
    const size_t l = motion::buildFrame(motion::TYPE_SESSION_CMD, 5, payload, sizeof(payload), frame);
    CHECK(l == 6 + motion::SESSION_CMD_PAYLOAD_LEN + 2);
    motion::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    motion::SessionCmd out{};
    motion::unpackSessionCmd(p.lastPayload, out);
    CHECK(out.token == in.token && out.mode == in.mode && out.flags == in.flags);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
}

TEST(v2_imu_accel_before_gyro) {
    motion::ImuMsg in{};
    in.ts_us = 0x11223344u;
    in.accel[0] = 1; in.accel[1] = 2; in.accel[2] = 3;
    in.gyro[0] = 4; in.gyro[1] = 5; in.gyro[2] = 6;
    in.temp = 7; in.sample_seq = 0x89AB;
    uint8_t payload[motion::IMU_PAYLOAD_LEN];
    CHECK(motion::packImu(in, payload) == motion::IMU_PAYLOAD_LEN);
    CHECK(payload[0] == 0x44 && payload[1] == 0x33 && payload[2] == 0x22 && payload[3] == 0x11); // ts LE
    CHECK(payload[4] == 1 && payload[5] == 0);   // accel[0] 在 4..5（accel 在 gyro 之前）
    CHECK(payload[6] == 2 && payload[7] == 0);   // accel[1]
    CHECK(payload[8] == 3 && payload[9] == 0);   // accel[2]
    CHECK(payload[10] == 4 && payload[11] == 0); // gyro[0] 在 10..11
    CHECK(payload[16] == 7 && payload[17] == 0); // temp
    CHECK(payload[18] == 0xAB && payload[19] == 0x89); // sample_seq LE

    uint8_t frame[motion::FRAME_MAX];
    const size_t l = motion::buildFrame(motion::TYPE_IMU, 7, payload, sizeof(payload), frame);
    motion::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == motion::TYPE_IMU);
    motion::ImuMsg out{};
    motion::unpackImu(p.lastPayload, out);
    CHECK(out.ts_us == in.ts_us && out.temp == in.temp && out.sample_seq == in.sample_seq);
    for (int i = 0; i < 3; ++i) { CHECK(out.accel[i] == in.accel[i]); CHECK(out.gyro[i] == in.gyro[i]); }
}

TEST(v2_encoder_known_bytes_and_rejection) {
    CHECK(motion::TYPE_ENCODER == 0x14 && motion::ENCODER_PAYLOAD_LEN == 24);
    uint8_t p[] = {0x78, 0x56, 0x34, 0x12, 0x00, 0x00, 0x00, 0x80,
                   0xfe, 0xff, 0xff, 0xff, 0x01, 0x00, 0x00, 0x80,
                   0xef, 0xcd, 0xab, 0x89, 0xcd, 0xab, 0x00, 0x00, 0x00};
    motion::EncoderMsg m{};
    CHECK(motion::unpackEncoder(p, 24, m));
    CHECK(m.ts_us == 0x12345678u && m.enc_seq == 0xabcdu);
    CHECK(m.tot[0] == INT32_MIN && m.tot[1] == -2);
    CHECK(m.z[0] == 0x80000001u && m.z[1] == 0x89abcdefu);
    CHECK(!motion::unpackEncoder(p, 23, m));
    CHECK(!motion::unpackEncoder(p, 25, m));
    p[23] = 1;
    CHECK(!motion::unpackEncoder(p, 24, m));
}

TEST(v2_sim_odom_sample_time_wrap_and_axes) {
    CHECK(motion::odom_v2::countDelta(INT32_MIN, INT32_MAX) == 1);
    CHECK(motion::odom_v2::countDelta(INT32_MAX, INT32_MIN) == -1);
    motion::odom_v2::Odom o;
    motion::EncoderMsg e{};
    motion::ImuMsg m{};
    m.ts_us = e.ts_us = UINT32_MAX - 2499;
    e.tot[0] = INT32_MAX;
    CHECK(o.update(e, m));
    CHECK(!o.update(e, m)); // 同拍重放
    e.ts_us = 2500;
    e.tot[0] = INT32_MIN;
    e.tot[1] = -4096;
    CHECK(!o.update(e, m)); // 不同采样时刻
    m.ts_us = e.ts_us;
    CHECK(o.update(e, m));
    CHECK_NEAR(o.x, 1.382212374, 1e-8);
    CHECK_NEAR(o.y, 1.200044487, 1e-8);
    CHECK_NEAR(o.laserPose().y, 1.340044487, 1e-6);
    m.gyro[2] = 6550; // 0 → 100°/s 的 100ms 梯形积分应增加 5°
    m.ts_us = e.ts_us = 102500;
    CHECK(o.update(e, m));
    CHECK_NEAR(o.theta, 1.65806279, 1e-7);
    m.ts_us = e.ts_us = 402500;
    CHECK(!o.update(e, m)); // 300ms 空洞不外推
}

TEST(field_still_bias_gates) {
    motion::ZeroTarget target;
    motion::StatusMsg st{};
    st.token = 9;
    st.capabilities = motion::CAP_IMU;
    st.state = motion::STATE_ARMED;
    CHECK(!target.encoder(0xfffffff0));
    target.status(st);
    CHECK(target.encoder(5000));
    CHECK(!target.encoder(50000));
    st.wheel[3] = 1;
    target.status(st);
    CHECK(!target.encoder(55000));
    st.wheel[3] = 0;
    st.faults = 4;
    target.status(st);
    CHECK(!target.encoder(60000));

    // 先用一秒静止样本建立锚点，再分别注入非零目标、计数变化、IMU 异常等。
    for (int mode=0; mode<=6; ++mode) {
        sim_v2::FieldCalibration f;
        f.enabled = f.refine = true;
        f.ready = false;
        motion::odom_v2::Odom o;
        motion::EncoderMsg e{};
        motion::ImuMsg m{};
        m.accel[2] = motion::ACCEL_LSB_PER_G;
        bool ok = true;
        for (int i=0; i<=401; ++i) {
            e.ts_us += mode==3 && i==300 ? 25000 : 5000;
            m.ts_us = e.ts_us;
            if (i>200) m.gyro[2] = mode==4 ? 4 : 1;
            if (i==300 && mode==2) ++e.tot[0];
            if (i==300 && mode==5) m.accel[0] = 1200;
            if (i==300 && mode==6) m.gyro[0] = 100;
            ok &= f.sample(o, e, m, mode != 1);
        }
        CHECK(ok && f.ready);
        CHECK(f.bias.accepted == (mode ? 0u : 201u));
        CHECK_NEAR(o.gyro_bias_dps, mode ? 0. : 201./401./motion::GYRO_LSB_PER_DEGPS, 1e-10);
    }
}

TEST(chassis_samples_do_not_overwrite_gyro_history) {
    motion::ChassisSamples q;
    motion::ChassisSamples::Batch b{};
    motion::ImuMsg m{};
    motion::EncoderMsg e{};
    q.imu(m); // 启动残帧
    q.encoder(e); // 本拍 IMU 未就绪
    for (int i = 1; i <= 3; ++i) {
        e.ts_us = m.ts_us = i*5000;
        e.tot[1] = i;
        m.gyro[2] = i == 2 ? 6550 : 0;
        q.encoder(e);
        q.imu(m);
    }
    CHECK(q.take(b, ms(0)) && b.size == 3);
    motion::odom_v2::Odom o;
    o.theta = 0.;
    for (unsigned i = 0; i < b.size; ++i) {
        CHECK(b.data[i].enc.tot[1] == int(i+1));
        CHECK(o.update(b.data[i].enc, b.data[i].imu));
    }
    CHECK_NEAR(o.theta, .00872664626, 1e-8); // 中间一拍的三角脉冲为 0.5°
    CHECK(q.take(b, ms(0)) && b.size == 0);
    for (int i = 0; i < 17; ++i) { q.encoder(e); q.imu(m); }
    CHECK(!q.take(b, ms(0)));
    CHECK(!q.take(b, ms(0)));
}

TEST(chassis_still_bias_projected_yaw) {
    using namespace motion::odom_v2;
    for (int fault = 0; fault <= 6; ++fault) {
        Odom o;
        StillStart init;
        motion::EncoderMsg e{};
        motion::ImuMsg m{};
        m.accel[0] = 1152;
        m.accel[2] = 8110;
        m.gyro[0] = -204; m.gyro[1] = -99; m.gyro[2] = -33;
        o.gyro_bias_dps = -.4;
        o.theta = 0.;
        auto state = StillStart::State::collecting;
        for (unsigned i = 0; i <= 200 && state == StillStart::State::collecting; ++i) {
            e.ts_us = m.ts_us = 5000*i - 100000u;
            if (fault == 1 && i == 40) e.tot[1] = 4;
            if (fault == 2) m.accel[2] = 0;
            if (fault == 3) m.accel[1] = i%2 ? 300 : -300;
            if (fault == 4) m.gyro[2] = 10;
            if (fault == 5 && i == 25) e.ts_us = m.ts_us = e.ts_us + 30000;
            if (fault == 6) m.gyro[0] = i%2 ? 100 : -100;
            state = init.feed(o, e, m);
        }
        if (fault) { CHECK(state == StillStart::State::invalid); continue; }
        CHECK(state == StillStart::State::ready);
        CHECK(o.update(e,m));
        for (int i = 0; i < 200; ++i) {
            e.ts_us += 5000; m.ts_us = e.ts_us;
            CHECK(o.update(e,m));
        }
        CHECK_NEAR(o.theta, 0., 1e-9);
        // 绕固定竖轴转 100°/s，倾斜安装使传感器 Z 分量只有约 99°/s。
        m.gyro[0] += 921; m.gyro[2] += 6485;
        m.accel[1] = 3000; // 运动加速度不应旋转投影轴
        for (int i = 0; i < 201; ++i) {
            if (i == 200) { m.gyro[0] -= 921; m.gyro[2] -= 6485; }
            e.ts_us += 5000; m.ts_us = e.ts_us;
            CHECK(o.update(e,m));
        }
        CHECK_NEAR(o.theta, 1.745329252, .0002);
    }
}

TEST(chassis_exact_arc_with_offset_pods) {
    motion::odom_v2::Odom o;
    o.x = o.y = o.theta = 0.;
    o.forward_channel = 1;
    o.forward_scale = .00005;
    o.right_scale = -.00005;
    o.right_arm_m = .02 / (3.141592653589793 / 2.);
    motion::EncoderMsg e{};
    motion::ImuMsg m{};
    m.gyro[2] = 29475; // 450°/s，200ms 划四分之一圆
    CHECK(o.update(e,m));
    e.ts_us = m.ts_us = 200000u;
    e.tot[1] = 2000; e.tot[0] = -400;
    CHECK(o.update(e,m));
    CHECK_NEAR(o.x, .2 / 3.141592653589793, 1e-8);
    CHECK_NEAR(o.y, .2 / 3.141592653589793, 1e-8);
}

TEST(v2_status_layout_and_roundtrip) {
    motion::StatusMsg in{};
    in.version = 2; in.state = motion::STATE_ARMED; in.faults = 0x0001;
    in.token = 0x0A0B0C0Du; in.boot_id = 0xDEADBEEFu; in.age_us = 0x00011111u;
    in.last_seq = 0x1234; in.capabilities = 0x07; in.reserved = 0;
    in.rejected = 0; in.rx_errors = 0; in.stop_epoch = 1;
    in.wheel[0] = 50; in.wheel[1] = -50; in.wheel[2] = 0; in.wheel[3] = 0;
    uint8_t payload[motion::STATUS_PAYLOAD_LEN];
    CHECK(motion::packStatus(in, payload) == motion::STATUS_PAYLOAD_LEN);
    CHECK(payload[0] == 2);                                  // version
    CHECK(payload[1] == motion::STATE_ARMED);                // state
    CHECK(payload[2] == 0x01 && payload[3] == 0x00);         // faults LE
    CHECK(payload[4] == 0x0D && payload[5] == 0x0C && payload[6] == 0x0B && payload[7] == 0x0A); // token LE
    CHECK(payload[32] == 50 && payload[33] == 0);            // wheel[0]=50
    CHECK(payload[34] == 0xCE && payload[35] == 0xFF);       // wheel[1]=-50 → 0xFFCE LE

    uint8_t frame[motion::FRAME_MAX];
    const size_t l = motion::buildFrame(motion::TYPE_STATUS, 9, payload, sizeof(payload), frame);
    motion::FrameParser p;
    CHECK(p.feed(frame, l) == 1);
    CHECK(p.lastType == motion::TYPE_STATUS);
    motion::StatusMsg out{};
    motion::unpackStatus(p.lastPayload, out);
    CHECK(out.state == in.state && out.token == in.token && out.faults == in.faults);
    for (int i = 0; i < 4; ++i) CHECK(out.wheel[i] == in.wheel[i]);
}

// ================= 主入口 =================

int main() {
    std::printf("=== motion_test：基础模块单元测试 ===\n");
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
