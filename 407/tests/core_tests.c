#include "safety.h"
#include "pd42.h"
#include "mpu6050.h"
#include "encoder.h"
#include "odom.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#define CHECK(x)                                                                                   \
    do {                                                                                           \
        if (!(x)) {                                                                                \
            fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x);                                \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
static unsigned checks;
static WireFrame control(uint8_t op, uint32_t token) {
    WireFrame f;
    memset(&f, 0, sizeof(f));
    f.type = MSG_CONTROL;
    f.len = 8;
    f.data[0] = op;
    f.data[1] = LINK_VERSION;
    wire_put32(f.data + 4, token);
    return f;
}
static WireFrame command(uint32_t token, uint16_t seq, int16_t speed) {
    WireFrame f;
    unsigned i;
    memset(&f, 0, sizeof(f));
    f.type = MSG_SESSION_CMD;
    f.len = 20;
    f.seq = seq;
    wire_put32(f.data, token);
    f.data[4] = 1;
    for (i = 0; i < 4; i++)
        wire_put16(f.data + 6 + 2 * i, (uint16_t)speed);
    return f;
}
static void arm(Safety *s, uint32_t now) {
    WireFrame f = control(CONTROL_HELLO, 0);
    CHECK(safety_receive(s, &f, now, 0));
    f = command(s->token, 65535u, 0);
    CHECK(safety_receive(s, &f, now, 0));
    f = control(CONTROL_ARM, s->token);
    CHECK(safety_receive(s, &f, now, 0));
    CHECK(s->state == SAFE_ARMED);
}
static void test_safety(void) {
    Safety s;
    WireFrame f;
    uint32_t old_token;
    unsigned i;
    safety_init(&s, 123);
    CHECK(s.state == SAFE_DISARMED);
    CHECK(!s.token);
    f = command(123, 1, 20);
    CHECK(!safety_receive(&s, &f, 0, 0));
    f = control(CONTROL_HELLO, 0);
    CHECK(safety_receive(&s, &f, 10, 0));
    old_token = s.token;
    f = control(CONTROL_ARM, s.token);
    CHECK(!safety_receive(&s, &f, 10, 0));
    f = command(s.token, 1, 1);
    CHECK(!safety_receive(&s, &f, 20, 0));
    f = command(s.token, 1, 0);
    CHECK(safety_receive(&s, &f, 20, 0));
    f = control(CONTROL_ARM, s.token);
    CHECK(!safety_receive(&s, &f, 100021, 0));
    CHECK(!s.have_zero);
    CHECK(!safety_receive(&s, &f, 21, 0)); /* full clock turn cannot revive the zero */
    f = control(CONTROL_DISARM, 0);
    CHECK(safety_receive(&s, &f, 100022, 0));
    arm(&s, 200000);
    CHECK(old_token != s.token);
    f = command(s.token, 0, 100);
    CHECK(safety_receive(&s, &f, 210000, 0)); /* u16 rollover */
    CHECK(s.wheel[0] == 100);
    CHECK(!safety_receive(&s, &f, 220000, 0)); /* duplicate */
    f.seq = 65534;
    CHECK(!safety_receive(&s, &f, 230000, 0));
    f.seq = 32768;
    CHECK(!safety_receive(&s, &f, 230001, 0));
    f = command(old_token, 1, 100);
    CHECK(!safety_receive(&s, &f, 240000, 0));
    f = command(s.token, 1, 4001);
    CHECK(!safety_receive(&s, &f, 240001, 0));
    f = command(s.token, 1, 100);
    f.data[14] = 1;
    CHECK(!safety_receive(&s, &f, 240002, 0));
    f = command(s.token, 1, 100);
    f.len = 19;
    CHECK(!safety_receive(&s, &f, 240003, 0));
    safety_tick(&s, 409999);
    CHECK(s.state == SAFE_ARMED);
    f = command(s.token, 1, 100);
    CHECK(!safety_receive(&s, &f, 410000, 0)); /* late frame cannot revive */
    CHECK(s.state == SAFE_FAULT && (s.faults & FAULT_TIMEOUT));
    for (i = 0; i < 4; i++)
        CHECK(!s.wheel[i]);
    f = control(CONTROL_HELLO, 0);
    CHECK(!safety_receive(&s, &f, 420000, 0));
    f = control(CONTROL_CLEAR, 0);
    CHECK(!safety_receive(&s, &f, 420000, FAULT_RX));
    CHECK(safety_receive(&s, &f, 420001, 0));
    CHECK(s.state == SAFE_DISARMED);
    arm(&s, 0xffffff00u);
    safety_tick(&s, 0xffffff00u + 199999u);
    CHECK(s.state == SAFE_ARMED);
    safety_tick(&s, 0xffffff00u + 200000u);
    CHECK(s.state == SAFE_FAULT);
    f = control(CONTROL_CLEAR, 0);
    CHECK(safety_receive(&s, &f, 250000, 0));
    arm(&s, 250001);
    f = command(999, 500, 0);
    f.data[4] = 0;
    CHECK(safety_receive(&s, &f, 250002, 0));
    CHECK(s.state == SAFE_DISARMED);
    f.type = MSG_CMD;
    f.len = 16;
    memset(f.data, 0, 16);
    f.data[0] = 1;
    CHECK(!safety_receive(&s, &f, 250003, 0));
    f.data[0] = 0;
    CHECK(safety_receive(&s, &f, 250004, 0));
    f = control(CONTROL_HELLO, 0);
    f.data[2] = 1;
    CHECK(!safety_receive(&s, &f, 250005, 0));
    arm(&s, 260000);
    safety_fault(&s, FAULT_CAN);
    CHECK(s.state == SAFE_FAULT && s.token == 0);
    safety_status(&s, &f, 260001, CAP_BENCH, 7);
    CHECK(f.len == 40 && f.data[18] == CAP_BENCH && wire_u32(f.data + 24) == 7);
    f = control(CONTROL_CLEAR, 0);
    CHECK(!safety_receive(&s, &f, 260002, FAULT_PLATFORM));
    CHECK(s.state == SAFE_FAULT);
    ++checks;
}
static void test_wire(void) {
    WireParser p = {0};
    WireFrame f = command(0x12345678, 73, -123), out;
    uint8_t b[72];
    size_t n, i;
    unsigned seed = 17;
    CHECK(wire_crc((const uint8_t *)"123456789", 9) == 0x29b1);
    n = wire_encode(b, &f);
    CHECK(n == 28);
    for (i = 0; i < n; i++)
        CHECK(wire_feed(&p, b[i], &out) == (i == n - 1));
    CHECK(out.seq == 73 && wire_u32(out.data) == 0x12345678 &&
          (int16_t)wire_u16(out.data + 6) == -123);
    b[n - 1] ^= 1;
    for (i = 0; i < n; i++)
        CHECK(!wire_feed(&p, b[i], &out));
    CHECK(p.errors);
    (void)wire_feed(&p, 0xaa, &out);
    (void)wire_feed(&p, 0x55, &out);
    (void)wire_feed(&p, 0, &out);
    (void)wire_feed(&p, 255, &out);
    memset(&p, 0, sizeof(p));
    /* 300k deterministic arbitrary bytes followed by valid frames; ASan bounds. */
    for (i = 0; i < 300000; i++) {
        seed = 1664525u * seed + 1013904223u;
        (void)wire_feed(&p, (uint8_t)(seed >> 24), &out);
        CHECK(p.used <= 72);
    }
    memset(&p, 0, sizeof(p));
    b[n - 1] ^= 1;
    (void)wire_feed(&p, 0xaa, &out); /* overlapping header */
    for (i = 0; i < n; i++)
        CHECK(wire_feed(&p, b[i], &out) == (i == n - 1));
    for (i = 0; i <= 64; i++) {
        f.len = (uint8_t)i;
        n = wire_encode(b, &f);
        memset(&p, 0, sizeof(p));
        for (size_t j = 0; j < n; j++)
            CHECK(wire_feed(&p, b[j], &out) == (j == n - 1));
    }
    f.len = 65;
    CHECK(!wire_encode(b, &f));
    ++checks;
}
typedef struct {
    int status, sends, aborts;
    uint8_t len[4], bytes[32];
    unsigned used;
} FakeCAN;
static int send_can(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    FakeCAN *f = ctx;
    CHECK(id == 0x1001 && f->sends < 4);
    f->len[f->sends++] = n;
    memcpy(f->bytes + f->used, p, n);
    f->used += n;
    return 0;
}
static int poll_can(void *ctx, int mb) {
    CHECK(mb == 0);
    return ((FakeCAN *)ctx)->status;
}
static void abort_can(void *ctx, int mb) {
    CHECK(mb == 0);
    ++((FakeCAN *)ctx)->aborts;
}
static void test_pd42(void) {
    PD42Request r;
    PD42Transaction t;
    FakeCAN fake = {0};
    PD42Bus b = {&fake, send_can, poll_can, abort_can};
    uint8_t ack[] = {0xc5, 1, 0xf1, 1, 0xb8, 0x5c};
    uint32_t p, i, d;
    const uint8_t speed[] = {0xc5, 1, 0xf1, 0, 100, 0x44, 0x16, 0, 0, 0x75, 0x5c};
    const uint8_t pid[] = {0xc5, 1, 0x26, 1, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0, 0, 0xf4, 0x5c};
    CHECK(pd42_speed(&r, 1, 600, 100));
    CHECK(r.len == 11 && !memcmp(r.bytes, speed, 11));
    CHECK(!pd42_speed(&r, 1, NAN, 0));
    CHECK(!pd42_speed(&r, 1, INFINITY, 0));
    CHECK(!pd42_speed(&r, 1, 0, 0));
    CHECK(!pd42_speed(&r, 1, 6001, 0));
    CHECK(!pd42_speed(&r, 1, 60, 201));
    CHECK(pd42_speed(&r, 255, -600, 100));
    CHECK(r.bytes[1] == 255 && r.bytes[3] == 1);
    CHECK(!pd42_speed(&r, 0, 600, 100));
    CHECK(pd42_speed(&r, 1, 600, 100));
    pd42_transaction_init(&t, b, 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 1);
    CHECK(fake.sends == 1);
    pd42_tick(&t, 2);
    CHECK(fake.sends == 1 && t.state == PD42_TX); /* Pending */
    pd42_receive(&t, 1, 1, 0, ack, 6, 3);
    CHECK(t.state == PD42_TX); /* premature ACK */
    fake.status = 1;
    pd42_tick(&t, 4);
    pd42_tick(&t, 5);
    CHECK(fake.sends == 2 && fake.len[0] == 8 && fake.len[1] == 3);
    CHECK(!memcmp(fake.bytes, speed, 11));
    pd42_tick(&t, 6);
    CHECK(t.state == PD42_ACK);
    pd42_receive(&t, 2, 1, 0, ack, 6, 7);
    CHECK(t.state == PD42_ACK);
    pd42_receive(&t, 1, 0, 0, ack, 6, 7);
    CHECK(t.state == PD42_ACK);
    ack[4] ^= 1;
    pd42_receive(&t, 1, 1, 0, ack, 6, 8);
    CHECK(t.state == PD42_ACK);
    ack[4] ^= 1;
    pd42_receive(&t, 1, 1, 0, ack, 6, 9000);
    CHECK(t.state == PD42_OK);
    CHECK(!pd42_begin(&t, 0x1001, 1, &r, 10999));
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 11000));
    fake.status = 0;
    pd42_tick(&t, 11001);
    pd42_tick(&t, 14000);
    CHECK(t.state == PD42_ERROR && fake.aborts == 1);
    CHECK(!pd42_begin(&t, 0x1001, 1, &r, 50000)); /* no implicit retry */
    memset(&fake, 0, sizeof(fake));
    pd42_transaction_init(&t, b, 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 0);
    pd42_cancel(&t, 1);
    CHECK(fake.aborts == 1);
    CHECK(pd42_speed_mode(&r, 1) && r.bytes[4] == 0x29);
    CHECK(pd42_enable(&r, 1, 1) && r.bytes[3] == 0 && r.bytes[4] == 0xc0);
    CHECK(pd42_enable(&r, 1, 0) && r.bytes[3] == 1 && r.bytes[4] == 0xc1);
    CHECK(pd42_brake(&r, 1) && r.bytes[3] == 0xc2);
    CHECK(pd42_read_pid(&r, 1) && r.len == 5 && r.reply_len == 18);
    CHECK(pd42_reply_pid(pid, &p, &i, &d) && p == 3 && i == 4 && d == 0);
    CHECK(pd42_write_pid(&r, 1, 0x12345678, 0, 0xffffffffu));
    CHECK(r.len == 17 && r.bytes[3] == 0x12 && r.bytes[14] == 0xff);
    CHECK(pd42_read_rpm(&r, 1) && r.reply_len == 8);
    ++checks;
}
static uint32_t deliver_tx(PD42Transaction *t, FakeCAN *fake, const PD42Request *r) {
    uint32_t now;
    memset(fake, 0, sizeof(*fake));
    fake->status = 1;
    CHECK(pd42_begin(t, 0x1001, 1, r, 0));
    for (now = 0; now < 1000 && t->state == PD42_TX; now += 100)
        pd42_tick(t, now);
    CHECK(t->state == PD42_ACK);
    return now;
}
static void test_pd42_replies(void) {
    PD42Transaction t;
    PD42Request r;
    FakeCAN fake = {0};
    PD42Bus bus = {&fake, send_can, poll_can, abort_can};
    uint32_t now, p, i, d;
    const uint8_t pid[] = {0xc5, 1, 0x26, 1, 0, 0, 0, 3, 0, 0, 0, 4, 0, 0, 0, 0, 0xf4, 0x5c};
    const uint8_t wrong_echo[] = {0xc5, 1, 0xfa, 1, 1, 0xc2, 0x5c};
    const uint8_t rpm[] = {0xc5, 1, 0x29, 1, 0xff, 0xe1, 0xd0, 0x5c};
    CHECK(pd42_read_pid(&r, 1));
    pd42_transaction_init(&t, bus, 0);
    now = deliver_tx(&t, &fake, &r);
    pd42_receive(&t, 1, 1, 0, pid, 8, now++);
    pd42_receive(&t, 1, 1, 0, pid + 8, 8, now++);
    CHECK(t.state == PD42_ACK);
    pd42_receive(&t, 1, 1, 0, pid + 16, 2, now++);
    CHECK(t.state == PD42_OK && pd42_reply_pid(t.reply, &p, &i, &d));
    CHECK(p == 3 && i == 4 && d == 0);
    CHECK(pd42_enable(&r, 1, 1));
    pd42_transaction_init(&t, bus, 0);
    now = deliver_tx(&t, &fake, &r);
    pd42_receive(&t, 1, 1, 0, wrong_echo, 7, now);
    CHECK(t.state == PD42_ERROR);
    CHECK(pd42_read_rpm(&r, 1));
    pd42_transaction_init(&t, bus, 0);
    now = deliver_tx(&t, &fake, &r);
    pd42_receive(&t, 1, 1, 1, rpm, 8, now); /* RTR cannot be an ACK */
    CHECK(t.state == PD42_ACK);
    pd42_receive(&t, 1, 1, 0, rpm, 8, now + 1);
    CHECK(t.state == PD42_OK && pd42_reply_rpm(t.reply) == -31);
    pd42_transaction_init(&t, bus, 0);
    (void)deliver_tx(&t, &fake, &r);
    pd42_receive(&t, 1, 1, 0, rpm, 8, 30000); /* late valid ACK */
    CHECK(t.state == PD42_ERROR);
    pd42_transaction_init(&t, bus, 0);
    memset(&fake, 0, sizeof(fake));
    fake.status = -1;
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 0);
    pd42_tick(&t, 1);
    CHECK(t.state == PD42_ERROR && fake.aborts == 1);
    ++checks;
}
typedef struct {
    uint8_t regs[256];
    int nack, wrong_who;
    unsigned writes;
} FakeIMU;
static int read_imu(void *ctx, uint8_t a, uint8_t reg, uint8_t *p, uint8_t n) {
    FakeIMU *f = ctx;
    CHECK(a == 0x68 || a == 0x69);
    if (f->nack)
        return 0;
    memcpy(p, f->regs + reg, n);
    if (reg == 0x75 && f->wrong_who)
        *p = 0x70;
    return 1;
}
static int write_imu(void *ctx, uint8_t a, uint8_t reg, uint8_t value) {
    FakeIMU *f = ctx;
    (void)a;
    if (f->nack)
        return 0;
    f->regs[reg] = value;
    ++f->writes;
    return 1;
}
static void test_imu(void) {
    FakeIMU f = {0};
    MPU6050 m;
    MPU6050Bus b = {&f, read_imu, write_imu};
    uint32_t now;
    unsigned k;
    f.regs[0x75] = 0x68;
    mpu6050_init(&m, b, 0x69, 0);
    CHECK(!mpu6050_tick(&m, 0));
    CHECK(f.writes == 1 && m.state == 1);
    CHECK(!mpu6050_tick(&m, 99999));
    now = 100000;
    for (k = 0; k < 6; k++) {
        CHECK(!mpu6050_tick(&m, now));
        now = m.deadline_us;
    }
    CHECK(f.regs[0x1b] == 8 && f.regs[0x1c] == 8 && f.regs[0x19] == 4 && f.regs[0x1a] == 3);
    f.regs[0x3a] = 1;
    f.regs[0x3b] = 0x20;
    f.regs[0x3d] = 0xff;
    f.regs[0x3e] = 0xff;
    f.regs[0x43] = 0x80;
    f.regs[0x44] = 0;
    f.regs[0x45] = 0;
    f.regs[0x46] = 0x83;
    CHECK(mpu6050_tick(&m, now));
    CHECK(m.valid && m.accel[0] == 8192 && m.accel[1] == -1 && m.gyro[0] == -32768 &&
          m.gyro[1] == 131);
    CHECK(m.sampled_us == now && m.seq == 1);
    f.regs[0x3a] = 0;
    CHECK(!mpu6050_tick(&m, now + 25000));
    CHECK(!m.valid);
    f.nack = 1;
    CHECK(!mpu6050_tick(&m, now + 30000));
    CHECK(m.errors == 1 && !m.valid);
    f.nack = 0;
    f.wrong_who = 1;
    CHECK(!mpu6050_tick(&m, m.deadline_us));
    CHECK(m.errors == 2);
    ++checks;
}
static void test_encoder(void) {
    Encoder e;
    CHECK(ENCODER_COUNTS_PER_REV / ENCODER_PPR_X1 == 4); /* 正交四倍频 */
    /* 32 位定时器：正反两个方向跨 0xFFFFFFFF 回绕 */
    encoder_init(&e, 0xfffffffeu, 0xffffffffu);
    CHECK(e.ready && !e.total);
    CHECK(encoder_update(&e, 5u) == 7);
    CHECK(encoder_update(&e, 0xfffffffcu) == -9);
    CHECK(e.total == -2);
    CHECK(!encoder_update(&e, 0xfffffffcu)); /* 重复读数不产生增量 */
    CHECK(e.total == -2);
    /* 16 位定时器（TIM4）：同样的回绕在 65536 处也必须连续 */
    encoder_init(&e, 65530u, 0xffffu);
    CHECK(encoder_update(&e, 3u) == 9);
    CHECK(encoder_update(&e, 65530u) == -9);
    CHECK(!e.total);
    /* 58mm 从动轮、4096 counts/rev：整圈 = π×58mm，残数不截断 */
    encoder_init(&e, 0, 0xffffffffu);
    CHECK(encoder_update(&e, 4096u) == 4096);
    CHECK(encoder_distance_um(&e) == ENCODER_UM_PER_REV);
    CHECK(encoder_update(&e, 8192u) == 4096);
    CHECK(encoder_distance_um(&e) == 2 * ENCODER_UM_PER_REV);
    CHECK(encoder_update(&e, 0u) == -8192);
    CHECK(!encoder_distance_um(&e));
    encoder_init(&e, 0, 0xffffffffu);
    CHECK(encoder_update(&e, 1u) == 1);
    CHECK(encoder_distance_um(&e) == ENCODER_UM_PER_REV / ENCODER_COUNTS_PER_REV); /* 44µm/计数 */
    /* 极端累计不溢出 int64 */
    encoder_init(&e, 0, 0xffffffffu);
    CHECK(encoder_update(&e, 0x7fffffffu) > 0);
    CHECK(encoder_distance_um(&e) > 0);
    ++checks;
}
static void test_odom(void) {
    /* 正交两轮：轮 0 在 x=+0.1 测 y 向，轮 1 在 y=+0.1 测 x 向。
     * c₀=+0.1、c₁=−0.1 —— 纯旋转时两个轮子必然读到相反符号。 */
    const OdomWheel w2[2] = {{0.10f, 0.00f, 0.0f, 1.0f}, {0.00f, 0.10f, 1.0f, 0.0f}};
    OdomWheel w3[3];
    OdomSolver s;
    OdomDelta d;
    float ds[3];
    unsigned k;

    CHECK(!odom_solver_init(&s, w2, 1)); /* 两轮才有两条方程，单独一轮无解 */
    CHECK(odom_solver_init(&s, w2, 2));
    CHECK(s.det > 0.999f && s.det < 1.001f); /* 正交 → 行列式 1 */
    /* 纯平移：Δsᵢ 直接就是该轮测到的方向分量 */
    ds[0] = 0.07f;
    ds[1] = -0.03f;
    CHECK(odom_solve(&s, ds, 0.0f, &d));
    CHECK(fabsf(d.dx + 0.03f) < 1e-5f && fabsf(d.dy - 0.07f) < 1e-5f);
    CHECK(d.residual_rms < 1e-5f);
    /* 纯原地转：位移必须是 0，转角项不能漏进平移 */
    ds[0] = 0.1f * 0.05f;
    ds[1] = -0.1f * 0.05f;
    CHECK(odom_solve(&s, ds, 0.05f, &d));
    CHECK(fabsf(d.dx) < 1e-6f && fabsf(d.dy) < 1e-6f);
    /* 方向不是单位向量 → 拒绝，不做静默归一化 */
    w3[0] = w2[0];
    w3[0].tx = 0.5f;
    CHECK(!odom_solver_init(&s, w3, 2));
    /* 两轮平行：不可观测，拒绝而不是给个看起来合理的数 */
    w3[0] = (OdomWheel){0.0f, 0.0f, 0.0f, 1.0f};
    w3[1] = (OdomWheel){0.1f, 0.0f, 0.0f, 1.0f};
    CHECK(!odom_solver_init(&s, w3, 2));
    /* 脏数据不能变成 NaN 位移继续传播 */
    CHECK(odom_solver_init(&s, w2, 2));
    ds[0] = NAN;
    CHECK(!odom_solve(&s, ds, 0.0f, &d));
    ds[0] = 0.0f;
    CHECK(!odom_solve(&s, ds, INFINITY, &d));
    /* 三轮过定：先给一致的运动（残差≈0），再把一路读数改错（残差变大 = 打滑指示） */
    w3[0] = (OdomWheel){0.10f, 0.00f, 0.0f, 1.0f};
    w3[1] = (OdomWheel){0.00f, 0.10f, 1.0f, 0.0f};
    w3[2] = (OdomWheel){-0.10f, 0.00f, 0.70710678f, 0.70710678f};
    CHECK(odom_solver_init(&s, w3, 3));
    for (k = 0; k < 3; k++) /* 用 Δx=0.01、Δy=−0.02、Δθ=0 反算各轮读数 */
        ds[k] = w3[k].tx * 0.01f + w3[k].ty * -0.02f;
    CHECK(odom_solve(&s, ds, 0.0f, &d));
    CHECK(fabsf(d.dx - 0.01f) < 1e-5f && fabsf(d.dy + 0.02f) < 1e-5f);
    CHECK(d.residual_rms < 1e-6f);
    ds[2] += 0.01f; /* 轮 2 多走了 10mm：算法不该假装没发生 */
    CHECK(odom_solve(&s, ds, 0.0f, &d));
    CHECK(d.residual_rms > 1e-3f);
    /* 计数 → 三角里程：整圈必须正好是 π×58mm，不能靠 44µm 累加漂移 */
    CHECK(encoder_counts_to_um(ENCODER_COUNTS_PER_REV) == ENCODER_UM_PER_REV);
    CHECK(encoder_counts_to_um(-ENCODER_COUNTS_PER_REV) == -ENCODER_UM_PER_REV);
    CHECK((float)encoder_counts_to_um(4096) * 1e-6f > 0.18221f);
    ++checks;
}
int main(void) {
    test_wire();
    test_safety();
    test_pd42();
    test_pd42_replies();
    test_imu();
    test_encoder();
    test_odom();
    printf("PASS: %u firmware groups (wire, safety, PD42 packets/transactions, MPU6050, encoder, "
           "odometry)\n",
           checks);
    return 0;
}
