#include "safety.h"
#include "axes.h"
#include "pd42.h"
#include "pd42_sched.h"
#include "drive.h"
#include "wheel_bench.h"
#include "can6_speed.h"
#include "imu660ra.h"
#include "encoder.h"
#include "servo.h"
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
static void test_axes(void) {
    Safety s;
    AxesTarget a = {0};
    AxesSample sample = {{-65000, 145000, 3271, 0, -119900}, 31, 31, 15, 8, 2, 0};
    WireFrame goal = {MSG_AXES_TARGET, 28, 0, {0}};
    WireFrame state = {0};
    safety_init(&s, 7);
    arm(&s, 10);
    wire_put32(goal.data, s.token);
    wire_put32(goal.data + 4, 1);
    wire_put32(goal.data + 8, (uint32_t)-65000);
    wire_put32(goal.data + 12, 145000);
    wire_put32(goal.data + 16, 3271);
    wire_put32(goal.data + 24, (uint32_t)-120000);

    /* The bench path must still reject axis commands even with a valid token. */
    CHECK(!safety_receive(&s, &goal, 123, 0));
    CHECK(s.rejected == 1 && s.last_cmd_us == 10 && s.wheel[0] == 0);
    CHECK(axes_receive(&a, &s, &goal));
    CHECK(a.id == 1 && a.goal[0] == -65000 && a.goal[4] == -120000);
    CHECK(!axes_receive(&a, &s, &goal));
    wire_put32(goal.data + 4, 2);
    wire_put32(goal.data + 8, 125000);
    wire_put32(goal.data + 24, 135001);
    CHECK(!axes_receive(&a, &s, &goal));
    CHECK(a.id == 1 && a.goal[0] == -65000);
    CHECK(axes_state(&state, &a, &s, 456, &sample));
    CHECK(state.type == MSG_AXES_STATE && state.len == 38);
    CHECK(wire_u32(state.data) == s.token && wire_u32(state.data + 4) == 1);
    CHECK(wire_u32(state.data + 8) == 456 && (int32_t)wire_u32(state.data + 28) == -119900);
    CHECK(state.data[34] == 15 && state.data[35] == 8 && state.data[36] == 2);
    safety_tick(&s, CMD_TIMEOUT_US + 10);
    CHECK(!axes_state(&state, &a, &s, CMD_TIMEOUT_US + 10, &sample));
    axes_sync(&a, &s);
    CHECK(a.id == 0 && a.token == 0);
    ++checks;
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
    f = command(s.token, 1, CMD_LIMIT_STEPS_S + 1);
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
    /* 解析器自身的长度上限。上面那条只证明了编码器会拒，走不到 wire_feed 的越界分支，
       所以这里绕开 wire_encode，直接灌一段声明 len=65 的原始字节。 */
    {
        uint8_t bad[9] = {0xaa, 0x55, MSG_CMD, 65, 0, 0, 0, 0, 0};
        memset(&p, 0, sizeof(p));
        for (i = 0; i < sizeof(bad); i++)
            CHECK(!wire_feed(&p, bad[i], &out));
        CHECK(p.errors);
    }
    ++checks;
}
typedef struct {
    int status, sends, aborts;
    uint8_t len[4], bytes[32];
    unsigned used;
    uint8_t busy[PD42_MAX_FRAGS]; /* 模拟三个 CAN 邮箱 */
} FakeCAN;
static int send_can(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    FakeCAN *f = ctx;
    int mb;
    CHECK((id == 0x1001 || id == 5 || id == 6) && f->sends < 4);
    for (mb = 0; mb < (int)PD42_MAX_FRAGS; ++mb)
        if (!f->busy[mb]) break;
    CHECK(mb < (int)PD42_MAX_FRAGS);
    f->busy[mb] = 1;
    f->len[f->sends++] = n;
    memcpy(f->bytes + f->used, p, n);
    f->used += n;
    return mb;
}
static int poll_can(void *ctx, int mb) {
    FakeCAN *f = ctx;
    CHECK(mb >= 0 && mb < (int)PD42_MAX_FRAGS && f->busy[mb]);
    if (f->status <= 0) return f->status;
    f->busy[mb] = 0;
    return 1;
}
static void abort_can(void *ctx, int mb) {
    FakeCAN *f = ctx;
    CHECK(mb >= 0 && mb < (int)PD42_MAX_FRAGS && f->busy[mb]);
    f->busy[mb] = 0;
    ++f->aborts;
}
static void test_pd42(void) {
    PD42Request r;
    PD42Transaction t;
    FakeCAN fake = {0};
    PD42Bus b = {&fake, send_can, poll_can, abort_can};
    uint8_t ack[] = {0xc5, 1, 0xf1, 1, 0xb8, 0x5c};
    uint32_t p, i, d;
    int16_t rpm = 99;
    uint8_t reading[] = {0xc5, 1, 0x29, 1, 0xff, 0xe1, 0xd1, 0x5c};
    CHECK(pd42_read_rpm(&r, 1));
    CHECK(r.len == 5u && !memcmp(r.bytes, "\xC5\x01\x29\xEF\x5C", r.len));
    CHECK(!pd42_probe_rpm_reply(reading, 7, 1, &rpm) && rpm == 99);
    CHECK(!pd42_probe_rpm_reply(reading, 8, 2, &rpm) && rpm == 99);
    CHECK(!pd42_probe_rpm_reply(reading, 8, 1, &rpm) && rpm == 99);
    reading[6] = 0xd0u;
    CHECK(pd42_probe_rpm_reply(reading, 8, 1, &rpm) == 1 && rpm == -31);
    CHECK(!pd42_probe_rpm_reply(reading, 8, 2, &rpm) && rpm == -31);
    {
        uint8_t positive[] = {0xc5, 1, 0x29, 1, 0, 0x1f, 0x0f, 0x5c};
        CHECK(pd42_probe_rpm_reply(positive, 8, 1, &rpm) == 1 && rpm == 31);
        --positive[3];
        --positive[6];
        CHECK(pd42_probe_rpm_reply(positive, 8, 1, &rpm) == -1 && rpm == 31);
    }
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
    /* 整帧一次排进两个邮箱，帧内间隔交给控制器，不再等上一片确认。 */
    CHECK(fake.sends == 2 && fake.len[0] == 8 && fake.len[1] == 3);
    CHECK(!memcmp(fake.bytes, speed, 11));
    CHECK(t.state == PD42_TX && t.pos == 0);
    pd42_tick(&t, 2);
    CHECK(t.state == PD42_TX); /* Pending */
    pd42_receive(&t, 1, 1, 0, ack, 6, 3);
    CHECK(t.state == PD42_TX); /* premature ACK */
    fake.status = 1;
    pd42_tick(&t, 4);
    CHECK(t.state == PD42_TX && t.pos == 8); /* 第一片完成 */
    pd42_tick(&t, 5);
    CHECK(t.state == PD42_ACK);              /* 第二片完成 */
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
    CHECK(t.state == PD42_ERROR && fake.aborts == 2);
    CHECK(t.failure == PD42_TX_TIMEOUT);
    CHECK(!pd42_begin(&t, 0x1001, 1, &r, 50000)); /* no implicit retry */
    /* 实车右后 F1 的首次入队晚了 3967 us。超期不能先发再撤销。
     * 顺便覆盖时钟回绕和 3 ms 的闭边界。 */
    {
        const uint32_t delays[] = {3967u, 3000u, 2999u};
        const uint32_t start = UINT32_MAX - 1000u;
        unsigned i;
        for (i = 0; i < sizeof(delays)/sizeof(delays[0]); ++i) {
            memset(&fake, 0, sizeof(fake));
            pd42_transaction_init(&t, b, start);
            CHECK(pd42_begin(&t, 0x1001, 1, &r, start));
            pd42_tick(&t, start + delays[i]);
            if (delays[i] >= 3000u) {
                CHECK(t.state == PD42_ERROR && t.failure == PD42_TX_TIMEOUT);
                CHECK(!fake.sends && !fake.aborts && !t.frags);
            } else {
                CHECK(t.state == PD42_TX && fake.sends == 2 && t.frags == 2);
                pd42_cancel(&t, start + delays[i]);
            }
        }
    }
    memset(&fake, 0, sizeof(fake));
    pd42_transaction_init(&t, b, 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 0);
    pd42_cancel(&t, 1);
    CHECK(fake.aborts == 2);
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
    CHECK(t.state == PD42_ERROR && t.failure == PD42_BAD_STATUS);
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
    CHECK(t.state == PD42_ERROR && t.failure == PD42_ACK_TIMEOUT);
    pd42_transaction_init(&t, bus, 0);
    memset(&fake, 0, sizeof(fake));
    fake.status = -1;
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 0);
    pd42_tick(&t, 1);
    CHECK(t.state == PD42_ERROR && fake.aborts == 1);
    CHECK(t.failure == PD42_TX_FAILED);
    ++checks;
}
static void test_pd42_early_reply_diag(void) {
    PD42Transaction t;
    PD42Request r;
    FakeCAN fake = {0};
    PD42Bus bus = {&fake, send_can, poll_can, abort_can};
    /* 现场两次首错的原始回包：分片中途驱动器判帧尾错误。 */
    const uint8_t tail_error[] = {0xc5, 1, 0xf1, 0xe3, 0x9c, 0x5c};
    CHECK(pd42_speed(&r, 1, 60, 100));
    pd42_transaction_init(&t, bus, 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 0);
    /* 两片在同一次调用里排进邮箱：帧内间隔不再由主循环周期决定。 */
    CHECK(fake.sends == 2 && t.frags == 2);
    CHECK(t.frag_sent_us[0] == 0 && t.frag_sent_us[1] == 0 && t.queued_end == 11);
    pd42_tick(&t, 500); /* 两个邮箱都还在发 */
    CHECK(t.state == PD42_TX && !t.frag_done_us[0]);
    /* 回包早到：状态还是 TX，判定行为不变（仍然丢弃），只留时序。 */
    pd42_receive(&t, 1, 1, 0, tail_error, 6, 600);
    CHECK(t.state == PD42_TX && t.early_count == 1 && t.early_state == PD42_TX);
    CHECK(t.early_us == 600 && t.early_sent == 11);
    fake.status = 1;
    pd42_tick(&t, 700);
    CHECK(t.frag_done_us[0] == 700 && t.pos == 8 && t.state == PD42_TX);
    pd42_tick(&t, 800);
    CHECK(t.frag_done_us[1] == 800 && t.pos == 11 && t.state == PD42_ACK);
    pd42_tick(&t, 30001); /* 30 ms 内没有第二包，仍按 ACK 超时收尾 */
    CHECK(t.state == PD42_ERROR && t.failure == PD42_ACK_TIMEOUT);
    CHECK(t.frags == 2 && t.frag_sent_us[1] == t.frag_sent_us[0]);
    ++checks;
}
typedef struct {
    uint8_t regs[256];
    int nack, wrong_who, no_18;
    unsigned writes;
} FakeIMU;
static int read_imu(void *ctx, uint8_t a, uint8_t reg, uint8_t *p, uint8_t n) {
    FakeIMU *f = ctx;
    CHECK(a == 0x18 || a == 0x19 || a == 0x68 || a == 0x69);
    if (f->nack || (f->no_18 && a == 0x18))
        return 0;
    memcpy(p, f->regs + reg, n);
    if (reg == 0x75 && f->wrong_who)
        *p = 0x12; /* 三个已知芯片 ID 都不是 */
    return 1;
}
static int write_imu(void *ctx, uint8_t a, uint8_t reg, uint8_t value) {
    FakeIMU *f = ctx;
    CHECK(a == 0x18 || a == 0x19 || a == 0x68 || a == 0x69);
    if (f->nack || (f->no_18 && a == 0x18))
        return 0;
    f->regs[reg] = value;
    ++f->writes;
    return 1;
}
static void test_imu660ra(void) {
    FakeIMU f = {0};
    Imu660Ra m;
    Imu660RaBus b = {&f, read_imu, write_imu};
    uint32_t now;
    unsigned k;
    f.regs[0x75] = 0x42;
    imu660ra_init(&m, b, 0);
    /* 探测：0x18 读回 ICM ID，只选路不写寄存器 */
    CHECK(!imu660ra_tick(&m, 0));
    CHECK(f.writes == 0 && m.state == 1 && m.address == 0x18 && m.whoami == 0x42);
    /* ICM 路径：软复位 → 确认 ID+低噪声 → ±500°/s → ±4g，每项校验回读 */
    CHECK(!imu660ra_tick(&m, 0));
    CHECK(f.writes == 1 && m.state == 2);
    CHECK(f.regs[0x11] == 0x01);
    CHECK(!imu660ra_tick(&m, 99999));
    now = 100000;
    for (k = 0; k < 3; k++) {
        CHECK(!imu660ra_tick(&m, now));
        now = m.deadline_us;
    }
    CHECK(f.regs[0x4e] == 0x0f && f.regs[0x4f] == 0x47 && f.regs[0x50] == 0x47);
    CHECK(m.state == 5);
    /* 陀螺启动等待窗口内不出样本；温度/加速度/陀螺同一次 14 字节连读拆包 */
    CHECK(!imu660ra_tick(&m, 199999));
    f.regs[0x2d] = 0x08;
    f.regs[0x1d] = 0x11; f.regs[0x1e] = 0x02; /* 温度原始值 0x1102 */
    f.regs[0x1f] = 0x20; f.regs[0x20] = 0x00; /* 加速度 x = +8192 */
    f.regs[0x21] = 0xff; f.regs[0x22] = 0xff; /* 加速度 y = -1 */
    f.regs[0x25] = 0x80; f.regs[0x26] = 0x00; /* 陀螺 x = -32768 */
    f.regs[0x27] = 0x00; f.regs[0x28] = 0x83; /* 陀螺 y = 131 */
    CHECK(imu660ra_tick(&m, m.deadline_us));
    CHECK(m.valid && m.accel[0] == 8192 && m.accel[1] == -1 && m.gyro[0] == -32768 &&
          m.gyro[1] == 131);
    CHECK(m.temperature == 0x1102 && m.seq == 1 && m.deadline_us == m.sampled_us + 5000u);
    /* ODR 200Hz：数据未就绪时先保 20ms 新鲜度，之后判失效 */
    f.regs[0x2d] = 0;
    CHECK(!imu660ra_tick(&m, m.deadline_us + 5000));
    CHECK(m.valid);
    CHECK(!imu660ra_tick(&m, m.deadline_us + 25000));
    CHECK(!m.valid);
    /* NACK 计一次错误，1s 后从第一个候选重新探测 */
    f.nack = 1;
    CHECK(!imu660ra_tick(&m, m.deadline_us));
    CHECK(m.errors == 1 && m.state == 0 && m.probe == 0);
    /* 全部候选都不对：探测耗尽同样计错并回到起点 */
    f.nack = 0;
    f.wrong_who = 1;
    for (k = 0; k < 4; k++)
        CHECK(!imu660ra_tick(&m, m.deadline_us));
    CHECK(m.errors == 2 && m.probe == 0 && m.state == 0);
    /* SDO 接高（0x18 不通）：跳过首个候选，落在 0x19 后正常初始化 */
    f.wrong_who = 0;
    f.no_18 = 1;
    CHECK(!imu660ra_tick(&m, m.deadline_us));
    CHECK(m.probe == 1 && m.state == 0);
    CHECK(!imu660ra_tick(&m, m.deadline_us));
    CHECK(m.state == 1 && m.address == 0x19 && f.regs[0x11] == 0x01);
    ++checks;
}
static void test_mpu6500(void) {
    FakeIMU f = {0};
    Imu660Ra m;
    Imu660RaBus b = {&f, read_imu, write_imu};
    uint32_t now;
    unsigned k;
    /* 备件实测 WHO_AM_I=0x70：MPU6500，寄存器布局与 6050 相同 */
    f.regs[0x75] = 0x70;
    imu660ra_init(&m, b, 0);
    CHECK(!imu660ra_tick(&m, 0));
    CHECK(m.state == 1 && m.address == 0x18 && m.whoami == 0x70);
    /* MPU 路径：复位 → 时钟 → DLPF/采样率/量程/中断，逐项校验回读 */
    CHECK(!imu660ra_tick(&m, 0));
    CHECK(f.regs[0x6b] == 0x80 && m.state == 2);
    CHECK(!imu660ra_tick(&m, 99999));
    now = 100000;
    for (k = 0; k < 6; k++) {
        CHECK(!imu660ra_tick(&m, now));
        now = m.deadline_us;
    }
    CHECK(f.regs[0x6b] == 0x01 && f.regs[0x1a] == 3 && f.regs[0x19] == 4 &&
          f.regs[0x1b] == 8 && f.regs[0x1c] == 8 && f.regs[0x38] == 1);
    CHECK(m.state == 8);
    /* 数据就绪后连读 0x3B 起 14 字节：加速度在前、温度居中、陀螺在后 */
    f.regs[0x3a] = 1;
    f.regs[0x3b] = 0x20;
    f.regs[0x3d] = 0xff;
    f.regs[0x3e] = 0xff;
    f.regs[0x41] = 0x11; f.regs[0x42] = 0x02; /* 温度原始值 0x1102 */
    f.regs[0x43] = 0x80;
    f.regs[0x44] = 0;
    f.regs[0x45] = 0;
    f.regs[0x46] = 0x83;
    CHECK(imu660ra_tick(&m, m.deadline_us));
    CHECK(m.valid && m.accel[0] == 8192 && m.accel[1] == -1 && m.gyro[0] == -32768 &&
          m.gyro[1] == 131);
    CHECK(m.temperature == 0x1102 && m.seq == 1 && m.deadline_us == m.sampled_us + 5000u);
    /* 未就绪 20ms 新鲜度语义一致 */
    f.regs[0x3a] = 0;
    CHECK(!imu660ra_tick(&m, m.deadline_us + 5000));
    CHECK(m.valid);
    CHECK(!imu660ra_tick(&m, m.deadline_us + 25000));
    CHECK(!m.valid);
    /* NACK 计一次错误 */
    f.nack = 1;
    CHECK(!imu660ra_tick(&m, m.deadline_us));
    CHECK(m.errors == 1 && m.state == 0);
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
    /* 16 位定时器（TIM3）：同样的回绕在 65536 处也必须连续 */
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
    /* 累计字段是模 2^32 的补码，正反向跨 i32 边界时不允许有符号溢出。 */
    CHECK(encoder_update(&e, 0x80000000u) == 1 && e.total == INT32_MIN);
    CHECK(encoder_update(&e, 0x7fffffffu) == -1 && e.total == INT32_MAX);
    encoder_init(&e, 0u, 0xffffu);
    e.total = INT32_MAX;
    CHECK(encoder_update(&e, 1u) == 1 && e.total == INT32_MIN);
    CHECK(encoder_update(&e, 0xffffu) == -2 && e.total == INT32_MAX - 1);
    ++checks;
}
typedef struct {
    uint32_t last_id;
    uint8_t len[8], bytes[64];
    unsigned sends;
    int status;
} SchedFake;
static int sched_send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    SchedFake *f = ctx;
    f->last_id = id;
    if (f->sends < 8u) {
        f->len[f->sends] = n;
        memcpy(f->bytes + f->sends * 8u, p, n);
    }
    ++f->sends;
    return 0;
}
static int sched_poll(void *ctx, int mb) {
    (void)mb;
    return ((SchedFake *)ctx)->status;
}
static void sched_abort(void *ctx, int mb) {
    (void)ctx;
    (void)mb;
}
/* 0x29 读转速回帧：帧头/地址/功能码/成功标志/转速大端/累加校验/帧尾 */
static void rpm_ack(uint8_t b[8], uint8_t addr, int16_t v) {
    b[0] = 0xc5;
    b[1] = addr;
    b[2] = 0x29;
    b[3] = 1;
    b[4] = (uint8_t)((uint16_t)v >> 8);
    b[5] = (uint8_t)((uint16_t)v & 0xffu);
    b[6] = (uint8_t)(b[0] + b[1] + b[2] + b[3] + b[4] + b[5]);
    b[7] = 0x5c;
}
/* 跑完一笔成功的读事务并收割，返回收割时刻 */
static uint32_t sched_one_ok(PD42Sched *s, SchedFake *f, uint8_t addr, int16_t rpm, uint32_t t) {
    uint8_t ack[8];
    pd42_sched_tick(s, t);
    pd42_sched_tick(s, t + 1u);
    pd42_sched_tick(s, t + 2u);
    CHECK(s->tx.state == PD42_ACK);
    CHECK(f->last_id == 0x1000u + addr); /* 下行 ID = 0x1000|地址 */
    rpm_ack(ack, addr, rpm);
    CHECK(pd42_sched_receive(s, 0x100u + addr, 1, 0, ack, 8, t + 3u));
    pd42_sched_tick(s, t + 3u);
    return t + 3u;
}
static void test_pd42_sched(void) {
    PD42Sched s;
    SchedFake fake = {0};
    PD42Bus bus = {&fake, sched_send, sched_poll, sched_abort};
    uint32_t t;
    unsigned k;
    fake.status = 1;
    pd42_sched_init(&s, bus, 0);
    CHECK(!s.count && s.in_flight == PD42_SCHED_NONE);
    pd42_sched_tick(&s, 0); /* 空调度不产生任何总线动作 */
    CHECK(!fake.sends);
    for (k = 0; k < 4u; k++) {
        CHECK(pd42_sched_add(&s, (uint8_t)(k + 1u), 0x101u + k) == (int)k);
        pd42_sched_set_job(&s, k, PD42_JOB_RPM);
    }
    CHECK(pd42_sched_add(&s, 9, 0x109u) == 4); /* 第 5 个节点没有任务，应被跳过 */
    CHECK(pd42_sched_add(&s, 0, 0x10au) < 0);  /* 地址 0 是广播，不允许 */
    /* 轮询顺序 1→2→3→4→回到 1：每次只允许一笔在途 */
    t = sched_one_ok(&s, &fake, 1, -31, 0);
    CHECK(s.node[0].rpm == -31 && (s.node[0].flags & PD42_NODE_RPM_VALID));
    CHECK(s.in_flight == PD42_SCHED_NONE);
    /* 2ms 事务间隔：刚收割完立刻 tick 不允许开下一笔 */
    pd42_sched_tick(&s, t + 1u);
    CHECK(s.in_flight == PD42_SCHED_NONE);
    t = sched_one_ok(&s, &fake, 2, 100, t + 2000u);
    CHECK(s.node[1].rpm == 100);
    /* 节点 3 不应答：事务超时后该节点锁存故障并让出总线 */
    pd42_sched_tick(&s, t + 2000u);
    CHECK(s.in_flight == 2);
    pd42_sched_tick(&s, t + 2001u);
    CHECK(fake.last_id == 0x1003u && fake.sends == 3);
    pd42_sched_tick(&s, t + 32000u); /* 事务从 4006 起算，30ms 后超时 */
    CHECK(s.node[2].flags & PD42_NODE_FAULT); /* 事务已被重建，故障只留在节点上 */
    CHECK(!(s.node[2].flags & PD42_NODE_RPM_VALID));
    CHECK(s.faults == 1 && s.in_flight == PD42_SCHED_NONE);
    /* 故障节点被跳过，下一笔轮到第 4 个节点；不是自动重试节点 3 */
    pd42_sched_tick(&s, t + 32001u);
    CHECK(s.in_flight == PD42_SCHED_NONE); /* 2ms 间隔仍未到 */
    pd42_sched_tick(&s, t + 34000u);
    CHECK(s.in_flight == 3);
    pd42_sched_tick(&s, t + 34001u);
    CHECK(fake.last_id == 0x1004u);
    CHECK(pd42_sched_add(&s, 8, 0x108u) == 5); /* 第 6 个仍可加 */
    CHECK(pd42_sched_add(&s, 10, 0x10au) < 0); /* 满 6 个后拒绝 */
    pd42_sched_clear_fault(&s, 2);
    CHECK(!s.node[2].flags);
    CHECK(s.ok == 2);
    ++checks;
}
static void test_servo(void) {
    /* 资料 2.1 公式（270° 版）：PWM = (角度/270)*1000 + 250 */
    CHECK(SERVO_PERIOD_COUNTS == 10000u); /* 20ms @ 500kHz 计数 */
    CHECK(servo_pwm_from_angle(0) == 250u);   /* 0.5ms */
    CHECK(servo_pwm_from_angle(135) == 750u); /* 1.5ms，中位 */
    CHECK(servo_pwm_from_angle(270) == 1250u);/* 2.5ms，满行程 */
    CHECK(servo_pwm_from_angle(45) == 416u);  /* 整数除法无残差 */
    CHECK(servo_pwm_from_angle(1) == 253u);   /* 250+1000/270=253 */
    CHECK(servo_pwm_from_angle(-10) == 250u); /* 越界截断 */
    CHECK(servo_pwm_from_angle(280) == 1250u);
    CHECK(servo_pwm_from_angle(999999) == 1250u);
    CHECK(servo_pwm_off() == 0u); /* 0 = 不输出脉冲 */
    ++checks;
}
static void test_pdxx_match(void) {
    PD42Request r;
    int32_t value = 0;
    uint8_t position[] = {0xc5, 1, 0x2a, 1, 0, 7, 0xd0, 0, 0xc8, 0x5c};
    /* PDxxS1 V1.0 §4.3.4、§4.3.15 示例：两种电流都是有符号 16 位。 */
    const uint8_t phase[] = {0xc5,1,0x23,1,0,0x6c,0x56,0x5c};
    const uint8_t stall[] = {0xc5,1,0x2e,1,5,0xdc,0xd6,0x5c};
    CHECK(pdxx_read_match(&r, 1, 0x23) && r.reply_len == sizeof(phase));
    CHECK(pdxx_read_match_reply(&r, phase, sizeof(phase), &value) == 1 && value == 108);
    CHECK(pdxx_read_match(&r, 1, 0x2e) && r.reply_len == sizeof(stall));
    CHECK(pdxx_read_match_reply(&r, stall, sizeof(stall), &value) == 1 && value == 1500);
    CHECK(!pdxx_read_match(&r, 1, 0x92));
    CHECK(pdxx_read_match(&r, 1, 0x2a));
    CHECK(r.len == 5u && r.reply_len == 10u && !memcmp(r.bytes, "\xc5\x01\x2a\xf0\x5c", 5));
    CHECK(!pdxx_read_match_reply(&r, position, 8, &value));
    CHECK(pdxx_read_match_reply(&r, position, 10, &value) == 1 && value == 512000);
    position[4] = position[5] = position[6] = position[7] = 0xff;
    position[8] = 0xed;
    CHECK(pdxx_read_match_reply(&r, position, 10, &value) == 1 && value == -1);
    CHECK(pdxx_read_match(&r, 5, 0x96) && r.reply_len == 7u);
    CHECK(pdxx_position_mode(&r, 5) && r.bytes[2] == 0x62 && r.bytes[3] == 0);
    /* 0x62 工作模式 7 = 回零模式，执行条件须另行实测。 */
    CHECK(pdxx_set_mode(&r, 5, 7) && r.bytes[2] == 0x62 && r.bytes[3] == 7 && r.reply_len == 7u);
    CHECK(!pdxx_set_mode(&r, 5, 8));
    /* 0x95 回包 10 B：结果 + 回显超时时间；按 7 B 收会永远 TIMEOUT。 */
    CHECK(pdxx_set_timeout(&r, 5, 11000) && r.bytes[2] == 0x95 && r.reply_len == 10u);
    CHECK(r.len == 9u && r.bytes[5] == 0x2a && r.bytes[6] == 0xf8);
    CHECK(pdxx_position(&r, 1, 0, 100, 2000, 512000));
    CHECK(r.len == 13u && r.reply_len == 6u);
    CHECK(!memcmp(r.bytes, "\xc5\x01\xf2\x00\x64\x07\xd0\x00\x07\xd0\x00\xca\x5c", 13));
    CHECK(!pdxx_position(&r, 5, 2, 100, 60, 51200));
    CHECK(!pdxx_home_config(&r, 5, 1, 0, 10));
    CHECK(pdxx_home_config(&r, 5, 2, 0, 10) && r.bytes[2] == 0x91 && r.reply_len == 14u);
    CHECK(!pdxx_home_config_ma(&r, 6, 2, 0, 25, 3001));
    CHECK(pdxx_home_config_ma(&r, 6, 2, 0, 25, 3000) && r.bytes[9] == 11 && r.bytes[10] == 184);
    CHECK(!pdxx_home_trigger(&r, 5, 3));
    CHECK(pdxx_home_trigger(&r, 5, 2) && r.bytes[2] == 0x92);
    CHECK(pdxx_home_abort(&r, 5) && r.bytes[2] == 0x93);
    ++checks;
}

static void test_wheel_bench(void) {
    PD42Request r;
    WheelBench w = {0};
    CHECK(!wheel_request(&w, &r, 0));
    w.phase = WHEEL_BASELINE;
    CHECK(wheel_request(&w, &r, 0) && r.bytes[1] == 1 && r.bytes[2] == 0x29);
    wheel_result(&w, 1, 0, 1000);
    CHECK(wheel_request(&w, &r, 1000) && r.bytes[2] == 0xfa && r.bytes[3] == 1);
    wheel_result(&w, 1, 0, 2000);
    CHECK(wheel_request(&w, &r, 2000) && r.bytes[2] == 0x62 && r.bytes[3] == 1);
    wheel_result(&w, 1, 0, 3000);
    CHECK(wheel_request(&w, &r, 3000) && r.bytes[2] == 0xfa && r.bytes[3] == 0);
    wheel_result(&w, 1, 0, 4000);
    CHECK(wheel_request(&w, &r, 4000) && r.bytes[2] == 0xf1);
    w.spin_start = 4000;
    wheel_result(&w, 1, 0, 5000);
    CHECK(!wheel_request(&w, &r, 104999));
    CHECK(wheel_request(&w, &r, 105000) && r.bytes[2] == 0x29);
    wheel_result(&w, 1, 20, 105100);
    CHECK(w.observed && !w.failed);
    CHECK(wheel_request(&w, &r, 604000) && r.bytes[2] == 0xfa && r.bytes[3] == 1);
    wheel_result(&w, 1, 0, 605000);
    CHECK(w.phase == WHEEL_VERIFY && !wheel_request(&w, &r, 684999));
    wheel_result(&w, 1, 0, 685000);
    wheel_result(&w, 1, 0, 765000);
    CHECK(w.phase == WHEEL_DONE && w.stopped == 2u);
    CHECK(!wheel_request(&w, &r, 1000000));
    w = (WheelBench){0};
    w.phase = WHEEL_SPEED;
    wheel_bench_abort(&w, 100);
    CHECK(w.failed && wheel_request(&w, &r, 100) && r.bytes[2] == 0xfa && r.bytes[3] == 1);
    wheel_result(&w, 0, 0, 30100);
    CHECK(wheel_request(&w, &r, 30100) && r.bytes[2] == 0xfc);
    wheel_result(&w, 1, 0, 31000);
    CHECK(wheel_request(&w, &r, 31000) && r.bytes[2] == 0xfa && r.bytes[3] == 1);
    wheel_result(&w, 0, 0, 61000);
    CHECK(w.phase == WHEEL_DONE && !w.stopped);
    ++checks;
}

static void test_can6_speed(void) {
    static const int8_t target[] = {10, -12, 14, -16, 18, -20};
    static const int8_t four[] = {10, -12, 14, -16, 0, 0};
    static const int8_t invalid[] = {30, 0, 0, 0, 0, 0};
    static const uint8_t ack[] = {0xc5, 5, 0xf1, 1, 0xbc, 0x5c};
    Can6Speed s = {0};
    PD42Request r;
    PD42Transaction tx;
    FakeCAN fake = {0};
    PD42Bus bus = {&fake, send_can, poll_can, abort_can};
    unsigned issued = 0, stop_attempts = 0, brakes = 0;
    uint32_t now;
    CHECK(!can6_speed_start(&s, invalid, 0));
    CHECK(can6_speed_start(&s, target, 0));
    CHECK(!can6_speed_start(&s, target, 0));
    for (now = 0; now < 2500000u && s.phase != CS_DONE; now += 1000u) {
        if (can6_speed_should_stop(&s, 0, now))
            can6_speed_stop(&s, now);
        if (!can6_speed_request(&s, &r, now))
            continue;
        if (s.phase == CS_SPEED) {
            CHECK(r.bytes[2] == 0xf1 && r.bytes[3] == (target[s.motor] < 0));
            issued |= 1u << s.motor;
        }
        if (s.phase == CS_STOP) {
            CHECK(r.bytes[2] == 0xfa && r.bytes[3] == 1);
            stop_attempts |= 1u << s.motor;
        }
        if (s.phase == CS_BRAKE) {
            CHECK(r.bytes[2] == 0xfc);
            brakes |= 1u << s.motor;
        }
        can6_speed_result(&s, !(s.phase == CS_STOP && s.motor == 4),
                          s.phase == CS_SAMPLE ? target[s.motor] : 0, now);
    }
    CHECK(s.phase == CS_DONE && issued == 63u && stop_attempts == 63u);
    CHECK(s.observed == 63u && s.zero_twice == 63u && s.disabled == 63u);
    CHECK(s.failed == 16u && brakes == 16u);
    s = (Can6Speed){0};
    CHECK(can6_speed_start(&s, four, 0) && s.selected == 15u);
    CHECK(can6_speed_request(&s, &r, 0) && s.phase == CS_BASELINE);
    CHECK(can6_speed_should_stop(&s, 1, 0));
    can6_speed_result(&s, 0, 0, 1000u);
    CHECK(s.phase == CS_STOP && s.failed == 1u);

    fake.status = 1;
    pd42_transaction_init(&tx, bus, 0);
    CHECK(pd42_speed(&r, 5, -18, 100) && pdxx_begin_standard(&tx, 5, 1, &r, 0));
    for (now = 0; now < 1000u && tx.state == PD42_TX; now += 100u)
        pd42_tick(&tx, now);
    CHECK(tx.state == PD42_ACK && fake.sends == 2 && fake.len[0] == 8 && fake.len[1] == 3);
    CHECK(!memcmp(fake.bytes, r.bytes, r.len));
    pd42_receive(&tx, 1, 1, 0, ack, sizeof(ack), now);
    CHECK(tx.state == PD42_ACK);
    pd42_receive(&tx, 1, 0, 0, ack, sizeof(ack), now);
    CHECK(tx.state == PD42_OK);
    ++checks;
}

static void test_switch_home(uint8_t addr, uint8_t input, int stuck_high) {
    HomeAxis axis = {0};
    HomeConfig c = {addr, input, 1, 300, 10, 100};
    PD42Request next;
    PD42Transaction t;
    FakeCAN fake = {0};
    PD42Bus bus = {&fake, send_can, poll_can, abort_can};
    pd42_transaction_init(&t, bus, 0);
    CHECK(home_start(&axis, c, 0, &next));
    for (uint32_t ms = 0; ms <= 100; ms += 10) {
        uint32_t us = ms * 1000u;
        uint8_t reply[18] = {0xc5, addr, next.bytes[2], 1};
        uint8_t n = next.reply_len;
        fake = (FakeCAN){.status = 1};
        CHECK(pdxx_begin_standard(&t, addr, 1, &next, us));
        for (uint32_t i = 0; i < 8 && t.state == PD42_TX; ++i)
            pd42_tick(&t, us+i*500);
        CHECK(t.state == PD42_ACK && fake.used == next.len);
        if (reply[2] == 0x96) {
            int pin_high = stuck_high || ms < 50;
            reply[4] = pin_high ? 1 : 2;
        } else {
            CHECK(reply[2] == 0x91 && ms == 0 && fake.bytes[9] == 1 && fake.bytes[10] == 0x2c);
            memcpy(reply+4, fake.bytes+3, n-6);
        }
        for (unsigned i = 0; i < n-2u; ++i)
            reply[n-2] = (uint8_t)(reply[n-2]+reply[i]);
        reply[n-1] = 0x5c;
        for (unsigned i = 0; i < n; i += 8)
            pd42_receive(&t, 1, 0, 0, reply+i, (uint8_t)(n-i > 8 ? 8 : n-i), us+4100+i);
        CHECK(t.state == PD42_OK);
        int send = home_step(&axis, &t, ms+5, &next);
        if (axis.state == HOME_DONE) {
            CHECK(!send && !stuck_high && ms == 50);
            return;
        }
        CHECK(send);
        if (axis.state == HOME_FAULT) {
            CHECK(stuck_high && ms == 100 && next.bytes[2] == 0x93);
            return;
        }
    }
    CHECK(0);
}

static void test_drive(void) {
    PD42Request r;
    PD42Transaction t = {0};
    HomeAxis h = {0};
    HomeConfig c = {5, 2, 1, 300, 10, 5000};
    const uint8_t example[] = {0xc5,1,0xf2,0,100,7,0xd0,0,7,0xd0,0,0xca,0x5c};
    const uint8_t one_rev[] = {0,0,0xc8,0};
    CHECK(pdxx_position(&r, 1, 0, 100, 2000, 512000));
    CHECK(r.len == sizeof(example) && !memcmp(r.bytes, example, sizeof(example)));
    CHECK(drive_linear(&r, 5, DRIVE_LIFT, 97000, 0, 100, 100));
    CHECK(!memcmp(r.bytes+7, one_rev, 4));
    CHECK(drive_linear(&r, 6, DRIVE_EXTEND, 40000, 1, 150, 100));
    CHECK(r.bytes[3] == 1 && !memcmp(r.bytes+7, one_rev, 4));
    CHECK(!drive_linear(&r, 5, DRIVE_LIFT, 145001, 0, 100, 100));
    CHECK(!drive_linear(&r, 6, DRIVE_EXTEND, -1, 0, 100, 100));
    CHECK(drive_wheel(&r, 1, -3200, 100) && r.bytes[2] == 0xf1 && r.bytes[3] == 1);
    CHECK(drive_wheel(&r, 1, 5, 100) && r.bytes[2] == 0xfc);
    CHECK(!drive_wheel(&r, 1, 4001, 100));
    CHECK(pdxx_read_match(&r, 1, 0x30) && r.bytes[2] == 0x30 && r.reply_len == 7);
    CHECK(!pdxx_home_config(&r, 1, 1, 0, 10));
    CHECK(home_start(&h, c, 0, &r) && r.bytes[2] == 0x91 && r.bytes[3] == 2);
    CHECK(!home_start(&h, c, 1, &r));
    t.state = PD42_OK;
    t.reply[1] = 5;
    t.reply[2] = 0x91;
    t.reply[3] = 1;
    t.reply[4] = 2;
    t.reply[5] = 1;
    CHECK(home_step(&h, &t, 3, &r) && r.bytes[2] == 0x96);
    t.reply[2] = 0x96;
    {
        HomeAxis stale = h;
        CHECK(home_step(&stale, &t, 9, &r) && stale.state == HOME_FAULT && r.bytes[2] == 0x93);
        CHECK(!home_step(&stale, &t, 12, &r));
    }
    t.reply[4] = 1;
    CHECK(home_step(&h, &t, 9, &r) && h.state == HOME_POLL && r.bytes[2] == 0x96);
    {
        HomeAxis jam = h;
        t.reply[4] = 3;
        CHECK(home_step(&jam, &t, 12, &r) && jam.state == HOME_FAULT && r.bytes[2] == 0x93);
    }
    t.reply[4] = 2;
    CHECK(!home_step(&h, &t, 12, &r) && h.state == HOME_DONE);
    memset(&h, 0, sizeof(h));
    c.addr = 6;
    c.input = 3;
    CHECK(home_start(&h, c, UINT32_MAX-99, &r) && r.bytes[3] == 3);
    CHECK(!home_step(&h, NULL, 4899, &r));
    CHECK(home_step(&h, NULL, 4900, &r) && r.bytes[2] == 0x93 && h.state == HOME_FAULT);
    test_switch_home(5, 2, 0);
    test_switch_home(6, 3, 0);
    test_switch_home(5, 2, 1);
    ++checks;
}

int main(void) {
    test_wire();
    test_safety();
    test_axes();
    test_pd42();
    test_pdxx_match();
    test_wheel_bench();
    test_can6_speed();
    test_drive();
    test_pd42_replies();
    test_pd42_early_reply_diag();
    test_imu660ra();
    test_mpu6500();
    test_encoder();
    test_pd42_sched();
    test_servo();
    printf("PASS: %u firmware groups (wire, safety, axes, PD42 packets/transactions, IMU660RA, encoder, "
           "PD42 bus scheduling, servo PWM)\n",
           checks);
    return 0;
}
