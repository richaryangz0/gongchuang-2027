#include "wheel_group.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

typedef struct {
    uint8_t packet[18], used, fail_node, moving_node;
    uint8_t busy[3]; /* 三个 CAN 邮箱：整帧一次排满，允许两片同时在途 */
    unsigned modes, enables, disables, speeds, aborts, brakes, reject_disable;
    int16_t moving_rpm; /* moving_node 的转速回包，默认 0 表示静止 */
    uint32_t rpm_bits[4];
} BusFixture;

static int busy_any(const BusFixture *b) { return b->busy[0] || b->busy[1] || b->busy[2]; }

static int send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    BusFixture *b = ctx;
    int mb;
    CHECK(id >= 0x1001 && id <= 0x1004 && b->used + n <= sizeof(b->packet));
    for (mb = 0; mb < 3; ++mb)
        if (!b->busy[mb]) break;
    CHECK(mb < 3);
    b->busy[mb] = 1;
    memcpy(b->packet+b->used, p, n);
    b->used = (uint8_t)(b->used+n);
    if (b->used == n)
        CHECK(b->packet[1] == id-0x1000);
    return mb;
}

static int poll(void *ctx, int mailbox) {
    BusFixture *b = ctx;
    CHECK(mailbox >= 0 && mailbox < 3 && b->busy[mailbox]);
    b->busy[mailbox] = 0;
    return 1;
}

static void abort_tx(void *ctx, int mailbox) {
    BusFixture *b = ctx;
    CHECK(mailbox >= 0 && mailbox < 3 && b->busy[mailbox]);
    b->busy[mailbox] = 0;
    if (!busy_any(b))
        b->used = 0;
    ++b->aborts;
}

static void pump(WheelGroup *g, Safety *s, BusFixture *b, uint32_t now) {
    uint8_t ack[8] = {0xc5};
    unsigned i, len = 6, tries;
    /* 整帧可能同时占两个邮箱，需要多拍才能把一笔事务推完。 */
    for (tries = 0; tries < 4u && g->tx.state != PD42_ACK; ++tries)
        wheel_group_tick(g, s, now);
    if (g->tx.state != PD42_ACK)
        return;
    CHECK(b->used == g->tx.request.len && !busy_any(b));
    ack[1] = b->packet[1];
    ack[2] = b->packet[2];
    ack[3] = ack[1] == b->fail_node && ack[2] == 0xf1 ? 0xe6 : 1;
    switch (ack[2]) {
    case 0xfc: ++b->brakes; break;
    case 0x29:
        len = 8;
        if (ack[1] == b->moving_node) {
            ack[4] = (uint8_t)((uint16_t)b->moving_rpm >> 8);
            ack[5] = (uint8_t)((uint16_t)b->moving_rpm & 0xffu);
        }
        break;
    case 0xf1: {
        uint32_t bits = 0;
        ++b->speeds;
        for (i = 5; i < 9; ++i)
            bits = (bits << 8) | b->packet[i];
        b->rpm_bits[ack[1]-1] = bits | (b->packet[3] ? 0x80000000u : 0u);
        break;
    }
    case 0x62: ++b->modes; len = 7; ack[4] = b->packet[3]; break;
    case 0xfa:
        len = 7;
        ack[4] = b->packet[3];
        if (ack[4]) {
            ++b->disables;
            if (ack[1] == b->reject_disable)
                ack[3] = 0xe6;
        }
        else ++b->enables;
        break;
    default: CHECK(0);
    }
    for (i = 0; i < len-2; ++i)
        ack[len-2] = (uint8_t)(ack[len-2]+ack[i]);
    ack[len-1] = 0x5c;
    b->used = 0;
    wheel_group_receive(g, s, 1, 1, 0, ack, (uint8_t)len, now);
}

static void ctl(Safety *s, unsigned op, uint32_t token, uint32_t now) {
    WireFrame f = {0};
    f.type = MSG_CONTROL;
    f.len = 8;
    f.data[0] = (uint8_t)op;
    f.data[1] = 2;
    wire_put32(f.data+4, token);
    CHECK(safety_receive(s, &f, now, 0));
}

static void wheel_cmd(Safety *s, uint16_t seq, uint32_t now, int movement) {
    const int16_t speeds[4] = {3200, -1600, 800, -400};
    WireFrame f = {0}, decoded;
    WireParser parser = {0};
    uint8_t bytes[WIRE_MAX_PAYLOAD+8];
    unsigned i;
    size_t n;
    f.type = MSG_SESSION_CMD;
    f.len = 20;
    f.seq = seq;
    wire_put32(f.data, s->token);
    f.data[4] = 1;
    for (i = 0; movement && i < 4; ++i)
        wire_put16(f.data+6+2*i, (uint16_t)speeds[i]);
    n = wire_encode(bytes, &f);
    CHECK(n == 28u);
    for (i = 0; i+1 < n; ++i)
        CHECK(!wire_feed(&parser, bytes[i], &decoded));
    CHECK(wire_feed(&parser, bytes[n-1], &decoded));
    CHECK(safety_receive(s, &decoded, now, 0));
}

static void run_group(int fail_node) {
    WheelGroup g;
    Safety s;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    WheelWiring wiring = {{3,4,2,1}, {1,-1,1,-1}};
    unsigned i;
    /* CAN addresses 1–4 receive RR 7.5, RL 15, FL 60, FR 30 RPM. */
    const uint32_t expected[] = {0x40f00000u, 0x41700000u, 0x42700000u, 0x41f00000u};
    fixture.fail_node = (uint8_t)fail_node;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    pump(&g, &s, &fixture, 0);
    CHECK(!busy_any(&fixture));
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_cmd(&s, 2, 4000, 1);
    for (i = 4000; i < 95000; i += 250)
        pump(&g, &s, &fixture, i);
    if (!fail_node) {
        CHECK(fixture.modes == 4 && fixture.enables == 4 && fixture.speeds >= 4);
        CHECK(!memcmp(expected, fixture.rpm_bits, sizeof(expected)));
        /* 即使上层漏调 safety_tick，也撤销过期的四轮输出。 */
        for (; i < 226000; i += 250)
            pump(&g, &s, &fixture, i);
    } else {
        CHECK(fixture.speeds == 2);
    }
    CHECK(g.latched && g.enabled == 0 && g.stop_failed == 0 && fixture.disables == 8);
    /* 即使上游新建并武装会话，故障调度器仍无输出。 */
    for (; i < 700000; i += 250)
        pump(&g, &s, &fixture, i);
    CHECK(g.stop_pass == 3 && !g.stop_failed);
    safety_tick(&s, i);
    ctl(&s, CONTROL_CLEAR, 0, i);
    ctl(&s, CONTROL_HELLO, 0, i+1000);
    wheel_cmd(&s, 1, i+2000, 0);
    ctl(&s, CONTROL_ARM, s.token, i+3000);
    wheel_cmd(&s, 2, i+4000, 1);
    pump(&g, &s, &fixture, i+4000);
    CHECK(!busy_any(&fixture) && !g.pending && g.latched);
}

static void run_limits(void) {
    Safety s;
    unsigned fault;
    for (fault = 0; fault < 4; ++fault) {
        safety_init(&s, 24);
        ctl(&s, CONTROL_HELLO, 0, 1000);
        wheel_cmd(&s, 1, 2000, 0);
        ctl(&s, CONTROL_ARM, s.token, 3000);
        s.wheel[0] = -CHASSIS_MAX_STEPS_S;
        s.wheel[3] = CHASSIS_MAX_STEPS_S;
        chassis_check(&s, 1, 1);
        CHECK(s.state == SAFE_ARMED);
        if (fault == 0) --s.wheel[0];
        if (fault == 1) ++s.wheel[3];
        chassis_check(&s, fault != 2, fault != 3);
        CHECK(s.state == SAFE_FAULT && s.faults == FAULT_PLATFORM && !s.token);
        CHECK(!s.wheel[0] && !s.wheel[3]);
    }
}

static void run_not_stationary(int startup, int reject) {
    WheelGroup g;
    WireFrame frame, late;
    Safety s;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    WheelWiring wiring = {{1,2,3,4}, {1,1,1,1}};
    unsigned i;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    CHECK(!wheel_fault_frame(&g, &frame, 24, 0));
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_cmd(&s, 2, 4000, 1);
    fixture.moving_node = startup ? 3 : 0;
    fixture.moving_rpm = 3; /* 超过分辨率容差，才算真的在转 */
    for (i = 4000; i < 95000; i += 250)
        pump(&g, &s, &fixture, i);
    if (startup) {
        CHECK(g.can_failed && !fixture.enables && !fixture.speeds);
        fixture.moving_node = 0;
    } else {
        CHECK(fixture.speeds >= 4);
        ctl(&s, CONTROL_DISARM, 0, i);
        if (reject) fixture.reject_disable = 3;
        else fixture.moving_node = 3;
    }
    for (; i < 700000; i += 250) {
        pump(&g, &s, &fixture, i);
        wheel_group_service(&g, &s, i);
    }
    CHECK(g.stop_pass == 3 && g.latched && !wheel_group_ready(&g, &s));
    CHECK(g.stop_failed == (startup ? 0 : 4));
    CHECK(fixture.brakes == (startup ? 0u : 1u));
    if (!startup) CHECK(fixture.disables == 9);
    CHECK(s.state == SAFE_FAULT && s.faults == FAULT_CAN);
    CHECK(wheel_fault_frame(&g, &frame, 24, 0x12340034));
    CHECK(frame.type == 0x18 && frame.len == 40 && frame.data[0] == 2);
    CHECK(frame.data[1] == (startup ? 7 : reject ? 5 : 8));
    CHECK(frame.data[2] == (reject ? 4 : 5) && frame.data[3] == 3);
    CHECK(wire_u32(frame.data+4) == 24 && wire_u32(frame.data+16) == 0x12340034);
    CHECK(frame.data[20] == (reject ? 0xfa : 0x29));
    CHECK(frame.data[21] == (startup || reject ? 0 : 1));
    CHECK(frame.data[22] == (reject ? 7 : 8) && !frame.data[23]);
    CHECK(wire_u16(frame.data+24) == (reject ? 0 : 3));
    CHECK(wire_u16(frame.data+26) == CHASSIS_MAX_STEPS_S);
    CHECK(frame.data[28] == 0xc5 && frame.data[29] == 3 && wire_u32(frame.data+36) == 1);
    CHECK(frame.data[31] == (reject ? 0xe6 : 1));
    wheel_group_note_fault(&g, WHEEL_BUS_OFF, i);
    CHECK(wheel_fault_frame(&g, &late, 24, 0x12340034));
    CHECK(!memcmp(&frame, &late, sizeof(frame)));
}

static void run_bus_off(void) {
    WheelGroup g;
    Safety s;
    WireFrame frame;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    const WheelWiring wiring = CHASSIS_WIRING_1005;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_group_tick(&g, &s, 4000);
    wheel_group_note_fault(&g, WHEEL_BUS_OFF, 4050);
    CHECK(wheel_fault_frame(&g, &frame, 24, 4));
    CHECK(frame.data[1] == 6 && frame.data[2] == 6 && frame.data[3] == 3);
    CHECK(wire_u32(frame.data+8) == 4050 && wire_u32(frame.data+12) == 50);
    CHECK(frame.data[20] == 0xfa && frame.data[22] == 0);
    /* 上行诊断不能充当命令或复位看门狗。 */
    CHECK(!safety_receive(&s, &frame, 5000, 0));
    CHECK(s.state == SAFE_ARMED && s.last_cmd_us == 3000 && s.rejected == 1);
}

/* 首错快照必须带上分片/回包时序，且上行 WHEEL_FAULT 帧长与格式不变。 */
static void run_tx_sampling_window(void) {
    WheelGroup g;
    Safety s;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    const WheelWiring wiring = CHASSIS_WIRING_1005;
    uint32_t now;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    CHECK(!wheel_group_tx_pending(&g));
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_cmd(&s, 2, 4000, 1);
    /* 用真实轮组走到右后 F1 的建单拍，模拟同拍恰好轮到同步采样。 */
    for (now = 4000; now < 90000; now += 250) {
        wheel_group_service(&g, &s, now);
        if (g.pending && g.tx.request.bytes[1] == 1 && g.tx.request.bytes[2] == 0xf1)
            break;
        pump(&g, &s, &fixture, now);
    }
    CHECK(now < 90000 && g.tx.frags == 0 && wheel_group_tx_pending(&g));
    wheel_group_service(&g, &s, now + 100);
    CHECK(g.tx.frags == 2 && g.tx.frags_done == 1 && wheel_group_tx_pending(&g));
    wheel_group_service(&g, &s, now + 350);
    CHECK(g.tx.state == PD42_ACK && !wheel_group_tx_pending(&g));
    /* 模拟此刻采样耗时 3967 us，仍在 30 ms 应答期限内。 */
    pump(&g, &s, &fixture, now + 350 + 3967);
    CHECK(g.tx.state == PD42_OK && fixture.speeds == 4 && !s.faults && !g.latched);
}

static void run_fragment_diag(void) {
    WheelGroup g;
    WireFrame frame;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    const WheelWiring wiring = CHASSIS_WIRING_1005;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    /* 造一笔进行中的 F1：两片已发，第二包比第一片晚 2.84 ms 到达。 */
    g.pending = 3;
    g.tx.request.bytes[1] = 3;
    g.tx.request.bytes[2] = 0xf1;
    g.tx.started_us = 1000;
    g.tx.frags = 2;
    g.tx.frag_sent_us[0] = 0;
    g.tx.frag_done_us[0] = 260;
    g.tx.frag_sent_us[1] = 3100;
    g.tx.frag_done_us[1] = 3300;
    g.tx.early_us = 2500;
    g.tx.early_state = PD42_TX;
    g.tx.early_sent = 8;
    g.tx.early_count = 1;
    wheel_group_note_fault(&g, PD42_ACK_TIMEOUT, 31000);
    CHECK(g.first.elapsed_us == 30000 && g.first.fn == 0xf1 && g.first.addr == 3);
    CHECK(g.first.frags == 2 && g.first.frag_done_us[0] == 260 && g.first.frag_sent_us[1] == 3100);
    CHECK(g.first.frag_done_us[1] == 3300 && g.first.frag_sent_us[1] - g.first.frag_done_us[0] == 2840);
    CHECK(g.first.early_count == 1 && g.first.early_us == 2500 && g.first.early_state == PD42_TX);
    CHECK(g.first.early_sent == 8);
    CHECK(wheel_fault_frame(&g, &frame, 24, 0));
    CHECK(frame.type == 0x18 && frame.len == 40 && frame.data[1] == 3 && frame.data[2] == 1);
    CHECK(frame.data[20] == 0xf1 && frame.data[3] == 3);
}

/* 停车复查失败后，操作员应当能用 CONTROL_CLEAR 解除锁存并重建轮组，
 * 而不是只能复位 407；但复查没跑完之前必须拦住。 */
static void run_clear_after_stop(void) {
    WheelGroup g;
    Safety s;
    WireFrame frame;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    WheelWiring wiring = {{1, 2, 3, 4}, {1, 1, 1, 1}};
    unsigned i;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_cmd(&s, 2, 4000, 1);
    for (i = 4000; i < 95000; i += 250)
        pump(&g, &s, &fixture, i);
    CHECK(fixture.speeds >= 4);
    /* 撤销后让地址 3 的停车复查回报非零，锁存首错。 */
    ctl(&s, CONTROL_DISARM, 0, i);
    fixture.moving_node = 3;
    fixture.moving_rpm = 3; /* 超过 WHEEL_STOP_RPM_TOL 才算未停车 */
    {
        uint32_t first_read = 0, second_read = 0;
        for (; i < 700000 && g.stop_pass != 3; i += 250) {
            if (!first_read && g.stop_pass == 1) first_read = i;
            if (!second_read && g.stop_pass == 2) second_read = i;
            pump(&g, &s, &fixture, i);
            wheel_group_service(&g, &s, i);
        }
        /* 失能后必须先整定 300 ms 再开始 0 RPM 扫描。 */
        CHECK(first_read && second_read && second_read - first_read >= WHEEL_STOP_SETTLE_US);
    }
    CHECK(g.latched && g.stop_failed == 4u && s.state == SAFE_FAULT);
    CHECK(!wheel_group_clear_blocked(&g)); /* 复查跑完才允许清除 */
    CHECK(wheel_fault_frame(&g, &frame, 24, 0));
    ctl(&s, CONTROL_CLEAR, 0, i);
    CHECK(s.faults == 0 && s.state == SAFE_DISARMED);
    wheel_group_service(&g, &s, i + 1000);
    CHECK(!g.latched && g.configured && wheel_group_ready(&g, &s));
    CHECK(!g.first.reason); /* 首错快照随重建清空，主循环据此重新允许捕获 */
    ++i;
    /* 复查没跑完时必须拦住清除，否则等于跳过失能确认。 */
    {
        WheelGroup h;
        BusFixture slow = {0};
        PD42Bus bus2 = {&slow, send, poll, abort_tx};
        CHECK(wheel_group_init(&h, bus2, &wiring, 0));
        h.latched = 1;
        h.stop_pass = 0;
        CHECK(wheel_group_clear_blocked(&h));
        h.stop_pass = 2;
        CHECK(wheel_group_clear_blocked(&h));
        h.stop_pass = 3;
        CHECK(!wheel_group_clear_blocked(&h));
    }
}

/* 驱动器转速回包只有整数 RPM，最低位就是 1（2026-12-20 前进 1.6 m 收尾实测
 * 地址 1 报 +1）。1 RPM 必须按静止处理：既不能挡住发车前的静置检查，也不能把
 * 正常停车判成未停车。2 RPM 起仍锁 WHEEL_MOVING，由 run_not_stationary 覆盖。 */
static void run_rpm_tolerance(void) {
    WheelGroup g;
    Safety s;
    BusFixture fixture = {0};
    PD42Bus bus = {&fixture, send, poll, abort_tx};
    WheelWiring wiring = {{1, 2, 3, 4}, {1, 1, 1, 1}};
    unsigned i;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    ctl(&s, CONTROL_HELLO, 0, 1000);
    wheel_cmd(&s, 1, 2000, 0);
    ctl(&s, CONTROL_ARM, s.token, 3000);
    wheel_cmd(&s, 2, 4000, 1);
    fixture.moving_node = 2; /* 静置检查：地址 2 报 1 RPM */
    fixture.moving_rpm = 1;
    for (i = 4000; i < 95000; i += 250)
        pump(&g, &s, &fixture, i);
    CHECK(fixture.speeds >= 4 && !g.can_failed && !g.latched);
    ctl(&s, CONTROL_DISARM, 0, i);
    for (; i < 700000; i += 250) {
        pump(&g, &s, &fixture, i);
        wheel_group_service(&g, &s, i);
    }
    /* 复查通过后 service 自动重建轮组：锁存清掉、没有故障码，才可能再次发车。 */
    CHECK(!g.latched && g.configured && !g.stop_failed && s.faults == 0);
    CHECK(s.state == SAFE_DISARMED);
}

int main(void) {
    run_limits();
    run_bus_off();
    run_clear_after_stop();
    run_rpm_tolerance();
    run_tx_sampling_window();
    run_fragment_diag();
    run_not_stationary(0, 0);
    run_not_stationary(0, 1);
    run_not_stationary(1, 0);
    run_group(0);
    run_group(4);
    puts("PASS: grouped SESSION_CMD, four PD42 setpoints and latched stop");
    return 0;
}
