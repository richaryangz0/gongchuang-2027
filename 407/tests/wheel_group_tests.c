#include "wheel_group.h"
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

typedef struct {
    uint8_t packet[18], used, waiting, fail_node;
    unsigned modes, enables, disables, speeds, aborts;
    uint32_t rpm_bits[4];
} BusFixture;

static int send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    BusFixture *b = ctx;
    CHECK(!b->waiting && id >= 0x1001 && id <= 0x1004 && b->used + n <= sizeof(b->packet));
    memcpy(b->packet+b->used, p, n);
    b->used = (uint8_t)(b->used+n);
    if (b->used == n)
        CHECK(b->packet[1] == id-0x1000);
    b->waiting = 1;
    return 0;
}

static int poll(void *ctx, int mailbox) {
    BusFixture *b = ctx;
    CHECK(mailbox == 0 && b->waiting);
    b->waiting = 0;
    return 1;
}

static void abort_tx(void *ctx, int mailbox) {
    BusFixture *b = ctx;
    CHECK(mailbox == 0);
    b->waiting = b->used = 0;
    ++b->aborts;
}

static void pump(WheelGroup *g, Safety *s, BusFixture *b, uint32_t now) {
    uint8_t ack[7] = {0xc5};
    unsigned i, len = 6;
    wheel_group_tick(g, s, now);
    if (g->tx.state != PD42_ACK)
        return;
    CHECK(b->used == g->tx.request.len && !b->waiting);
    ack[1] = b->packet[1];
    ack[2] = b->packet[2];
    ack[3] = ack[1] == b->fail_node && ack[2] == 0xf1 ? 0xe6 : 1;
    switch (ack[2]) {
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
        if (ack[4]) ++b->disables;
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
    WheelWiring wiring = {{1,2,3,4}, {1,-1,1,-1}};
    unsigned i;
    const uint32_t expected[] = {0x42700000u, 0x41f00000u, 0x41700000u, 0x40f00000u};
    fixture.fail_node = (uint8_t)fail_node;
    CHECK(wheel_group_init(&g, bus, &wiring, 0));
    safety_init(&s, 24);
    pump(&g, &s, &fixture, 0);
    CHECK(!fixture.waiting);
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
    CHECK(g.latched && g.enabled == 0 && g.stop_failed == 0 && fixture.disables == 4);
    /* 即使上游新建并武装会话，故障调度器仍无输出。 */
    i = 230000;
    safety_tick(&s, i);
    ctl(&s, CONTROL_CLEAR, 0, i);
    ctl(&s, CONTROL_HELLO, 0, i+1000);
    wheel_cmd(&s, 1, i+2000, 0);
    ctl(&s, CONTROL_ARM, s.token, i+3000);
    wheel_cmd(&s, 2, i+4000, 1);
    pump(&g, &s, &fixture, i+4000);
    CHECK(!fixture.waiting && !g.pending && g.latched);
}

int main(void) {
    run_group(0);
    run_group(2);
    puts("PASS: grouped SESSION_CMD, four PD42 setpoints and latched stop");
    return 0;
}
