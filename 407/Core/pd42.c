/* PD42S1 V1.2 protocol adapter. Vendor protocol remains property of ALIENTEK. */
#include "pd42.h"
#include <string.h>
static uint8_t sum(const uint8_t *p, unsigned n) {
    uint8_t s = 0;
    while (n--)
        s = (uint8_t)(s + *p++);
    return s;
}
static void be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}
static uint32_t get32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static int packet(PD42Request *r, uint8_t addr, uint8_t fn, uint8_t data_n, uint8_t reply_n) {
    if (!addr)
        return 0; /* 1..255 unicast; 0 broadcast has no ACK. */
    r->bytes[0] = 0xc5;
    r->bytes[1] = addr;
    r->bytes[2] = fn;
    r->len = (uint8_t)(data_n + 5u);
    r->reply_len = reply_n;
    r->bytes[r->len - 2u] = sum(r->bytes, r->len - 2u);
    r->bytes[r->len - 1u] = 0x5c;
    return 1;
}
int pd42_speed_mode(PD42Request *r, uint8_t a) {
    r->bytes[3] = 1;
    return packet(r, a, 0x62, 1, 7);
}
int pd42_speed(PD42Request *r, uint8_t a, float rpm, uint8_t accel) {
    uint32_t bits;
    float mag = rpm < 0 ? -rpm : rpm;
    /* Also rejects NaN/Inf. Zero uses explicit disable/brake, not undocumented F1 zero. */
    if (!(mag >= 0.1f && mag <= 6000.0f) || accel > 200u || sizeof(float) != 4u)
        return 0;
    r->bytes[3] = (uint8_t)(rpm < 0);
    r->bytes[4] = accel;
    memcpy(&bits, &mag, 4);
    be32(r->bytes + 5, bits);
    return packet(r, a, 0xf1, 6, 6);
}
int pd42_read_pid(PD42Request *r, uint8_t a) { return packet(r, a, 0x26, 0, 18); }
int pd42_write_pid(PD42Request *r, uint8_t a, uint32_t p, uint32_t i, uint32_t d) {
    be32(r->bytes + 3, p);
    be32(r->bytes + 7, i);
    be32(r->bytes + 11, d);
    return packet(r, a, 0x73, 12, 18);
}
int pd42_read_rpm(PD42Request *r, uint8_t a) { return packet(r, a, 0x29, 0, 8); }
int pd42_enable(PD42Request *r, uint8_t a, int enable) {
    r->bytes[3] = (uint8_t)(enable ? 0 : 1);
    return packet(r, a, 0xfa, 1, 7);
}
int pd42_brake(PD42Request *r, uint8_t a) { return packet(r, a, 0xfc, 0, 6); }
int pd42_reply_pid(const uint8_t r[18], uint32_t *p, uint32_t *i, uint32_t *d) {
    if ((r[2] != 0x26 && r[2] != 0x73) || r[0] != 0xc5 || r[3] != 1 || r[17] != 0x5c ||
        sum(r, 16) != r[16])
        return 0;
    *p = get32(r + 4);
    *i = get32(r + 8);
    *d = get32(r + 12);
    return 1;
}
int16_t pd42_reply_rpm(const uint8_t r[8]) {
    return (int16_t)((uint16_t)((uint16_t)r[4] << 8) | r[5]);
}
int pd42_probe_rpm_reply(const uint8_t *p, uint8_t n, uint8_t address, int16_t *rpm) {
    if (n != 8u || p[0] != 0xc5 || p[1] != address || p[2] != 0x29 ||
        p[7] != 0x5c || sum(p, 6u) != p[6])
        return 0;
    if (p[3] != 1u)
        return -1;
    *rpm = pd42_reply_rpm(p);
    return 1;
}
void pd42_transaction_init(PD42Transaction *t, PD42Bus bus, uint32_t now) {
    memset(t, 0, sizeof(*t));
    t->bus = bus;
    t->mailbox = -1;
    t->completed_us = now - 2000u;
}
int pd42_begin(PD42Transaction *t, uint32_t tx, uint32_t rx, const PD42Request *r, uint32_t now) {
    if (!t->bus.send || !t->bus.poll || !t->bus.abort ||
        (t->state != PD42_IDLE && t->state != PD42_OK) ||
        (uint32_t)(now - t->completed_us) < 2000u || tx < 0x1000u || tx > 0x100fu ||
        rx > 0x1fffffffu || r->len < 5 || r->len > 18 || r->reply_len < 6 || r->reply_len > 18 ||
        r->bytes[0] != 0xc5 || r->bytes[r->len - 1] != 0x5c ||
        sum(r->bytes, r->len - 2u) != r->bytes[r->len - 2u])
        return 0;
    t->request = *r;
    t->tx_id = tx;
    t->rx_id = rx;
    t->pos = 0;
    t->rx_len = 0;
    t->mailbox = -1;
    t->started_us = now;
    t->fragment_us = now;
    t->state = PD42_TX;
    return 1;
}
void pd42_cancel(PD42Transaction *t, uint32_t now) {
    if (t->mailbox >= 0)
        t->bus.abort(t->bus.ctx, t->mailbox);
    t->mailbox = -1;
    t->rx_len = 0;
    t->state = PD42_ERROR;
    t->completed_us = now;
    /* Error is latched: explicit transaction_init after bus/device recovery, no auto retry. */
}
void pd42_tick(PD42Transaction *t, uint32_t now) {
    int result;
    uint8_t n;
    if (t->state != PD42_TX && t->state != PD42_ACK)
        return;
    if ((uint32_t)(now - t->started_us) >= 30000u) {
        pd42_cancel(t, now);
        return;
    }
    if (t->state == PD42_ACK)
        return;
    if ((uint32_t)(now - t->fragment_us) >= 3000u) {
        pd42_cancel(t, now);
        return;
    }
    if (t->mailbox < 0) {
        n = (uint8_t)(t->request.len - t->pos);
        if (n > 8u)
            n = 8;
        t->mailbox = t->bus.send(t->bus.ctx, t->tx_id, t->request.bytes + t->pos, n);
        t->fragment_len = n;
        return;
    }
    result = t->bus.poll(t->bus.ctx, t->mailbox);
    if (result < 0) {
        pd42_cancel(t, now);
        return;
    }
    if (result == 0)
        return; /* Pending is NEVER success. */
    t->mailbox = -1;
    t->pos = (uint8_t)(t->pos + t->fragment_len);
    t->fragment_us = now;
    if (t->pos == t->request.len)
        t->state = PD42_ACK;
}
void pd42_receive(PD42Transaction *t, uint32_t id, int extended, int remote, const uint8_t *p,
                  uint8_t n, uint32_t now) {
    unsigned i;
    uint8_t *r = t->reply;
    uint8_t fn = t->request.bytes[2];
    pd42_tick(t, now);
    if (t->state != PD42_ACK || !extended || remote || id != t->rx_id || n > 8u)
        return;
    for (i = 0; i < n; i++) {
        if (!t->rx_len && p[i] != 0xc5)
            continue;
        r[t->rx_len++] = p[i];
        if ((t->rx_len == 2 && r[1] != t->request.bytes[1]) || (t->rx_len == 3 && r[2] != fn)) {
            t->rx_len = 0;
            continue;
        }
        if (t->rx_len == t->request.reply_len) {
            t->rx_len = 0;
            if (r[t->request.reply_len - 1u] != 0x5c ||
                sum(r, t->request.reply_len - 2u) != r[t->request.reply_len - 2u])
                continue;
            if (r[3] != 1u || ((fn == 0x62 || fn == 0xfa) && r[4] != t->request.bytes[3]) ||
                (fn == 0x73 && memcmp(r + 4, t->request.bytes + 3, 12) != 0)) {
                t->state = PD42_ERROR;
                return;
            }
            t->state = PD42_OK;
            t->completed_us = now;
            return;
        }
    }
}
