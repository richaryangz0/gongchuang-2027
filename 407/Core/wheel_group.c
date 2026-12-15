#include "wheel_group.h"
#include <string.h>

enum { SPEED_MODE = 1, ENABLE, RPM, DISABLE, FAULT_STOP };

int wheel_group_init(WheelGroup *g, PD42Bus bus, const WheelWiring *wiring, uint32_t now) {
    unsigned i, mask = 0;
    memset(g, 0, sizeof(*g));
    if (!wiring || !bus.send || !bus.poll || !bus.abort)
        return 0;
    for (i = 0; i < 4; ++i) {
        unsigned address = wiring->address[i];
        if (!address || address > 4u || (mask & (1u << address)) ||
            (wiring->direction[i] != -1 && wiring->direction[i] != 1))
            return 0;
        mask |= 1u << address;
    }
    g->wiring = *wiring;
    pd42_transaction_init(&g->tx, bus, now);
    g->configured = 1;
    return 1;
}

static int authorized(const WheelGroup *g, const Safety *s, uint32_t now) {
    return s->state == SAFE_ARMED && !s->faults && s->token && s->have_seq &&
           now - s->last_cmd_us < CMD_TIMEOUT_US &&
           (!g->token || (s->token == g->token && s->stop_epoch == g->stop_epoch));
}

static void reset_tx(WheelGroup *g, uint32_t now) {
    pd42_transaction_init(&g->tx, g->tx.bus, now);
    g->tx.completed_us = now; /* 成功和失败之后都遵守厂家事务间隔。 */
    g->pending = 0;
}

static void stop_group(WheelGroup *g, uint32_t now) {
    g->latched = 1;
    g->in_group = 0;
    g->stopping = 0x0fu;
    if (g->pending)
        pd42_cancel(&g->tx, now);
    reset_tx(g, now);
}

static int begin(WheelGroup *g, const PD42Request *r, uint8_t job, uint32_t now) {
    const uint8_t addr = g->wiring.address[g->wheel];
    /* 六机联测实收 PD42 的扩展应答 ID 为 0x1，负载内仍核对地址和功能码。 */
    if (!pd42_begin(&g->tx, 0x1000u | addr, 1u, r, now))
        return 0;
    g->pending = job;
    return 1;
}

static void stop_next(WheelGroup *g, uint32_t now) {
    PD42Request r;
    unsigned i;
    for (i = 0; i < 4; ++i) {
        if (!(g->stopping & (1u << i)))
            continue;
        g->wheel = (uint8_t)i;
        if (pd42_enable(&r, g->wiring.address[i], 0))
            begin(g, &r, FAULT_STOP, now);
        return;
    }
}

void wheel_group_tick(WheelGroup *g, const Safety *s, uint32_t now) {
    PD42Request r;
    if (!g->configured)
        return;
    if (!g->latched && g->token && !authorized(g, s, now))
        stop_group(g, now);
    pd42_tick(&g->tx, now);
    if (g->pending && (g->tx.state == PD42_OK || g->tx.state == PD42_ERROR)) {
        uint8_t job = g->pending;
        uint8_t bit = (uint8_t)(1u << g->wheel);
        int ok = g->tx.state == PD42_OK;
        reset_tx(g, now);
        if (job == FAULT_STOP) {
            if (!ok)
                g->stop_failed |= bit;
            else
                g->enabled &= (uint8_t)~bit;
            g->stopping &= (uint8_t)~bit; /* 一台没应答也继续尝试其他轮。 */
        } else if (!ok) {
            stop_group(g, now);
        } else if (job == ENABLE) {
            g->enabled |= bit;
        } else if (job == SPEED_MODE) {
            g->mode_ready |= bit; /* 模式确认后再使能，同组里 g->wheel 不变。 */
        } else {
            if (job == DISABLE)
                g->enabled &= (uint8_t)~bit;
            ++g->wheel;
        }
    }
    if (g->pending)
        return;
    if (g->latched) {
        stop_next(g, now);
        return;
    }
    if (!authorized(g, s, now))
        return;
    if (!g->token) {
        g->token = s->token;
        g->stop_epoch = s->stop_epoch;
        g->last_group_us = now - WHEEL_GROUP_RATE_US;
    }
    if (!g->in_group) {
        if (now - g->last_group_us < WHEEL_GROUP_RATE_US)
            return;
        memcpy(g->goal, s->wheel, sizeof(g->goal));
        g->seq = s->last_seq;
        g->last_group_us = now;
        g->in_group = 1;
        g->wheel = 0;
    }
    while (g->wheel < 4u) {
        unsigned i = g->wheel;
        uint8_t addr = g->wiring.address[i];
        int on = g->enabled & (1u << i);
        int32_t rate = g->goal[i] * g->wiring.direction[i];
        /* F1 的非零幅值下限 0.1 RPM。停轮命令走失能，避免把不支持的 0 RPM 发给驱动器。 */
        if (rate >= -5 && rate <= 5) {
            if (on) {
                if (pd42_enable(&r, addr, 0))
                    begin(g, &r, DISABLE, now);
                return;
            }
            ++g->wheel;
            continue;
        }
        if (!on) {
            if (g->mode_ready & (1u << i)) {
                if (pd42_enable(&r, addr, 1))
                    begin(g, &r, ENABLE, now);
            } else if (pd42_speed_mode(&r, addr)) {
                begin(g, &r, SPEED_MODE, now);
            }
        } else if (pd42_speed(&r, addr, (float)rate * 60.0f / WHEEL_GROUP_STEPS_PER_REV, 100)) {
            begin(g, &r, RPM, now);
        }
        return;
    }
    g->in_group = 0;
}

void wheel_group_receive(WheelGroup *g, const Safety *s, uint32_t id, int extended, int remote,
                         const uint8_t *p, uint8_t n, uint32_t now) {
    if (!g->configured)
        return;
    if (!g->latched && g->token && !authorized(g, s, now))
        stop_group(g, now);
    if (g->pending)
        pd42_receive(&g->tx, id, extended, remote, p, n, now);
}
