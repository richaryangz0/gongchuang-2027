#include "wheel_group.h"
#include <string.h>

/* 数值同步 MSG_WHEEL_FAULT 阶段。 */
enum { SPEED_MODE = 1, ENABLE = 2, RPM = 3, DISABLE = 4, FAULT_STOP = 5,
       PRE_DISABLE = 6, BASELINE = 7, VERIFY = 8, BRAKE = 9, RETRY_STOP = 10 };

void wheel_group_note_fault(WheelGroup *g, uint8_t reason, uint32_t now) {
    WheelFailure *f = &g->first;
    if (f->reason || !reason)
        return;
    f->reason = reason;
    f->at_us = now;
    f->stage = g->pending;
    f->pass = g->stop_pass;
    if (g->pending) {
        f->addr = g->tx.request.bytes[1];
        f->fn = g->tx.request.bytes[2];
        f->elapsed_us = now - g->tx.started_us;
        f->frags = g->tx.frags;
        memcpy(f->frag_sent_us, g->tx.frag_sent_us, sizeof(f->frag_sent_us));
        memcpy(f->frag_done_us, g->tx.frag_done_us, sizeof(f->frag_done_us));
        f->early_us = g->tx.early_us;
        f->early_state = g->tx.early_state;
        f->early_sent = g->tx.early_sent;
        f->early_count = g->tx.early_count;
        if (reason == WHEEL_MOVING)
            f->rpm = pd42_reply_rpm(g->tx.reply);
    } else {
        f->rx_len = 0;
        f->rx_id = 0;
    }
}

int wheel_fault_frame(const WheelGroup *g, WireFrame *out, uint32_t boot, uint32_t esr) {
    const WheelFailure *f = &g->first;
    uint8_t *p = out->data;
    if (!f->reason)
        return 0;
    memset(out, 0, sizeof(*out));
    out->type = MSG_WHEEL_FAULT;
    out->len = 40;
    p[0] = LINK_VERSION;
    p[1] = f->stage;
    p[2] = f->reason;
    p[3] = f->addr;
    wire_put32(p+4, boot);
    wire_put32(p+8, f->at_us);
    wire_put32(p+12, f->elapsed_us);
    wire_put32(p+16, esr);
    p[20] = f->fn;
    p[21] = f->pass;
    p[22] = f->rx_len;
    wire_put16(p+24, (uint16_t)f->rpm);
    wire_put16(p+26, CHASSIS_MAX_STEPS_S);
    memcpy(p+28, f->rx, f->rx_len);
    wire_put32(p+36, f->rx_id);
    return 1;
}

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

int wheel_group_ready(const WheelGroup *g, const Safety *s) {
    return g->configured && !g->latched && !s->faults;
}

int wheel_group_tx_pending(const WheelGroup *g) {
    return g->tx.state == PD42_TX;
}

int wheel_group_clear_blocked(const WheelGroup *g) {
    return g->latched && g->stop_pass != 3u;
}

void chassis_check(Safety *s, int usb_ready, int imu_ready) {
    unsigned i;
    if (s->state != SAFE_ARMED)
        return;
    if (!usb_ready || !imu_ready)
        safety_fault(s, FAULT_PLATFORM);
    for (i = 0; i < 4; ++i) {
        if (s->wheel[i] < -CHASSIS_MAX_STEPS_S || s->wheel[i] > CHASSIS_MAX_STEPS_S)
            safety_fault(s, FAULT_PLATFORM);
    }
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
    g->stop_pass = 0;
    g->checking = 0;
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
    if (!g->first.reason) {
        g->first.rx_id = 0;
        g->first.rx_len = 0;
    }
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
    /* 先给所有轮发一次失能，再补救未确认的轮。每轮最多一组刹车及失能，
     * 无论补救是否成功，第一次错误都保持锁存。 */
    for (i = 0; i < 4; ++i) {
        uint8_t bit = (uint8_t)(1u << i);
        if (!(g->disable_retry & bit) && !(g->brake_pending & bit))
            continue;
        g->wheel = (uint8_t)i;
        if (g->disable_retry & bit) {
            if (pd42_enable(&r, g->wiring.address[i], 0))
                begin(g, &r, RETRY_STOP, now);
        } else if (pd42_brake(&r, g->wiring.address[i])) {
            begin(g, &r, BRAKE, now);
        }
        return;
    }
    if (!g->stop_pass) {
        g->checking = 0x0fu;
        g->verify_us = now;
        g->settle_us = now;
        g->stop_pass = 1;
    }
    /* 先让轮子停稳：失能后立刻读转速会把 1 RPM 的惯性滑行判成未停车。 */
    if (g->stop_pass > 2 || (uint32_t)(now - g->verify_us) < 80000u ||
        (uint32_t)(now - g->settle_us) < WHEEL_STOP_SETTLE_US)
        return;
    for (i = 0; i < 4; ++i) {
        if (!(g->checking & (1u << i)))
            continue;
        g->wheel = (uint8_t)i;
        if (pd42_read_rpm(&r, g->wiring.address[i]))
            begin(g, &r, VERIFY, now);
        return;
    }
    ++g->stop_pass;
    g->verify_us = now;
    g->checking = g->stop_pass == 2 ? 0x0fu : 0u;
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
        int rpm = ok && (job == BASELINE || job == VERIFY) ? pd42_reply_rpm(g->tx.reply) : 0;
        int moving = rpm > WHEEL_STOP_RPM_TOL || rpm < -WHEEL_STOP_RPM_TOL;
        if (!ok || moving)
            wheel_group_note_fault(g, moving ? WHEEL_MOVING : g->tx.failure, now);
        reset_tx(g, now);
        if (job == BRAKE) {
            g->brake_pending &= (uint8_t)~bit;
            g->disable_retry |= bit;
        } else if (job == RETRY_STOP) {
            g->disable_retry &= (uint8_t)~bit;
            if (ok)
                g->enabled &= (uint8_t)~bit;
        } else if (job == FAULT_STOP) {
            if (!ok) {
                g->stop_failed |= bit;
                g->brake_pending |= bit;
                g->retried |= bit;
            } else {
                g->enabled &= (uint8_t)~bit;
            }
            g->stopping &= (uint8_t)~bit; /* 一台没应答也继续尝试其他轮。 */
        } else if (job == VERIFY) {
            if (!ok || moving) {
                g->stop_failed |= bit;
                if (!(g->retried & bit)) {
                    g->brake_pending |= bit;
                    g->retried |= bit;
                }
            }
            g->checking &= (uint8_t)~bit;
        } else if (!ok || moving) {
            g->can_failed = 1;
            stop_group(g, now);
        } else if (job == PRE_DISABLE) {
            g->prepared |= bit;
        } else if (job == BASELINE) {
            g->stationary |= bit;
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
    /* 所有驱动器都确认失能且静止，才允许这一会话下发第一条非零速度。 */
    if (g->stationary != 0x0fu) {
        unsigned i;
        for (i = 0; i < 4; ++i) {
            if (g->stationary & (1u << i))
                continue;
            g->wheel = (uint8_t)i;
            if (!(g->prepared & (1u << i))) {
                pd42_enable(&r, g->wiring.address[i], 0);
                begin(g, &r, PRE_DISABLE, now);
            } else {
                pd42_read_rpm(&r, g->wiring.address[i]);
                begin(g, &r, BASELINE, now);
            }
            return;
        }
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

void wheel_group_service(WheelGroup *g, Safety *s, uint32_t now) {
    safety_tick(s, now);
    wheel_group_tick(g, s, now);
    if (!g->latched)
        return;
    /* 停车序列跑完、操作员已清除故障后，先重建轮组。
     * 重建后仍要求新会话：逐台失能确认 + 两轮 0 RPM 复查通过才可能再发非零给定，
     * 所以这里放开清除不等于放开运动。 */
    if (g->stop_pass == 3 && s->state == SAFE_DISARMED && !s->faults) {
        WheelWiring wiring = g->wiring;
        wheel_group_init(g, g->tx.bus, &wiring, now);
        return;
    }
    if (g->can_failed || g->stop_failed || s->state == SAFE_ARMED) {
        if (!(s->faults & FAULT_CAN))
            safety_fault(s, FAULT_CAN);
    }
}

void wheel_group_receive(WheelGroup *g, const Safety *s, uint32_t id, int extended, int remote,
                         const uint8_t *p, uint8_t n, uint32_t now) {
    if (!g->configured)
        return;
    if (!g->latched && g->token && !authorized(g, s, now))
        stop_group(g, now);
    if (g->pending && !g->first.reason && (g->tx.state == PD42_TX || g->tx.state == PD42_ACK) &&
        extended && !remote && n <= 8u && id == g->tx.rx_id) {
        /* 最后一帧仅为线索。地址错、校验错和拒绝的包也要保留。 */
        g->first.rx_id = id;
        g->first.rx_len = n;
        memcpy(g->first.rx, p, n);
    }
    if (g->pending)
        pd42_receive(&g->tx, id, extended, remote, p, n, now);
}
