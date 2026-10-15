#include "safety.h"
#include <string.h>
static void stop(Safety *s) {
    memset(s->wheel, 0, sizeof(s->wheel));
    s->have_zero = 0;
    ++s->stop_epoch;
}
static void disarm(Safety *s) {
    stop(s);
    s->token = 0;
    s->have_seq = 0;
    s->state = s->faults ? SAFE_FAULT : SAFE_DISARMED;
}
void safety_init(Safety *s, uint32_t boot_id) {
    memset(s, 0, sizeof(*s));
    s->boot_id = boot_id;
    s->nonce = boot_id;
}
void safety_fault(Safety *s, uint16_t faults) {
    s->faults |= faults;
    disarm(s);
}
void safety_tick(Safety *s, uint32_t now_us) {
    /* Expire while ticking, so a READY zero cannot become fresh again after
     * the 32-bit microsecond clock makes a full turn. */
    if (s->state == SAFE_READY && s->have_zero &&
        (uint32_t)(now_us - s->zero_us) > ARM_ZERO_AGE_US)
        s->have_zero = 0;
    if (s->state == SAFE_ARMED && (uint32_t)(now_us - s->last_cmd_us) >= CMD_TIMEOUT_US)
        safety_fault(s, FAULT_TIMEOUT);
}
static int reject(Safety *s) {
    ++s->rejected;
    return 0;
}
int safety_receive(Safety *s, const WireFrame *f, uint32_t now, uint16_t live) {
    const uint8_t *p;
    unsigned i;
    int all_zero = 1;
    int16_t w[4];
    uint16_t delta;
    /* Check deadline BEFORE receiving a delayed command; it cannot erase timeout. */
    safety_tick(s, now);
    if (f->type == MSG_CONTROL) {
        if (f->len != 8u || f->data[1] != LINK_VERSION || wire_u16(f->data + 2) != 0u)
            return reject(s);
        if (f->data[0] == CONTROL_DISARM) {
            disarm(s);
            return 1;
        }
        if (f->data[0] == CONTROL_HELLO) {
            if (wire_u32(f->data + 4) != 0u || s->faults)
                return reject(s);
            disarm(s);
            /* Fresh device-generated session, not an authentication credential. */
            s->nonce += 0x9e3779b9u;
            if (!s->nonce)
                ++s->nonce;
            s->token = s->nonce;
            s->state = SAFE_READY;
            return 1;
        }
        if (f->data[0] == CONTROL_CLEAR) {
            if (live || s->state != SAFE_FAULT || wire_u32(f->data + 4) != 0u)
                return reject(s);
            s->faults = 0;
            disarm(s);
            return 1;
        }
        if (f->data[0] == CONTROL_ARM) {
            if (live || s->faults || s->state != SAFE_READY || wire_u32(f->data + 4) != s->token ||
                !s->have_zero || (uint32_t)(now - s->zero_us) > ARM_ZERO_AGE_US)
                return reject(s);
            s->state = SAFE_ARMED;
            s->last_cmd_us = now;
            return 1;
        }
        return reject(s);
    }
    if (f->type == MSG_CMD) {
        /* Legacy navigation must never accidentally arm real actuators. */
        if (f->len == 16u && f->data[0] == 0u && f->data[1] == 0u) {
            disarm(s);
            return 1;
        }
        return reject(s);
    }
    if (f->type != MSG_SESSION_CMD || f->len != 20u)
        return reject(s);
    p = f->data + 4;
    if (p[0] > 1u || p[1] != 0u)
        return reject(s);
    for (i = 0; i < 4; i++) {
        w[i] = (int16_t)wire_u16(p + 2 + 2 * i);
        if (w[i] > CMD_LIMIT_STEPS_S || w[i] < -CMD_LIMIT_STEPS_S)
            return reject(s);
        if (w[i])
            all_zero = 0;
    }
    /* Servo motion is intentionally unsupported; require all reserved fields zero. */
    for (i = 10; i < 16; i++)
        if (p[i])
            return reject(s);
    if (p[0] == 0u) {
        disarm(s);
        return 1;
    } /* Stop is safe even for a stale session/sequence. */
    if (live || s->faults || !s->token || wire_u32(f->data) != s->token ||
        (s->state != SAFE_READY && s->state != SAFE_ARMED))
        return reject(s);
    delta = (uint16_t)(f->seq - s->last_seq);
    if (s->have_seq && (delta == 0u || delta >= 0x8000u))
        return reject(s);
    if (s->state == SAFE_READY && !all_zero)
        return reject(s);
    s->last_seq = f->seq;
    s->have_seq = 1;
    s->last_cmd_us = now;
    if (s->state == SAFE_READY) {
        s->have_zero = 1;
        s->zero_us = now;
    }
    memcpy(s->wheel, w, sizeof(w));
    return 1;
}
void safety_status(const Safety *s, WireFrame *f, uint32_t now, uint8_t caps, uint32_t rx_errors) {
    unsigned i;
    memset(f, 0, sizeof(*f));
    f->type = MSG_STATUS;
    f->len = 40;
    f->data[0] = LINK_VERSION;
    f->data[1] = s->state;
    wire_put16(f->data + 2, s->faults);
    wire_put32(f->data + 4, s->token);
    wire_put32(f->data + 8, s->boot_id);
    wire_put32(f->data + 12, s->have_seq ? (uint32_t)(now - s->last_cmd_us) : 0xffffffffu);
    wire_put16(f->data + 16, s->have_seq ? s->last_seq : 0u);
    f->data[18] = caps;
    wire_put32(f->data + 20, s->rejected);
    wire_put32(f->data + 24, rx_errors);
    wire_put32(f->data + 28, s->stop_epoch);
    for (i = 0; i < 4; i++)
        wire_put16(f->data + 32 + 2 * i, (uint16_t)s->wheel[i]);
}
