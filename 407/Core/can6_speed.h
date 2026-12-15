#ifndef GC_CAN6_SPEED_H
#define GC_CAN6_SPEED_H
#include "pd42.h"

#define CAN6_SPEED_COUNT 6u
#define CAN6_SPEED_US 600000u
enum {
    CS_IDLE, CS_BASELINE, CS_DISABLE, CS_MODE, CS_ENABLE, CS_SPEED,
    CS_SAMPLE, CS_STOP, CS_BRAKE, CS_RETRY, CS_VERIFY, CS_DONE
};

typedef struct {
    int8_t rpm[CAN6_SPEED_COUNT];
    uint8_t phase, motor, selected, observed, failed, retry, disabled, zero_once, zero_twice;
    uint32_t due, spin_start, verify_start;
} Can6Speed;

static inline void can6_speed_stop(Can6Speed *s, uint32_t now) {
    s->phase = CS_STOP;
    s->motor = 0;
    s->due = now;
}

static inline int can6_speed_should_stop(const Can6Speed *s, int cancel, uint32_t now) {
    return s->phase > CS_IDLE && s->phase < CS_STOP &&
           (cancel || (s->phase >= CS_ENABLE && now - s->spin_start >= CAN6_SPEED_US));
}

static inline int can6_speed_start(Can6Speed *s, const int8_t *rpm, uint32_t now) {
    unsigned i, selected = 0;
    if (s->phase != CS_IDLE)
        return 0;
    for (i = 0; i < CAN6_SPEED_COUNT; ++i) {
        const int magnitude = rpm[i] < 0 ? -rpm[i] : rpm[i];
        if (magnitude && (magnitude < 10 || magnitude > 20))
            return 0;
        if (magnitude)
            selected |= 1u << i;
    }
    if (!selected)
        return 0;
    for (i = 0; i < CAN6_SPEED_COUNT; ++i)
        s->rpm[i] = rpm[i];
    s->selected = (uint8_t)selected;
    s->phase = CS_BASELINE;
    s->due = now;
    return 1;
}

static inline int can6_speed_request(Can6Speed *s, PD42Request *r, uint32_t now) {
    unsigned mask;
    uint8_t address;
    if (s->phase == CS_IDLE || s->phase == CS_DONE || (int32_t)(now - s->due) < 0)
        return 0;
    for (;;) {
        mask = (s->phase == CS_BRAKE || s->phase == CS_RETRY) ? s->retry : s->selected;
        while (s->motor < CAN6_SPEED_COUNT && !(mask & (1u << s->motor)))
            ++s->motor;
        if (s->motor < CAN6_SPEED_COUNT)
            break;
        s->motor = 0;
        if (s->phase == CS_SAMPLE || s->phase == CS_VERIFY) {
            if (s->phase == CS_VERIFY &&
                (s->zero_twice == s->selected || now - s->verify_start >= 800000u))
                s->phase = CS_DONE;
            s->due = now + (s->phase == CS_SAMPLE ? 40000u : 80000u);
            return 0;
        }
        if (++s->phase == CS_ENABLE)
            s->spin_start = now;
        if (s->phase == CS_SAMPLE || s->phase == CS_VERIFY) {
            s->verify_start = now;
            s->due = now + 100000u;
            return 0;
        }
    }
    address = (uint8_t)(s->motor + 1u);
    switch (s->phase) {
    case CS_BASELINE:
    case CS_SAMPLE:
    case CS_VERIFY: return pd42_read_rpm(r, address);
    case CS_DISABLE:
    case CS_STOP:
    case CS_RETRY: return pd42_enable(r, address, 0);
    case CS_MODE: return pd42_speed_mode(r, address);
    case CS_ENABLE: return pd42_enable(r, address, 1);
    case CS_SPEED: return pd42_speed(r, address, s->rpm[s->motor], 100);
    case CS_BRAKE: return pd42_brake(r, address);
    default: return 0;
    }
}

static inline void can6_speed_result(Can6Speed *s, int ok, int rpm, uint32_t now) {
    const unsigned bit = 1u << s->motor;
    if (s->phase == CS_SAMPLE) {
        const int target = s->rpm[s->motor];
        const int directional_rpm = target < 0 ? -rpm : rpm;
        const int magnitude = target < 0 ? -target : target;
        if (directional_rpm < -2 || directional_rpm > 2 * magnitude)
            ok = 0;
        if (ok && directional_rpm >= magnitude - 5 && directional_rpm <= magnitude + 5)
            s->observed |= bit;
    }
    if (s->phase == CS_BASELINE && rpm)
        ok = 0;
    if (s->phase < CS_STOP && !ok) {
        s->failed |= bit;
        can6_speed_stop(s, now);
        return;
    }
    if (s->phase == CS_STOP && !ok) {
        s->retry |= bit;
        s->failed |= bit;
    }
    if ((s->phase == CS_STOP || s->phase == CS_RETRY) && ok)
        s->disabled |= bit;
    if (s->phase == CS_VERIFY) {
        if (!ok || rpm) {
            s->zero_once &= (uint8_t)~bit;
            s->zero_twice &= (uint8_t)~bit;
        } else if (s->zero_once & bit) {
            s->zero_twice |= bit;
        } else {
            s->zero_once |= bit;
        }
    }
    ++s->motor;
    s->due = now + 2000u;
}
#endif
