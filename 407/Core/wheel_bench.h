#ifndef GC_WHEEL_BENCH_H
#define GC_WHEEL_BENCH_H
#include "pd42.h"

/* 固定地址 1，单次有限时动作。仿真测试与 Keil 共用状态转换。 */
enum {
    WHEEL_IDLE, WHEEL_BASELINE, WHEEL_PRE_DISABLE, WHEEL_MODE, WHEEL_ENABLE,
    WHEEL_SPEED, WHEEL_SAMPLE, WHEEL_STOP, WHEEL_BRAKE, WHEEL_STOP_RETRY,
    WHEEL_VERIFY, WHEEL_DONE
};

#define WHEEL_BENCH_RPM 20
#define WHEEL_BENCH_US 600000u

typedef struct {
    uint8_t phase, failed, observed, stopped;
    uint32_t due, spin_start, verify_start;
} WheelBench;

static inline int wheel_due(uint32_t now, uint32_t due) {
    return (int32_t)(now - due) >= 0;
}

static inline void wheel_bench_abort(WheelBench *w, uint32_t now) {
    if (w->phase > WHEEL_IDLE && w->phase < WHEEL_STOP) {
        w->failed = 1;
        w->phase = WHEEL_STOP;
        w->due = now;
    }
}

static inline int wheel_request(WheelBench *w, PD42Request *r, uint32_t now) {
    if (w->phase == WHEEL_SAMPLE && now - w->spin_start >= WHEEL_BENCH_US)
        w->phase = WHEEL_STOP;
    if (!wheel_due(now, w->due))
        return 0;
    switch (w->phase) {
    case WHEEL_BASELINE:
    case WHEEL_SAMPLE:
    case WHEEL_VERIFY: return pd42_read_rpm(r, 1);
    case WHEEL_PRE_DISABLE:
    case WHEEL_STOP:
    case WHEEL_STOP_RETRY: return pd42_enable(r, 1, 0);
    case WHEEL_ENABLE: return pd42_enable(r, 1, 1);
    case WHEEL_MODE: return pd42_speed_mode(r, 1);
    case WHEEL_SPEED: return pd42_speed(r, 1, WHEEL_BENCH_RPM, 100);
    case WHEEL_BRAKE: return pd42_brake(r, 1);
    default: return 0;
    }
}

static inline void wheel_result(WheelBench *w, int ok, int16_t rpm, uint32_t now) {
    w->due = now;
    switch (w->phase) {
    case WHEEL_BASELINE:
        if (!ok || rpm) {
            w->failed = 1;
            w->phase = WHEEL_DONE;
        } else {
            w->phase = WHEEL_PRE_DISABLE;
        }
        break;
    case WHEEL_PRE_DISABLE:
    case WHEEL_MODE:
    case WHEEL_ENABLE:
        if (ok)
            ++w->phase;
        else
            wheel_bench_abort(w, now);
        break;
    case WHEEL_SPEED:
        if (ok) {
            w->phase = WHEEL_SAMPLE;
            w->due = now + 100000u;
        } else {
            wheel_bench_abort(w, now);
        }
        break;
    case WHEEL_SAMPLE:
        if (!ok || rpm < 0 || rpm > 2 * WHEEL_BENCH_RPM) {
            wheel_bench_abort(w, now);
        } else {
            if (rpm >= 15 && rpm <= 25)
                w->observed = 1;
            w->due = now + 80000u;
        }
        break;
    case WHEEL_STOP:
        if (ok) {
            w->phase = WHEEL_VERIFY;
            w->verify_start = now;
            w->due = now + 80000u;
        } else {
            w->failed = 1;
            w->phase = WHEEL_BRAKE;
        }
        break;
    case WHEEL_BRAKE:
        w->phase = WHEEL_STOP_RETRY;
        break;
    case WHEEL_STOP_RETRY:
        if (ok) {
            w->phase = WHEEL_VERIFY;
            w->verify_start = now;
            w->due = now + 80000u;
        } else {
            w->phase = WHEEL_DONE;
        }
        break;
    case WHEEL_VERIFY:
        w->stopped = ok && rpm == 0 ? (uint8_t)(w->stopped + 1u) : 0;
        if (w->stopped >= 2u || now - w->verify_start >= 800000u)
            w->phase = WHEEL_DONE;
        else
            w->due = now + 80000u;
        break;
    default: break;
    }
}
#endif
