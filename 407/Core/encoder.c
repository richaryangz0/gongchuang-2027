#include "encoder.h"

void encoder_init(Encoder *e, uint32_t raw, uint32_t mask) {
    e->mask = mask;
    e->last = raw & mask;
    e->total = 0;
    e->ready = 1;
}

/* 把本次计数与上次的差解释成有符号增量。mask 必须是 2^n−1：
 * 先按位宽取差，再看最高位判断方向，最后把超出位宽的高位补齐成负号。 */
int32_t encoder_update(Encoder *e, uint32_t raw) {
    uint32_t d = (raw - e->last) & e->mask;
    if (d & ((e->mask >> 1) + 1u))
        d |= ~e->mask;
    e->last = raw & e->mask;
    e->total += (int32_t)d;
    return (int32_t)d;
}

int64_t encoder_distance_um(const Encoder *e) {
    return ((int64_t)e->total * ENCODER_UM_PER_REV) / ENCODER_COUNTS_PER_REV;
}
