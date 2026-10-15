#include "mpu6050.h"
#include <string.h>
static int16_t signed16(const uint8_t *p) {
    return (int16_t)((uint16_t)((uint16_t)p[0] << 8) | p[1]);
}
static int failed(MPU6050 *m, uint32_t now) {
    m->valid = 0;
    m->state = 0;
    ++m->errors;
    m->deadline_us = now + 1000000u;
    return 0;
}
void mpu6050_init(MPU6050 *m, MPU6050Bus bus, uint8_t address, uint32_t now) {
    memset(m, 0, sizeof(*m));
    m->bus = bus;
    m->address = address;
    m->deadline_us = now;
}
int mpu6050_tick(MPU6050 *m, uint32_t now) {
    uint8_t p[14];
    unsigned i;
    static const uint8_t regs[6] = {0x6b, 0x1a, 0x19, 0x1b, 0x1c, 0x38};
    static const uint8_t vals[6] = {0x01, 0x03, 0x04, 0x08, 0x08, 0x01};
    if ((int32_t)(now - m->deadline_us) < 0)
        return 0;
    if (m->address != 0x68 && m->address != 0x69)
        return failed(m, now);
    if (m->state == 0) {
        if (!m->bus.read(m->bus.ctx, m->address, 0x75, p, 1) || p[0] != 0x68 ||
            !m->bus.write(m->bus.ctx, m->address, 0x6b, 0x80))
            return failed(m, now);
        m->state = 1;
        m->deadline_us = now + 100000u;
        return 0;
    }
    if (m->state <= 6) {
        i = (unsigned)m->state - 1u;
        if (!m->bus.write(m->bus.ctx, m->address, regs[i], vals[i]) ||
            !m->bus.read(m->bus.ctx, m->address, regs[i], p, 1) || p[0] != vals[i])
            return failed(m, now);
        ++m->state;
        m->deadline_us = now + (i == 0u ? 30000u : (i == 5u ? 50000u : 1000u));
        return 0;
    }
    m->deadline_us = now + 5000u;
    if (!m->bus.read(m->bus.ctx, m->address, 0x3a, p, 1))
        return failed(m, now);
    if (!(p[0] & 1u)) {
        if (m->valid && (uint32_t)(now - m->sampled_us) > 20000u)
            m->valid = 0;
        return 0;
    }
    if (!m->bus.read(m->bus.ctx, m->address, 0x3b, p, 14))
        return failed(m, now);
    for (i = 0; i < 3; i++) {
        m->accel[i] = signed16(p + 2 * i);
        m->gyro[i] = signed16(p + 8 + 2 * i);
    }
    m->temperature = signed16(p + 6);
    m->sampled_us = now;
    ++m->seq;
    m->valid = 1;
    return 1;
}
