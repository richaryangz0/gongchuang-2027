#include "imu660ra.h"
#include <string.h>
enum {
    IMU660RA_WHO_AM_I = 0x75,
    IMU660RA_WHO_ICM = 0x42,   /* ICM-42605（逐飞 IMU660RA） */
    IMU660RA_WHO_MPU6050 = 0x68,
    IMU660RA_WHO_MPU6500 = 0x70,
    IMU660RA_PROBE_COUNT = 4,
    /* ICM-42605（Bank 0） */
    IMU660RA_DEVICE_CONFIG = 0x11,   /* bit0=1 软复位 */
    IMU660RA_TEMP_DATA1 = 0x1d,      /* 连读 14 字节起点：温度2+加速度6+陀螺6 */
    IMU660RA_INT_STATUS = 0x2d,      /* bit3=DATA_RDY，读后自动清零 */
    IMU660RA_INT_DATA_RDY = 0x08,
    IMU660RA_PWR_MGMT0 = 0x4e,       /* 加速度/陀螺低噪声 + 温度使能 = 0x0F */
    IMU660RA_GYRO_CONFIG0 = 0x4f,    /* 高3位量程、低4位ODR：±500°/s + 200Hz = 0x47 */
    IMU660RA_ACCEL_CONFIG0 = 0x50,   /* ±4g + 200Hz = 0x47 */
    /* MPU6050 / MPU6500（两代寄存器布局一致） */
    MPU_PWR_MGMT1 = 0x6b,
    MPU_SMPLRT_DIV = 0x19,
    MPU_CONFIG = 0x1a,
    MPU_GYRO_CONFIG = 0x1b,
    MPU_ACCEL_CONFIG = 0x1c,
    MPU_INT_ENABLE = 0x38,
    MPU_INT_STATUS = 0x3a,           /* bit0=DATA_RDY，读后自动清零 */
    MPU_INT_DATA_RDY = 0x01,
    MPU_ACCEL_XOUT_H = 0x3b          /* 连读 14 字节起点：加速度6+温度2+陀螺6 */
};
/* ICM-42605 的 I2C 地址随 SDO/SA0 变化（逐飞模块手册 0x18/0x19），MPU 系为
 * 0x68/0x69。上电探测一次定案，之后不再换地址。 */
static const uint8_t probe_addresses[IMU660RA_PROBE_COUNT] = {0x18, 0x19, 0x68, 0x69};
static int16_t signed16(const uint8_t *p) {
    return (int16_t)((uint16_t)((uint16_t)p[0] << 8) | p[1]);
}
static int failed(Imu660Ra *m, uint32_t now) {
    m->valid = 0;
    m->state = 0;
    m->probe = 0;
    ++m->errors;
    m->deadline_us = now + 1000000u;
    return 0;
}
void imu660ra_init(Imu660Ra *m, Imu660RaBus bus, uint32_t now) {
    memset(m, 0, sizeof(*m));
    m->bus = bus;
    m->deadline_us = now;
}
static int icm_tick(Imu660Ra *m, uint32_t now) {
    uint8_t p[14];
    unsigned i;
    if (m->state == 1) {
        /* 软复位，1ms 内完成，等稳了再配置。 */
        if (!m->bus.write(m->bus.ctx, m->address, IMU660RA_DEVICE_CONFIG, 0x01))
            return failed(m, now);
        m->state = 2;
        m->deadline_us = now + 100000u;
        return 0;
    }
    if (m->state == 2) {
        /* 复位后确认 ID，再开陀螺/加速度计低噪声模式。 */
        if (!m->bus.read(m->bus.ctx, m->address, IMU660RA_WHO_AM_I, p, 1) || p[0] != IMU660RA_WHO_ICM ||
            !m->bus.write(m->bus.ctx, m->address, IMU660RA_PWR_MGMT0, 0x0f) ||
            !m->bus.read(m->bus.ctx, m->address, IMU660RA_PWR_MGMT0, p, 1) || p[0] != 0x0f)
            return failed(m, now);
        m->state = 3;
        m->deadline_us = now + 1000u;
        return 0;
    }
    if (m->state == 3) {
        if (!m->bus.write(m->bus.ctx, m->address, IMU660RA_GYRO_CONFIG0, 0x47) ||
            !m->bus.read(m->bus.ctx, m->address, IMU660RA_GYRO_CONFIG0, p, 1) || p[0] != 0x47)
            return failed(m, now);
        m->state = 4;
        m->deadline_us = now + 1000u;
        return 0;
    }
    if (m->state == 4) {
        /* 最后一项配置后等陀螺低噪声启动（规格 ~45ms）再出第一个样本。 */
        if (!m->bus.write(m->bus.ctx, m->address, IMU660RA_ACCEL_CONFIG0, 0x47) ||
            !m->bus.read(m->bus.ctx, m->address, IMU660RA_ACCEL_CONFIG0, p, 1) || p[0] != 0x47)
            return failed(m, now);
        m->state = 5;
        m->deadline_us = now + 100000u;
        return 0;
    }
    m->deadline_us = now + 5000u;
    if (!m->bus.read(m->bus.ctx, m->address, IMU660RA_INT_STATUS, p, 1))
        return failed(m, now);
    if (!(p[0] & IMU660RA_INT_DATA_RDY)) {
        if (m->valid && (uint32_t)(now - m->sampled_us) > 20000u)
            m->valid = 0;
        return 0;
    }
    if (!m->bus.read(m->bus.ctx, m->address, IMU660RA_TEMP_DATA1, p, 14))
        return failed(m, now);
    m->temperature = signed16(p);
    for (i = 0; i < 3; i++) {
        m->accel[i] = signed16(p + 2 + 2 * i);
        m->gyro[i] = signed16(p + 8 + 2 * i);
    }
    m->sampled_us = now;
    ++m->seq;
    m->valid = 1;
    return 1;
}
static int mpu_tick(Imu660Ra *m, uint32_t now) {
    static const uint8_t regs[5] = {MPU_CONFIG, MPU_SMPLRT_DIV, MPU_GYRO_CONFIG,
                                    MPU_ACCEL_CONFIG, MPU_INT_ENABLE};
    static const uint8_t vals[5] = {0x03, 0x04, 0x08, 0x08, 0x01};
    uint8_t p[14];
    unsigned i;
    if (m->state == 1) {
        if (!m->bus.write(m->bus.ctx, m->address, MPU_PWR_MGMT1, 0x80))
            return failed(m, now);
        m->state = 2;
        m->deadline_us = now + 100000u;
        return 0;
    }
    if (m->state == 2) {
        /* 复位后上时钟（PLL），MPU6500 与 6050 同布局。 */
        if (!m->bus.write(m->bus.ctx, m->address, MPU_PWR_MGMT1, 0x01) ||
            !m->bus.read(m->bus.ctx, m->address, MPU_PWR_MGMT1, p, 1) || p[0] != 0x01)
            return failed(m, now);
        m->state = 3;
        m->deadline_us = now + 30000u;
        return 0;
    }
    if (m->state <= 7) {
        i = (unsigned)m->state - 3u;
        if (!m->bus.write(m->bus.ctx, m->address, regs[i], vals[i]) ||
            !m->bus.read(m->bus.ctx, m->address, regs[i], p, 1) || p[0] != vals[i])
            return failed(m, now);
        ++m->state;
        m->deadline_us = now + (i == 4u ? 50000u : 1000u);
        return 0;
    }
    m->deadline_us = now + 5000u;
    if (!m->bus.read(m->bus.ctx, m->address, MPU_INT_STATUS, p, 1))
        return failed(m, now);
    if (!(p[0] & MPU_INT_DATA_RDY)) {
        if (m->valid && (uint32_t)(now - m->sampled_us) > 20000u)
            m->valid = 0;
        return 0;
    }
    if (!m->bus.read(m->bus.ctx, m->address, MPU_ACCEL_XOUT_H, p, 14))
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
int imu660ra_tick(Imu660Ra *m, uint32_t now) {
    uint8_t p[1];
    if ((int32_t)(now - m->deadline_us) < 0)
        return 0;
    if (m->state == 0) {
        /* 地址/芯片探测：一次只试一个候选，全 miss 才算一次错误。 */
        uint8_t who = 0;
        if (m->bus.read(m->bus.ctx, probe_addresses[m->probe], IMU660RA_WHO_AM_I, p, 1)) {
            who = p[0];
            m->whoami = who;
        }
        if (who != IMU660RA_WHO_ICM && who != IMU660RA_WHO_MPU6050 && who != IMU660RA_WHO_MPU6500) {
            if (++m->probe >= IMU660RA_PROBE_COUNT)
                return failed(m, now);
            m->deadline_us = now + 10000u;
            return 0;
        }
        m->address = probe_addresses[m->probe];
        m->state = 1;
        m->deadline_us = now;
        return 0;
    }
    if (m->whoami == IMU660RA_WHO_ICM)
        return icm_tick(m, now);
    return mpu_tick(m, now);
}
