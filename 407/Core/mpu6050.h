#ifndef GC_MPU6050_H
#define GC_MPU6050_H
#include <stdint.h>
/* All addresses are 7-bit (0x68/0x69), not left-shifted STM32 wire addresses. */
typedef struct {
    void *ctx;
    int (*read)(void *, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n);
    int (*write)(void *, uint8_t address, uint8_t reg, uint8_t value);
} MPU6050Bus;
typedef struct {
    MPU6050Bus bus;
    uint8_t address, state, valid;
    uint16_t seq;
    uint32_t deadline_us, sampled_us, errors;
    int16_t accel[3], gyro[3], temperature;
} MPU6050;
/* +/-4g:8192 LSB/g; +/-500 deg/s:65.5 LSB/(deg/s).
 * rad/s = raw*pi/(180*65.5); degC = raw/340 + 36.53. No magnetometer. */
void mpu6050_init(MPU6050 *m, MPU6050Bus bus, uint8_t address, uint32_t now);
int mpu6050_tick(MPU6050 *m, uint32_t now);
#endif
