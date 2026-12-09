/* ============================================================================
 * mpu6050 —— MPU6050 六轴 IMU 驱动状态机（纯逻辑，可在电脑上测试）
 *
 * 干什么：按固定时序初始化 MPU6050（复位→写量程配置→逐项校验回读），
 * 之后周期性读加速度/角速度/温度。它不直接碰 I2C 寄存器——
 * 只通过 MPU6050Bus 抽象接口读写，具体 I2C 时序在 Board 层实现（硬件 I2C1）。
 *
 * 量程：±4g（8192 LSB/g）、±500°/s（65.5 LSB/(°/s)）。
 * 换算：rad/s = raw × π/(180×65.5)；温度 = raw/340 + 36.53 ℃。无磁力计。
 * 纯状态机 + 纯算术：不碰寄存器，主机可直接测（把 bus 换成假实现即可）。
 * ============================================================================
 */
#ifndef GC_MPU6050_H
#define GC_MPU6050_H
#include <stdint.h>
/* 地址是 7 位地址（0x68/0x69），不是左移后的 STM32 写地址。 */
typedef struct {
    void *ctx;
    int (*read)(void *, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n);  /* 读 n 字节 */
    int (*write)(void *, uint8_t address, uint8_t reg, uint8_t value);         /* 写 1 字节 */
} MPU6050Bus;
/* IMU 驱动状态：state=初始化进度, valid=数据是否新鲜有效 */
typedef struct {
    MPU6050Bus bus;
    uint8_t address, state, valid;
    uint16_t seq;
    uint32_t deadline_us, sampled_us, errors;
    int16_t accel[3], gyro[3], temperature;  /* 原始寄存器值（未换算） */
} MPU6050;
/* 初始化：记总线/地址，进入初始化状态机。 */
void mpu6050_init(MPU6050 *m, MPU6050Bus bus, uint8_t address, uint32_t now);
/* 周期推进：到点就做下一步（初始化/读数据）。有新样本返回 1。 */
int mpu6050_tick(MPU6050 *m, uint32_t now);
#endif
