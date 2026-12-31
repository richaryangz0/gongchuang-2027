/* ============================================================================
 * imu660ra —— 逐飞 IMU660RA（ICM-42605）六轴 IMU 驱动状态机（纯逻辑，可在电脑上测试）
 *
 * 干什么：按固定时序初始化 ICM-42605（地址探测→软复位→开低噪声→写量程并逐项
 * 校验回读），之后周期性读加速度/角速度/温度。它不直接碰 I2C 寄存器——
 * 只通过 Imu660RaBus 抽象接口读写，具体 I2C 时序在 Board 层实现（硬件 I2C1）。
 *
 * 寄存器（Bank 0）：WHO_AM_I=0x75（期望 0x42）、DEVICE_CONFIG=0x11（软复位）、
 * INT_STATUS=0x2D（bit3=DATA_RDY）、TEMP_DATA1=0x1D、PWR_MGMT0=0x4E、
 * GYRO_CONFIG0=0x4F、ACCEL_CONFIG0=0x50；Bank 切换寄存器 0x76（全程只用 Bank 0）。
 * 初始化：探测地址 {0x18,0x19,0x68,0x69}（逐飞模块 SDO/SA0 决定 I2C 地址）→
 * 软复位 → PWR_MGMT0=0x0F（陀螺/加速度计低噪声、温度开）→
 * GYRO_CONFIG0=0x47（±500°/s、200Hz）→ ACCEL_CONFIG0=0x47（±4g、200Hz）。
 * 量程刻意与旧 MPU6050 配置对齐：65.5 LSB/(°/s)、8192 LSB/g，Pi 侧换算常量不变。
 * 温度换算与 MPU6050 不同：°C = raw/132.48 + 25。无磁力计。
 * 运行：每 5ms 读 INT_STATUS，DATA_RDY 后连读 0x1D 起 14 字节
 * （温度2 + 加速度6 + 陀螺6，大端）。ODR 200Hz 与轮询周期一致。
 * 纯状态机 + 纯算术：不碰寄存器，主机可直接测（把 bus 换成假实现即可）。
 * ============================================================================
 */
#ifndef GC_IMU660RA_H
#define GC_IMU660RA_H
#include <stdint.h>
/* 地址是 7 位地址（逐飞模块 SDO 接地 0x18、悬空/接高 0x19），不是左移后的 STM32 写地址。 */
typedef struct {
    void *ctx;
    int (*read)(void *, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n);  /* 读 n 字节 */
    int (*write)(void *, uint8_t address, uint8_t reg, uint8_t value);         /* 写 1 字节 */
} Imu660RaBus;
/* IMU 驱动状态：state=初始化进度, valid=数据是否新鲜有效, whoami=最后一次探测读到的 ID */
typedef struct {
    Imu660RaBus bus;
    uint8_t address, probe, state, valid, whoami;
    uint16_t seq;
    uint32_t deadline_us, sampled_us, errors;
    int16_t accel[3], gyro[3], temperature;  /* 原始寄存器值（未换算） */
} Imu660Ra;
/* 初始化：记总线，进入地址探测状态机（地址不用指定，由探测得出）。 */
void imu660ra_init(Imu660Ra *m, Imu660RaBus bus, uint32_t now);
/* 周期推进：到点就做下一步（探测/初始化/读数据）。有新样本返回 1。 */
int imu660ra_tick(Imu660Ra *m, uint32_t now);
#endif
