/* ============================================================================
 * imu660ra —— 六轴 IMU 驱动状态机（纯逻辑，可在电脑上测试）
 *
 * 自动识别三种芯片：逐飞 IMU660RA（ICM-42605）、MPU6050、MPU6500。
 * 备件现实：车上原配 MPU6050（烧毁），现有 ICM-42605 模块与 MPU6500 备件，
 * 一套固件换模块即用。三者 WHO_AM_I 寄存器同为 0x75，I2C 地址由探测得出。
 *
 * 探测：逐个试地址 {0x18,0x19,0x68,0x69}（逐飞模块手册写 0x18/0x19，
 * InvenSense/MPU 系写 0x68/0x69），按 WHO_AM_I 分路径：
 *   0x42 ICM-42605：软复位→PWR_MGMT0=0x0F 低噪声→GYRO/ACCEL_CONFIG0=0x47；
 *         数据 0x1D 起 14 字节（温度2+加速度6+陀螺6），INT_STATUS=0x2D bit3。
 *   0x68 MPU6050 / 0x70 MPU6500：寄存器布局相同（0x75 读回 ID 不同），
 *         复位→时钟→DLPF/采样率/量程/中断使能；数据 0x3B 起 14 字节
 *         （加速度6+温度2+陀螺6），INT_STATUS=0x3A bit0。
 * 量程统一 ±500°/s、±4g：65.5 LSB/(°/s)、8192 LSB/g，Pi 侧换算常量不变。
 * 温度换算不同（ICM: /132.48+25；MPU: /340+36.53），仅诊断用。无磁力计。
 * 运行：每 5ms 轮询 DATA_RDY，ODR/轮询均 200Hz。纯状态机 + 纯算术，
 * 不碰寄存器，主机可直接测（把 bus 换成假实现即可）。
 * ============================================================================
 */
#ifndef GC_IMU660RA_H
#define GC_IMU660RA_H
#include <stdint.h>
/* 地址是 7 位地址（逐飞模块 SDO 接地 0x18、悬空/接高 0x19；MPU 系 AD0 决定 0x68/0x69），
 * 不是左移后的 STM32 写地址。 */
typedef struct {
    void *ctx;
    int (*read)(void *, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n);  /* 读 n 字节 */
    int (*write)(void *, uint8_t address, uint8_t reg, uint8_t value);         /* 写 1 字节 */
} Imu660RaBus;
/* IMU 驱动状态：state=初始化进度, valid=数据是否新鲜有效,
 * whoami=最后一次探测读到的芯片 ID（0x42/0x68/0x70）。 */
typedef struct {
    Imu660RaBus bus;
    uint8_t address, probe, state, valid, whoami;
    uint16_t seq;
    uint32_t deadline_us, sampled_us, errors;
    int16_t accel[3], gyro[3], temperature;  /* 原始寄存器值（未换算） */
} Imu660Ra;
/* 初始化：记总线，进入地址/芯片探测状态机（地址和芯片都不用指定）。 */
void imu660ra_init(Imu660Ra *m, Imu660RaBus bus, uint32_t now);
/* 周期推进：到点就做下一步（探测/初始化/读数据）。有新样本返回 1。 */
int imu660ra_tick(Imu660Ra *m, uint32_t now);
#endif
