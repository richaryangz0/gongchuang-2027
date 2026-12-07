#ifndef GC_BOARD_H
#define GC_BOARD_H
#include "wire.h"
#include "pd42.h"
#include "mpu6050.h"
#include "encoder.h"
/* No actuator output path in this bench image. Production needs reviewed
 * addresses, units, signs and independent enable/stop hardware. */
#define BOARD_CAPABILITIES 1u
#ifndef BOARD_IMU_ENABLE
#define BOARD_IMU_ENABLE 0 /* 硬件 I2C1：PB6=SCL / PB7=SDA（AF4），AD0 下拉 → 0x68 */
#endif

/* ---- 独立里程计编码器（PD-1503-ENC ABZ，TIM 编码器接口模式四倍频）----
 * 2026-12-07 冻结（见 引脚使用表.md）：
 *   ENC1 = TIM3 CH1/CH2（PB4/PB5，AF2，16 位），Z = PD0（EXTI0）；
 *   ENC2 = TIM5 CH1/CH2（PA0/PA1，AF2，32 位），Z = PC1（EXTI1）。
 * 纯输入、内部上拉：编码器未供电时 A/B 同为高，不产生伪计数；本模块不驱动外部器件。
 * Z 相（每转 1 个脉冲）走外部中断，不做定时器输入捕获。 */
#ifndef BOARD_ENC_ENABLE
#define BOARD_ENC_ENABLE 1
#endif
#define BOARD_ENC_COUNT     2
#define BOARD_ENC1_TIM      TIM3
#define BOARD_ENC1_PORT     GPIOB
#define BOARD_ENC1_PINS     (GPIO_Pin_4 | GPIO_Pin_5)
#define BOARD_ENC1_AF       GPIO_AF_TIM3
#define BOARD_ENC1_MASK     0x0000FFFFu
#define BOARD_ENC1_Z_PORT   GPIOD
#define BOARD_ENC1_Z_PIN    GPIO_Pin_0
#define BOARD_ENC2_TIM      TIM5
#define BOARD_ENC2_PORT     GPIOA
#define BOARD_ENC2_PINS     (GPIO_Pin_0 | GPIO_Pin_1)
#define BOARD_ENC2_AF       GPIO_AF_TIM5
#define BOARD_ENC2_MASK     0xFFFFFFFFu
#define BOARD_ENC2_Z_PORT   GPIOC
#define BOARD_ENC2_Z_PIN    GPIO_Pin_1

/* ---- CAN1（电机总线）只读轮询开关（默认关）----
 * 打开后会按 1..4 号地址轮询四轮电机轴 RPM，只读状态、不发速度/使能。
 * 必须有驱动器在线并会 ACK，否则重发会让总线进 bus-off；台架无驱动器时保持 0。 */
#ifndef BOARD_CAN_SCHED_ENABLE
#define BOARD_CAN_SCHED_ENABLE 0
#endif

/* ---- 舵机 PWM（TIM2，50Hz，0.5–2.5ms 对应 0–270°）----
 * 2026-12-07 冻结（见 引脚使用表.md）：三路全 270° 舵机，同一定时器 TIM2：
 *   CH1=PA15（云台，AF1）、CH2=PB3（后转盘，AF1）、CH3=PB10（夹爪，AF1）。
 * PA15(JTDI)/PB3(JTDO) 是 JTAG 脚：F407 无 SWJ_CFG 寄存器，配置成 AF1 后
 * 自动脱离 JTAG（ST-Link 仍走 SWD，不受影响）。
 * 计数时钟 500kHz、周期 10000 计数，角度换算见 Core/servo.h。
 * 换引脚只改这里的宏与 board.c 的 board_servo_init()，不碰 Core 逻辑。 */
#ifndef BOARD_SERVO_ENABLE
#define BOARD_SERVO_ENABLE 0
#endif
#define BOARD_SERVO_TIM      TIM2
#define BOARD_SERVO1_GPIO    GPIOA
#define BOARD_SERVO1_PIN     GPIO_Pin_15
#define BOARD_SERVO1_AF      GPIO_AF_TIM2
#define BOARD_SERVO1_CHANNEL TIM_Channel_1
#define BOARD_SERVO2_GPIO    GPIOB
#define BOARD_SERVO2_PIN     GPIO_Pin_3
#define BOARD_SERVO2_AF      GPIO_AF_TIM2
#define BOARD_SERVO2_CHANNEL TIM_Channel_2
#define BOARD_SERVO3_GPIO    GPIOB
#define BOARD_SERVO3_PIN     GPIO_Pin_10
#define BOARD_SERVO3_AF      GPIO_AF_TIM2
#define BOARD_SERVO3_CHANNEL TIM_Channel_3

/* ---- USB OTG_FS（PA11=DM / PA12=DP，AF10）----
 * 开关分两层：
 *   BOARD_USB_ENABLE —— 编译 USB CDC 驱动并作为正式主链路（默认 1）。
 *                       纯串口台架可改 0，收帧退回 USART1；USART1 定位是日志口；
 *   BOARD_USB_TEST  —— 用测试 main 替换正式 main（默认 0）：
 *     1 = 回环测试（发什么收什么，验证枚举与双向通路）；
 *     2 = 舵机指令测试（模拟 Pi：CDC 收 "s<角度>\n" 驱动舵机，需 BOARD_SERVO_ENABLE=1）。
 * 板级约束（见引脚使用表）：OTG_FS 只用 PA11/PA12；SOF(PA8)/VBUS(PA9)/
 * ID(PA10) 归舵机与 USART1，VBUS 检测必须保持禁用（usb_conf.h）。 */
#ifndef BOARD_USB_ENABLE
#define BOARD_USB_ENABLE 1
#endif
#ifndef BOARD_USB_TEST
#define BOARD_USB_TEST 0
#endif
#if BOARD_USB_TEST && !BOARD_USB_ENABLE
#error "BOARD_USB_TEST requires BOARD_USB_ENABLE=1"
#endif
#if BOARD_USB_TEST == 2 && !BOARD_SERVO_ENABLE
#error "BOARD_USB_TEST=2 (servo command test) requires BOARD_SERVO_ENABLE=1"
#endif

void board_init(void);
uint32_t board_micros(void);
uint32_t board_boot_id(void);
int board_rx_byte(uint8_t *byte);
uint16_t board_take_rx_fault(void);
uint16_t board_live_faults(void);
int board_tx(const WireFrame *f);
void board_watchdog_feed(void);
void board_encoder_init(void);
uint32_t board_encoder_raw(int index);
uint32_t board_encoder_mask(int index);
uint32_t board_encoder_z(int index);
#if BOARD_SERVO_ENABLE
/* TIM2 三路 PWM 初始化（比较值 0 = 不输出脉冲，舵机脱力），board_init 之后调用。
 * channel 0/1/2 → TIM2 CH1/CH2/CH3。角度→计数换算用 Core/servo.h。 */
void board_servo_init(void);
void board_servo_set_counts(int channel, unsigned counts);
#endif
MPU6050Bus board_imu_bus(void);
#if BOARD_USB_ENABLE
void board_usb_init(void);      /* USBD_Init + CDC 类；在 board_init 之后调用 */
int board_usb_configured(void); /* 主机完成 SET_CONFIGURATION 后为 1（诊断用） */
#endif
/* CAN1（电机总线）：PB8=RX, PB9=TX（AF9），500kbps 扩展帧。 */
PD42Bus board_can_bus(void);
int board_can_init(void);
/* CAN1 收包：从 FIFO0 取一帧（最多 8 字节载荷）。返回 1=取到，0=当前无帧，
 * -1=总线关闭/硬件错误。调用方负责按 ID 分发给事务或调度器。 */
int board_can_read(uint32_t *id, int *extended, int *remote, uint8_t *data, uint8_t *len);
#endif
