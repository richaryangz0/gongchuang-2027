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
#define BOARD_IMU_ENABLE 0 /* opt-in provisional PB8=SCL, PB9=SDA; 3.3V pullups */
#endif

/* ---- 电源开关（4 路，高电平导通）与启动按键 ----
 * 引脚集中定义在此，核对后只需改这里与 407/引脚使用表.md。
 * 复位/死机期间 GPIO 浮空，由开关电路下拉电阻保证默认断电。 */
#define BOARD_POWER_PORT    GPIOC
#define BOARD_PWR_42        GPIO_Pin_1 /* PC1 42步进电源 */
#define BOARD_PWR_35        GPIO_Pin_2 /* PC2 35步进电源 */
#define BOARD_PWR_SERVO     GPIO_Pin_3 /* PC3 舵机电源 */
#define BOARD_PWR_AUX       GPIO_Pin_4 /* PC4 其他外设电源(IMU/蓝牙/编码器) */
#define BOARD_BTN_PORT      GPIOC
#define BOARD_BTN_PIN       GPIO_Pin_13 /* PC13 启动按键，内部上拉，低电平触发 */

/* ---- 独立里程计编码器（PD-1503-ENC ABZ，TIM 编码器接口模式四倍频）----
 * 2026-11-14 分配：ENC1=TIM2 CH1/CH2(PA0/PA1，32 位)；ENC2=TIM4 CH1/CH2(PB6/PB7，16 位)。
 * 两组脚在 DS8626 Table 7 均为 FT（5V 容忍输入），编码器 5V 推挽供电可直接接入。
 * 纯输入、内部上拉：编码器未供电时 A/B 同为高，不产生伪计数；本模块不驱动任何外部器件。
 * Z（每转 1 个 4µs 脉冲）本轮不接。预留与 A/B 同定时器的 CH3 输入捕获：
 * ENC1=PA2(TIM2_CH3)、ENC2=PD14(TIM4_CH3)，用于每转标定/打滑检测。
 * 代码尚未实现 Z 捕获（无 Z 宏），实接时再加 TIM2/TIM4 CH3 输入捕获。 */
#ifndef BOARD_ENC_ENABLE
#define BOARD_ENC_ENABLE 1
#endif
#define BOARD_ENC_COUNT     2
#define BOARD_ENC1_TIM      TIM2
#define BOARD_ENC1_PORT     GPIOA
#define BOARD_ENC1_PINS     (GPIO_Pin_0 | GPIO_Pin_1)
#define BOARD_ENC1_AF       GPIO_AF_TIM2
#define BOARD_ENC1_MASK     0xFFFFFFFFu
#define BOARD_ENC2_TIM      TIM4
#define BOARD_ENC2_PORT     GPIOB
#define BOARD_ENC2_PINS     (GPIO_Pin_6 | GPIO_Pin_7)
#define BOARD_ENC2_AF       GPIO_AF_TIM4
#define BOARD_ENC2_MASK     0x0000FFFFu

/* ---- CAN2 只读轮询开关（默认关）----
 * 打开后会按 1..4 号地址轮询四轮电机轴 RPM，只读状态、不发速度/使能。
 * 必须有驱动器在线并会 ACK，否则重发会让总线进 bus-off；台架无驱动器时保持 0。 */
#ifndef BOARD_CAN_SCHED_ENABLE
#define BOARD_CAN_SCHED_ENABLE 0
#endif

/* ---- 舵机 PWM（TIM8，50Hz，0.5–2.5ms 对应 0–180°）----
 * 2026-11-15 分配：SERVO1 = TIM8_CH1 / PC6（AF3）；后续 SERVO2/3 计划
 * TIM8_CH2/CH3（PC7/PC8），同一定时器时序一致。
 * 计数时钟 500kHz、周期 10000 计数，角度换算见 Core/servo.h。
 * 换引脚只改这里的宏与 board.c 的 board_servo_init()，不碰 Core 逻辑。 */
#ifndef BOARD_SERVO_ENABLE
#define BOARD_SERVO_ENABLE 0
#endif
#define BOARD_SERVO_TIM      TIM8
#define BOARD_SERVO1_GPIO    GPIOC
#define BOARD_SERVO1_PIN     GPIO_Pin_6
#define BOARD_SERVO1_AF      GPIO_AF_TIM8
#define BOARD_SERVO1_CHANNEL TIM_Channel_1

/* 执行器上电集合。BOARD_SERVO_ENABLE=0 时不纳入 PC3：舵机模块关闭时
 * PC6 不会被配置成 TIM8 复用，此时拉高舵机电源等于给未初始化的脚供电。
 * 依赖上面的 BOARD_SERVO_ENABLE，故定义放在舵机宏之后。 */
#if BOARD_SERVO_ENABLE
#define BOARD_PWR_ACTUATORS (BOARD_PWR_42 | BOARD_PWR_35 | BOARD_PWR_SERVO)
#else
#define BOARD_PWR_ACTUATORS (BOARD_PWR_42 | BOARD_PWR_35)
#endif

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
void board_power_init(void);
void board_power_set(uint16_t pins, int on);
int board_button_pressed(void);
void board_encoder_init(void);
uint32_t board_encoder_raw(int index);
uint32_t board_encoder_mask(int index);
#if BOARD_SERVO_ENABLE
/* TIM8 PWM 初始化（比较值 0 = 不输出脉冲，舵机脱力），board_init 之后调用。
 * 角度→计数换算用 Core/servo.h，这里只收硬件计数值。 */
void board_servo_init(void);
void board_servo_set_counts(unsigned counts);
#endif
MPU6050Bus board_imu_bus(void);
#if BOARD_USB_ENABLE
void board_usb_init(void);      /* USBD_Init + CDC 类；在 board_init 之后调用 */
int board_usb_configured(void); /* 主机完成 SET_CONFIGURATION 后为 1（诊断用） */
#endif
/* Compiled CAN2 adapter: PB12=RX, PB13=TX. Bench main still does not
 * initialize CAN or call it, so this change cannot move a real motor. */
PD42Bus board_can_bus(void);
int board_can_init(void);
/* CAN2 收包：从 FIFO0 取一帧（最多 8 字节载荷）。返回 1=取到，0=当前无帧，
 * -1=总线关闭/硬件错误。调用方负责按 ID 分发给事务或调度器。 */
int board_can_read(uint32_t *id, int *extended, int *remote, uint8_t *data, uint8_t *len);
#endif
