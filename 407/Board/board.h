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
#define BOARD_PWR_ACTUATORS (BOARD_PWR_42 | BOARD_PWR_35 | BOARD_PWR_SERVO)
#define BOARD_BTN_PORT      GPIOC
#define BOARD_BTN_PIN       GPIO_Pin_13 /* PC13 启动按键，内部上拉，低电平触发 */

/* ---- 独立里程计编码器（PD-1503-ENC ABZ，TIM 编码器接口模式四倍频）----
 * 2026-11-14 分配：ENC1=TIM2 CH1/CH2(PA0/PA1，32 位)；ENC2=TIM4 CH1/CH2(PB6/PB7，16 位)。
 * 两组脚在 DS8626 Table 7 均为 FT（5V 容忍输入），编码器 5V 推挽供电可直接接入。
 * 纯输入、内部上拉：编码器未供电时 A/B 同为高，不产生伪计数；本模块不驱动任何外部器件。
 * Z（每转 1 个 4µs 脉冲）本轮不接，预留 TIM3_CH1/CH2(PA6/PA7) 输入捕获做每转标定/打滑检测。 */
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

/* ---- USB OTG_FS（PA11=DM / PA12=DP，AF10）----
 * 开关分两层：
 *   BOARD_USB_ENABLE —— 编译 USB CDC 驱动（默认 0：台架不碰 USB）；
 *   BOARD_USB_TEST  —— 用最小回环 main 替换正式 main（默认 0）。
 * 测试流程：两个都置 1 → Keil 编译烧录 → 设备管理器看枚举（ST 虚拟串口，
 * VID 0483 PID 5740）→ 串口助手发什么收什么即回环通。
 * 板级约束（见引脚使用表）：OTG_FS 只用 PA11/PA12；SOF(PA8)/VBUS(PA9)/
 * ID(PA10) 归舵机与 USART1，VBUS 检测必须保持禁用（usb_conf.h）。 */
#ifndef BOARD_USB_ENABLE
#define BOARD_USB_ENABLE 0
#endif
#ifndef BOARD_USB_TEST
#define BOARD_USB_TEST 0
#endif
#if BOARD_USB_TEST && !BOARD_USB_ENABLE
#error "BOARD_USB_TEST requires BOARD_USB_ENABLE=1"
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
