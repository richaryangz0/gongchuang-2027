#ifndef GC_BOARD_H
#define GC_BOARD_H
#include "wire.h"
#include "pd42.h"
#include "mpu6050.h"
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
MPU6050Bus board_imu_bus(void);
/* Compiled CAN2 adapter: PB12=RX, PB13=TX. Bench main still does not
 * initialize CAN or call it, so this change cannot move a real motor. */
PD42Bus board_can_bus(void);
int board_can_init(void);
#endif
