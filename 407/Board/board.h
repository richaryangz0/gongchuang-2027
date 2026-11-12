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
void board_init(void);
uint32_t board_micros(void);
uint32_t board_boot_id(void);
int board_rx_byte(uint8_t *byte);
uint16_t board_take_rx_fault(void);
uint16_t board_live_faults(void);
int board_tx(const WireFrame *f);
void board_watchdog_feed(void);
MPU6050Bus board_imu_bus(void);
/* Compiled CAN2 adapter: PB12=RX, PB13=TX. Bench main still does not
 * initialize CAN or call it, so this change cannot move a real motor. */
PD42Bus board_can_bus(void);
int board_can_init(void);
#endif
