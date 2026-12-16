#ifndef GC_WHEEL_GROUP_H
#define GC_WHEEL_GROUP_H
#include "pd42.h"
#include "safety.h"

#define WHEEL_GROUP_RATE_US 25000u
#define WHEEL_GROUP_STEPS_PER_REV 3200u
#ifndef CHASSIS_MAX_STEPS_S
#define CHASSIS_MAX_STEPS_S 1066
#endif
#if CHASSIS_MAX_STEPS_S <= 0 || CHASSIS_MAX_STEPS_S > CMD_LIMIT_STEPS_S
#error "Chassis speed limit must fit inside the session command envelope"
#endif

typedef struct {
    uint8_t address[4]; /* FL、FR、RL、RR，须与实车标定表一致 */
    int8_t direction[4]; /* 车体正轮速对应电机正转为 +1，反转为 -1 */
} WheelWiring;

/* 1005 实测接线，Pi 在发包前按轮位处理安装极性。 */
#define CHASSIS_WIRING_1005 {{3, 4, 2, 1}, {1, 1, 1, 1}}

typedef struct {
    PD42Transaction tx;
    WheelWiring wiring;
    int16_t goal[4];
    uint32_t token, stop_epoch, last_group_us;
    uint16_t seq;
    uint8_t enabled, mode_ready, in_group, wheel, pending, latched;
    uint8_t stopping, stop_failed, configured, can_failed;
    uint8_t prepared, stationary, checking, stop_pass;
    uint8_t brake_pending, disable_retry, retried;
    uint32_t verify_us;
} WheelGroup;

/* 同一调度器接 CAN1 或仿真驱动器。 */
int wheel_group_init(WheelGroup *g, PD42Bus bus, const WheelWiring *wiring, uint32_t now);
void wheel_group_tick(WheelGroup *g, const Safety *s, uint32_t now);
void wheel_group_service(WheelGroup *g, Safety *s, uint32_t now);
int wheel_group_ready(const WheelGroup *g, const Safety *s);
void chassis_check(Safety *s, int usb_ready, int imu_ready);
void wheel_group_receive(WheelGroup *g, const Safety *s, uint32_t id, int extended, int remote,
                         const uint8_t *p, uint8_t n, uint32_t now);
#endif
