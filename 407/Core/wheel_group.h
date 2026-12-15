#ifndef GC_WHEEL_GROUP_H
#define GC_WHEEL_GROUP_H
#include "pd42.h"
#include "safety.h"

#define WHEEL_GROUP_RATE_US 25000u
#define WHEEL_GROUP_STEPS_PER_REV 3200u

typedef struct {
    uint8_t address[4]; /* FL、FR、RL、RR，须与实车标定表一致 */
    int8_t direction[4]; /* 车体正轮速对应电机正转为 +1，反转为 -1 */
} WheelWiring;

typedef struct {
    PD42Transaction tx;
    WheelWiring wiring;
    int16_t goal[4];
    uint32_t token, stop_epoch, last_group_us;
    uint16_t seq;
    uint8_t enabled, mode_ready, in_group, wheel, pending, latched;
    uint8_t stopping, stop_failed, configured;
} WheelGroup;

/* 通过注入总线验证。默认实机 main 未挂接该调度器。 */
int wheel_group_init(WheelGroup *g, PD42Bus bus, const WheelWiring *wiring, uint32_t now);
void wheel_group_tick(WheelGroup *g, const Safety *s, uint32_t now);
void wheel_group_receive(WheelGroup *g, const Safety *s, uint32_t id, int extended, int remote,
                         const uint8_t *p, uint8_t n, uint32_t now);
#endif
