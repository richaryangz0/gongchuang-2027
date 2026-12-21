#pragma once
#include "wheel_group.h"

typedef struct {
    WheelGroup group;
    uint8_t packet[11], used, enabled, speed_mode, drop_speed_ack;
    uint8_t drop_disable_ack, moving_at_verify;
    uint32_t clock, response_at, speed_writes;
    int16_t applied[4];
    int started, active, chassis_only;
} WheelBus;

void wheel_bus_advance(WheelBus *bus, Safety *safety, uint32_t now);
