/* 仿真 PD42 接收分片并按厂商帧回复。计时基于 500 kbit/s 只读实测的量级。 */
#include "wheel_bus.h"
#include <math.h>
#include <string.h>

static int transmit(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    WheelBus *bus = ctx;
    if (n > 8 || bus->used + n > sizeof bus->packet || id < 0x1001 || id > 0x1004)
        return -1;
    memcpy(bus->packet + bus->used, p, n);
    bus->used += n;
    if (bus->packet[1] != id - 0x1000)
        return -1;
    bus->response_at = bus->clock + 1800u;
    return 0;
}

static int complete(void *ctx, int mailbox) {
    (void)ctx;
    return mailbox == 0;
}

static void cancel(void *ctx, int mailbox) {
    (void)mailbox;
    ((WheelBus *)ctx)->used = 0;
}

static uint8_t checksum(const uint8_t *bytes, unsigned size) {
    uint8_t result = 0;
    for (unsigned i = 0; i < size; ++i)
        result += bytes[i];
    return result;
}

static void respond(WheelBus *bus, Safety *safety) {
    const uint8_t *p = bus->packet;
    unsigned n = bus->used;
    bus->used = 0;
    if (n < 5 || p[0] != 0xc5 || p[n-1] != 0x5c || checksum(p, n-2) != p[n-2])
        return;
    unsigned index = p[1]-1, bit = 1u << index;
    uint8_t ack[8] = {0xc5, p[1], p[2], 1};
    uint8_t len = 6;
    if (p[2] == 0xfa && n == 6 && p[3] <= 1) {
        len = 7;
        ack[4] = p[3];
        if (p[3]) {
            bus->enabled &= ~bit;
            bus->applied[index] = 0;
            if (bus->group.latched && bus->drop_disable_ack == p[1]) {
                bus->drop_disable_ack = 0; /* 仅丢第一次停车失能应答，允许后续补救。 */
                return;
            }
        } else {
            bus->enabled |= bit;
        }
    } else if (p[2] == 0x62 && n == 6 && p[3] == 1) {
        len = 7;
        ack[4] = 1;
        bus->speed_mode |= bit;
    } else if (p[2] == 0xf1 && n == 11 && p[3] <= 1 && p[4] <= 200 &&
               (bus->speed_mode & bus->enabled & bit)) {
        uint32_t bytes = ((uint32_t)p[5]<<24) | ((uint32_t)p[6]<<16) | (p[7]<<8) | p[8];
        float rpm;
        memcpy(&rpm, &bytes, sizeof rpm);
        const float max_rpm = CHASSIS_MAX_STEPS_S * 60.0f / WHEEL_GROUP_STEPS_PER_REV;
        if (!(rpm >= 0.1f && rpm <= max_rpm))
            return;
        const float steps = rpm * WHEEL_GROUP_STEPS_PER_REV / 60.0f;
        bus->applied[index] = (int16_t)lroundf(p[3] ? -steps : steps);
        ++bus->speed_writes;
        if (bus->drop_speed_ack == p[1])
            return; /* 驱动器可能已执行，但应答丢失。 */
    } else if (p[2] == 0xfc && n == 5) {
        bus->applied[index] = 0;
    } else if (p[2] == 0x29 && n == 5) {
        int16_t rpm = (int16_t)lroundf(bus->applied[index]*60.f/WHEEL_GROUP_STEPS_PER_REV);
        if (bus->group.latched && bus->moving_at_verify == p[1]) {
            bus->moving_at_verify = 0; /* 模拟首次复查仍有余转，随后的读数恢复正常。 */
            /* 2 RPM 才超过 WHEEL_STOP_RPM_TOL（1）：1 RPM 属驱动器整数回包分辨率，
             * 固件按静止处理，注进去不再构成未停车。 */
            rpm = 2;
        }
        len = 8;
        ack[4] = (uint8_t)((uint16_t)rpm >> 8);
        ack[5] = (uint8_t)rpm;
    } else {
        ack[3] = 0xe6;
    }
    ack[len-2] = checksum(ack, len-2);
    ack[len-1] = 0x5c;
    wheel_group_receive(&bus->group, safety, 1, 1, 0, ack, len, bus->clock);
}

void wheel_bus_advance(WheelBus *bus, Safety *safety, uint32_t now) {
    if (!bus->active)
        return;
    if (!bus->started) {
        const WheelWiring wiring = CHASSIS_WIRING_1005;
        PD42Bus driver = {bus, transmit, complete, cancel};
        bus->clock = now;
        bus->started = wheel_group_init(&bus->group, driver, &wiring, now);
    }
    /* 不用 Python 帧率替代 CAN 主循环。长时间挂起时先让看门狗判超时。 */
    if (now - bus->clock >= CMD_TIMEOUT_US)
        bus->clock = now - 100u;
    while (now - bus->clock >= 100u) {
        bus->clock += 100u;
        wheel_group_service(&bus->group, safety, bus->clock);
        if (bus->group.tx.state == PD42_ACK && bus->used &&
            (int32_t)(bus->clock - bus->response_at) >= 0)
            respond(bus, safety);
        if (bus->group.tx.state == PD42_IDLE)
            bus->used = 0;
    }
}
