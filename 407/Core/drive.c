#include "drive.h"

int drive_linear(PD42Request *r, uint8_t addr, uint8_t axis, int32_t um,
                 uint8_t reverse, uint16_t rpm, uint8_t accel) {
    uint32_t travel, pitch, counts;
    if (axis > DRIVE_EXTEND || um < 0 || um > (axis == DRIVE_LIFT ? 145000 : 190000))
        return 0;
    /* 模型在上端和缩回端回零，正行程分别向下和向外。直连，2GT 每齿 2 mm。
     * counts = round(um * 51200 / pitch_um)，约去 200 后乘积适合 32 位。 */
    travel = axis == DRIVE_LIFT ? 145000u - (uint32_t)um : (uint32_t)um;
    pitch = axis == DRIVE_LIFT ? 240u : 200u;
    counts = (travel * 256u + pitch / 2u) / pitch;
    return pdxx_position(r, addr, reverse, accel, rpm, counts);
}

int drive_wheel(PD42Request *r, uint8_t addr, int32_t steps_s, uint8_t accel) {
    if (steps_s < -4000 || steps_s > 4000 || accel > 200u)
        return 0;
    /* 沿用 v2 暂定 3200 等效步/转。低于 F1 的 0.1 RPM 下限按停轮建模。 */
    if (steps_s >= -5 && steps_s <= 5)
        return pd42_brake(r, addr);
    return pd42_speed(r, addr, (float)steps_s * 60.0f / 3200.0f, accel);
}

int home_start(HomeAxis *h, HomeConfig c, uint32_t now, PD42Request *next) {
    if (h->state != HOME_IDLE || !c.timeout_ms || c.timeout_ms > 60000u || c.mode > 2u ||
        !pdxx_home_config(next, c.addr, c.input, c.reverse, c.rpm))
        return 0;
    h->config = c;
    h->running = 0;
    h->started_ms = now;
    h->state = HOME_CONFIG;
    return 1;
}

int home_step(HomeAxis *h, const PD42Transaction *ack, uint32_t now, PD42Request *next) {
    const HomeConfig *c = &h->config;
    uint8_t status;
    if (h->state < HOME_CONFIG || h->state > HOME_POLL)
        return 0;
    if (now - h->started_ms >= c->timeout_ms)
        goto fault;
    if (!ack)
        return 0;
    if (ack->state != PD42_OK || ack->reply[1] != c->addr || ack->reply[3] != 1u)
        goto fault;
    if (h->state == HOME_CONFIG && ack->reply[2] == 0x91) {
        if (ack->reply[4] != c->input || ack->reply[5] != c->reverse)
            goto fault;
        h->state = HOME_TRIGGER;
        return pdxx_home_trigger(next, c->addr, c->mode);
    }
    if (h->state == HOME_TRIGGER && ack->reply[2] == 0x92 && ack->reply[4] == c->mode) {
        h->state = HOME_POLL;
        return pdxx_read_match(next, c->addr, 0x96);
    }
    if (h->state != HOME_POLL || ack->reply[2] != 0x96)
        goto fault;
    status = ack->reply[4];
    if (status == 2u && h->running) {
        h->state = HOME_DONE;
        return 0;
    }
    if (status > 1u || (!status && h->running))
        goto fault; /* 旧的完成标志、失败、状态倒退均不能建立原点 */
    if (status == 1u)
        h->running = 1;
    return pdxx_read_match(next, c->addr, 0x96);
fault:
    h->state = HOME_FAULT;
    return pdxx_home_abort(next, c->addr);
}
