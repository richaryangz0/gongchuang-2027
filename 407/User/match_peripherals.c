#include "match_peripherals.h"
#include "board.h"
#include "lcd_display.h"
#include "safety.h"
#include <string.h>

#if !BOARD_USB_TEST

#if BOARD_ENC_ENABLE
static Encoder encoders[2];
static uint32_t last_encoder_us;
static uint16_t encoder_seq;
#endif
#if BOARD_IMU_ENABLE
static MPU6050 imu;
#endif
#if BOARD_LCD_ENABLE
static LcdDisplay display;
#endif

void match_peripherals_init(void) {
#if BOARD_ENC_ENABLE
    int i;
    board_encoder_init();
    for (i = 0; i < 2; ++i)
        encoder_init(&encoders[i], board_encoder_raw(i), board_encoder_mask(i));
    last_encoder_us = board_micros();
    encoder_seq = 0u;
#endif
#if BOARD_IMU_ENABLE
    mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
#endif
#if BOARD_LCD_ENABLE
    board_lcd_init();
    memset(&display, 0, sizeof(display));
#endif
}

uint8_t match_capabilities(uint32_t now) {
    uint8_t caps = BOARD_CAPABILITIES;
#if BOARD_IMU_ENABLE
    if (imu.valid && (uint32_t)(now - imu.sampled_us) <= 20000u)
        caps |= CAP_IMU;
#else
    (void)now;
#endif
    return caps;
}

int match_encoder_frame(WireFrame *out, uint32_t now) {
#if BOARD_ENC_ENABLE
    if ((uint32_t)(now - last_encoder_us) < 5000u)
        return 0;
    last_encoder_us = now;
    (void)encoder_update(&encoders[0], board_encoder_raw(0));
    (void)encoder_update(&encoders[1], board_encoder_raw(1));
    memset(out, 0, sizeof(*out));
    out->type = MSG_ENC;
    out->len = 24;
    wire_put32(out->data, now);
    wire_put32(out->data + 4, (uint32_t)encoders[0].total);
    wire_put32(out->data + 8, (uint32_t)encoders[1].total);
    wire_put32(out->data + 12, board_encoder_z(0));
    wire_put32(out->data + 16, board_encoder_z(1));
    wire_put16(out->data + 20, encoder_seq++);
    return 1;
#else
    (void)out;
    (void)now;
    return 0;
#endif
}

int match_imu_frame(WireFrame *out, uint32_t now) {
#if BOARD_IMU_ENABLE
    unsigned i;
    if (!mpu6050_tick(&imu, now))
        return 0;
    memset(out, 0, sizeof(*out));
    out->type = MSG_IMU;
    out->len = 20;
    wire_put32(out->data, imu.sampled_us);
    for (i = 0; i < 3; ++i) {
        wire_put16(out->data + 4 + 2 * i, (uint16_t)imu.accel[i]);
        wire_put16(out->data + 10 + 2 * i, (uint16_t)imu.gyro[i]);
    }
    wire_put16(out->data + 16, (uint16_t)imu.temperature);
    wire_put16(out->data + 18, imu.seq);
    return 1;
#else
    (void)out;
    (void)now;
    return 0;
#endif
}

int match_display_receive(const WireFrame *frame) {
#if BOARD_LCD_ENABLE
    if (frame->type == MSG_DISPLAY && frame->len == LCD_DISPLAY_LEN) {
        lcd_display_submit(&display, frame->data);
        return 1;
    }
#else
    (void)frame;
#endif
    return 0;
}

void match_display_tick(uint32_t now) {
#if BOARD_LCD_ENABLE
    lcd_display_tick(&display, now, board_lcd_try_write, board_lcd_tx_idle);
#else
    (void)now;
#endif
}

#endif /* !BOARD_USB_TEST */
