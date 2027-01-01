#include "board.h"
#include "match_peripherals.h"
#include "safety.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { \
    if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } \
} while (0)

static uint32_t now, raw[2], z[2];
static uint8_t registers[256], tx[96];
static size_t tx_count;
static char uart[512];

void board_log_write(const char *s) {
    CHECK(strlen(uart) + strlen(s) < sizeof(uart));
    strcat(uart, s);
}

uint32_t board_micros(void) { return now; }
uint32_t board_can_rx_count(void) { return 0; }
void board_encoder_init(void) {}
uint32_t board_encoder_raw(int i) { return raw[i]; }
uint32_t board_encoder_mask(int i) { return i ? UINT32_MAX : UINT16_MAX; }
uint32_t board_encoder_z(int i) { return z[i]; }
void board_lcd_init(void) {}
int board_lcd_tx_idle(void) { return 1; }
int board_lcd_try_write(uint8_t byte) {
    CHECK(tx_count < sizeof(tx));
    tx[tx_count++] = byte;
    return 1;
}

static int imu_read_stub(void *ctx, uint8_t address, uint8_t reg, uint8_t *out, uint8_t len) {
    (void)ctx;
    CHECK(address == 0x18 && (unsigned)reg + len <= sizeof(registers));
    memcpy(out, registers + reg, len);
    return 1;
}

static int imu_write_stub(void *ctx, uint8_t address, uint8_t reg, uint8_t value) {
    (void)ctx;
    CHECK(address == 0x18);
    registers[reg] = value;
    return 1;
}

Imu660RaBus board_imu_bus(void) {
    Imu660RaBus bus = {NULL, imu_read_stub, imu_write_stub};
    return bus;
}

int main(void) {
    static const char page[] = "page start\xff\xff\xff";
    static const char text[] = "t4.txt=\"156+123+\"\xff\xff\xff"
                               "t5.txt=\"516+231\"\xff\xff\xff";
    WireFrame out, display = {0};
    int imu_frames = 0;

    registers[0x75] = 0x70; /* WHO_AM_I：MPU6500 备件（实测同款），MPU 路径 */
    registers[0x3a] = 1;    /* DATA_RDY */
    registers[0x3f] = 0x20; /* 加速度 z = +8192 */
    registers[0x47] = 0xff; /* 陀螺 z = -2 */
    registers[0x48] = 0xfe;
    match_peripherals_init();
    CHECK(match_capabilities(now) == CAP_BENCH);
    display.type = MSG_DISPLAY;
    display.len = 19;
    CHECK(!match_display_receive(&display));
    display.len = 20;
    memcpy(display.data, "156+123+516+231", 15);
    CHECK(match_display_receive(&display));
    match_display_tick(0);

    /* 各外设共用同一时基。等待翻页时 IMU 初始化、编码器上报都在推进。 */
    raw[0] = 21;
    raw[1] = UINT32_MAX - 3u;
    z[0] = 1;
    CHECK(!match_encoder_frame(&out, 4999));
    for (now = 5000; now <= 530000; now += 5000) {
        CHECK(match_encoder_frame(&out, now));
        CHECK(out.type == MSG_ENC && out.len == 24);
        CHECK(wire_u32(out.data) == now && wire_u32(out.data + 4) == 21u);
        CHECK(wire_u32(out.data + 8) == UINT32_MAX - 3u && wire_u32(out.data + 12) == 1u);
        CHECK(wire_u16(out.data + 20) == now / 5000u - 1u && wire_u16(out.data + 22) == 0u);
        if (match_imu_frame(&out, now)) {
            ++imu_frames;
            CHECK(out.type == MSG_IMU && out.len == 20 && wire_u32(out.data) == now);
            CHECK(wire_u16(out.data + 8) == 8192u && wire_u16(out.data + 14) == 0xfffeu);
            CHECK(wire_u16(out.data + 18) == (unsigned)imu_frames);
        }
        match_display_tick(now);
        if (now == 245000u)
            CHECK(tx_count == sizeof(page) - 1u && imu_frames > 0);
    }
    CHECK(match_capabilities(now) == (CAP_BENCH | CAP_IMU));
    match_log_report(SAFE_READY, 0, 123);
    CHECK(strstr(uart, "match state=1 fault=0 parse=123") && strstr(uart, "valid=1"));
    CHECK(tx_count == sizeof(page) + sizeof(text) - 2u);
    CHECK(memcmp(tx, page, sizeof(page) - 1u) == 0);
    CHECK(memcmp(tx+sizeof(page)-1u, text, sizeof(text)-1u) == 0);
    registers[0x3a] = 0;
    now += 25000u;
    CHECK(!match_imu_frame(&out, now) && match_capabilities(now) == CAP_BENCH);
    match_log_report(SAFE_FAULT, FAULT_CAN, 124);
    CHECK(strstr(uart, "match state=3 fault=4 parse=124") && strstr(uart, "valid=0"));
    puts("PASS: match display, ENCODER and IMU share the main scheduler clock");
    return 0;
}
