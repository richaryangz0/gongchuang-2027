#include "board.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr,"line %d: %s\n",__LINE__,#x); exit(1); } } while (0)
#define ASK "@GC407?\n"
#define DRIVE "@GC407 CHASSIS 1 AB123456\n"
#define BENCH "@GC407 BENCH 1 AB123456\n"
static uint32_t now, boot;
static int online = 1, overrun, responses;
static const char *rx = "";
uint32_t board_micros(void) { return now; }
uint32_t board_boot_id(void) { return boot; }
int board_usb_configured(void) { return online; }
uint16_t board_take_rx_fault(void) {
    int lost = overrun;
    overrun = 0;
    return (uint16_t)lost;
}
int board_rx_byte(uint8_t *p) {
    if (!*rx) return 0;
    *p = (uint8_t)*rx++;
    return 1;
}
void vcp_tx_str(const char *s) {
    CHECK(!strcmp(s, "@GC407 WAIT 1 AB123456\r\n"));
    ++responses;
}
static void push(const char *s) {
    rx = s;
    do { CHECK(boot_mode_poll() == BOOT_WAIT); } while (*rx);
}
static void idle(void) {
    now += 150000u;
    CHECK(boot_mode_poll() == BOOT_WAIT);
    CHECK(!boot_mode_allow_tx(0x1001, 0) && !boot_mode_allow_tx(5,5));
}
int main(int argc, char **argv) {
    int bench = argc == 2 && !strcmp(argv[1], "bench");
    BootRole expected = bench ? BOOT_BENCH : BOOT_CHASSIS;
    push(ASK DRIVE); idle(); CHECK(!responses); /* RNG unavailable */
    boot = 0xAB123456u;
    push("\xaa\x55\x10\x08\ns 0 90\nprep 1500 h 6 2 0 5\ngo 1 2\n" DRIVE); idle();
    CHECK(!responses);
    push(ASK "@GC407 BENCH 1 AB123455\n" BENCH); idle();
    CHECK(responses == 1);
    push(ASK); now += 2000000u; push(BENCH); idle();
    push(ASK "@GC407 BENCH "); now += 250000u; push("1 AB123456\n"); idle();
    push(ASK BENCH "s 0 90\n"); idle();
    push(ASK DRIVE BENCH); idle();
    push(ASK "ABCDEFGHIJKLMNOPQRSTUVWXYZ01234567890123456789" BENCH); idle();
    push(ASK DRIVE); overrun = 1; idle();
    push(ASK BENCH); online = 0; idle(); online = 1; idle();
    now = 0xffff0000u; /* 32-bit us rollover */
    push("@GC4"); push("07?\n");
    push(bench ? BENCH : DRIVE);
    now += 99999u; CHECK(boot_mode_poll() == BOOT_WAIT);
    now++; CHECK(boot_mode_poll() == expected);
    CHECK(BOARD_IMU_I2C_KHZ == (bench ? 50u : 100u));
    rx = bench ? DRIVE : BENCH;
    online = 0; CHECK(boot_mode_poll() == expected);
    online = 1; CHECK(boot_mode_poll() == expected && *rx);
    CHECK(boot_mode_role() == expected);
    CHECK(BOARD_IMU_I2C_KHZ == (bench ? 50u : 100u));
    CHECK(!!boot_mode_allow_tx(5,5) == bench && !!boot_mode_allow_tx(6,6) == bench);
    CHECK(!boot_mode_allow_tx(5,6) && !boot_mode_allow_tx(6,0));
    CHECK(!boot_mode_allow_tx(1,1) && !boot_mode_allow_tx(0x1000,0));
    CHECK(!!boot_mode_allow_tx(0x1001,0) == !bench && !!boot_mode_allow_tx(0x1004,0) == !bench);
    CHECK(!boot_mode_allow_tx(0x1005,5) && !boot_mode_allow_tx(0x1006,6));
    return 0;
}
