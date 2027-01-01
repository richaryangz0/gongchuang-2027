/* 运行与 Keil 相同的 BenchAll 入口逻辑，只有板级 I/O 和时钟由假设备提供。 */
#include "board.h"
#include "bench_all.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%d: %s\n", __LINE__, #x); exit(1); } } while (0)

static uint32_t now, raw[2], esr;
static uint8_t regs[256], rx[8];
static int pending, mailbox, tx_result = 1, rx_ext, rx_id, init_ok = 1, overflow, online = 1;
static unsigned starts, aborts, pulse_writes, pwm[3], samples, old_sends;
static const char *usb = "";
static char output[8192], lcd[180];
static char uart[8192];
static unsigned services;
static size_t lcd_size;

int board_log_service(uint32_t t) { CHECK(t == now); ++services; return 0; }
void board_log_write(const char *s) {
    CHECK(strlen(uart) + strlen(s) < sizeof(uart));
    strcat(uart, s);
}
uint32_t board_micros(void) { return now; }
uint32_t board_boot_id(void) { return 999u; }
void board_usb_init(void) {}
int board_usb_configured(void) { return online; }
int board_rx_byte(uint8_t *b) {
    if (!*usb)
        return 0;
    *b = (uint8_t)*usb++;
    return 1;
}
uint16_t board_take_rx_fault(void) {
    int lost = overflow;
    overflow = 0;
    return (uint16_t)lost;
}
void vcp_tx_str(const char *s) {
    CHECK(strlen(output) + strlen(s) < sizeof(output));
    strcat(output, s);
}
void board_encoder_init(void) {}
uint32_t board_encoder_raw(int i) { return raw[i]; }
uint32_t board_encoder_mask(int i) { return i ? UINT32_MAX : UINT16_MAX; }
uint32_t board_encoder_z(int i) { return i + 2u; }
void board_servo_init(void) { memset(pwm, 0, sizeof(pwm)); }
void board_servo_set_counts(int i, unsigned value) {
    CHECK(i >= 0 && i <= 2);
    pwm[i] = value;
    if (value)
        ++pulse_writes;
}
void board_lcd_init(void) {}
int board_lcd_try_write(uint8_t b) {
    CHECK(lcd_size + 1 < sizeof(lcd));
    lcd[lcd_size++] = (char)b;
    return 1;
}
int board_lcd_tx_idle(void) { return 1; }

static int imu_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *p, uint8_t n) {
    (void)ctx;
    if (addr != 0x68)
        return 0;
    now += (3u+n) * 180u; /* 50 kHz, 九个时钟/字节，模拟 1+14 B 两次读共 3780 us。 */
    if (reg == 0x3b)
        ++samples;
    memcpy(p, regs + reg, n);
    return 1;
}
static int imu_write(void *ctx, uint8_t addr, uint8_t reg, uint8_t val) {
    (void)ctx;
    CHECK(addr == 0x68);
    regs[reg] = val;
    return 1;
}
Imu660RaBus board_imu_bus(void) {
    Imu660RaBus b = {NULL, imu_read, imu_write};
    return b;
}

int board_can_init(void) { return init_ok; }
uint32_t board_can_esr(void) { return esr; }
uint32_t board_can_tsr(void) { return 0x1234u; }
static int old_send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    (void)ctx;
    CHECK(id == 0x1001 && n == 5 && p[2] == 0x29);
    ++old_sends;
    return 0;
}
static int poll(void *ctx, int mb) {
    (void)ctx;
    CHECK(mb == 0);
    if (tx_result == 1)
        mailbox = 0;
    return tx_result;
}
static void abort_tx(void *ctx, int mb) {
    (void)ctx;
    CHECK(mb == 0);
    ++aborts;
    mailbox = 0;
}
PD42Bus board_can_bus(void) {
    PD42Bus b = {NULL, old_send, poll, abort_tx};
    return b;
}
int board_can_probe_start(uint8_t addr, int ext, uint8_t fn) {
    CHECK(!mailbox && addr && addr <= 6 && ext == (addr <= 4) && fn == 0x29);
    ++starts;
    pending = mailbox = 1;
    rx_id = 1;
    rx_ext = ext;
    rx[0] = 0xc5; rx[1] = addr; rx[2] = fn; rx[3] = 1;
    rx[4] = rx[5] = 0;
    rx[6] = (uint8_t)(0xefu + addr);
    rx[7] = 0x5c;
    return 0;
}
int board_can_read(uint32_t *id, int *ext, int *remote, uint8_t *p, uint8_t *n) {
    if (esr & 4u)
        return -1;
    if (!pending)
        return 0;
    pending = 0;
    *id = (uint32_t)rx_id;
    *ext = rx_ext;
    *remote = 0;
    *n = 8;
    memcpy(p, rx, 8);
    return 1;
}

static void feed(const char *s) {
    CHECK(!*usb);
    output[0] = 0;
    usb = s;
    do {
        bench_all_tick();
    } while (*usb);
}
static void wait_us(unsigned us) {
    uint32_t start = now;
    do {
        now += 50;
        bench_all_tick();
    } while (now - start < us);
}
static void old_failure(void) {
    PD42Transaction t;
    PD42Request r;
    CHECK(pd42_read_rpm(&r, 1));
    pd42_transaction_init(&t, board_can_bus(), 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 3780u);
    CHECK(old_sends == 1 && aborts == 1 && t.failure == PD42_TX_TIMEOUT);
}
static void queries(void) {
    const char *commands[] = {"R E 01\n", "R E 02\n", "R E 03\n",
                              "R E 04\n", "R S 05\n", "R S 06\n"};
    unsigned i;
    feed("?\nCAN6?\r\n");
    CHECK(strstr(output, "BENCHALL READY 2 CAN6_RO") && strstr(output, "CAN6 READY 1 500"));
    for (i = 0; i < 18; ++i) {
        char expect[64];
        unsigned a = i % 6u + 1u;
        char f = a <= 4u ? 'E' : 'S';
        feed(commands[a-1u]);
        CHECK(starts == i+1u);
        now += 3780u;
        bench_all_tick();
        snprintf(expect, sizeof(expect), "CAN6 %c %02X OK %c 00000001 0 C5%02X29010000%02X5C",
                 f, a, f, a, 0xefu + a);
        CHECK(strstr(output, expect) && strstr(uart, expect));
        wait_us(2200);
    }
    feed("q 5\r\nq 6\n");
    CHECK(strstr(output, "BUSY"));
    tx_result = 0;
    bench_all_tick();
    CHECK(pending); /* 邮箱未确认，接收 FIFO 中的早到回包必须保留。 */
    tx_result = 1;
    bench_all_tick();
    CHECK(strstr(output, "MOTOR Q addr=5 OK rpm=0"));
    feed("q 1\n");
    CHECK(strstr(output, "BUSY"));
    wait_us(2500);
}
static void failures(void) {
    int i;
    feed("q 4\n");
    now += 30001u;
    bench_all_tick();
    CHECK(strstr(output, "FAULT reason=TX_ERROR") && !strstr(output, "OK rpm="));
    wait_us(2500);
    for (i = 0; i < 4; ++i) {
        feed("q 4\n");
        if (i == 0) rx_ext = 0;
        if (i == 1) rx_id = 2;
        if (i == 2) rx[6] ^= 1;
        if (i == 3) pending = 0;
        wait_us(33000);
        CHECK(strstr(output, "FAULT reason=NO_REPLY") && !strstr(output, "OK rpm="));
        wait_us(2500);
    }
    feed("q 6\n");
    rx[3] = 0; --rx[6];
    bench_all_tick();
    CHECK(strstr(output, "FAULT reason=REJECT"));
    wait_us(2500);
    tx_result = -1;
    feed("q 3\n");
    bench_all_tick();
    CHECK(strstr(output, "FAULT reason=TX_ERROR") && strstr(output, "CAN6 ERR 00000000 00001234"));
    CHECK(strstr(uart, "CAN6 ERR 00000000 00001234"));
    tx_result = 1;
    wait_us(2500);
    esr = 4;
    feed("q 3\n");
    CHECK(strstr(output, "FAULT reason=BUS_OFF"));
    esr = 0;
    wait_us(2500);
    feed("q 3\n");
    bench_all_tick();
    CHECK(strstr(output, "OK rpm=0"));
    init_ok = 0;
    bench_all_init();
    feed("q 2\n");
    CHECK(strstr(output, "FAULT reason=INIT_ERROR"));
}

int main(void) {
    old_failure();
    now = UINT32_MAX - 1200000u;
    regs[0x75] = 0x70; regs[0x3a] = 1;
    raw[0] = 65534;
    bench_all_init();
    raw[0] = 2; raw[1] = UINT32_MAX;
    wait_us(1100000);
    CHECK(samples > 150 && strstr(output, "who=70 addr=68") && strstr(output, "valid=1"));
    CHECK(strstr(output, "io enc=4,-1 z=2,3 pwm=0,0,0"));
    CHECK(services && strstr(uart, "bench boot=999") && strstr(uart, "valid=1"));
    CHECK(strstr(uart, "imu g=") && strstr(uart, "io enc=4,-1"));
    uart[0] = output[0] = 0;
    online = 0;
    wait_us(1100000);
    CHECK(!*output && !pulse_writes && !starts && strstr(uart, "bench boot=999"));
    CHECK(strstr(uart, "imu g=") && strstr(uart, "pwm=0,0,0"));
    online = 1;
    feed("e 1 1\nv 2 20\nGO6\nR E 05\nR S 01\nq 0\nq 7\nq 1x\nB 1000\nQ S 05 91\n");
    feed("123456789012345678901234s1:135\ns0:84x\ns2:300\ns3:0\ns4294967296\n");
    overflow = 1;
    feed("s2:110\n");
    feed("s1:");
    online = 0; bench_all_tick(); online = 1;
    feed("135\n");
    CHECK(!pulse_writes && !starts && old_sends == 1);
    queries();
    CHECK(!pulse_writes && old_sends == 1);
    feed("lcd 0\n");
    wait_us(400000);
    CHECK(strstr(lcd, "page start") && strstr(lcd, "156+123+"));
    feed("lcd 1\n");
    wait_us(400000);
    CHECK(strstr(lcd, "page page0") && strstr(lcd, "t3.txt=\"8\"") && strstr(lcd, "t1.txt=\"5\""));
    CHECK(!pulse_writes && starts == 19);
    feed("s135\ns1:0\ns2:270\n");
    CHECK(pwm[0] == 750 && pwm[1] == 250 && pwm[2] == 1250);
    feed("x1\n");
    CHECK(pwm[0] == 750 && pwm[1] == 0 && pwm[2] == 1250);
    feed("z\n");
    CHECK(!pwm[0] && !pwm[1] && !pwm[2] && starts == 19);
    failures();
    CHECK(old_sends == 1 && pulse_writes == 3);
    puts("Old timeout reproduced; combined CAN6 18/18, faults, IMU, encoders, LCD, servo gates OK");
    return 0;
}
