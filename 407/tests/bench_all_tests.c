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
/* ---- 动作通道桩：记录闸门状态与每个动作帧 ---- */
static int gate_addr;                 /* 0=未授权 */
static unsigned action_sends, gate_denied;
static uint8_t act_id, act_fn, act_req[18], act_req_len;
/* 回包队列：动作回包可能是多帧（0x91 为 14 B）。 */
static uint8_t rq[4][8], rq_len[4];
static int rq_head, rq_count;
static uint8_t rx_lenv = 8; /* 只读探测回包长度（0x29 为 8，0x96 为 7） */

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
int board_can_action_arm(uint8_t address) {
    if (address != 5u && address != 6u) {
        ++gate_denied;
        return 0;
    }
    gate_addr = address;
    return 1;
}
void board_can_action_disarm(void) { gate_addr = 0; }

/* 按动作请求构造驱动器回包并压入队列。回显规则与 pd42_receive 的校验一致。 */
static void push_reply(uint8_t addr, uint8_t fn) {
    uint8_t buf[16], n = 0, s = 0, reply_len, i;
    buf[n++] = 0xc5;
    buf[n++] = addr;
    buf[n++] = fn;
    buf[n++] = 1;
    if (fn == 0x91u) {
        for (i = 0; i < 8u; ++i)
            buf[n++] = act_req[3u + i];
        reply_len = 14u;
    } else if (fn == 0x90u || fn == 0x98u) {
        for (i = 0; i < 4u; ++i)
            buf[n++] = act_req[3u + i];
        reply_len = 10u;
    } else if (fn == 0x62u || fn == 0xfau || fn == 0x92u || fn == 0x95u ||
               fn == 0x99u || fn == 0x97u) {
        buf[n++] = act_req[3];
        reply_len = 7u;
    } else {
        reply_len = 6u;
    }
    for (i = 0; i < n; ++i)
        s = (uint8_t)(s + buf[i]);
    buf[n++] = s;
    buf[n++] = 0x5c;
    CHECK(n == reply_len);
    for (i = 0; i < n; i += 8u) {
        unsigned left = (unsigned)(n - i);
        uint8_t chunk = (uint8_t)(left > 8u ? 8u : left);
        CHECK(rq_count < 4);
        memcpy(rq[(rq_head + rq_count) % 4], buf + i, chunk);
        rq_len[(rq_head + rq_count) % 4] = chunk;
        ++rq_count;
    }
}

static int old_send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    (void)ctx;
    if (id == 5u || id == 6u) {
        /* 动作事务：标准帧，必须先授权，且只能发往授权的轴。
         * 每笔新事务的首片以 0xc5 开头，据此重置累积缓冲。 */
        CHECK(gate_addr == (int)id);
        CHECK(n >= 1u);
        ++action_sends;
        if (p[0] == 0xc5) {
            CHECK(p[1] == id);
            act_req_len = 0;
            act_id = (uint8_t)id;
        }
        CHECK((unsigned)act_req_len + n <= sizeof(act_req));
        memcpy(act_req + act_req_len, p, n);
        act_req_len = (uint8_t)(act_req_len + n);
        act_fn = act_req[2];
        mailbox = 0;
        return 0;
    }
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
    uint8_t s;
    CHECK(!mailbox && addr && addr <= 6 && ext == (addr <= 4) &&
          (fn == 0x29 || fn == 0x96));
    ++starts;
    pending = mailbox = 1;
    rx_id = 1;
    rx_ext = ext;
    rx[0] = 0xc5;
    rx[1] = addr;
    rx[2] = fn;
    rx[3] = 1;
    if (fn == 0x29) {
        rx[4] = rx[5] = 0;
        rx[6] = (uint8_t)(0xefu + addr);
        rx[7] = 0x5c;
        rx_lenv = 8;
    } else { /* 0x96 回零状态：7 B，值为 2 = 完成 */
        rx[4] = 2;
        s = (uint8_t)(0xc5u + addr + fn + 1u + rx[4]);
        rx[5] = s;
        rx[6] = 0x5c;
        rx_lenv = 7;
    }
    return 0;
}
int board_can_read(uint32_t *id, int *ext, int *remote, uint8_t *p, uint8_t *n) {
    if (esr & 4u)
        return -1;
    if (rq_count > 0) { /* 动作事务回包，标准帧、ID 1，可能分多段。 */
        *id = 1;
        *ext = 0;
        *remote = 0;
        *n = rq_len[rq_head];
        memcpy(p, rq[rq_head], rq_len[rq_head]);
        rq_head = (rq_head + 1) % 4;
        --rq_count;
        return 1;
    }
    if (!pending)
        return 0;
    pending = 0;
    *id = (uint32_t)rx_id;
    *ext = rx_ext;
    *remote = 0;
    *n = rx_lenv;
    memcpy(p, rx, rx_lenv);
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
    CHECK(strstr(output, "BENCHALL READY 4 CAN6_RO") && strstr(output, "CAN6 READY 1 500"));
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
/* 动作通道：只允许机械臂 5/6，必须授权，回显校验通过才算 OK。 */
static void actions(void) {
    /* 底盘四轮 1-4 与越界地址一律拒绝，且不得发出任何帧。 */
    feed("m 1 1\n");
    CHECK(strstr(output, "REJECT action addr 5/6"));
    feed("b 4\n");
    CHECK(strstr(output, "REJECT action addr 5/6"));
    feed("j 7 60 100\n");
    CHECK(strstr(output, "REJECT action addr 5/6"));
    CHECK(!action_sends && !gate_addr);

    /* 使能 0xFA：请求 7 B，回包需回显 byte3。命令解析在 tick 末尾，
     * 动作帧要下一拍才排进邮箱，所以这里先推进 1 ms 再断言。 */
    act_req_len = 0;
    feed("m 5 1\n");
    wait_us(1000);
    CHECK(action_sends == 1 && act_fn == 0xfa && act_id == 5 && gate_addr == 5);
    CHECK(act_req_len == 6 && act_req[3] == 0); /* 帧长 5+1，使能 → 参数 0 */
    push_reply(5, 0xfa);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR M addr=5 OK fn=FA"));
    CHECK(!gate_addr);

    /* 相对点动 0xF3：请求 13 B，分两帧发出。 */
    act_req_len = 0;
    feed("j 6 60 5120\n");
    wait_us(2000);
    CHECK(act_fn == 0xf3 && act_req_len == 13 && act_req[3] == 0 && act_req[4] == 100);
    push_reply(6, 0xf3);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR j addr=6 OK fn=F3") && !gate_addr);

    /* 回零配置 0x91：14 B 回包（8+6 两段），要求 8 字节配置原样回显。 */
    act_req_len = 0;
    feed("h 5 2 0 60\n");
    wait_us(2000);
    CHECK(act_fn == 0x91 && act_req_len == 13 && act_req[3] == 2 && act_req[4] == 0);
    push_reply(5, 0x91);
    wait_us(9000);
    CHECK(strstr(output, "MOTOR H addr=5 OK fn=91") && !gate_addr);

    /* 回零触发 0x92 与中止 0x93。 */
    act_req_len = 0;
    feed("H 6 1\n");
    wait_us(1000);
    CHECK(act_fn == 0x92 && act_req[3] == 1);
    push_reply(6, 0x92);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR G addr=6 OK fn=92"));
    act_req_len = 0;
    feed("a 5\n");
    wait_us(1000);
    CHECK(act_fn == 0x93 && act_req_len == 5);
    push_reply(5, 0x93);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR X addr=5 OK fn=93") && !gate_addr);

    /* 参数非法：不产生任何帧。 */
    {
        unsigned before = action_sends;
        feed("j 5 0 100\n");
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("h 5 1 0 60\n"); /* side 只允许 2/3 */
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("j 5 601 100\n"); /* rpm 上限 600 */
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("L 5 2\n");
        CHECK(strstr(output, "REJECT bad motor command"));
        CHECK(action_sends == before && !gate_addr);
    }

    /* 反向点动 0xF3（rev=1）与位置清零 0xF8、速度模式 0xF1、设左原点 0x90。 */
    act_req_len = 0;
    feed("k 6 20 12800\n");
    wait_us(2000);
    CHECK(act_fn == 0xf3 && act_req[3] == 1 && act_req_len == 13);
    push_reply(6, 0xf3);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR k addr=6 OK fn=F3") && !gate_addr);

    act_req_len = 0;
    feed("Z 6\n");
    wait_us(1000);
    CHECK(act_fn == 0xf8 && act_req_len == 5);
    push_reply(6, 0xf8);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR Z addr=6 OK fn=F8") && !gate_addr);

    act_req_len = 0;
    feed("v 6 -20\n");
    wait_us(1000);
    CHECK(act_fn == 0xf1 && act_req[3] == 1); /* 负 rpm → 反转位 */
    push_reply(6, 0xf1);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR V addr=6 OK fn=F1") && !gate_addr);

    act_req_len = 0;
    feed("O 6 51200\n");
    wait_us(1000);
    CHECK(act_fn == 0x90 && act_req_len == 9);
    push_reply(6, 0x90);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR O addr=6 OK fn=90") && !gate_addr);

    act_req_len = 0;
    feed("C 6\n");
    wait_us(1000);
    CHECK(act_fn == 0xfb);
    push_reply(6, 0xfb);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR C addr=6 OK fn=FB") && !gate_addr);

    /* 只读扩展：0x96 回零状态走白名单通道，不占动作闸门。 */
    feed("S 5\n");
    CHECK(starts == 20 && !gate_addr);
    wait_us(33000);
    feed("p 6 96\n");
    CHECK(starts == 21);
    wait_us(33000);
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
    actions();
    /* z 现在除了舵机脱力，还会排队对 5/6 刹车（只刹车不失能）。 */
    feed("z\n");
    CHECK(!pwm[0] && !pwm[1] && !pwm[2] && starts == 21);
    wait_us(1000);
    push_reply(5, 0xfc);
    wait_us(6000);
    push_reply(6, 0xfc);
    wait_us(6000);
    CHECK(!gate_addr);
    failures();
    CHECK(old_sends == 1 && pulse_writes == 3);
    puts("BenchAll 3: CAN6 18/18 RO, action gate 5/6, home 0x91/0x92/0x93, jog 0xF3, "
         "IMU, encoders, LCD, servo gates OK");
    return 0;
}
