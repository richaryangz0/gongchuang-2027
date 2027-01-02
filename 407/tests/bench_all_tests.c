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
    } else if (fn == 0x90u || fn == 0x98u || fn == 0x95u) {
        for (i = 0; i < 4u; ++i)
            buf[n++] = act_req[3u + i];
        reply_len = 10u;
    } else if (fn == 0x62u || fn == 0xfau || fn == 0x92u ||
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
          (fn == 0x29 || fn == 0x96 || fn == 0x2c || fn == 0x2d || fn == 0x32 || fn == 0x20));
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
        rx[4] = fn == 0x96 ? 2 : 0;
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
static void check_tx_deadline(void) {
    PD42Transaction t;
    PD42Request r;
    CHECK(pd42_read_rpm(&r, 1));
    pd42_transaction_init(&t, board_can_bus(), 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    pd42_tick(&t, 3780u);
    CHECK(!old_sends && !aborts && t.failure == PD42_TX_TIMEOUT);
    /* 对照已在途但未完成的事务，超时仍须撤销邮箱。 */
    pd42_transaction_init(&t, board_can_bus(), 0);
    CHECK(pd42_begin(&t, 0x1001, 1, &r, 0));
    tx_result = 0;
    pd42_tick(&t, 0);
    pd42_tick(&t, 3780u);
    tx_result = 1;
    CHECK(old_sends == 1 && aborts == 1 && t.failure == PD42_TX_TIMEOUT);
}
static void queries(void) {
    const char *commands[] = {"R E 01\n", "R E 02\n", "R E 03\n",
                              "R E 04\n", "R S 05\n", "R S 06\n"};
    unsigned i;
    feed("?\nCAN6?\r\n");
    CHECK(strstr(output, "BENCHALL READY 6 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP HOME91") && strstr(output, "CAN6 READY 1 500"));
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
static void one_shot(const char *line) {
    char msg[64];
    unsigned before = action_sends;
    bench_all_init(); /* 各条帧的独立冷启动；同一次启动下的防重放另测 */
    snprintf(msg, sizeof(msg), "prep 1500 %s", line);
    feed(msg);
    CHECK(strstr(output, "TICKET 999 1 1500 ") && before == action_sends);
    feed("go 999 1\n");
}
static void actions(void) {
    /* 底盘四轮 1-4 与越界地址一律拒绝，且不得发出任何帧。 */
    feed("prep 1000 m 1 1\n");
    CHECK(strstr(output, "REJECT action addr 5/6"));
    feed("b 4\n");
    CHECK(strstr(output, "REJECT"));
    feed("prep 1000 j 7 60 100\n");
    CHECK(strstr(output, "REJECT action addr 5/6"));
    CHECK(!action_sends && !gate_addr);

    /* 使能 0xFA：请求 7 B，回包需回显 byte3。命令解析在 tick 末尾，
     * 动作帧要下一拍才排进邮箱，所以这里先推进 1 ms 再断言。 */
    act_req_len = 0;
    one_shot("m 5 1\n");
    wait_us(1000);
    CHECK(action_sends == 1 && act_fn == 0xfa && act_id == 5 && gate_addr == 5);
    CHECK(act_req_len == 6 && act_req[3] == 0); /* 帧长 5+1，使能 → 参数 0 */
    push_reply(5, 0xfa);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR M addr=5 OK fn=FA"));
    CHECK(!gate_addr);

    /* 相对点动 0xF3：请求 13 B，分两帧发出。 */
    act_req_len = 0;
    one_shot("j 6 60 5120\n");
    wait_us(2000);
    CHECK(act_fn == 0xf3 && act_req_len == 13 && act_req[3] == 0 && act_req[4] == 100);
    push_reply(6, 0xf3);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR j addr=6 OK fn=F3") && !gate_addr);

    /* 回零配置 0x91：14 B 回包（8+6 两段），要求 8 字节配置原样回显。 */
    act_req_len = 0;
    one_shot("h 5 2 0 60\n");
    wait_us(2000);
    CHECK(act_fn == 0x91 && act_req_len == 13 && act_req[3] == 2 && act_req[4] == 0);
    push_reply(5, 0x91);
    wait_us(9000);
    CHECK(strstr(output, "MOTOR H addr=5 OK fn=91") && !gate_addr);

    /* 回零触发 0x92 与中止 0x93。 */
    act_req_len = 0;
    one_shot("H 6 1\n");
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

    /* 中止 5 不结束 6 的监护。独立初始化后测试非法参数。 */
    bench_all_init();
    {
        unsigned before = action_sends;
        feed("prep 1000 j 5 0 100\n");
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("prep 1000 h 5 1 0 60\n"); /* side 只允许 2/3 */
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("prep 1000 j 5 601 100\n"); /* rpm 上限 600 */
        CHECK(strstr(output, "REJECT bad motor command"));
        feed("prep 1000 L 5 2\n");
        CHECK(strstr(output, "REJECT bad motor command"));
        CHECK(action_sends == before && !gate_addr);
    }

    /* 反向点动 0xF3（rev=1）与位置清零 0xF8、速度模式 0xF1、设左原点 0x90。 */
    act_req_len = 0;
    one_shot("k 6 20 12800\n");
    wait_us(2000);
    CHECK(act_fn == 0xf3 && act_req[3] == 1 && act_req_len == 13);
    push_reply(6, 0xf3);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR k addr=6 OK fn=F3") && !gate_addr);

    act_req_len = 0;
    one_shot("Z 6\n");
    wait_us(1000);
    CHECK(act_fn == 0xf8 && act_req_len == 5);
    push_reply(6, 0xf8);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR Z addr=6 OK fn=F8") && !gate_addr);

    act_req_len = 0;
    one_shot("v 6 -20\n");
    wait_us(1000);
    CHECK(act_fn == 0xf1 && act_req[3] == 1); /* 负 rpm → 反转位 */
    push_reply(6, 0xf1);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR V addr=6 OK fn=F1") && !gate_addr);

    act_req_len = 0;
    one_shot("O 6 51200\n");
    wait_us(1000);
    CHECK(act_fn == 0x90 && act_req_len == 9);
    push_reply(6, 0x90);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR O addr=6 OK fn=90") && !gate_addr);

    act_req_len = 0;
    one_shot("C 6\n");
    wait_us(1000);
    CHECK(act_fn == 0xfb);
    push_reply(6, 0xfb);
    wait_us(6000);
    CHECK(strstr(output, "MOTOR C addr=6 OK fn=FB") && !gate_addr);

    /* 只读扩展：0x96 回零状态走白名单通道，不占动作闸门。 */
    bench_all_init();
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

static void fresh(void) {
    CHECK(!rq_count && !pending && !mailbox);
    output[0] = uart[0] = 0;
    online = init_ok = tx_result = 1;
    esr = 0;
    regs[0x75] = 0;
    act_req_len = 0;
    bench_all_init();
    wait_us(5000);
}

static void long_read(unsigned n, int bad) {
    uint8_t data[50] = {0xc5,6,0x32,1,7};
    unsigned i, m;
    /* 模拟一个参数字节恰好为帧头。 */
    data[8] = 0xc5; data[9] = 6; data[10] = 0x32;
    for (i=0; i<n-2; ++i)
        data[n-2] = (uint8_t)(data[n-2] + data[i]);
    data[n-1] = 0x5c;
    if (bad) ++data[n-2];
    feed("p 6 32\n");
    CHECK(pending);
    for (i=0; i<n; i+=8) {
        m = n-i < 8 ? n-i : 8;
        memcpy(rx, data+i, m);
        rx_lenv = (uint8_t)m;
        pending = 1;
        wait_us(150);
    }
    if (bad) {
        wait_us(31000);
        CHECK(strstr(output, "NO_REPLY") && !strstr(output, " OK "));
        CHECK(strstr(output, "CAN6 PARTIAL C50632"));
    } else {
        char *start = strstr(output, "C506320107");
        CHECK(start && strstr(output, "OK S 00000001 7 "));
        CHECK(strcspn(start, "\r\n") == n*2);
    }
    wait_us(2500);
}

/* 在现有假 CAN 队列中注入单个 29h/96h 样本，保留真实校验、地址和时序。 */
static void seek_sample(unsigned fn, int value) {
    unsigned i;
    feed(fn == 0x29 ? "q 6\n" : "S 6\n");
    CHECK(pending && rx[2] == fn);
    if (fn == 0x29) {
        rx[4] = (uint8_t)((uint16_t)value >> 8);
        rx[5] = (uint8_t)value;
    } else
        rx[4] = (uint8_t)value;
    rx[rx_lenv-2] = 0;
    for (i = 0; i+2u < rx_lenv; ++i)
        rx[rx_lenv-2] = (uint8_t)(rx[rx_lenv-2] + rx[i]);
    wait_us(3100);
}
static void seek_poll(int status) {
    seek_sample(0x29, 0);
    feed("p 6 2C\n"); wait_us(3100);
    feed("p 6 2D\n"); wait_us(3100);
    seek_sample(0x96, status);
}
static void seek_abort(void) {
    /* 中止会把 93h 和 FCh 连续下发；等待时间变长后，检查时最后发出去的可能是任一帧。 */
    CHECK(act_id == 6 && (act_fn == 0x93 || act_fn == 0xfc));
    if (act_fn == 0x93) {
        push_reply(6, 0x93); wait_us(4000);
    }
    CHECK(act_id == 6 && (act_fn == 0x93 || act_fn == 0xfc));
    if (act_fn == 0xfc)
        push_reply(6, 0xfc);
    wait_us(4000);
}
static void seek_tests(void) {
    static const uint8_t tx[] = {0xc5,6,0x91,2,0,0,0,0,0x19,1,0x2c,0xa4,0x5c};
    const char *bad[] = {"prep 1500 h 6 2 0 0 300\n", "prep 1500 h 6 2 0 26 300\n",
        "prep 1500 h 6 2 0 8 65836\n", "prep 1500 h 6 2 0 8 300 1\n",
        "prep 1500 h 6 3 0 8 300\n", "prep 1500 h 6 2 1 8 300\n",
        "prep 1500 h 5 2 0 8 300\n", "prep 1500 h 6 2 0 15.5 300\n",
        "prep 1500 h 6 2 0 25\n","prep 1500 h 6 2 0 25 0\n"};
    unsigned before = action_sends, i;
    fresh();
    for (i = 0; i < sizeof(bad)/sizeof(*bad); ++i) {
        feed(bad[i]);
        CHECK(strstr(output, "REJECT") && !gate_addr && before == action_sends);
    }
    feed("prep 1500 h 6 2 0 8 1000\n");
    CHECK(strstr(output, "C5069102000000000803E8515C") && action_sends == before);
    feed("prep 1500 h 6 2 0 1 300\n");
    CHECK(strstr(output, "TICKET") && action_sends == before);
    one_shot("h 6 2 0 25 300\n");
    wait_us(2000);
    CHECK(act_req_len == sizeof(tx) && !memcmp(tx,act_req,sizeof(tx)) && action_sends == before+2);
    push_reply(6,0x91); wait_us(3500);
    CHECK(strstr(output,"MOTOR H addr=6 OK fn=91 raw=C5069101020000000019012CA55C"));
    seek_sample(0x29,25);
    seek_sample(0x96,1);
    for (i=0;i<4;++i) { wait_us(140000); seek_poll(2); }
    feed("finish 999 1\n");
    CHECK(strstr(output,"STEP drive stopped") && action_sends == before+2);
    /* 只有上次的完成位，即使已静止也不能提前摘除监护。 */
    fresh();
    one_shot("h 6 2 0 12 300\n"); push_reply(6,0x91); wait_us(3500);
    for (i=0;i<4;++i) { wait_us(140000); seek_poll(2); }
    feed("finish 999 1\n");
    CHECK(strstr(output,"REJECT unconfirmed stop"));
    /* 寻零遥测窗口为 5 s，需等满窗口才会触发中止。 */
    wait_us(5005000);
    seek_abort();
    for (i=0;i<6;++i) {
        fresh();
        one_shot("h 6 2 0 12 300\n"); wait_us(2000);
        if (i == 5)
            ++act_req[10]; /* 电流错一字节，驱动器回复校验和仍正确 */
        push_reply(6,0x91); wait_us(3500);
        /* 2027-01-01 起转速保护改为固定 100 RPM 上限：实测比设定高约 12%，
         * 原先「超过本次设定即故障」会误杀正常寻零。反向和超过上限仍立即中止。 */
        if (i == 0 || i == 1)
            seek_sample(0x29,i == 0 ? -1 : 101);
        if (i == 2 || i == 3) {
            seek_sample(0x96,1);
            seek_sample(0x96,i == 2 ? 0 : 3);
        }
        if (i == 4) { /* 持续查 RPM 不能掩盖缺失的状态回读（窗口 5 s） */
            wait_us(210000); seek_sample(0x29,12); wait_us(4900000);
        }
        seek_abort();
    }
}

static void step_tests(void) {
    unsigned before;
    now = UINT32_MAX - 12000u;
    fresh();
    before = action_sends;
    feed("h 6 2 0 10\nH 6 2\nc 6 7\nt 6 3000\nk 6 10 100\n");
    CHECK(before == action_sends && strstr(output,"REJECT"));
    feed("prep 1500 h 6 258 0 10\n");
    CHECK(strstr(output,"REJECT"));
    feed("prep 1500 H 6 256\n");
    CHECK(strstr(output,"REJECT"));
    feed("prep 1500 H 6 4294967296\n");
    CHECK(strstr(output,"REJECT"));
    feed("prep 1500 H 6 2x\n");
    CHECK(strstr(output,"REJECT"));
    feed("prep 1500 h 6 2 0 25 300\n");
    CHECK(strstr(output,"TICKET 999 1 1500 C50691020000000019012CA45C"));
    feed("go 998 1\n");
    feed("go 999 1\n");
    CHECK(strstr(output,"REJECT ticket") && before == action_sends);
    feed("prep 1500 H 6 2\n");
    wait_us(2000050u);
    feed("go 999 2\n");
    CHECK(strstr(output,"REJECT ticket") && before == action_sends);
    feed("prep 1500 H 6 2\n");
    online=0; bench_all_tick(); online=1;
    feed("go 999 3\n");
    CHECK(before == action_sends);
    feed("prep 1500 H 6 2\n");
    feed("go 999 4\n");
    CHECK(action_sends == before+1 && act_id == 6 && act_fn == 0x92);
    push_reply(6,0x92); wait_us(100);
    feed("go 999 4\n");
    CHECK(strstr(output,"REJECT ticket") && action_sends == before+1);
    feed("q 6\n"); CHECK(strstr(output,"BUSY"));
    feed("finish 999 4\n"); CHECK(strstr(output,"REJECT"));
    wait_us(190000); feed("q 6\n"); wait_us(190000); feed("q 6\n");
    wait_us(140000); feed("p 6 2C\n"); wait_us(3000);
    feed("p 6 2D\n"); wait_us(3000); feed("S 6\n"); wait_us(3000);
    feed("q 6\n"); wait_us(3000); feed("finish 999 4\n");
    CHECK(strstr(output,"STEP drive stopped") && action_sends == before+1);
    feed("go 999 4\n"); CHECK(action_sends == before+1);

    /* 守护失联，在 91h 后只发中止、刹车，绝不自动触发 92h。 */
    fresh();
    one_shot("h 6 2 0 10\n");
    push_reply(6,0x91); wait_us(3500);
    before=action_sends;
    online=0; wait_us(1000);
    CHECK(act_fn==0x93 && act_id==6);
    push_reply(6,0x93); wait_us(4000);
    CHECK(act_fn==0xfc && action_sends==before+2);
    push_reply(6,0xfc); wait_us(4000);
    online=1;
    fresh();
    one_shot("H 6 0\n");
    push_reply(6,0x92); wait_us(301000);
    CHECK(act_fn==0x93 && strstr(output,"GUARD link"));
    push_reply(6,0x93); wait_us(3500);
    CHECK(act_fn==0xfc);
    push_reply(6,0xfc); wait_us(3500);

    /* 急停既不被只读查询抢占，也不因 5 号回包失败丢掉 6 号。 */
    fresh();
    before=action_sends;
    feed("q 6\nA\n"); wait_us(1100);
    CHECK(before==action_sends);
    wait_us(2000); CHECK(act_id==5 && act_fn==0xfc);
    wait_us(34000); CHECK(act_id==6 && act_fn==0xfc && action_sends==before+2);
    push_reply(6,0xfc); wait_us(4000);
    feed("prep 1500 c 6 7\n"); CHECK(strstr(output,"REJECT"));

    /* 额外 3.78 ms 的轮询延迟不应丢失已完成的 6 字节回包。 */
    fresh();
    tx_result=0;
    feed("b 6\n"); wait_us(50);
    CHECK(act_fn==0xfc);
    push_reply(6,0xfc); bench_all_tick(); CHECK(rq_count==1);
    tx_result=1; now+=3780; bench_all_tick();
    CHECK(strstr(output,"addr=6 OK fn=FC") && !rq_count);
    wait_us(3000);
    long_read(37,0); long_read(50,0); long_read(50,1); long_read(42,1);

    fresh();
    one_shot("t 6 11000\n");
    push_reply(6,0x95); wait_us(200);
    CHECK(strstr(output,"addr=6 OK fn=95 raw=C506950100002AF8"));
    fresh();
    one_shot("t 6 11000\n");
    ++act_req[6]; /* 错误超时回显，但校验和正确 */
    push_reply(6,0x95); wait_us(3000);
    CHECK(strstr(output,"BAD_STATUS_OR_ECHO") && act_fn==0xfc);
    push_reply(6,0xfc); wait_us(3000);
}

int main(void) {
    check_tx_deadline();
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
    CHECK(!gate_addr && act_id == 6 && act_fn == 0xfc && strstr(output, "addr=6 OK fn=FC"));
    failures();
    CHECK(old_sends == 1 && pulse_writes == 3);
    step_tests();
    seek_tests();
    puts("BenchAll 6: CAN6 18/18 RO, action gate 5/6, home 0x91/0x92/0x93, jog 0xF3, "
         "IMU, encoders, LCD, servo gates OK");
    return 0;
}
