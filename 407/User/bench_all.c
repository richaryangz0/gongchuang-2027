/* 装车综合台架（档 9）。上电全部安全态：舵机无脉冲、电机不动作、CAN 不发帧。
 *
 * 三层边界：
 *   1. 只读探测走 CanProbe（board_can_probe_start，功能白名单在 Board 层）；
 *   2. 动作事务走 PD42Transaction，必须先 board_can_action_arm() 授权，
 *      且 Board 层只放行机械臂 5/6 轴（标准帧），底盘四轮 1-4 永远拒绝；
 *   3. 两条通道互斥，同一时刻只允许一笔在途，避免争夺 CAN FIFO。
 *
 * 动作默认为零：没有显式命令不产生任何执行器输出。z / A 只刹车不失能，
 * 升降轴不主动失能（防坠）。 */
#include "board.h"
#if BOARD_USB_TEST == 9
#include "bench_all.h"
#include "can_probe.h"
#include "lcd_display.h"
#include "servo.h"
#include <stdio.h>
#include <string.h>

extern void vcp_tx_str(const char *s);

#define ACTION_TIMEOUT_US 30000u
#define ACTION_MIN_GAP_US 2000u

static struct {
    Imu660Ra imu;
    Encoder enc[2];
    LcdDisplay lcd;
    unsigned pwm[3];
    PD42Bus bus;
    CanProbe probe;
    PD42Transaction act;
    int can_ready, legacy_query;
    /* 动作事务状态：active=一笔在途；pending_stop=急停队列剩余轴（0/5/6）。 */
    int act_active;
    char act_tag;
    uint8_t act_addr, pending_stop;
    uint32_t act_started, act_finished;
    unsigned act_ok, act_fault;
    uint32_t ok, fault, samples, max_gap, last_io, last_status;
    char line[28];
    unsigned size;
    int discard;
} bench;

static void query_result(void) {
    char msg[80];
    const CanProbe *p = &bench.probe;
    int ok = !strcmp(p->status, "OK");
    if (ok)
        ++bench.ok;
    else
        ++bench.fault;
    /* 共用 CAN6 原始回包行，另保留旧 q 的成功行。失败不伪造零转速。 */
    if (bench.legacy_query) {
        if (ok)
            snprintf(msg, sizeof(msg), "MOTOR Q addr=%u OK rpm=%ld\r\n",
                     (unsigned)p->address, (long)p->value);
        else
            snprintf(msg, sizeof(msg), "MOTOR Q addr=%u FAULT reason=%s\r\n",
                     (unsigned)p->address, p->status);
        vcp_tx_str(msg);
    }
}

static void poll_can(void) {
    int pending = bench.probe.active;
    /* 动作事务在途时 FIFO 归它独占：can_poll_probe 空闲会清接收队列，
     * 若同时运行会把动作回执丢掉（见 交接 20270101 的时序陷阱）。 */
    if (bench.act_active)
        return;
    if (bench.can_ready)
        can_poll_probe(&bench.probe, &bench.bus, board_micros());
    if (pending && !bench.probe.active)
        query_result();
}

static void query_rpm(unsigned a, int legacy) {
    uint32_t now = board_micros();
    if (bench.act_active) {
        vcp_tx_str("CAN6 BUSY action\r\n");
        return;
    }
    if (bench.probe.active || now - bench.probe.last_finished < 2000u) {
        vcp_tx_str("CAN6 BUSY\r\n");
        return;
    }
    bench.legacy_query = legacy;
    can_start_probe(&bench.probe, a <= 4u ? 'E' : 'S', (uint8_t)a, 0x29u,
                    bench.can_ready, now);
    if (!bench.probe.active)
        query_result(); /* CAN 初始化失败、邮箱不可用、总线关闭。 */
}

/* ---- 动作通道：只读白名单之外的写操作，仅机械臂 5/6 轴 ---- */

/* 动作完成上报。tag 由发起命令决定：M 使能 / B 刹车 / C 模式 / j 相对点动 /
 * J 绝对位置 / H 回零配置 / G 回零触发 / X 回零中止 / T 超时设置 /
 * L 限位 / U 自动回零 / S 急停刹车。 */
static void action_report(void) {
    char msg[64];
    int ok = bench.act.state == PD42_OK;
    if (ok)
        ++bench.act_ok;
    else
        ++bench.act_fault;
    snprintf(msg, sizeof(msg), "MOTOR %c addr=%u %s fn=%02X\r\n", bench.act_tag,
             (unsigned)bench.act_addr, ok ? "OK" : "FAULT",
             (unsigned)bench.act.request.bytes[2]);
    vcp_tx_str(msg);
}

static int action_start(PD42Request *r, uint8_t addr, char tag, uint32_t now) {
    if (addr < 5u || addr > 6u) {
        vcp_tx_str("REJECT action only addr 5/6\r\n");
        return 0;
    }
    if (bench.act_active || bench.probe.active) {
        vcp_tx_str("REJECT busy\r\n");
        return 0;
    }
    if (now - bench.act_finished < ACTION_MIN_GAP_US) {
        vcp_tx_str("REJECT gap\r\n");
        return 0;
    }
    if (!board_can_action_arm(addr)) {
        vcp_tx_str("REJECT gate\r\n");
        return 0;
    }
    if (!pdxx_begin_standard(&bench.act, addr, 1u, r, now)) {
        board_can_action_disarm();
        vcp_tx_str("MOTOR TX_ERROR setup\r\n");
        return 0;
    }
    bench.act_active = 1;
    bench.act_tag = tag;
    bench.act_addr = addr;
    bench.act_started = now;
    return 1;
}

static void action_finish(uint32_t now, const char *status) {
    char msg[64];
    board_can_action_disarm();
    ++bench.act_fault;
    snprintf(msg, sizeof(msg), "MOTOR %c addr=%u FAULT %s fn=%02X\r\n", bench.act_tag,
             (unsigned)bench.act_addr, status, (unsigned)bench.act.request.bytes[2]);
    vcp_tx_str(msg);
    pd42_transaction_init(&bench.act, bench.bus, now);
    bench.act_active = 0;
    bench.act_finished = now;
}

/* 急停队列：先 5（升降）再 6（伸缩），只发刹车不失能，避免无防坠失能。 */
static void stop_step(uint32_t now) {
    PD42Request r;
    if (!bench.pending_stop || bench.act_active)
        return;
    if (!pd42_brake(&r, bench.pending_stop)) {
        bench.pending_stop = 0;
        return;
    }
    if (action_start(&r, bench.pending_stop, 'S', now))
        bench.pending_stop = (bench.pending_stop == 5u) ? 6u : 0u;
    else
        bench.pending_stop = 0; /* 被拒绝时不再排队，交上层重试。 */
}

static void poll_action(uint32_t now) {
    unsigned i;
    int result;
    if (!bench.act_active)
        return;
    if (now - bench.act_started >= ACTION_TIMEOUT_US) {
        pd42_cancel(&bench.act, now);
        action_finish(now, "TIMEOUT");
        return;
    }
    pd42_tick(&bench.act, now);
    for (i = 0; i < 8u; ++i) {
        uint32_t id;
        uint8_t data[8], len;
        int ext, remote;
        result = board_can_read(&id, &ext, &remote, data, &len);
        if (result < 0) {
            action_finish(now, "BUS_OFF");
            return;
        }
        if (!result)
            break;
        pd42_receive(&bench.act, id, ext, remote, data, len, now);
    }
    if (bench.act.state == PD42_OK || bench.act.state == PD42_ERROR) {
        action_report();
        board_can_action_disarm();
        pd42_transaction_init(&bench.act, bench.bus, now);
        bench.act_active = 0;
        bench.act_finished = now;
    }
}

/* ---- 舵机 ---- */

static void set_servo(unsigned ch, unsigned counts) {
    bench.pwm[ch] = counts;
    board_servo_set_counts((int)ch, counts);
}

static void servo_command(const char *p) {
    unsigned ch = 0, deg = 0, n = 0;
    char msg[40];
    if (*p >= '0' && *p <= '2' && p[1] == ':') {
        ch = (unsigned)(*p - '0');
        p += 2;
    }
    while (*p >= '0' && *p <= '9' && n < 3u) {
        deg = 10u * deg + (unsigned)(*p++ - '0');
        ++n;
    }
    if (!n || *p || deg > SERVO_ANGLE_RANGE) {
        vcp_tx_str("SERVO err\r\n");
        return;
    }
    set_servo(ch, servo_pwm_from_angle((int)deg));
    snprintf(msg, sizeof(msg), "SERVO ch=%u deg=%u\r\n", ch, deg);
    vcp_tx_str(msg);
}

/* ---- 文本解析辅助 ---- */

static const char *num_dec(const char *p, unsigned *v) {
    unsigned n = 0, k = 0;
    while (*p == ' ')
        p++;
    while (*p >= '0' && *p <= '9') {
        n = n * 10u + (unsigned)(*p++ - '0');
        ++k;
    }
    if (!k)
        return 0;
    *v = n;
    return p;
}

static const char *num_signed(const char *p, int *v) {
    unsigned n;
    int neg = 0;
    while (*p == ' ')
        p++;
    if (*p == '-') {
        neg = 1;
        p++;
    }
    p = num_dec(p, &n);
    if (!p)
        return 0;
    *v = neg ? -(int)n : (int)n;
    return p;
}

static const char *num_hex8(const char *p, unsigned *v) {
    unsigned n = 0, k = 0, d;
    char c;
    while (*p == ' ')
        p++;
    while (k < 2u) {
        c = *p;
        if (c >= '0' && c <= '9')
            d = (unsigned)(c - '0');
        else if (c >= 'A' && c <= 'F')
            d = (unsigned)(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f')
            d = (unsigned)(c - 'a' + 10);
        else
            break;
        n = n * 16u + d;
        ++k;
        ++p;
    }
    if (!k)
        return 0;
    *v = n;
    return p;
}

/* 只读功能：任意 1-6，功能号由 Board 层白名单复核。 */
static void read_function(unsigned a, unsigned fn) {
    uint32_t now = board_micros();
    if (bench.act_active) {
        vcp_tx_str("CAN6 BUSY action\r\n");
        return;
    }
    if (bench.probe.active || now - bench.probe.last_finished < 2000u) {
        vcp_tx_str("CAN6 BUSY\r\n");
        return;
    }
    bench.legacy_query = 0;
    can_start_probe(&bench.probe, a <= 4u ? 'E' : 'S', (uint8_t)a, (uint8_t)fn,
                    bench.can_ready, now);
    if (!bench.probe.active && bench.can_ready)
        vcp_tx_str("CAN6 READ_FN REJECT\r\n");
}

static void help(void) {
    vcp_tx_str("BENCHALL READY 4 CAN6_RO IMU ENC LCD SERVO ARM5_6\r\n"
               "read: q 1-6 / R E 01 / p <a> <hex> / S <a>=96 / P <a>=94 / CAN6?\r\n"
               "      read fn 23-32: 23 phase-I 24 bus-V 28 pulses 29 rpm 2A pos\r\n"
               "                      2B err 2C run 2D stall 2E stall-I 2F en 30 done\r\n"
               "servo: s<ch>:<deg> s<deg> x[ch]\r\n"
               "motor(5/6): m a 0|1  b a  c a  v a rpm(+/- continuous)\r\n"
               "            j a rpm cnt  J a rpm cnt  k a rpm cnt  K a rpm cnt (rev)\r\n"
               "            Z a clear-pos  F a clear-stall  C a clear-status\r\n"
               "            O a pos left-origin  Q a pos right-origin\r\n"
               "            h a side rev rpm  H a mode  a a  t a ms  L a 0|1  u a 0|1\r\n"
               "stop: A motors brake / z servo off + motors brake\r\n");
}

static void motor_command(char c, const char *rest, uint32_t now) {
    PD42Request r;
    unsigned a = 0, v1 = 0, v2 = 0, side = 0, rev = 0, mode = 0, ms = 0;
    int rv = 0;
    const char *p = num_dec(rest, &a);
    if (!p || a < 5u || a > 6u) {
        vcp_tx_str("REJECT action addr 5/6\r\n");
        return;
    }
    switch (c) {
    case 'm': /* 使能 / 失能 */
        p = num_dec(p, &v1);
        if (!p || v1 > 1u || !pd42_enable(&r, (uint8_t)a, (int)v1))
            break;
        action_start(&r, (uint8_t)a, 'M', now);
        return;
    case 'b': /* 刹车 */
        if (!pd42_brake(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'B', now);
        return;
    case 'c': /* 位置模式 */
        if (!pdxx_position_mode(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'C', now);
        return;
    case 'j': /* 相对点动（正转方向） */
    case 'J': /* 绝对位置（正转方向） */
    case 'k': /* 相对点动（反转方向，用于往反方向退出） */
    case 'K': /* 绝对位置（反转方向） */
        p = num_dec(p, &v1);            /* rpm */
        if (!p)
            break;
        p = num_dec(p, &v2);            /* counts */
        if (!p || !v1 || v1 > 600u || !v2 || v2 > 51200u)
            break;
        if (c == 'j' || c == 'k') {
            uint8_t rev = (uint8_t)(c == 'k');
            if (!pdxx_rel_position(&r, (uint8_t)a, rev, 100u, (uint16_t)v1, v2))
                break;
        } else {
            uint8_t rev = (uint8_t)(c == 'K');
            if (!pdxx_position(&r, (uint8_t)a, rev, 100u, (uint16_t)v1, v2))
                break;
        }
        action_start(&r, (uint8_t)a, c, now);
        return;
    case 'Z': /* 当前位置清零（0xF8），不运动 */
        if (!pdxx_clear_position(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'Z', now);
        return;
    case 'v': /* 速度模式（0xF1），rpm 可负；停止用 b 刹车 */
        p = num_signed(p, &rv);
        if (!p || !rv || rv > 600 || rv < -600 || !pd42_speed(&r, (uint8_t)a, (float)rv, 100))
            break;
        action_start(&r, (uint8_t)a, 'V', now);
        return;
    case 'F': /* 解除堵转保护（0xF9），不运动 */
        if (!pdxx_clear_stall(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'F', now);
        return;
    case 'C': /* 清除状态（0xFB）：堵转/刹车/失能，不运动 */
        if (!pdxx_clear_status(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'C', now);
        return;
    case 'O': /* 设左限位原点位置（0x90） */
    case 'Q': /* 设右限位原点位置（0x98） */
        p = num_dec(p, &v2);
        if (!p || v2 > 0xffffffu || !pdxx_set_origin(&r, (uint8_t)a, c == 'Q', v2))
            break;
        action_start(&r, (uint8_t)a, c, now);
        return;
    case 'h': /* 回零配置 */
        p = num_dec(p, &side);
        if (!p)
            break;
        p = num_dec(p, &rev);
        if (!p)
            break;
        p = num_dec(p, &v1);            /* rpm */
        if (!p || !pdxx_home_config(&r, (uint8_t)a, (uint8_t)side, (uint8_t)rev, v1))
            break;
        action_start(&r, (uint8_t)a, 'H', now);
        return;
    case 'H': /* 回零触发 */
        p = num_dec(p, &mode);
        if (!p || !pdxx_home_trigger(&r, (uint8_t)a, (uint8_t)mode))
            break;
        action_start(&r, (uint8_t)a, 'G', now);
        return;
    case 'a': /* 回零中止 */
        if (!pdxx_home_abort(&r, (uint8_t)a))
            break;
        action_start(&r, (uint8_t)a, 'X', now);
        return;
    case 't': /* 回零超时 */
        p = num_dec(p, &ms);
        if (!p || !pdxx_set_timeout(&r, (uint8_t)a, ms))
            break;
        action_start(&r, (uint8_t)a, 'T', now);
        return;
    case 'L': /* 限位功能 */
        p = num_dec(p, &v1);
        if (!p || v1 > 1u || !pdxx_limit_config(&r, (uint8_t)a, (int)v1))
            break;
        action_start(&r, (uint8_t)a, 'L', now);
        return;
    case 'u': /* 上电自动回零（默认不开） */
        p = num_dec(p, &v1);
        if (!p || v1 > 1u || !pdxx_auto_home(&r, (uint8_t)a, (int)v1))
            break;
        action_start(&r, (uint8_t)a, 'U', now);
        return;
    default:
        break;
    }
    vcp_tx_str("REJECT bad motor command\r\n");
}

static void command(const char *line, unsigned len) {
    uint32_t now = board_micros();
    unsigned i, a = 0, fn = 0;
    const char *p;
    if (!strcmp(line, "?")) {
        help();
    } else if (!strcmp(line, "CAN6?")) {
        vcp_tx_str(bench.can_ready ? "CAN6 READY 1 500\r\n" : "CAN6 INIT_ERROR\r\n");
    } else if ((len == 3u || len == 2u) && line[0] == 'q' &&
               (len == 2u || line[1] == ' ') && line[len-1] >= '1' && line[len-1] <= '6') {
        query_rpm((unsigned)(line[len-1] - '0'), 1);
    } else if (len == 6u && line[0] == 'R' && line[1] == ' ' && line[3] == ' ' &&
               line[4] == '0' && line[5] >= '1' && line[5] <= '6' &&
               line[2] == (line[5] <= '4' ? 'E' : 'S')) {
        query_rpm((unsigned)(line[5] - '0'), 0);
    } else if (len >= 4u && line[0] == 'p' && line[1] == ' ') {
        p = num_dec(line + 2, &a);
        if (!p || !num_hex8(p, &fn) || a < 1u || a > 6u)
            vcp_tx_str("REJECT p <1-6> <hex>\r\n");
        else
            read_function(a, fn);
    } else if (len >= 3u && (line[0] == 'S' || line[0] == 'P') && line[1] == ' ') {
        p = num_dec(line + 2, &a);
        if (!p || *p || a < 1u || a > 6u)
            vcp_tx_str(line[0] == 'S' ? "REJECT S <1-6>\r\n" : "REJECT P <1-6>\r\n");
        else
            read_function(a, line[0] == 'S' ? 0x96u : 0x94u);
    } else if (!strcmp(line, "lcd 0") || !strcmp(line, "lcd 1")) {
        uint8_t frame[LCD_DISPLAY_LEN] = "156+123+516+231";
        if (line[4] == '1') {
            frame[16] = 8;
            frame[18] = 5;
        }
        lcd_display_submit(&bench.lcd, frame);
        vcp_tx_str("LCD queued\r\n");
    } else if (!strcmp(line, "A")) {
        bench.pending_stop = 5u;
        vcp_tx_str("STOP motors brake 5,6\r\n");
    } else if (!strcmp(line, "x") || !strcmp(line, "z")) {
        for (i = 0; i < 3u; ++i)
            set_servo(i, servo_pwm_off());
        if (line[0] == 'z') {
            bench.pending_stop = 5u;
            vcp_tx_str("STOP servo off all + motors brake 5,6\r\n");
        } else {
            vcp_tx_str("SERVO off all\r\n");
        }
    } else if (len == 2u && line[0] == 'x' && line[1] >= '0' && line[1] <= '2') {
        set_servo((unsigned)(line[1] - '0'), servo_pwm_off());
        vcp_tx_str("SERVO off channel\r\n");
    } else if (line[0] == 's') {
        servo_command(line + 1);
    } else if (len >= 3u && line[1] == ' ' &&
               strchr("mbcjJkKhHatLuvFCOQZ", line[0]) && line[0] != 'x' && line[0] != 'z') {
        motor_command(line[0], line + 2, now);
    } else {
        vcp_tx_str("REJECT unknown; ? for commands\r\n");
    }
}

static void receive_commands(void) {
    unsigned budget;
    uint8_t c;
    if (board_take_rx_fault()) {
        bench.size = 0;
        bench.discard = 1;
    }
    for (budget = 16u; budget && board_rx_byte(&c); --budget) {
        if (c == '\r' || c == '\n') {
            if (bench.discard)
                vcp_tx_str("REJECT invalid line\r\n");
            else if (bench.size) {
                bench.line[bench.size] = 0;
                command(bench.line, bench.size);
            }
            bench.size = 0;
            bench.discard = 0;
        } else if (c < 32u || c > 126u || bench.size >= sizeof(bench.line)-1u) {
            bench.discard = 1; /* 丢到行尾，绝不把残留后缀当作舵机命令。 */
        } else if (!bench.discard) {
            bench.line[bench.size++] = (char)c;
        }
    }
}

/* 保留 USB 自动联测原有行。即使 Pi 还没枚举 USB，PA9 也能独立记录。 */
static void telemetry(int usb, const char *line) {
    if (usb)
        vcp_tx_str(line);
    board_log_write(line);
}

static void report(uint32_t now, int usb) {
    static char msg[208];
    const Imu660Ra *m = &bench.imu;
    if (now - bench.last_io >= 200000u) {
        bench.last_io = now;
        if (m->valid) {
            long temp = m->whoami == 0x42 ? (long)m->temperature * 1000 / 13248 + 250
                                          : (long)m->temperature * 10 / 340 + 365;
            snprintf(msg, sizeof(msg), "imu g=%ld,%ld,%ld a=%ld,%ld,%ld t=%ld seq=%u\r\n",
                     (long)m->gyro[0] * 200 / 131, (long)m->gyro[1] * 200 / 131,
                     (long)m->gyro[2] * 200 / 131, (long)m->accel[0] * 125 / 1024,
                     (long)m->accel[1] * 125 / 1024, (long)m->accel[2] * 125 / 1024,
                     temp, (unsigned)m->seq);
            telemetry(usb, msg);
        }
        snprintf(msg, sizeof(msg), "io enc=%ld,%ld z=%lu,%lu pwm=%u,%u,%u\r\n",
                 (long)bench.enc[0].total, (long)bench.enc[1].total,
                 (unsigned long)board_encoder_z(0), (unsigned long)board_encoder_z(1),
                 bench.pwm[0], bench.pwm[1], bench.pwm[2]);
        telemetry(usb, msg);
    }
    if (now - bench.last_status >= 1000000u) {
        bench.last_status = now;
        snprintf(msg, sizeof(msg),
                 "bench boot=%lu who=%02X addr=%02X imu=%lu err=%lu can=%u ok=%lu fault=%lu esr=%08lX"
                 " valid=%u gap_us=%lu us=%lu act=%u aok=%u afault=%u\r\n",
                 (unsigned long)board_boot_id(), (unsigned)m->whoami, (unsigned)m->address,
                 (unsigned long)bench.samples, (unsigned long)m->errors, (unsigned)bench.can_ready,
                 (unsigned long)bench.ok, (unsigned long)bench.fault,
                 (unsigned long)(bench.can_ready ? board_can_esr() : 0u), (unsigned)m->valid,
                 (unsigned long)bench.max_gap, (unsigned long)now,
                 (unsigned)bench.act_active, bench.act_ok, bench.act_fault);
        telemetry(usb, msg);
        bench.max_gap = 0;
    }
}

void bench_all_init(void) {
    int i;
    memset(&bench, 0, sizeof(bench));
    board_servo_init();
    board_encoder_init();
    for (i = 0; i < 2; ++i)
        encoder_init(&bench.enc[i], board_encoder_raw(i), board_encoder_mask(i));
    board_lcd_init();
    board_usb_init();
    bench.bus = board_can_bus();
    bench.can_ready = board_can_init();
    bench.probe.strict = 1;
    bench.probe.last_finished = board_micros() - 2000u;
    pd42_transaction_init(&bench.act, bench.bus, board_micros());
    bench.act_finished = board_micros() - ACTION_MIN_GAP_US;
    imu660ra_init(&bench.imu, board_imu_bus(), board_micros());
}

void bench_all_tick(void) {
    uint32_t prev = bench.imu.sampled_us;
    int i, usb;
    poll_can();
    poll_action(board_micros());
    stop_step(board_micros());
    if (imu660ra_tick(&bench.imu, board_micros())) {
        uint32_t gap = bench.imu.sampled_us - prev;
        if (bench.samples && gap > bench.max_gap)
            bench.max_gap = gap;
        ++bench.samples;
    }
    /* I2C 同步读可能超过 3 ms。立即复查 CAN 并用新的时钟处理命令。 */
    poll_can();
    poll_action(board_micros());
    for (i = 0; i < 2; ++i)
        encoder_update(&bench.enc[i], board_encoder_raw(i));
    lcd_display_tick(&bench.lcd, board_micros(), board_lcd_try_write, board_lcd_tx_idle);
    usb = board_usb_configured();
    if (usb) {
        receive_commands();
    } else if (bench.size) {
        bench.size = 0;
        bench.discard = 1;
    }
    (void)board_log_service(board_micros());
    report(board_micros(), usb);
}
#endif
