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
#if BOARD_HAS_BENCH
#include "bench_all.h"
#include "can_probe.h"
#include "diag_text.h"
#include "lcd_display.h"
#include "servo.h"
#include <stdio.h>
#include <string.h>

extern void vcp_tx_str(const char *s);

#define ACTION_TIMEOUT_US 30000u
#define ACTION_MIN_GAP_US 2000u
#define WATCH_US 300000u
/* 寻零专用遥测窗口。驱动器执行回零任务时回读会卡到秒级，
 * 300 ms 会把正常寻零判成失联并中止（2027-01-01 实测：只抽动 0.2 mm）。 */
#define SEEK_IDLE_US 5000000u
/* 监护期的绝对转速上限，回零和普通点动/速度模式共用。
 * 2027-01-01 实机：驱动器实测比设定高约 12%（设定 25 读到 28），
 * 原先用「实测 ≤ 本次设定」把正常寻零误判成失控，故改为固定上限。 */
#define BENCH_RPM_CEILING 100u

static struct {
    Imu660Ra imu;
    Encoder enc[2];
    LcdDisplay lcd;
    unsigned pwm[3];
    PD42Bus bus;
    CanProbe probe;
    PD42Transaction act;
    int can_ready, legacy_query;
    int act_active;
    char act_tag;
    uint8_t act_addr, pending_stop;
    uint32_t act_started, last_can;
    PD42Request ticket;
    uint32_t seq, prepared_at, budget_us, watch_started;
    uint32_t last_rpm, first_zero, run_at, stall_at, home_at;
    uint8_t prepared, watched, home_possible, still, stopped, home_idle, no_stall, stop_failed;
    uint8_t seek_rpm, seek_running, seek_done;
    char ticket_tag;
    unsigned act_ok, act_fault;
    uint32_t ok, fault, samples, max_gap, last_io, last_status;
    char line[52];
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

/* 读与写使用同一条总线。跨通道切换也从最后一次事务结束计时。 */
static int can_busy(uint32_t now) {
    return bench.act_active || bench.probe.active || now - bench.last_can < ACTION_MIN_GAP_US;
}

static void cancel_watch(void) {
    bench.watched = 0;
    bench.seek_rpm = bench.seek_running = bench.seek_done = 0;
    bench.still = bench.stopped = bench.home_idle = bench.no_stall = 0;
}

static void request_stop(unsigned brakes, unsigned aborts) {
    unsigned mask = bench.watched ? (1u << (bench.watched - 5u)) : 0u;
    bench.prepared = 0;
    if (mask & (brakes | aborts)) {
        brakes |= mask;
        if (bench.home_possible)
            aborts |= mask;
        cancel_watch();
    }
    bench.pending_stop |= (uint8_t)(brakes | (aborts << 2));
}

static void guard_fault(const char *why) {
    if (bench.watched) {
        vcp_tx_str(why);
        request_stop(1u << (bench.watched - 5u), 0);
    }
}

static void watch_reply(const CanProbe *p, uint32_t now) {
    if (!bench.watched || p->address != bench.watched)
        return;
    if (strcmp(p->status, "OK")) {
        guard_fault("GUARD read failed\r\n");
        return;
    }
    switch (p->request.bytes[2]) {
    case 0x29:
        bench.last_rpm = now;
        if (p->value < 0 || p->value > (int32_t)BENCH_RPM_CEILING) {
            guard_fault("GUARD rpm ceiling\r\n");
            return;
        }
        if (p->value != 0) {
            bench.still = bench.stopped = bench.home_idle = bench.no_stall = 0;
        } else if (!bench.still) {
            bench.still = 1;
            bench.first_zero = now;
        } else if (now - bench.first_zero >= 50000u)
            bench.still = 2;
        break;
    case 0x2c:
        bench.stopped = p->value == 0 || p->value == 1;
        bench.run_at = now;
        if (!bench.stopped)
            bench.still = 0;
        if (p->value >= 3)
            guard_fault("GUARD drive fault\r\n");
        break;
    case 0x2d:
        bench.no_stall = p->value == 0;
        bench.stall_at = now;
        if (!bench.no_stall)
            guard_fault("GUARD stall\r\n");
        break;
    case 0x96:
        bench.home_idle = p->value == 0 || p->value == 2;
        bench.home_at = now;
        if (bench.seek_rpm) {
            /* 本次 91h 必须实见 1→2。复用上次的完成位会把未起动当成成功。 */
            if ((bench.seek_running && !p->value) || (bench.seek_done && p->value != 2)) {
                guard_fault("GUARD seek state\r\n");
                return;
            }
            if (p->value == 1)
                bench.seek_running = 1;
            if (bench.seek_running && p->value == 2)
                bench.seek_done = 1;
        }
        if (!bench.home_idle)
            bench.still = 0;
        if (p->value >= 3)
            guard_fault("GUARD home failed\r\n");
        break;
    }
}

static void guard_tick(uint32_t now, int usb) {
    if (!usb || now - bench.prepared_at >= 2000000u)
        bench.prepared = 0;
    /* 寻零遥测窗口沿用 SEEK_IDLE_US；时间戳在 go 时已重置（见 commit_ticket）。 */
    if (bench.seek_rpm && (now - bench.home_at >= SEEK_IDLE_US || now - bench.run_at >= SEEK_IDLE_US ||
                           now - bench.stall_at >= SEEK_IDLE_US))
        guard_fault("GUARD seek telemetry\r\n");
    if (bench.watched && (!usb || now - bench.last_rpm >= (bench.seek_rpm ? SEEK_IDLE_US : WATCH_US) ||
                          now - bench.watch_started >= bench.budget_us))
        guard_fault("GUARD link or deadline\r\n");
}

static void poll_can(void) {
    CanProbe *p = &bench.probe;
    int pending = p->active;
    if (bench.act_active)
        return;
    if (bench.can_ready)
        can_poll_probe(p, &bench.bus, board_micros());
    if (pending && !p->active) {
        bench.last_can = board_micros();
        query_result();
        watch_reply(p, bench.last_can);
    }
}

static void query(unsigned a, unsigned fn, int legacy) {
    uint32_t now = board_micros();
    if (bench.pending_stop || can_busy(now)) {
        vcp_tx_str("CAN6 BUSY\r\n");
        return;
    }
    if ((bench.watched && a != bench.watched) ||
        !pdxx_read_match(&bench.probe.request, (uint8_t)a, (uint8_t)fn)) {
        vcp_tx_str("CAN6 READ_FN REJECT\r\n");
        return;
    }
    bench.legacy_query = legacy;
    can_start_probe(&bench.probe, a <= 4u ? 'E' : 'S', (uint8_t)a, (uint8_t)fn,
                    bench.can_ready, now);
    if (!bench.probe.active) {
        bench.last_can = board_micros();
        query_result();
        guard_fault("GUARD query failed\r\n");
    }
}

/* 只有已匹配的驱动器回执才输出 OK。保留真实原始字节区分回显错误与丢包。 */
static void action_finish(uint32_t now, const char *fault) {
    char msg[144], *p;
    unsigned i;
    PD42Transaction *t = &bench.act;
    int ok = !fault;
    if (!ok && (t->state == PD42_TX || t->state == PD42_ACK))
        pd42_cancel(t, now);
    board_can_action_disarm();
    if (ok)
        ++bench.act_ok;
    else
        ++bench.act_fault;
    snprintf(msg, sizeof(msg), "MOTOR %c addr=%u %s fn=%02X", bench.act_tag,
             (unsigned)bench.act_addr, ok ? "OK" : "FAULT", (unsigned)t->request.bytes[2]);
    p = msg + strlen(msg);
    if (fault)
        p = append(append(p, " reason="), fault);
    if (ok || t->failure == PD42_BAD_STATUS) {
        p = append(p, " raw=");
        for (i = 0; i < t->request.reply_len; ++i)
            p = hex_write(p, t->reply[i], 2);
    }
    *append(p, "\r\n") = 0;
    vcp_tx_str(msg);
    if (!ok) {
        if (t->request.bytes[2] == 0xfc || t->request.bytes[2] == 0x93)
            bench.stop_failed = 1;
        guard_fault("GUARD action uncertain\r\n");
    }
    pd42_transaction_init(t, bench.bus, now);
    bench.act_active = 0;
    bench.last_can = board_micros();
}

static void poll_action(uint32_t now) {
    PD42Transaction *t = &bench.act;
    unsigned i;
    if (!bench.act_active)
        return;
    if (now - bench.act_started >= ACTION_TIMEOUT_US) {
        action_finish(now, t->state == PD42_TX ? "TX_TIMEOUT" : "ACK_TIMEOUT");
        return;
    }
    if (board_can_esr() & 4u) {
        action_finish(now, "BUS_OFF");
        return;
    }
    /* 确认各发送邮箱后再取 FIFO。不要吃掉紧随第二个分片到达的回执。 */
    for (i = 0; i < PD42_MAX_FRAGS && t->state == PD42_TX; ++i) {
        uint8_t pos = t->pos;
        pd42_tick(t, now);
        if (pos == t->pos)
            break;
    }
    for (i = 0; i < 8u && t->state == PD42_ACK; ++i) {
        uint32_t id;
        uint8_t data[8], len;
        int ext, remote;
        int rc = board_can_read(&id, &ext, &remote, data, &len);
        if (rc < 0) {
            action_finish(now, "BUS_OFF");
            return;
        }
        if (!rc)
            break;
        pd42_receive(t, id, ext, remote, data, len, now);
    }
    if (t->state == PD42_OK)
        action_finish(now, NULL);
    else if (t->state == PD42_ERROR)
        action_finish(now, t->failure == PD42_BAD_STATUS ? "BAD_STATUS_OR_ECHO" :
                      t->failure == PD42_TX_TIMEOUT ? "TX_TIMEOUT" : "TX_ERROR");
}

static int action_start(const PD42Request *r, char tag, uint32_t now) {
    uint8_t addr = r->bytes[1];
    if (!bench.can_ready || addr < 5u || addr > 6u || can_busy(now) ||
        !board_can_action_arm(addr))
        return 0;
    if (!pdxx_begin_standard(&bench.act, addr, 1u, r, now)) {
        board_can_action_disarm();
        return 0;
    }
    bench.act.bench_poll = 1;
    bench.act_active = 1;
    bench.act_tag = tag;
    bench.act_addr = addr;
    bench.act_started = now;
    poll_action(now);
    return 1;
}

/* 每个轴的中止、刹车各占一位。等待总线空闲和完整间隔，任何一轴出错都继续处理其余位。 */
static void stop_step(uint32_t now) {
    PD42Request r;
    unsigned bit;
    uint8_t addr;
    if (!bench.pending_stop || can_busy(now))
        return;
    bit = (bench.pending_stop & 4u) ? 4u : (bench.pending_stop & 8u) ? 8u :
          (bench.pending_stop & 1u) ? 1u : 2u;
    addr = (bit & 5u) ? 5u : 6u;
    if (bit >= 4u)
        pdxx_home_abort(&r, addr);
    else
        pd42_brake(&r, addr);
    bench.pending_stop &= (uint8_t)~bit;
    if (!action_start(&r, bit >= 4u ? 'X' : 'B', now)) {
        bench.stop_failed = 1;
        vcp_tx_str(addr == 5 ? "STOP FAULT addr=5\r\n" : "STOP FAULT addr=6\r\n");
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
        unsigned digit = (unsigned)(*p++ - '0');
        if (n > (UINT32_MAX - digit) / 10u)
            return NULL;
        n = n * 10u + digit;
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
    if (!p || n > 2147483647u)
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

static void help(void) {
    vcp_tx_str("BENCHALL READY 6 CAN6_RO IMU ENC LCD SERVO ARM5_6 STEP HOME91\r\n"
               "read: q 1-6 / R E 01 / p <a> <hex> / S <a>=96 / P <a>=94 / CAN6?\r\n"
               "      read fn 20 version 32 mode: 23 phase-I 24 bus-V 28 pulses 29 rpm 2A pos\r\n"
               "                      2B err 2C run 2D stall 2E stall-I 2F en 30 done\r\n"
               "servo: s<ch>:<deg> s<deg> x[ch]\r\n"
               "prep <ms> <motor cmd>, go <boot> <seq>, finish <boot> <seq>\r\n"
               "motor(5/6): m a 0|1  b a  c a [0-7] mode(7=home)  v a rpm(+/-)\r\n"
               "            j a rpm cnt  J a rpm cnt  k a rpm cnt  K a rpm cnt (rev)\r\n"
               "            Z a clear-pos  F a clear-stall  C a clear-status\r\n"
               "            O a pos left-origin  Q a pos right-origin\r\n"
               "            h a side rev rpm  H a mode  a a  t a ms  L a 0|1  u a 0|1\r\n"
               "seek: h 6 2 0 rpm mA (1..25 RPM, 300/1000 mA); no auto 92h\r\n"
               "stop: a <axis> abort / b <axis> brake / A motors brake / z servo off + motors brake\r\n");
}

/* 预览只生成帧。go 绑定本次启动和序号，只消费一次，不接受新参数。 */
static void preview(const PD42Request *r, char tag, uint32_t now) {
    unsigned i;
    char msg[104], *q;
    if (bench.watched || bench.pending_stop || bench.stop_failed || can_busy(now) ||
        !bench.can_ready || (board_can_esr() & 4u)) {
        vcp_tx_str("REJECT busy or unsafe\r\n");
        return;
    }
    if (++bench.seq == 0u)
        ++bench.seq;
    bench.ticket = *r;
    bench.ticket_tag = tag;
    bench.prepared_at = now;
    bench.prepared = 1;
    snprintf(msg, sizeof(msg), "TICKET %lu %lu %lu ", (unsigned long)board_boot_id(),
             (unsigned long)bench.seq, (unsigned long)(bench.budget_us / 1000u));
    q = msg + strlen(msg);
    for (i = 0; i < r->len; ++i)
        q = hex_write(q, r->bytes[i], 2);
    *append(q, "\r\n") = 0;
    vcp_tx_str(msg);
}

static int ticket_matches(const char *p) {
    unsigned boot, seq;
    p = num_dec(p, &boot);
    if (!p)
        return 0;
    p = num_dec(p, &seq);
    return p && !*p && boot == board_boot_id() && seq == bench.seq;
}

static void commit_ticket(const char *p, uint32_t now) {
    int ready = bench.prepared;
    bench.prepared = 0;
    if (!ready || !ticket_matches(p) || now - bench.prepared_at >= 2000000u ||
        bench.watched || bench.pending_stop || bench.stop_failed || can_busy(now) ||
        !bench.can_ready || (board_can_esr() & 4u)) {
        vcp_tx_str("REJECT ticket\r\n");
        return;
    }
    bench.watched = bench.ticket.bytes[1];
    bench.home_possible = bench.ticket.bytes[2] == 0x91 || bench.ticket.bytes[2] == 0x92 ||
                         bench.ticket.bytes[2] == 0x62;
    /* 四个遥测时间戳必须在提交时一起重置。否则寻零一起步就带着上一次动作留下的旧值，
     * 立刻被 300 ms 遥测看门狗判成丢失并发 93h+FCh 中止（实测只抽动 0.2 mm）。 */
    bench.watch_started = bench.last_rpm = now;
    bench.home_at = bench.run_at = bench.stall_at = now;
    if (bench.watched == 6u && bench.ticket.bytes[2] == 0x91) {
        /* 该路径只允许正转 1..25 RPM，转速大端高三字节必为零。 */
        bench.seek_rpm = bench.ticket.bytes[8];
        bench.home_at = bench.run_at = bench.stall_at = now;
    }
    if (!action_start(&bench.ticket, bench.ticket_tag, now)) {
        cancel_watch();
        vcp_tx_str("REJECT setup\r\n");
    }
}

static void finish_ticket(const char *p, uint32_t now) {
    if (!bench.watched || !ticket_matches(p) || bench.act_active || bench.probe.active ||
        (bench.seek_rpm && !bench.seek_done) ||
        bench.still < 2u || !bench.stopped || !bench.home_idle || !bench.no_stall ||
        now - bench.watch_started < 500000u || now - bench.last_rpm >= WATCH_US ||
        now - bench.run_at >= WATCH_US || now - bench.stall_at >= WATCH_US ||
        now - bench.home_at >= WATCH_US || now - bench.watch_started >= bench.budget_us) {
        vcp_tx_str("REJECT unconfirmed stop\r\n");
        return;
    }
    cancel_watch();
    vcp_tx_str("STEP drive stopped\r\n");
}

static void motor_command(char c, const char *rest, uint32_t now) {
    PD42Request r = {0};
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
        if (*p) break;
        preview(&r, 'M', now);
        return;
    case 'c': /* 工作模式 0x62，缺省 0 = 通信位置模式；7 = 回零模式 */
        v1 = 0u;
        if (p && *p) {
            p = num_dec(p, &v1);
            if (!p || v1 > 7u)
                break;
        }
        if (!pdxx_set_mode(&r, (uint8_t)a, (uint8_t)v1))
            break;
        if (*p) break;
        preview(&r, 'C', now);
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
        if (*p) break;
        preview(&r, c, now);
        return;
    case 'Z': /* 当前位置清零（0xF8），不运动 */
        if (!pdxx_clear_position(&r, (uint8_t)a))
            break;
        if (*p) break;
        preview(&r, 'Z', now);
        return;
    case 'v': /* 速度模式（0xF1），rpm 可负；停止用 b 刹车 */
        p = num_signed(p, &rv);
        if (!p || !rv || rv > 600 || rv < -600 || !pd42_speed(&r, (uint8_t)a, (float)rv, 100))
            break;
        if (*p) break;
        preview(&r, 'V', now);
        return;
    case 'F': /* 解除堵转保护（0xF9），不运动 */
        if (!pdxx_clear_stall(&r, (uint8_t)a))
            break;
        if (*p) break;
        preview(&r, 'F', now);
        return;
    case 'C': /* 清除状态（0xFB）：堵转/刹车/失能，不运动 */
        if (!pdxx_clear_status(&r, (uint8_t)a))
            break;
        if (*p) break;
        preview(&r, 'C', now);
        return;
    case 'O': /* 设左限位原点位置（0x90） */
    case 'Q': /* 设右限位原点位置（0x98） */
        p = num_dec(p, &v2);
        if (!p || v2 > 0xffffffu || !pdxx_set_origin(&r, (uint8_t)a, c == 'Q', v2))
            break;
        if (*p) break;
        preview(&r, c, now);
        return;
    case 'h': /* 91h 设置有无限位回零，可能立即启动寻零 */
        p = num_dec(p, &side);
        if (!p)
            break;
        p = num_dec(p, &rev);
        if (!p)
            break;
        p = num_dec(p, &v1);            /* rpm */
        if (!p || side > 3u || rev > 1u || v1 > 600u)
            break;
        if (a == 6u) {
            if (side != 2u || rev != 0u || v1 > 25u)
                break;
            if (*p) {
                p = num_dec(p, &v2);
                if (!p || (v2 != 300u && v2 != 1000u))
                    break;
            } else if (v1 > 15u)
                break; /* 兼容旧低速预览，省略电流时仍编码为零。 */
        }
        if (*p || !pdxx_home_config_ma(&r, (uint8_t)a, (uint8_t)side, (uint8_t)rev, v1, (uint16_t)v2))
            break;
        preview(&r, 'H', now);
        return;
    case 'H': /* 92h 触发回零，不假定会寻找实体开关 */
        p = num_dec(p, &mode);
        if (!p || mode > 2u || !pdxx_home_trigger(&r, (uint8_t)a, (uint8_t)mode))
            break;
        if (*p) break;
        preview(&r, 'G', now);
        return;
    case 't': /* 回零超时 */
        p = num_dec(p, &ms);
        if (!p || !pdxx_set_timeout(&r, (uint8_t)a, ms))
            break;
        if (*p) break;
        preview(&r, 'T', now);
        return;
    case 'L': /* 限位功能 */
        p = num_dec(p, &v1);
        if (!p || v1 > 1u || !pdxx_limit_config(&r, (uint8_t)a, (int)v1))
            break;
        if (*p) break;
        preview(&r, 'L', now);
        return;
    case 'u': /* 上电自动回零（默认不开） */
        p = num_dec(p, &v1);
        if (!p || v1 > 1u || !pdxx_auto_home(&r, (uint8_t)a, (int)v1))
            break;
        if (*p) break;
        preview(&r, 'U', now);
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
    if (!strncmp(line, "go ", 3)) {
        commit_ticket(line + 3, now);
        return;
    }
    bench.prepared = 0; /* 包括查询、错误命令和停止，均使旧票失效 */
    if (!strncmp(line, "prep ", 5)) {
        unsigned ms;
        p = num_dec(line + 5, &ms);
        if (!p || ms < 600u || ms > 15000u || *p != ' ' || !p[1] || p[2] != ' ' ||
            !strchr("mcjJkKhHtLuvFCOQZ", p[1]) || bench.watched) {
            vcp_tx_str("REJECT prep\r\n");
            return;
        }
        bench.budget_us = ms * 1000u;
        motor_command(p[1], p + 3, now);
    } else if (!strncmp(line, "finish ", 7)) {
        finish_ticket(line + 7, now);
    } else if (len == 3u && (line[0] == 'a' || line[0] == 'b') && line[1] == ' ' &&
               (line[2] == '5' || line[2] == '6')) {
        unsigned mask = 1u << (line[2] - '5');
        request_stop(line[0] == 'b' ? mask : 0u, line[0] == 'a' ? mask : 0u);
        vcp_tx_str("STOP queued\r\n");
    } else if (!strcmp(line, "?")) {
        help();
    } else if (!strcmp(line, "CAN6?")) {
        vcp_tx_str(bench.can_ready ? "CAN6 READY 1 500\r\n" : "CAN6 INIT_ERROR\r\n");
    } else if ((len == 3u || len == 2u) && line[0] == 'q' &&
               (len == 2u || line[1] == ' ') && line[len-1] >= '1' && line[len-1] <= '6') {
        query((unsigned)(line[len-1] - '0'), 0x29u, 1);
    } else if (len == 6u && line[0] == 'R' && line[1] == ' ' && line[3] == ' ' &&
               line[4] == '0' && line[5] >= '1' && line[5] <= '6' &&
               line[2] == (line[5] <= '4' ? 'E' : 'S')) {
        query((unsigned)(line[5] - '0'), 0x29u, 0);
    } else if (len >= 4u && line[0] == 'p' && line[1] == ' ') {
        p = num_dec(line + 2, &a);
        p = p && *p == ' ' ? num_hex8(p, &fn) : NULL;
        if (!p || *p || a < 1u || a > 6u)
            vcp_tx_str("REJECT p <1-6> <hex>\r\n");
        else
            query(a, fn, 0);
    } else if (len >= 3u && (line[0] == 'S' || line[0] == 'P') && line[1] == ' ') {
        p = num_dec(line + 2, &a);
        if (!p || *p || a < 1u || a > 6u)
            vcp_tx_str(line[0] == 'S' ? "REJECT S <1-6>\r\n" : "REJECT P <1-6>\r\n");
        else
            query(a, line[0] == 'S' ? 0x96u : 0x94u, 0);
    } else if (!strcmp(line, "lcd 0") || !strcmp(line, "lcd 1")) {
        uint8_t frame[LCD_DISPLAY_LEN] = "156+123+516+231";
        if (line[4] == '1') {
            frame[16] = 8;
            frame[18] = 5;
        }
        lcd_display_submit(&bench.lcd, frame);
        vcp_tx_str("LCD queued\r\n");
    } else if (!strcmp(line, "A")) {
        request_stop(3u, 0);
        vcp_tx_str("STOP motors brake 5,6\r\n");
    } else if (!strcmp(line, "x") || !strcmp(line, "z")) {
        for (i = 0; i < 3u; ++i)
            set_servo(i, servo_pwm_off());
        if (line[0] == 'z') {
            request_stop(3u, 0);
            vcp_tx_str("STOP servo off all + motors brake 5,6\r\n");
        } else {
            vcp_tx_str("SERVO off all\r\n");
        }
    } else if (len == 2u && line[0] == 'x' && line[1] >= '0' && line[1] <= '2') {
        set_servo((unsigned)(line[1] - '0'), servo_pwm_off());
        vcp_tx_str("SERVO off channel\r\n");
    } else if (line[0] == 's' && !bench.watched && !bench.pending_stop) {
        servo_command(line + 1);
    } else if (len >= 3u && line[1] == ' ' &&
               strchr("mbcjJkKhHatLuvFCOQZ", line[0]) && line[0] != 'x' && line[0] != 'z') {
        vcp_tx_str("REJECT single ticket required\r\n");
    } else {
        vcp_tx_str("REJECT unknown; ? for commands\r\n");
    }
}

static void receive_commands(void) {
    unsigned budget;
    uint8_t c;
    if (board_take_rx_fault()) {
        bench.prepared = 0;
        guard_fault("GUARD USB overrun\r\n");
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
            bench.prepared = 0;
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
    static char msg[248];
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
                 " valid=%u gap_us=%lu us=%lu act=%u aok=%u afault=%u watch=%u stop=%u sfail=%u\r\n",
                 (unsigned long)board_boot_id(), (unsigned)m->whoami, (unsigned)m->address,
                 (unsigned long)bench.samples, (unsigned long)m->errors, (unsigned)bench.can_ready,
                 (unsigned long)bench.ok, (unsigned long)bench.fault,
                 (unsigned long)(bench.can_ready ? board_can_esr() : 0u), (unsigned)m->valid,
                 (unsigned long)bench.max_gap, (unsigned long)now,
                 (unsigned)bench.act_active, bench.act_ok, bench.act_fault, (unsigned)bench.watched,
                 (unsigned)bench.pending_stop, (unsigned)bench.stop_failed);
        telemetry(usb, msg);
        bench.max_gap = 0;
    }
}

void bench_all_init(void) {
    int i;
    memset(&bench, 0, sizeof(bench));
    board_can_action_disarm();
    board_servo_init();
    board_encoder_init();
    for (i = 0; i < 2; ++i)
        encoder_init(&bench.enc[i], board_encoder_raw(i), board_encoder_mask(i));
    board_lcd_init();
#if !BOARD_DUAL_MODE
    board_usb_init();
#endif
    bench.bus = board_can_bus();
    bench.can_ready = board_can_init();
    bench.probe.strict = 1;
    bench.probe.last_finished = board_micros() - 2000u;
    pd42_transaction_init(&bench.act, bench.bus, board_micros());
    bench.last_can = board_micros() - ACTION_MIN_GAP_US;
    imu660ra_init(&bench.imu, board_imu_bus(), board_micros());
}

void bench_all_tick(void) {
    uint32_t prev = bench.imu.sampled_us;
    int i, usb;
    guard_tick(board_micros(), board_usb_configured());
    poll_can();
    poll_action(board_micros());
    stop_step(board_micros());
    /* 32h 可连到七个 CAN 分片，FIFO0 仅三帧。长读和待发阶段避开同步 I2C。 */
    if (!(bench.probe.active && bench.probe.request.bytes[2] == 0x32u) &&
        !(bench.act_active && bench.act.state == PD42_TX) &&
        imu660ra_tick(&bench.imu, board_micros())) {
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
    guard_tick(board_micros(), usb);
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
