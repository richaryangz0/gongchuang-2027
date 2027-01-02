/* PD42S1 V1.2 protocol adapter. Vendor protocol remains property of ALIENTEK. */
#include "pd42.h"
#include <string.h>
static uint8_t sum(const uint8_t *p, unsigned n) {
    uint8_t s = 0;
    while (n--)
        s = (uint8_t)(s + *p++);
    return s;
}
static void be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}
static uint32_t get32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}
static int packet(PD42Request *r, uint8_t addr, uint8_t fn, uint8_t data_n, uint8_t reply_n) {
    if (!addr)
        return 0; /* 1..255 unicast; 0 broadcast has no ACK. */
    r->bytes[0] = 0xc5;
    r->bytes[1] = addr;
    r->bytes[2] = fn;
    r->len = (uint8_t)(data_n + 5u);
    r->reply_len = reply_n;
    r->bytes[r->len - 2u] = sum(r->bytes, r->len - 2u);
    r->bytes[r->len - 1u] = 0x5c;
    return 1;
}
int pd42_speed_mode(PD42Request *r, uint8_t a) {
    r->bytes[3] = 1;
    return packet(r, a, 0x62, 1, 7);
}
int pd42_speed(PD42Request *r, uint8_t a, float rpm, uint8_t accel) {
    uint32_t bits;
    float mag = rpm < 0 ? -rpm : rpm;
    /* Also rejects NaN/Inf. Zero uses explicit disable/brake, not undocumented F1 zero. */
    if (!(mag >= 0.1f && mag <= 6000.0f) || accel > 200u || sizeof(float) != 4u)
        return 0;
    r->bytes[3] = (uint8_t)(rpm < 0);
    r->bytes[4] = accel;
    memcpy(&bits, &mag, 4);
    be32(r->bytes + 5, bits);
    return packet(r, a, 0xf1, 6, 6);
}
int pd42_read_pid(PD42Request *r, uint8_t a) { return packet(r, a, 0x26, 0, 18); }
int pd42_write_pid(PD42Request *r, uint8_t a, uint32_t p, uint32_t i, uint32_t d) {
    be32(r->bytes + 3, p);
    be32(r->bytes + 7, i);
    be32(r->bytes + 11, d);
    return packet(r, a, 0x73, 12, 18);
}
int pd42_read_rpm(PD42Request *r, uint8_t a) { return packet(r, a, 0x29, 0, 8); }
int pd42_enable(PD42Request *r, uint8_t a, int enable) {
    r->bytes[3] = (uint8_t)(enable ? 0 : 1);
    return packet(r, a, 0xfa, 1, 7);
}
int pd42_brake(PD42Request *r, uint8_t a) { return packet(r, a, 0xfc, 0, 6); }
int pdxx_position_mode(PD42Request *r, uint8_t a) {
    return pdxx_set_mode(r, a, 0);
}
int pdxx_set_mode(PD42Request *r, uint8_t a, uint8_t mode) {
    /* §4.3.22 设置工作模式。7 = 回零模式，切模式本身可能带来运动。 */
    if (mode > 7u)
        return 0;
    r->bytes[3] = mode;
    return packet(r, a, 0x62, 1, 7);
}
int pdxx_position(PD42Request *r, uint8_t a, uint8_t reverse, uint8_t accel,
                  uint16_t rpm, uint32_t position) {
    if (reverse > 1u || accel > 200u || !rpm || rpm > 6000u)
        return 0;
    r->bytes[3] = reverse;
    r->bytes[4] = accel;
    r->bytes[5] = (uint8_t)(rpm >> 8);
    r->bytes[6] = (uint8_t)rpm;
    be32(r->bytes + 7, position);
    return packet(r, a, 0xf2, 8, 6);
}
int pdxx_rel_position(PD42Request *r, uint8_t a, uint8_t reverse, uint8_t accel,
                      uint16_t rpm, uint32_t delta) {
    if (reverse > 1u || accel > 200u || !rpm || rpm > 6000u || !delta)
        return 0;
    r->bytes[3] = reverse;
    r->bytes[4] = accel;
    r->bytes[5] = (uint8_t)(rpm >> 8);
    r->bytes[6] = (uint8_t)rpm;
    be32(r->bytes + 7, delta);
    return packet(r, a, 0xf3, 8, 6);
}
int pdxx_home_config(PD42Request *r, uint8_t a, uint8_t side, uint8_t reverse, uint32_t rpm) {
    return pdxx_home_config_ma(r, a, side, reverse, rpm, 0);
}
int pdxx_home_config_ma(PD42Request *r, uint8_t a, uint8_t side, uint8_t reverse,
                        uint32_t rpm, uint16_t current_ma) {
    /* V1.0 §4.5.2 的表中 2=左有限位、3=右有限位。同页例文不一致，方向须实机确认。 */
    if ((side != 2u && side != 3u) || reverse > 1u || !rpm || rpm > 6000u || current_ma > 3000u)
        return 0;
    r->bytes[3] = side;
    r->bytes[4] = reverse;
    be32(r->bytes + 5, rpm);
    r->bytes[9] = (uint8_t)(current_ma >> 8);
    r->bytes[10] = (uint8_t)current_ma;
    return packet(r, a, 0x91, 8, 14);
}
int pdxx_home_trigger(PD42Request *r, uint8_t a, uint8_t mode) {
    if (mode > 2u)
        return 0;
    r->bytes[3] = mode;
    return packet(r, a, 0x92, 1, 7);
}
int pdxx_home_abort(PD42Request *r, uint8_t a) { return packet(r, a, 0x93, 0, 6); }
/* 0x94 参数包回复 23 B（8+8+7 三帧）。字段含义须按驱动器实际版本核验，
 * 在核对之前台架只把它当“原样十六进制参数”记录，不解释数值含义。 */
int pdxx_read_params(PD42Request *r, uint8_t a) { return packet(r, a, 0x94, 0, 23); }
int pdxx_set_timeout(PD42Request *r, uint8_t a, uint32_t ms) {
    if (!ms || ms > 600000u)
        return 0;
    be32(r->bytes + 3, ms);
    /* §4.5.6 回包 10 B：Byte1 结果 + Byte2~5 回显超时时间。旧代码按 7 B 收，
     * 永远等不到匹配帧，回执必报 TIMEOUT（实测 2027-01-01）。 */
    return packet(r, a, 0x95, 4, 10);
}
/* 0x99 限位功能开关：byte3 = 1 开启 / 0 关闭。台架不主动开启，仅按用户命令设置。 */
int pdxx_limit_config(PD42Request *r, uint8_t a, int enable) {
    r->bytes[3] = (uint8_t)(enable ? 1 : 0);
    return packet(r, a, 0x99, 1, 7);
}
/* 0x97 上电自动回零开关。台架默认不开启，避免上电即动。 */
int pdxx_auto_home(PD42Request *r, uint8_t a, int enable) {
    r->bytes[3] = (uint8_t)(enable ? 1 : 0);
    return packet(r, a, 0x97, 1, 7);
}
/* 0xF8：清零当前位置/误差/累计脉冲。手册 §4.4.9，回包 6 B。 */
int pdxx_clear_position(PD42Request *r, uint8_t a) { return packet(r, a, 0xf8, 0, 6); }
int pdxx_clear_stall(PD42Request *r, uint8_t a) { return packet(r, a, 0xf9, 0, 6); }
int pdxx_clear_status(PD42Request *r, uint8_t a) { return packet(r, a, 0xfb, 0, 6); }
/* §4.5.1 / §4.5.9：回包 10 B（结果 + int32 原点值）。 */
int pdxx_set_origin(PD42Request *r, uint8_t a, int right, uint32_t position) {
    be32(r->bytes + 3, position);
    return packet(r, a, (uint8_t)(right ? 0x98 : 0x90), 4, 10);
}
int pdxx_read_match(PD42Request *r, uint8_t a, uint8_t fn) {
    switch (fn) {
    case 0x20: return packet(r, a, fn, 0, 8); /* 版本 */
    case 0x32: return packet(r, a, fn, 0, PDXX_DRIVE_REPLY);
    case 0x29: return pd42_read_rpm(r, a); /* 8 B：2 字节转速 */
    case 0x23: case 0x2e: /* §4.3.4 / §4.3.15 电流 int16，mA */
        return packet(r, a, fn, 0, 8);
    /* 位置、位置误差、累计脉冲和母线电压（保留 float 的原始位）。 */
    case 0x2a: case 0x24: case 0x2b: case 0x28:
        return packet(r, a, fn, 0, 10);
    /* 1 字节状态类：运行状态/堵转/使能/到位/回零状态 */
    case 0x2c: case 0x2d: case 0x2f: case 0x30: case 0x96:
        return packet(r, a, fn, 0, 7);
    case 0x94: /* 参数包 23 B */
        return pdxx_read_params(r, a);
    default: return 0;
    }
}

int pdxx_read_match_reply(const PD42Request *r, const uint8_t *p, uint8_t n, int32_t *value) {
    uint8_t fn = r->bytes[2];
    int size_ok = fn == 0x32u ? (r->reply_len == PDXX_DRIVE_REPLY && (n == 37u || n == PDXX_DRIVE_REPLY)) :
                  (n == r->reply_len && (n == 7u || n == 8u || n == 10u || n == 23u));
    if (!size_ok ||
        p[0] != 0xc5 || p[1] != r->bytes[1] || p[2] != fn ||
        p[n-1u] != 0x5c || p[n-2u] != sum(p, n-2u))
        return 0;
    if (p[3] != 1u)
        return -1;
    if (fn == 0x20u || fn == 0x32u)
        *value = p[4];
    else if (n == 8u)
        *value = (int16_t)(((uint16_t)p[4] << 8) | p[5]);
    else if (n == 10u)
        *value = (int32_t)get32(p+4);
    else
        *value = p[4];
    return 1;
}
int pd42_reply_pid(const uint8_t r[18], uint32_t *p, uint32_t *i, uint32_t *d) {
    if ((r[2] != 0x26 && r[2] != 0x73) || r[0] != 0xc5 || r[3] != 1 || r[17] != 0x5c ||
        sum(r, 16) != r[16])
        return 0;
    *p = get32(r + 4);
    *i = get32(r + 8);
    *d = get32(r + 12);
    return 1;
}
int16_t pd42_reply_rpm(const uint8_t r[8]) {
    return (int16_t)((uint16_t)((uint16_t)r[4] << 8) | r[5]);
}
int pd42_probe_rpm_reply(const uint8_t *p, uint8_t n, uint8_t address, int16_t *rpm) {
    if (n != 8u || p[0] != 0xc5 || p[1] != address || p[2] != 0x29 ||
        p[7] != 0x5c || sum(p, 6u) != p[6])
        return 0;
    if (p[3] != 1u)
        return -1;
    *rpm = pd42_reply_rpm(p);
    return 1;
}
void pd42_transaction_init(PD42Transaction *t, PD42Bus bus, uint32_t now) {
    memset(t, 0, sizeof(*t));
    t->bus = bus;
    t->completed_us = now - 2000u;
}
static int begin(PD42Transaction *t, uint32_t tx, uint32_t rx, int extended,
                 const PD42Request *r, uint32_t now) {
    if (!t->bus.send || !t->bus.poll || !t->bus.abort ||
        (t->state != PD42_IDLE && t->state != PD42_OK) ||
        (uint32_t)(now - t->completed_us) < 2000u ||
        r->len < 5 || r->len > 18 || r->reply_len < 6 || r->reply_len > PD42_MAX_PACKET ||
        r->bytes[0] != 0xc5 || r->bytes[r->len - 1] != 0x5c ||
        sum(r->bytes, r->len - 2u) != r->bytes[r->len - 2u])
        return 0;
    t->request = *r;
    t->failure = 0;
    t->tx_id = tx;
    t->rx_id = rx;
    t->extended = (uint8_t)extended;
    t->pos = 0;
    t->rx_len = 0;
    t->mb_count = 0;
    t->queued_end = 0;
    t->frags = 0;
    t->frags_done = 0;
    t->started_us = now;
    t->fragment_us = now;
    t->state = PD42_TX;
    return 1;
}
int pd42_begin(PD42Transaction *t, uint32_t tx, uint32_t rx, const PD42Request *r, uint32_t now) {
    return tx >= 0x1000u && tx <= 0x100fu && rx <= 0x1fffffffu &&
           begin(t, tx, rx, 1, r, now);
}
int pdxx_begin_standard(PD42Transaction *t, uint32_t tx, uint32_t rx,
                        const PD42Request *r, uint32_t now) {
    return tx > 0u && tx <= 127u && rx <= 0x7ffu && begin(t, tx, rx, 0, r, now);
}
void pd42_cancel(PD42Transaction *t, uint32_t now) {
    while (t->mb_count) {
        --t->mb_count;
        t->bus.abort(t->bus.ctx, t->mb[t->mb_count]);
    }
    t->queued_end = t->pos;
    t->rx_len = 0;
    t->state = PD42_ERROR;
    t->completed_us = now;
    /* Error is latched: explicit transaction_init after bus/device recovery, no auto retry. */
}
/* 把还没入队的分片尽量一次排进 CAN 邮箱。控制器按序连续发送，帧内间隔只剩
 * 帧间间隔（3 bit），不受主循环周期影响。邮箱不够时下一拍再补，不抢发。 */
static void queue_fragments(PD42Transaction *t, uint32_t now) {
    while (t->queued_end < t->request.len) {
        uint8_t n = (uint8_t)(t->request.len - t->queued_end);
        int mb;
        if (t->mb_count >= PD42_MAX_FRAGS)
            return;
        if (n > 8u)
            n = 8;
        mb = t->bus.send(t->bus.ctx, t->tx_id, t->request.bytes + t->queued_end, n);
        if (mb < 0)
            return;
        if (t->frags < PD42_MAX_FRAGS)
            t->frag_sent_us[t->frags++] = now - t->started_us;
        t->mb[t->mb_count] = (int8_t)mb;
        t->mb_len[t->mb_count] = n;
        ++t->mb_count;
        t->queued_end = (uint8_t)(t->queued_end + n);
    }
}
void pd42_tick(PD42Transaction *t, uint32_t now) {
    int result;
    uint8_t i;
    if (t->state != PD42_TX && t->state != PD42_ACK)
        return;
    if ((uint32_t)(now - t->started_us) >= 30000u) {
        t->failure = t->state == PD42_ACK ? PD42_ACK_TIMEOUT : PD42_TX_TIMEOUT;
        pd42_cancel(t, now);
        return;
    }
    if (t->state == PD42_ACK)
        return;
    /* 从未排入邮箱的帧超时后不可在本次轮询中补发。 */
    if (t->bench_poll && t->queued_end < t->request.len && now - t->fragment_us >= 3000u) {
        t->failure = PD42_TX_TIMEOUT;
        pd42_cancel(t, now);
        return;
    }
    queue_fragments(t, now);
    if (!t->mb_count) {
        if (t->pos == t->request.len)
            t->state = PD42_ACK;
        else if (now - t->fragment_us >= 3000u) {
            t->failure = PD42_TX_TIMEOUT;
            pd42_cancel(t, now);
        }
        return;
    }
    if (!t->bench_poll && (uint32_t)(now - t->fragment_us) >= 3000u) {
        t->failure = PD42_TX_TIMEOUT;
        pd42_cancel(t, now);
        return;
    }
    result = t->bus.poll(t->bus.ctx, t->mb[0]);
    if (result < 0) {
        t->failure = PD42_TX_FAILED;
        pd42_cancel(t, now);
        return;
    }
    if (result == 0) {
        if (now - t->fragment_us >= 3000u) {
            t->failure = PD42_TX_TIMEOUT;
            pd42_cancel(t, now);
        }
        return; /* Pending is NEVER success. */
    }
    if (t->frags_done < PD42_MAX_FRAGS)
        t->frag_done_us[t->frags_done] = now - t->started_us;
    ++t->frags_done;
    t->pos = (uint8_t)(t->pos + t->mb_len[0]);
    for (i = 1; i < t->mb_count; ++i) {
        t->mb[i - 1] = t->mb[i];
        t->mb_len[i - 1] = t->mb_len[i];
    }
    --t->mb_count;
    t->fragment_us = now;
    if (t->pos == t->request.len)
        t->state = PD42_ACK;
}
void pd42_receive(PD42Transaction *t, uint32_t id, int extended, int remote, const uint8_t *p,
                  uint8_t n, uint32_t now) {
    unsigned i;
    uint8_t *r = t->reply;
    uint8_t fn = t->request.bytes[2];
    pd42_tick(t, now);
    /* 早到回包：还没进入 ACK 就收到形状匹配本请求的回包。判定行为不变（仍然丢弃），
     * 只留时间戳和当时的已发字节数，现场就能区分“回包早于最后一片”和“回包没来”。 */
    if (t->state == PD42_TX && id == t->rx_id && (extended != 0) == t->extended && !remote &&
        n >= 5u && p[0] == 0xc5 && p[1] == t->request.bytes[1] && p[2] == fn) {
        ++t->early_count;
        t->early_us = now - t->started_us;
        t->early_state = t->state;
        t->early_sent = t->queued_end;
    }
    if (t->state != PD42_ACK || (extended != 0) != t->extended || remote || id != t->rx_id || n > 8u)
        return;
    for (i = 0; i < n; i++) {
        if (!t->rx_len && p[i] != 0xc5)
            continue;
        r[t->rx_len++] = p[i];
        if ((t->rx_len == 2 && r[1] != t->request.bytes[1]) || (t->rx_len == 3 && r[2] != fn)) {
            t->rx_len = 0;
            continue;
        }
        if (t->rx_len == t->request.reply_len) {
            t->rx_len = 0;
            if (r[t->request.reply_len - 1u] != 0x5c ||
                sum(r, t->request.reply_len - 2u) != r[t->request.reply_len - 2u])
                continue;
            if (r[3] != 1u || ((fn == 0x62 || fn == 0xfa || fn == 0x92 || fn == 0x97 || fn == 0x99) && r[4] != t->request.bytes[3]) ||
                ((fn == 0x90 || fn == 0x95 || fn == 0x98) && memcmp(r + 4, t->request.bytes + 3, 4) != 0) ||
                (fn == 0x91 && memcmp(r + 4, t->request.bytes + 3, 8) != 0) ||
                (fn == 0x73 && memcmp(r + 4, t->request.bytes + 3, 12) != 0)) {
                t->failure = PD42_BAD_STATUS;
                t->state = PD42_ERROR;
                return;
            }
            t->state = PD42_OK;
            t->completed_us = now;
            return;
        }
    }
}
