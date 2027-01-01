#include "match_peripherals.h"
#include "board.h"
#include "lcd_display.h"
#include "safety.h"
#include <string.h>
#include <stdio.h>

#if !BOARD_USB_TEST
#if BOARD_ENC_ENABLE
static Encoder encoders[2];
static uint32_t last_encoder_us;
static uint16_t encoder_seq;
#endif
#if BOARD_IMU_ENABLE
static Imu660Ra imu;
#endif
#if BOARD_UART_LOG
void match_log_report(uint8_t state, uint16_t faults, uint32_t parse_errors) {
    static char line[160];
    snprintf(line, sizeof(line), "match state=%u fault=%u parse=%lu",
             (unsigned)state, (unsigned)faults, (unsigned long)parse_errors);
    board_log_write(line);
#if BOARD_IMU_ENABLE
    snprintf(line, sizeof(line), "imu who=%02X addr=%02X valid=%u seq=%u err=%lu",
             (unsigned)imu.whoami, (unsigned)imu.address,
             (unsigned)((match_capabilities(board_micros()) & CAP_IMU) != 0),
             (unsigned)imu.seq, (unsigned long)imu.errors);
    board_log_write(line);
#endif
}
#endif

/* 兼容已部署的 USB 首错记录和显式 ChassisImuDiag 探针。新增周期日志只走 PA9。 */
#if BOARD_IMU_TRACE || BOARD_CHASSIS_ENABLE
#include "usbd_cdc_vcp.h"
static void diagnostic_line(const char *line) {
    vcp_tx_str(line);
#if BOARD_UART_LOG
    board_log_write(line);
#endif
}
#endif
#if BOARD_IMU_TRACE
/* ---- IMU 诊断探针（BOARD_IMU_TRACE=1，仅诊断构建启用）----
 * 纯被动观测：包装 I2C 回调记录最后一次传输的方向/寄存器/回读值，
 * match_imu_frame 里统计 tick 调用数、到期数、成功采样数和失败数。
 * 配合 board.c 的 I2C 失败现场（wait/sr1/sr2/线电平），一次烧录即可回答：
 *   tick 有没有被调用、卡在状态机哪一步、失败是 I2C 错误还是回读不匹配。
 * 诊断文本每秒上报，经 vcp_tx_str 与二进制帧共用 CDC。 */
static Imu660RaBus imu_raw_bus;
typedef struct {
    char op;
    uint8_t reg, rb;
    int ok;
} TraceTransfer;
static TraceTransfer last_io;
static struct {
    uint32_t ticks, due, samples, fail, not_ready;
    uint32_t last_fail_us;
    unsigned phase;
    TraceTransfer failed_io;
    BoardImuFault fault;
} imu_trace;
/* 失败现场立即打印：不等每秒汇总，避免同一秒内多次失败只留最后一次；
 * canrx 是旁证——若失败前后 CAN 接收计数有跳变，说明 CAN 中断可能在拉长
 * I2C 时序；dt_us 用来判断失败是否周期性（例如与某个 5s 周期任务同期）。 */
static void trace_fail_line(uint32_t now, unsigned phase, uint32_t prev_us) {
    static char line[320];
    const BoardImuFault *f = &imu_trace.fault;
    const TraceTransfer *io = &imu_trace.failed_io;
    snprintf(line, sizeof(line),
             "imufail t=%lu n=%lu dt_us=%lu phase=%u op=%c reg=%02X ok=%u rb=%02X "
             "wait=%04X sr1=%04X sr2=%04X scl=%u sda=%u busaddr=%02X rxleft=%u "
             "canrx=%lu retry=%lu arlo=%lu/%lu berr=%lu\r\n",
             (unsigned long)now, (unsigned long)imu_trace.fail,
             (unsigned long)(prev_us ? now - prev_us : 0u), phase,
             io->op ? io->op : '-', (unsigned)io->reg, (unsigned)io->ok, (unsigned)io->rb,
             (unsigned)f->wait_flag, (unsigned)f->sr1, (unsigned)f->sr2,
             f->lines & 1u, (f->lines >> 1) & 1u,
             (unsigned)f->address_byte, (unsigned)f->rx_left,
             (unsigned long)board_can_rx_count(), (unsigned long)board_imu_read_retries(),
             (unsigned long)board_imu_arlo_recovered(), (unsigned long)board_imu_arlo_retries(),
             (unsigned long)board_imu_berr_cleared());
    diagnostic_line(line);
}
static int trace_read(void *ctx, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n) {
    int ok = imu_raw_bus.read(ctx, address, reg, p, n);
    last_io.op = 'R';
    last_io.reg = reg;
    last_io.ok = ok;
    last_io.rb = ok ? p[0] : 0;
    /* ICM-42605: INT_STATUS 0x2D bit3；MPU6050/6500: 0x3A bit0 */
    if (ok && ((reg == 0x2d && !(p[0] & 0x08u)) || (reg == 0x3a && !(p[0] & 0x01u))))
        ++imu_trace.not_ready;
    return ok;
}
static int trace_write(void *ctx, uint8_t address, uint8_t reg, uint8_t value) {
    int ok = imu_raw_bus.write(ctx, address, reg, value);
    last_io.op = 'W';
    last_io.reg = reg;
    last_io.ok = ok;
    last_io.rb = value;
    return ok;
}
void match_imu_trace_report(uint32_t now) {
    static char line[320];
    const BoardImuFault *f = &imu_trace.fault;
    const TraceTransfer *io = &imu_trace.failed_io;
    unsigned pins = board_imu_line_levels();
    snprintf(line, sizeof(line),
             "imutrace boot=%lu tick=%lu due=%lu samples=%lu notready=%lu "
             "st=%u val=%u seq=%u addr=%02X who=%02X scl=%u sda=%u fail=%lu berr=%lu retry=%lu clear=%lu/%lu arlo=%lu/%lu\r\n",
             (unsigned long)board_boot_id(), (unsigned long)imu_trace.ticks,
             (unsigned long)imu_trace.due, (unsigned long)imu_trace.samples,
             (unsigned long)imu_trace.not_ready, (unsigned)imu.state,
             (unsigned)imu.valid, (unsigned)imu.seq, (unsigned)imu.address,
             (unsigned)imu.whoami,
             pins & 1u, (pins >> 1) & 1u, (unsigned long)imu_trace.fail,
             (unsigned long)board_imu_berr_cleared(), (unsigned long)board_imu_read_retries(),
             (unsigned long)board_imu_clear_ok(), (unsigned long)board_imu_clear_attempts(),
             (unsigned long)board_imu_arlo_recovered(), (unsigned long)board_imu_arlo_retries());
    diagnostic_line(line);
    if (imu_trace.fail) {
        snprintf(line, sizeof(line),
                 "imutrace-fail age_us=%lu phase=%u op=%c reg=%02X ok=%u rb=%02X "
                 "wait=%04X sr1=%04X sr2=%04X scl=%u sda=%u busaddr=%02X rxleft=%u\r\n",
                 (unsigned long)(now - imu_trace.last_fail_us), imu_trace.phase,
                 io->op ? io->op : '-', (unsigned)io->reg, (unsigned)io->ok, (unsigned)io->rb,
                 (unsigned)f->wait_flag, (unsigned)f->sr1, (unsigned)f->sr2,
                 f->lines & 1u, (f->lines >> 1) & 1u,
                 (unsigned)f->address_byte, (unsigned)f->rx_left);
        diagnostic_line(line);
    }
}
#endif
#if BOARD_CHASSIS_ENABLE
/* ---- 四轮首错诊断（底盘构建）----
 * 首错锁存时把那一笔 PD42 事务的分片、回包时序打成一行文本，走 vcp_tx_str
 * 与二进制帧共用 CDC。上行 WHEEL_FAULT 帧格式和长度都不变。
 * 一次烧录即可回答：失败那笔 F1 的第二片离第一片多久、错误回包是早到还是没来。 */
#include "wheel_group.h"
void match_wheel_diag_report(const WheelFailure *f, uint32_t boot, uint32_t esr) {
    static const char digits[] = "0123456789ABCDEF";
    static char line[320];
    char hex[2 * 8u + 1u];
    unsigned i, k = 0;
    for (i = 0; i < f->rx_len && i < 8u; ++i) {
        hex[k++] = digits[f->rx[i] >> 4];
        hex[k++] = digits[f->rx[i] & 15u];
    }
    hex[k] = 0;
    snprintf(line, sizeof(line),
             "wfault boot=%lu stage=%u cause=%u addr=%u fn=%02X pass=%u esr=%08lX "
             "frags=%u s0=%lu d0=%lu s1=%lu d1=%lu s2=%lu d2=%lu "
             "early_n=%u early_us=%lu early_state=%u early_sent=%u rx_len=%u rx=%s\r\n",
             (unsigned long)boot, (unsigned)f->stage, (unsigned)f->reason,
             (unsigned)f->addr, (unsigned)f->fn, (unsigned)f->pass, (unsigned long)esr,
             (unsigned)f->frags, (unsigned long)f->frag_sent_us[0],
             (unsigned long)f->frag_done_us[0], (unsigned long)f->frag_sent_us[1],
             (unsigned long)f->frag_done_us[1], (unsigned long)f->frag_sent_us[2],
             (unsigned long)f->frag_done_us[2], (unsigned)f->early_count,
             (unsigned long)f->early_us, (unsigned)f->early_state, (unsigned)f->early_sent,
             (unsigned)f->rx_len, hex);
    diagnostic_line(line);
}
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
#if BOARD_IMU_TRACE
    {
        Imu660RaBus observed;
        imu_raw_bus = board_imu_bus();
        observed.ctx = imu_raw_bus.ctx;
        observed.read = trace_read;
        observed.write = trace_write;
        imu660ra_init(&imu, observed, board_micros());
    }
#else
    imu660ra_init(&imu, board_imu_bus(), board_micros());
#endif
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
    int got;
#if BOARD_IMU_TRACE
    unsigned phase = imu.state;
    uint32_t errors = imu.errors;
    last_io.op = 0; /* A pre-transfer failure has no bus snapshot. */
    ++imu_trace.ticks;
    if ((int32_t)(now - imu.deadline_us) >= 0)
        ++imu_trace.due;
#endif
    got = imu660ra_tick(&imu, now);
#if BOARD_IMU_TRACE
    if (imu.errors != errors) {
        uint32_t prev = imu_trace.last_fail_us;
        ++imu_trace.fail;
        imu_trace.last_fail_us = now;
        imu_trace.phase = phase;
        imu_trace.failed_io = last_io;
        memset(&imu_trace.fault, 0, sizeof(imu_trace.fault));
        if (!last_io.op)
            memset(&imu_trace.failed_io, 0, sizeof(imu_trace.failed_io));
        else if (!last_io.ok)
            imu_trace.fault = *board_imu_last_fault();
        trace_fail_line(now, phase, prev);
    }
    if (got)
        ++imu_trace.samples;
#endif
    if (!got)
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
