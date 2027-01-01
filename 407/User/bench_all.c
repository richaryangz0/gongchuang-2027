/* 装车综合台架。只有显式查询才发 CAN，电机只允许 0x29。
 * 舵机上电无脉冲，须单独给出完整角度命令。与比赛主循环互斥。 */
#include "board.h"
#if BOARD_USB_TEST == 9
#include "bench_all.h"
#include "can_probe.h"
#include "lcd_display.h"
#include "servo.h"
#include <stdio.h>
#include <string.h>

extern void vcp_tx_str(const char *s);

static struct {
    Imu660Ra imu;
    Encoder enc[2];
    LcdDisplay lcd;
    unsigned pwm[3];
    PD42Bus bus;
    CanProbe probe;
    int can_ready, legacy_query;
    uint32_t ok, fault, samples, max_gap, last_io, last_status;
    char line[24];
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
    if (bench.can_ready)
        can_poll_probe(&bench.probe, &bench.bus, board_micros());
    if (pending && !bench.probe.active)
        query_result();
}

static void query_rpm(unsigned a, int legacy) {
    uint32_t now = board_micros();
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

static void command(const char *line, unsigned len) {
    unsigned i;
    if (!strcmp(line, "?")) {
        vcp_tx_str("BENCHALL READY 2 CAN6_RO IMU ENC LCD SERVO\r\n"
                   "bench: q <1-6> / CAN6? / R E 01 .. R S 06 / lcd 0|1 / s<ch>:<deg> / x[ch]\r\n");
    } else if (!strcmp(line, "CAN6?")) {
        vcp_tx_str(bench.can_ready ? "CAN6 READY 1 500\r\n" : "CAN6 INIT_ERROR\r\n");
    } else if ((len == 3u || len == 2u) && line[0] == 'q' &&
               (len == 2u || line[1] == ' ') && line[len-1] >= '1' && line[len-1] <= '6') {
        query_rpm((unsigned)(line[len-1] - '0'), 1);
    } else if (len == 6u && line[0] == 'R' && line[1] == ' ' && line[3] == ' ' &&
               line[4] == '0' && line[5] >= '1' && line[5] <= '6' &&
               line[2] == (line[5] <= '4' ? 'E' : 'S')) {
        query_rpm((unsigned)(line[5] - '0'), 0);
    } else if (!strcmp(line, "lcd 0") || !strcmp(line, "lcd 1")) {
        uint8_t frame[LCD_DISPLAY_LEN] = "156+123+516+231";
        if (line[4] == '1') {
            frame[16] = 8;
            frame[18] = 5;
        }
        lcd_display_submit(&bench.lcd, frame);
        vcp_tx_str("LCD queued\r\n");
    } else if (!strcmp(line, "x") || !strcmp(line, "z")) {
        for (i = 0; i < 3u; ++i)
            set_servo(i, servo_pwm_off());
        vcp_tx_str("SERVO off all; CAN read only\r\n");
    } else if (len == 2u && line[0] == 'x' && line[1] >= '0' && line[1] <= '2') {
        set_servo((unsigned)(line[1] - '0'), servo_pwm_off());
        vcp_tx_str("SERVO off channel\r\n");
    } else if (line[0] == 's') {
        servo_command(line + 1);
    } else {
        vcp_tx_str("REJECT CAN read only; ? for commands\r\n");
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
                 " valid=%u gap_us=%lu us=%lu\r\n",
                 (unsigned long)board_boot_id(), (unsigned)m->whoami, (unsigned)m->address,
                 (unsigned long)bench.samples, (unsigned long)m->errors, (unsigned)bench.can_ready,
                 (unsigned long)bench.ok, (unsigned long)bench.fault,
                 (unsigned long)(bench.can_ready ? board_can_esr() : 0u), (unsigned)m->valid,
                 (unsigned long)bench.max_gap, (unsigned long)now);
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
    imu660ra_init(&bench.imu, board_imu_bus(), board_micros());
}

void bench_all_tick(void) {
    uint32_t prev = bench.imu.sampled_us;
    int i, usb;
    poll_can();
    if (imu660ra_tick(&bench.imu, board_micros())) {
        uint32_t gap = bench.imu.sampled_us - prev;
        if (bench.samples && gap > bench.max_gap)
            bench.max_gap = gap;
        ++bench.samples;
    }
    /* I2C 同步读可能超过 3 ms。立即复查 CAN 并用新的时钟处理命令。 */
    poll_can();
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
