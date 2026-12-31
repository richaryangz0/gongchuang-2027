/* 单外设旧测试入口。正常比赛输入链路由 main.c 提供。 */
#include "board.h"
#include "stm32f4xx.h"
#include <string.h>

#if BOARD_USB_TEST
/* ---------------------------------------------------------------------------
 * USB 测试固件 + 枚举诊断。只有 CAN 专项模式初始化 CAN。
 *   BOARD_USB_TEST == 1：回环测试，收什么发回什么（VCP_DataRx 内回环）。
 *   BOARD_USB_TEST == 2：舵机指令测试，模拟 Pi 经 CDC 下发指令。
 * 诊断输出走 USART1(PA9/PA10) 921600-8-N-1，每秒一行（阻塞发送）：
 *   sysclk=168000000 → HSE/PLL 正常，USB 48MHz 成立；
 *   sysclk=16000000  → HSE 没起振，PLL 没跑（枚举必败）。
 *   isr   → OTG_FS 中断次数。插线后一直为 0 = 中断路径断；增长 = 中断正常。
 *   state → 1=DEFAULT(主机没完成SET_ADDRESS) 2=ADDRESSED 3=CONFIGURED(枚举成功)。
 * ------------------------------------------------------------------------- */
#include "usb_core.h"

extern USB_OTG_CORE_HANDLE USB_OTG_dev;
extern volatile uint32_t usb_isr_count;

static void diag_putc(char c) {
    while (!(USART1->SR & USART_SR_TXE)) {
    }
    USART1->DR = (uint8_t)c;
}
static void diag_str(const char *s) {
    while (*s)
        diag_putc(*s++);
}
static void diag_u32(uint32_t v) {
    char b[11];
    int i = 10;
    b[10] = 0;
    if (!v)
        diag_putc('0');
    while (v && i) {
        b[--i] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    diag_str(&b[i]);
}
static void diag_line(void) {
    RCC_ClocksTypeDef c;
    RCC_GetClocksFreq(&c);
    diag_str("sysclk=");
    diag_u32(c.SYSCLK_Frequency);
    diag_str(" isr=");
    diag_u32(usb_isr_count);
    diag_str(" state=");
    diag_u32(USB_OTG_dev.dev.device_status);
    diag_str("\r\n");
}

/* 把 u32/i32 转成十进制字符串写入缓冲区（返回写后的指针）。
 * 供编码器/IMU 诊断段拼 CDC 文本行用；不依赖 printf/浮点，裸机安全。
 * 只在用到的构建里定义，避免其他诊断档出现“声明未引用”警告。 */
#if BOARD_USB_TEST == 4 || BOARD_USB_TEST == 5
static char *put_u32(char *p, uint32_t v) {
    char t[10];
    int n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n)
        *p++ = t[--n];
    return p;
}
static char *put_i32(char *p, int32_t v) {
    uint32_t u;
    if (v < 0) {
        *p++ = '-';
        u = (uint32_t)(-(int64_t)v);
    } else {
        u = (uint32_t)v;
    }
    return put_u32(p, u);
}
#endif

#if BOARD_USB_TEST == 1
int main(void) {
    RCC_ClocksTypeDef c;
    uint32_t last = 0;
    board_init();
    board_usb_init();
    RCC_GetClocksFreq(&c);
    diag_str("\r\nusb-diag sysclk=");
    diag_u32(c.SYSCLK_Frequency);
    diag_str("\r\n");
    for (;;) {
        board_watchdog_feed();
        if ((uint32_t)(board_micros() - last) >= 1000000u) {
            last = board_micros();
            diag_line();
        }
    }
}

#elif BOARD_USB_TEST == 2
/* ---------------------------------------------------------------------------
 * 舵机指令测试（模拟 Pi）：
 *   CDC 文本行指令（\n 或 \r 结尾）：
 *     s<角度>  → 舵机 0 路转到该角度（0..270，超出截断），如 s90
 *     x        → 停止输出脉冲（舵机脱力）
 *   每条应答 ok/err 一行，回环验证走 USART1 诊断行。
 * 安全口径：这是台架测试固件——脉冲比较值上电为 0（无脉冲，舵机脱力），
 * 收到指令才有输出；舵机为外部直供，上电即就绪。正式固件的舵机路径必须走
 * safety/ARM 门控，不经此测试通路。
 * ------------------------------------------------------------------------- */
#include "servo.h"
#include <stdio.h>

extern int vcp_rx_byte(uint8_t *b);
extern void vcp_tx_str(const char *s);

/* 行解析：s<角度>=0 路（兼容旧脚本）；s<路>:<角度> 指定 0..2 路；
 * x 三路全脱力、x<路> 单路脱力；其余 err。 */
static void servo_cmd_line(char *line, unsigned len) {
    char msg[32];
    long angle = 0;
    unsigned i, pwm, ch = 0;
    int neg = 0;
    if (len < 1u)
        return;
    if (line[0] == 'x') {
        if (len == 1u) {
            for (i = 0; i < 3u; i++)
                board_servo_set_counts((int)i, servo_pwm_off());
            vcp_tx_str("ok off all\r\n");
            return;
        }
        if (len == 2u && line[1] >= '0' && line[1] <= '2') {
            board_servo_set_counts((int)(line[1] - '0'), servo_pwm_off());
            snprintf(msg, sizeof(msg), "ok off ch=%c\r\n", line[1]);
            vcp_tx_str(msg);
            return;
        }
        vcp_tx_str("err cmd\r\n");
        return;
    }
    if (line[0] != 's' || len < 2u) {
        vcp_tx_str("err cmd\r\n");
        return;
    }
    i = 1;
    /* 三路选择：仅当形如 s<0..2>: 时才解析，避免与旧 s<角度> 冲突 */
    if (i + 1u < len && line[i] >= '0' && line[i] <= '2' && line[i + 1u] == ':') {
        ch = (unsigned)(line[i] - '0');
        i += 2u;
    }
    if (i < len && line[i] == '-') {
        neg = 1;
        i++;
    }
    if (i >= len) {
        vcp_tx_str("err cmd\r\n");
        return;
    }
    for (; i < len; i++) {
        if (line[i] < '0' || line[i] > '9') {
            vcp_tx_str("err num\r\n");
            return;
        }
        angle = angle * 10 + (line[i] - '0');
        if (angle > 10000) /* 防溢出，反正会被截断 */
            angle = 10000;
    }
    if (neg)
        angle = -angle;
    pwm = servo_pwm_from_angle((int)angle);
    board_servo_set_counts((int)ch, pwm);
    snprintf(msg, sizeof(msg), "ok ch=%u pwm=%u\r\n", ch, pwm);
    vcp_tx_str(msg);
}

int main(void) {
    char line[16];
    unsigned len = 0;
    uint8_t byte;
    uint32_t last = 0;
    board_init();
    board_servo_init(); /* 比较值 0：无脉冲，舵机脱力 */
    board_usb_init();
    diag_str("\r\nservo-test: s<deg>=ch0 / s<ch>:<deg> ch0..2 / x[ch]\r\n");
    for (;;) {
        board_watchdog_feed();
        while (vcp_rx_byte(&byte)) {
            if (byte == '\n' || byte == '\r') {
                if (len) {
                    servo_cmd_line(line, len);
                    len = 0;
                }
            } else if (len < sizeof(line) - 1u) {
                line[len++] = (char)byte;
            } else {
                len = 0; /* 超长行丢弃 */
            }
        }
        if ((uint32_t)(board_micros() - last) >= 1000000u) {
            last = board_micros();
            diag_line();
        }
    }
}
#elif BOARD_USB_TEST == 3
/* ---------------------------------------------------------------------------
 * 蓝牙测试（HC-05 V3，USART2 PA2/PA3 + PC0=EN，模拟调试台）：
 *   对端：手机/电脑蓝牙串口 ↔ 模块 ↔ 407；PC 经 USB CDC 控制台操作。
 *   CDC 文本行指令（\n 或 \r 结尾）：
 *     at <指令>       → 给模块发 AT 指令（自动补 \r\n），如 at AT+NAME?
 *     en1 / en0       → PC0 拉高/拉低（EN：高=AT 命令模式，低=常规透传模式）
 *     baud96 / baud38 / baud115 → USART2 波特率切 9600/38400/115200
 *                       （V3 出厂 9600；经典模块 AT 模式锁 38400，两种都试）
 *     其余任意文本    → 原样发进蓝牙（透传给对端）
 *   蓝牙收到的每个字节：原样回发对端（回环验证）+ 转发到 CDC 控制台；
 *   接收故障（溢出/帧错误）在控制台报 bt fault。
 * 安全口径：蓝牙是附加通道，本测试不触碰舵机/电机路径；EN 默认低=常规模式。
 * ------------------------------------------------------------------------- */
extern int vcp_rx_byte(uint8_t *b);
extern void vcp_tx_str(const char *s);

int main(void) {
    char line[32];
    unsigned len = 0;
    uint8_t byte;
    char echo[33];
    unsigned echo_len = 0;
    uint32_t last = 0;
    board_init();
    board_bluetooth_init();
    board_usb_init();
    diag_str("\r\nbt-test: at <cmd> / en0,en1 / baud96,baud38,baud115 / other text -> BT\r\n");
    for (;;) {
        board_watchdog_feed();
        /* CDC 控制台：逐字节攒行，整行处理。 */
        while (vcp_rx_byte(&byte)) {
            if (byte == '\n' || byte == '\r') {
                if (len) {
                    line[len] = 0;
                    if (len >= 3u && (line[0] | 0x20) == 'a' && (line[1] | 0x20) == 't' &&
                        line[2] == ' ') {
                        board_bt_tx_str(&line[3]);
                        board_bt_tx_str("\r\n"); /* AT 指令以回车换行结尾 */
                    } else if (len == 3 && line[0] == 'e' && line[1] == 'n' &&
                               (line[2] == '0' || line[2] == '1')) {
                        board_bt_set_en(line[2] == '1');
                        vcp_tx_str(line[2] == '1' ? "ok en=1 (AT mode)\r\n"
                                                  : "ok en=0 (normal mode)\r\n");
                    } else if (len == 6 && line[0] == 'b' && line[1] == 'a' && line[2] == 'u' &&
                               line[3] == 'd' && line[4] == '9' && line[5] == '6') {
                        board_bt_set_baud(9600u);
                        vcp_tx_str("ok uart=9600\r\n");
                    } else if (len == 6 && line[0] == 'b' && line[1] == 'a' && line[2] == 'u' &&
                               line[3] == 'd' && line[4] == '3' && line[5] == '8') {
                        board_bt_set_baud(38400u);
                        vcp_tx_str("ok uart=38400\r\n");
                    } else if (len == 7 && line[0] == 'b' && line[1] == 'a' && line[2] == 'u' &&
                               line[3] == 'd' && line[4] == '1' && line[5] == '1' &&
                               line[6] == '5') {
                        board_bt_set_baud(115200u);
                        vcp_tx_str("ok uart=115200\r\n");
                    } else {
                        board_bt_tx_str(line); /* 透传：原样发给对端 */
                    }
                    len = 0;
                }
            } else if (len < sizeof(line) - 1u) {
                line[len++] = (char)byte;
            } else {
                len = 0; /* 超长行丢弃 */
            }
        }
        /* 蓝牙回环：收到的字节回发对端并转发 CDC 控制台。 */
        while (board_bt_rx_byte(&byte)) {
            board_bt_tx_bytes((const char *)&byte, 1u);
            if (echo_len < sizeof(echo) - 1u)
                echo[echo_len++] = (char)byte;
        }
        if (echo_len) {
            echo[echo_len] = 0;
            vcp_tx_str(echo);
            echo_len = 0;
        }
        if (board_bt_take_rx_fault())
            vcp_tx_str("bt fault\r\n");
        if ((uint32_t)(board_micros() - last) >= 1000000u) {
            last = board_micros();
            diag_line();
        }
    }
}
#elif BOARD_USB_TEST == 4
/* ---------------------------------------------------------------------------
 * 编码器测试（ENC1=TIM3 PB4/PB5，Z=PD0；ENC2=TIM5 PA0/PA1，Z=PC1）：
 * 纯输入测试，不跑安全核心/上电时序/CAN/舵机/IMU。
 *   CDC 每 200ms 上报两行（一路编码器一行）：
 *     e1 raw=<原始计数> d=<本拍增量> tot=<累计计数> z=<Z相计数> um=<换算里程微米>
 *   CDC 指令：r → 累计清零（以当前计数为基准重新起算）。
 * 手转编码器轴验证要点：
 *   1) raw 随转动增减，来回转动后 tot 能回到原值（正交计数无丢步）；
 *   2) 转一整圈 tot 变化 ≈ ±4096（1024 线 × 四倍频口径）；
 *   3) Z 相每整转 +1（EXTI 下降沿触发，极性未标定，反转时应仍约等于圈数）；
 *   4) 正方向符号由接线决定，此处不做人为翻转，标定后再写死。
 * 报告间隔 200ms：手转最慢也在每拍数千 counts 量级，TIM3 16 位（65536）
 * 不会在两拍之间回绕超过一圈，Core 层解回绕逻辑成立。
 * ------------------------------------------------------------------------- */
#include "encoder.h"

extern int vcp_rx_byte(uint8_t *b);
extern void vcp_tx_str(const char *s);

/* 读一路编码器、推进 Core 层累计，并拼一行报告。raw 只读一次，
 * 保证打印的 raw 与参与增量计算的 raw 是同一个值。 */
static char *enc_report(char *p, const char *tag, Encoder *e, int index) {
    uint32_t raw = board_encoder_raw(index);
    int32_t d = encoder_update(e, raw);
    const char *s;
    for (s = tag; *s; s++)
        *p++ = *s;
    *p++ = ' ';
    memcpy(p, "raw=", 4u);
    p += 4;
    p = put_u32(p, raw);
    memcpy(p, " d=", 3u);
    p += 3;
    p = put_i32(p, d);
    memcpy(p, " tot=", 5u);
    p += 5;
    p = put_i32(p, e->total);
    memcpy(p, " z=", 3u);
    p += 3;
    p = put_u32(p, board_encoder_z(index));
    memcpy(p, " um=", 4u);
    p += 4;
    /* 里程理论上可超 int32（约 2.1km），台架手转场景远达不到，直接截断打印 */
    p = put_i32(p, (int32_t)encoder_distance_um(e));
    return p;
}

int main(void) {
    Encoder e1, e2;
    uint8_t byte;
    char line[96];
    char *p;
    uint32_t last = 0;
    board_init();
    board_encoder_init();
    board_usb_init();
    diag_line(); /* 上电打一次 USART1 时钟诊断：sysclk=168000000 才说明时基正确 */
    encoder_init(&e1, board_encoder_raw(0), board_encoder_mask(0));
    encoder_init(&e2, board_encoder_raw(1), board_encoder_mask(1));
    vcp_tx_str("\r\nenc-test: r = reset\r\n");
    for (;;) {
        board_watchdog_feed();
        while (vcp_rx_byte(&byte)) {
            if ((byte | 0x20) == 'r') {
                encoder_init(&e1, board_encoder_raw(0), board_encoder_mask(0));
                encoder_init(&e2, board_encoder_raw(1), board_encoder_mask(1));
                vcp_tx_str("ok rst\r\n");
            }
        }
        if ((uint32_t)(board_micros() - last) >= 200000u) {
            last = board_micros();
            p = line;
            p = enc_report(p, "e1", &e1, 0);
            *p++ = '\r';
            *p++ = '\n';
            *p = 0;
            vcp_tx_str(line);
            p = line;
            p = enc_report(p, "e2", &e2, 1);
            *p++ = '\r';
            *p++ = '\n';
            *p = 0;
            vcp_tx_str(line);
        }
    }
}
#elif BOARD_USB_TEST == 5
/* ---------------------------------------------------------------------------
 * IMU 测试（逐飞 IMU660RA / ICM-42605，硬件 I2C1：PB6=SCL / PB7=SDA，
 * I2C 地址由驱动探测：0x18/0x19/0x68/0x69）：
 * 纯输入测试，不跑安全核心/CAN/舵机/编码器。直接初始化 I2C1，不依赖
 * BOARD_IMU_ENABLE（那是正式固件里"是否采样并上传 IMU 帧"的开关）。
 *   CDC 每 200ms 上报一行（imu.valid 有效才发）：
 *     imu g=<gx>,<gy>,<gz> a=<ax>,<ay>,<az> t=<temp> seq=<seq>
 *   g = 角速度（°/s ×100 定点，1234 = 12.34°/s）；量程 ±500°/s
 *   a = 加速度（mg，1g=1000；静止平放 z 轴 ≈ ±1000 即重力 ±1g）
 *   t = 温度（°C ×10，251 = 25.1°C）
 *   seq = 采样序号（内部 5ms 采一次，200ms 上报一次所以会跳号，正常）
 * 手拿模块验证：
 *   1) 静止：g 三轴接近 0（零点漂移 <1°/s 正常）；
 *   2) 绕某轴转：对应 g 轴明显变化；
 *   3) 静止平放：a 的 z 轴 ≈ ±1000，x/y 接近 0；
 *   4) 温度接近室温。
 * 换算（文档）：°/s = raw×2/131，g = raw/8192，°C = raw/132.48 + 25。
 * 每秒输出状态，失败时另记失败步骤、寄存器与总线现场。
 * ------------------------------------------------------------------------- */
#include "imu660ra.h"
#include <stdio.h>

extern void vcp_tx_str(const char *s);

/* Observe existing transactions; never issue an extra read of INT_STATUS. */
static Imu660RaBus imu_hardware;
static struct {
    char op;
    uint8_t reg, value;
    int ok;
} imu_io;
static int observe_read(void *ctx, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n) {
    imu_io.op = 'R';
    imu_io.reg = reg;
    imu_io.ok = imu_hardware.read(ctx, address, reg, p, n);
    imu_io.value = imu_io.ok ? p[0] : 0;
    return imu_io.ok;
}
static int observe_write(void *ctx, uint8_t address, uint8_t reg, uint8_t value) {
    imu_io.op = 'W';
    imu_io.reg = reg;
    imu_io.value = value;
    imu_io.ok = imu_hardware.write(ctx, address, reg, value);
    return imu_io.ok;
}
static void imu_diag_status(const Imu660Ra *m) {
    char line[160];
    unsigned pins = board_imu_line_levels();
    snprintf(line, sizeof(line),
             "imu-state boot=%lu state=%u valid=%u seq=%u errors=%lu addr=%02X who=%02X scl=%u sda=%u\r\n",
             (unsigned long)board_boot_id(), (unsigned)m->state, (unsigned)m->valid,
             (unsigned)m->seq, (unsigned long)m->errors, (unsigned)m->address,
             (unsigned)m->whoami, pins & 1u, (pins >> 1) & 1u);
    vcp_tx_str(line);
}
static void imu_diag_failure(unsigned phase) {
    char line[144];
    if (imu_io.ok) {
        snprintf(line, sizeof(line),
                 "imu-fail state=%u reg=%02X readback=%02X\r\n",
                 phase, (unsigned)imu_io.reg, (unsigned)imu_io.value);
    } else {
        const BoardImuFault *f = board_imu_last_fault();
        snprintf(line, sizeof(line),
                 "imu-fail state=%u op=%c reg=%02X wait=%04X sr1=%04X sr2=%04X scl=%u sda=%u\r\n",
                 phase, imu_io.op, (unsigned)imu_io.reg, (unsigned)f->wait_flag,
                 (unsigned)f->sr1, (unsigned)f->sr2, f->lines & 1u, (f->lines >> 1) & 1u);
    }
    vcp_tx_str(line);
}

/* 角速度 °/s ×100 = raw×200/131（°/s = raw/65.5，×100 保留两位）。 */
static int32_t gyro_cds(int16_t raw) { return (int32_t)raw * 200 / 131; }
/* 加速度 mg = raw×125/1024（g = raw/8192，×1000 得 mg）。 */
static int32_t accel_mg(int16_t raw) { return (int32_t)raw * 125 / 1024; }
/* 温度 °C ×10 = raw×1000/13248 + 250（°C = raw/132.48 + 25，ICM-42605 换算）。 */
static int32_t temp_x10(int16_t raw) { return (int32_t)raw * 1000 / 13248 + 250; }

static char *imu_report(char *p, const Imu660Ra *m) {
    int i;
    memcpy(p, "imu g=", 6u);
    p += 6;
    for (i = 0; i < 3; i++) {
        if (i)
            *p++ = ',';
        p = put_i32(p, gyro_cds(m->gyro[i]));
    }
    memcpy(p, " a=", 3u);
    p += 3;
    for (i = 0; i < 3; i++) {
        if (i)
            *p++ = ',';
        p = put_i32(p, accel_mg(m->accel[i]));
    }
    memcpy(p, " t=", 3u);
    p += 3;
    p = put_i32(p, temp_x10(m->temperature));
    memcpy(p, " seq=", 5u);
    p += 5;
    p = put_u32(p, m->seq);
    return p;
}

int main(void) {
    Imu660Ra imu;
    Imu660RaBus observed;
    char line[80];
    char *p;
    uint32_t last_rpt = 0, last_status = 0;
    board_init();
    board_usb_init();
    imu_hardware = board_imu_bus();
    observed.ctx = imu_hardware.ctx;
    observed.read = observe_read;
    observed.write = observe_write;
    imu660ra_init(&imu, observed, board_micros());
    diag_line();
    vcp_tx_str("\r\nimu-test: report per 200ms\r\n");
    for (;;) {
        unsigned phase = imu.state;
        uint32_t errors = imu.errors;
        board_watchdog_feed();
        imu660ra_tick(&imu, board_micros());
        if (imu.errors != errors)
            imu_diag_failure(phase);
        if (imu.valid && (uint32_t)(board_micros() - last_rpt) >= 200000u) {
            last_rpt = board_micros();
            p = imu_report(line, &imu);
            *p++ = '\r';
            *p++ = '\n';
            *p = 0;
            vcp_tx_str(line);
        }
        if ((uint32_t)(board_micros() - last_status) >= 1000000u) {
            last_status = board_micros();
            imu_diag_status(&imu);
        }
    }
}
#elif BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8
#include "usbd_cdc_vcp.h"
#if BOARD_USB_TEST == 8
#include "can6_speed.h"
#endif

/* CDC 每条 R E 01 或 R S 01 只查询一个节点。收到命令前 CAN 不发送。 */
typedef struct {
    uint32_t started;
    uint32_t last_finished;
    int mailbox;
    uint8_t address;
    char format;
    int active;
    PD42Request request;
    uint32_t reply_id;
    uint8_t reply[10], reply_length;
    int reply_extended;
    int quiet;
    const char *status;
} CanProbe;

typedef struct {
    uint32_t started, duration, next, period;
    uint32_t sent, replies[6], sum_us, max_us;
    unsigned rate;
    char workload;
    int active, pending;
} CanLoad;

static unsigned hex_value(char c) {
    if (c >= '0' && c <= '9')
        return (unsigned)(c - '0');
    if (c >= 'A' && c <= 'F')
        return (unsigned)(c - 'A' + 10);
    return 16u;
}

static char *hex_write(char *p, uint32_t value, unsigned digits) {
    static const char hex[] = "0123456789ABCDEF";
    while (digits)
        *p++ = hex[(value >> (4u * --digits)) & 15u];
    return p;
}

static char *append(char *p, const char *text) {
    while (*text)
        *p++ = *text++;
    return p;
}

static void can_error_snapshot(void) {
    const uint32_t esr = CAN1->ESR;
    const uint32_t tsr = CAN1->TSR;
    char line[32], *p = append(line, "CAN6 ERR ");
    p = hex_write(p, esr, 8);
    *p++ = ' ';
    p = hex_write(p, tsr, 8);
    p = append(p, "\r\n");
    *p = 0;
    vcp_tx_str(line);
}

static void can_report(CanProbe *probe, uint32_t now, const char *status, uint32_t id,
                       int extended, int32_t value, const uint8_t *data) {
    char line[80], *p = append(line, "CAN6 ");
    unsigned k;
    probe->active = 0;
    probe->last_finished = now;
    probe->status = status;
    if (probe->quiet)
        return;
    *p++ = probe->format;
    *p++ = ' ';
    p = hex_write(p, probe->address, 2);
    *p++ = ' ';
    p = append(p, status);
    if (data) {
        *p++ = ' ';
        *p++ = extended ? 'E' : 'S';
        *p++ = ' ';
        p = hex_write(p, id, 8);
        *p++ = ' ';
        p = put_i32(p, value);
        *p++ = ' ';
        for (k = 0; k < probe->request.reply_len; ++k)
            p = hex_write(p, data[k], 2);
    }
    p = append(p, "\r\n");
    *p = 0;
    vcp_tx_str(line);
}

static void can_preview(char format, const PD42Request *r) {
    char line[64], *p = append(line, "CAN6 PREVIEW ");
    unsigned i;
    *p++ = format;
    *p++ = ' ';
    p = hex_write(p, format == 'E' ? 0x1000u | r->bytes[1] : r->bytes[1], 8);
    *p++ = ' ';
    for (i = 0; i < r->len; ++i)
        p = hex_write(p, r->bytes[i], 2);
    p = append(p, "\r\n");
    *p = 0;
    vcp_tx_str(line);
}

/* 固定样例在 MCU 编码后只写 USB。演示距离/方向/转速都不是装车参数。 */
static void can_preview_motor(char format, uint8_t address) {
    PD42Request r;
    if (format == 'E') {
        if (pd42_speed_mode(&r, address)) can_preview(format, &r);
        if (pd42_speed(&r, address, 60.0f, 100)) can_preview(format, &r);
    } else {
        if (pd42_speed_mode(&r, address)) can_preview(format, &r);
        if (pd42_speed(&r, address, 60.0f, 100)) can_preview(format, &r);
        if (pdxx_position_mode(&r, address)) can_preview(format, &r);
        if (pdxx_position(&r, address, 0, 100, 60, 51200)) can_preview(format, &r);
        if (pdxx_home_config(&r, address, 2, 0, 10)) can_preview(format, &r);
        if (pdxx_home_trigger(&r, address, 2)) can_preview(format, &r);
        if (pdxx_home_abort(&r, address)) can_preview(format, &r);
    }
    if (pd42_enable(&r, address, 1)) can_preview(format, &r);
    if (pd42_enable(&r, address, 0)) can_preview(format, &r);
    if (pd42_brake(&r, address)) can_preview(format, &r);
    vcp_tx_str("CAN6 PREVIEW END\r\n");
}

static int can_reply(CanProbe *probe, uint32_t id, int extended, const uint8_t *data, uint8_t len,
                     int32_t *value) {
    if (len >= 3u && data[0] == 0xc5 && data[1] == probe->address &&
        data[2] == probe->request.bytes[2]) {
        probe->reply_length = 0;
        probe->reply_id = id;
        probe->reply_extended = extended;
    } else if (!probe->reply_length || id != probe->reply_id || extended != probe->reply_extended) {
        return 0;
    }
    if (probe->reply_length + len > probe->request.reply_len) {
        probe->reply_length = 0;
        return 0;
    }
    memcpy(probe->reply + probe->reply_length, data, len);
    probe->reply_length = (uint8_t)(probe->reply_length + len);
    if (probe->reply_length != probe->request.reply_len)
        return 0;
    probe->reply_length = 0;
    return pdxx_read_match_reply(&probe->request, probe->reply, probe->request.reply_len, value);
}

static void can_poll_probe(CanProbe *probe, PD42Bus *bus, uint32_t now) {
    unsigned i;
    int tx = 0;
    if (probe->active) {
        tx = probe->mailbox < 0 ? 1 : bus->poll(bus->ctx, probe->mailbox);
        if (tx == 0 && now - probe->started < 30000u)
            return; /* TX 确认前先保留 FIFO 内可能已到的驱动器响应。 */
        if (tx > 0)
            probe->mailbox = -1;
    }
    /* 空闲也清接收 FIFO，避免把积压帧用于下一笔测试。 */
    for (i = 0; i < 8u; ++i) {
        uint32_t id;
        uint8_t data[8], length;
        int extended, remote, reply;
        int32_t value = 0;
        int received = board_can_read(&id, &extended, &remote, data, &length);
        if (received <= 0) {
            if (received < 0 && probe->active) {
                can_error_snapshot();
                if (probe->mailbox >= 0)
                    bus->abort(bus->ctx, probe->mailbox);
                can_report(probe, now, "BUS_OFF", 0, 0, 0, 0);
            }
            break;
        }
        if (probe->active && tx > 0 && !remote) {
            reply = can_reply(probe, id, extended, data, length, &value);
            if (reply)
                can_report(probe, now, reply > 0 ? "OK" : "REJECT", id, extended, value, probe->reply);
        }
    }
    if (probe->active && (tx < 0 || now - probe->started >= 30000u)) {
        can_error_snapshot();
        if (probe->mailbox >= 0)
            bus->abort(bus->ctx, probe->mailbox);
        can_report(probe, now, tx > 0 ? "NO_REPLY" : "TX_ERROR", 0, 0, 0, 0);
    }
}

static void can_start_probe(CanProbe *probe, char format, uint8_t address, uint8_t function,
                            int can_ready, uint32_t now) {
    if (!pdxx_read_match(&probe->request, address, function))
        return;
    probe->format = format;
    probe->address = address;
    probe->reply_length = 0;
    if (!can_ready) {
        can_report(probe, now, "INIT_ERROR", 0, 0, 0, 0);
        return;
    }
    if (CAN_GetFlagStatus(CAN1, CAN_FLAG_BOF) != RESET) {
        can_error_snapshot();
        can_report(probe, now, "BUS_OFF", 0, 0, 0, 0);
        return;
    }
    CAN_ClearFlag(CAN1, CAN_FLAG_LEC);
    probe->started = now;
    probe->mailbox = board_can_probe_start(address, format == 'E', function);
    if (probe->mailbox < 0) {
        can_error_snapshot();
        can_report(probe, now, "TX_ERROR", 0, 0, 0, 0);
        return;
    }
    probe->active = 1;
}

static void can_load_finish(CanLoad *load, CanProbe *probe, uint32_t now, const char *status) {
    char line[144], *p = append(line, "CAN6 LOAD ");
    uint32_t fields[] = {load->rate, now - load->started, load->sent, load->sum_us,
                         load->max_us, load->replies[0], load->replies[1], load->replies[2],
                         load->replies[3], load->replies[4], load->replies[5]};
    unsigned i;
    *p++ = load->workload;
    for (i = 0; i < sizeof(fields)/sizeof(fields[0]); ++i) {
        *p++ = ' ';
        p = put_u32(p, fields[i]);
    }
    *p++ = ' ';
    p = append(p, status);
    p = append(p, "\r\n");
    *p = 0;
    vcp_tx_str(line);
    load->active = 0;
    probe->quiet = 0;
}

static void can_load_tick(CanLoad *load, CanProbe *probe, uint32_t now) {
    uint8_t address, function = 0x29;
    if (!load->active || probe->active)
        return;
    if (load->pending) {
        const uint32_t elapsed = probe->last_finished - probe->started;
        load->pending = 0;
        if (strcmp(probe->status, "OK")) {
            can_load_finish(load, probe, probe->last_finished, probe->status);
            return;
        }
        ++load->replies[probe->address - 1u];
        load->sum_us += elapsed;
        if (elapsed > load->max_us)
            load->max_us = elapsed;
    }
    if (now - load->started >= load->duration) {
        can_load_finish(load, probe, now, "DONE");
        return;
    }
    if ((int32_t)(now - load->next) < 0 || now - probe->last_finished < 2000u)
        return;
    address = (uint8_t)(load->sent % 6u + 1u);
    if (load->workload == 'M' && (load->sent / 6u) % 2u)
        function = 0x2a;
    load->next += load->period;
    if ((int32_t)(now - load->next) >= 0)
        load->next = now + load->period; /* 避免延迟后补发历史任务。 */
    ++load->sent;
    load->pending = 1;
    can_start_probe(probe, address <= 4u ? 'E' : 'S', address, function, 1, now);
}

static int can_load_start(CanLoad *load, CanProbe *probe, const char *line, uint32_t now) {
    unsigned i, rate = 0, seconds = 0;
    if ((line[2] != 'R' && line[2] != 'M') || line[1] != ' ' ||
        line[3] != ' ' || line[7] != ' ')
        return 0;
    for (i = 4; i <= 9; ++i) {
        if (i == 7)
            continue;
        if (line[i] < '0' || line[i] > '9')
            return 0;
        if (i < 7)
            rate = 10u * rate + (unsigned)(line[i] - '0');
        else
            seconds = 10u * seconds + (unsigned)(line[i] - '0');
    }
    if (rate < 10u || rate > 500u || !seconds || seconds > 30u)
        return 0;
    memset(load, 0, sizeof(*load));
    load->workload = line[2];
    load->rate = rate;
    load->period = (1000000u + rate - 1u) / rate;
    load->duration = seconds * 1000000u;
    load->started = load->next = now;
    load->active = probe->quiet = 1;
    return 1;
}

static void can_command(CanProbe *probe, CanLoad *load, PD42Bus *bus, const char *line,
                        unsigned len, unsigned *bitrate, uint32_t now) {
    unsigned high, low, address, function = 0x29;
    if (load->active) {
        if (len == 1u && line[0] == 'X') {
            if (probe->active && probe->mailbox >= 0)
                bus->abort(bus->ctx, probe->mailbox);
            probe->active = 0;
            probe->last_finished = now;
            can_load_finish(load, probe, now, "CANCELLED");
        }
        return;
    }
    if (len == 5u && !memcmp(line, "CAN6?", 5)) {
        char response[32], *p = response;
        if (*bitrate) {
            p = append(p, "CAN6 READY 1 ");
            p = put_u32(p, *bitrate);
            p = append(p, "\r\n");
            *p = 0;
            vcp_tx_str(response);
        } else {
            vcp_tx_str("CAN6 INIT_ERROR\r\n");
        }
        return;
    }
    if (len == 5u && !memcmp(line, "CAN6+", 5)) {
        vcp_tx_str(*bitrate ? "CAN6 FRAME READY\r\n" : "CAN6 INIT_ERROR\r\n");
        return;
    }
    if (len == 5u && !memcmp(line, "LOAD?", 5)) {
        vcp_tx_str("CAN6 LOAD READY\r\n");
        return;
    }
    if (len == 6u && line[0] == 'B' && line[1] == ' ' && !probe->active) {
        unsigned requested = 0, i;
        for (i = 2; i < 6u; ++i) {
            if (line[i] < '0' || line[i] > '9')
                return;
            requested = 10u * requested + (unsigned)(line[i] - '0');
        }
        if (requested == 125u || requested == 250u || requested == 500u || requested == 1000u) {
            if (requested != *bitrate)
                *bitrate = board_can_probe_bitrate(requested) ? requested : 0u;
            vcp_tx_str(*bitrate ? "CAN6 BITRATE OK\r\n" : "CAN6 INIT_ERROR\r\n");
        }
        return;
    }
    if (len == 10u && line[0] == 'L') {
        if (!*bitrate || probe->active || !can_load_start(load, probe, line, now))
            vcp_tx_str("CAN6 LOAD INVALID\r\n");
        return;
    }
    if (!((len == 6u && (line[0] == 'R' || line[0] == 'P')) ||
          (len == 9u && line[0] == 'Q' && line[6] == ' ')) ||
        line[1] != ' ' || line[3] != ' ' ||
        (line[2] != 'E' && line[2] != 'S'))
        return;
    high = hex_value(line[4]);
    low = hex_value(line[5]);
    address = high * 16u + low;
    if (high > 15u || low > 15u || !address || address > (line[2] == 'E' ? 15u : 127u))
        return;
    if (probe->active || now - probe->last_finished < 2000u) {
        vcp_tx_str("CAN6 BUSY\r\n");
        return;
    }
    if (line[0] == 'P') {
        can_preview_motor(line[2], (uint8_t)address);
        return;
    }
    if (line[0] == 'Q') {
        high = hex_value(line[7]);
        low = hex_value(line[8]);
        if (high > 15u || low > 15u)
            return;
        function = high * 16u + low;
    }
    can_start_probe(probe, line[2], (uint8_t)address, (uint8_t)function, *bitrate != 0u, now);
}

#if BOARD_USB_TEST == 8
static int can6_speed_running(const Can6Speed *speed) {
    return speed->phase > CS_IDLE && speed->phase < CS_DONE;
}

static int can6_speed_parse(const char *line, unsigned size, int8_t *rpm) {
    unsigned i;
    if (size != 25u || line[0] != 'V')
        return 0;
    for (i = 0; i < CAN6_SPEED_COUNT; ++i) {
        const char *field = line + 1u + 4u * i;
        int value;
        if (field[0] != ' ' || (field[1] != '+' && field[1] != '-') ||
            field[2] < '0' || field[2] > '9' || field[3] < '0' || field[3] > '9')
            return 0;
        value = 10 * (field[2] - '0') + (field[3] - '0');
        rpm[i] = (int8_t)(field[1] == '-' ? -value : value);
    }
    return 1;
}

static void can6_speed_log(unsigned motor, unsigned phase, const char *tag, int rpm) {
    char line[56], *p = append(line, "CAN6 SPEED ");
    p = append(p, tag);
    *p++ = ' ';
    p = put_u32(p, motor + 1u);
    *p++ = ' ';
    p = put_u32(p, phase);
    *p++ = ' ';
    p = put_i32(p, rpm);
    *append(p, "\r\n") = 0;
    vcp_tx_str(line);
}

static void can6_speed_tick(Can6Speed *speed, PD42Transaction *tx, int cancel, uint32_t now) {
    unsigned i;
    if (can6_speed_should_stop(speed, cancel, now)) {
        if (cancel)
            speed->failed |= speed->selected;
        if (tx->state == PD42_TX || tx->state == PD42_ACK)
            pd42_cancel(tx, now);
        pd42_transaction_init(tx, tx->bus, now);
        can6_speed_stop(speed, now);
    }
    pd42_tick(tx, now);
    for (i = 0; i < 8u && tx->state != PD42_TX; ++i) {
        uint8_t data[8], len;
        uint32_t id;
        int extended, remote;
        const int received = board_can_read(&id, &extended, &remote, data, &len);
        if (received < 0 && tx->state == PD42_ACK)
            pd42_cancel(tx, now);
        if (received <= 0)
            break;
        pd42_receive(tx, id, extended, remote, data, len, now);
    }
    if (tx->state == PD42_OK || tx->state == PD42_ERROR) {
        const unsigned motor = speed->motor;
        const unsigned phase = speed->phase;
        const unsigned observed = speed->observed;
        const unsigned failed = speed->failed;
        const int ok = tx->state == PD42_OK;
        const int rpm = ok && tx->request.bytes[2] == 0x29 ? pd42_reply_rpm(tx->reply) : 0;
        pd42_transaction_init(tx, tx->bus, now);
        can6_speed_result(speed, ok, rpm, now);
        if ((!ok && phase != CS_VERIFY) || failed != speed->failed)
            can6_speed_log(motor, phase, "FAULT", rpm);
        if (observed != speed->observed)
            can6_speed_log(motor, phase, "RPM", rpm);
    }
    if (tx->state == PD42_IDLE) {
        PD42Request request;
        if (can6_speed_request(speed, &request, now)) {
            const uint8_t address = request.bytes[1];
            if (address <= 4)
                pd42_begin(tx, 0x1000u | address, 1u, &request, now);
            else
                pdxx_begin_standard(tx, address, 1u, &request, now);
        }
    }
    if (speed->phase == CS_DONE) {
        char line[64], *p = append(line, "CAN6 SPEED RESULT ");
        p = hex_write(p, speed->selected, 2);
        *p++ = ' ';
        p = hex_write(p, speed->observed, 2);
        *p++ = ' ';
        p = hex_write(p, speed->zero_twice, 2);
        *p++ = ' ';
        p = hex_write(p, speed->disabled, 2);
        *p++ = ' ';
        p = hex_write(p, speed->failed, 2);
        *append(p, "\r\n") = 0;
        vcp_tx_str(line);
    }
}
#endif

int main(void) {
    CanProbe probe = {0};
    CanLoad load = {0};
#if BOARD_USB_TEST == 8
    Can6Speed speed = {0}, staged = {0};
    PD42Transaction motor_tx;
    int armed = 0;
    uint32_t armed_at = 0;
    char line[25];
#else
    char line[10];
#endif
    uint8_t byte;
    unsigned size = 0;
    board_init();
    board_usb_init();
    PD42Bus bus = board_can_bus();
    unsigned bitrate = board_can_init() ? 500u : 0u;
#if BOARD_USB_TEST == 8
    pd42_transaction_init(&motor_tx, bus, board_micros());
#endif
    probe.last_finished = board_micros() - 2000u;
    diag_line();
    for (;;) {
        unsigned budget;
#if BOARD_USB_TEST == 8
        int cancel = !board_usb_configured();
#endif
        board_watchdog_feed();
        if (bitrate
#if BOARD_USB_TEST == 8
            && !can6_speed_running(&speed)
#endif
        )
            can_poll_probe(&probe, &bus, board_micros());
        if (load.active && !board_usb_configured())
            can_command(&probe, &load, &bus, "X", 1, &bitrate, board_micros());
        can_load_tick(&load, &probe, board_micros());
        if (board_take_rx_fault()) {
            size = sizeof(line) + 1u; /* 不把溢出前后的命令片段拼起来。 */
#if BOARD_USB_TEST == 8
            cancel = 1;
#endif
            if (load.active)
                can_command(&probe, &load, &bus, "X", 1, &bitrate, board_micros());
        }
        for (budget = 16; budget && board_rx_byte(&byte); --budget) {
            if (byte == '\r' || byte == '\n') {
#if BOARD_USB_TEST == 8
                int8_t rpm[CAN6_SPEED_COUNT];
                uint32_t now = board_micros();
                if (size == 1u && line[0] == 'X')
                    cancel = 1;
                if (size == 6u && !memcmp(line, "SPEED?", 6)) {
                    vcp_tx_str(bitrate == 500u && speed.phase == CS_IDLE ?
                               "CAN6 SPEED READY 6 20 600\r\n" : "CAN6 SPEED UNAVAILABLE\r\n");
                } else if (size && line[0] == 'V') {
                    staged.phase = CS_IDLE;
                    armed = !cancel && bitrate == 500u && speed.phase == CS_IDLE &&
                            !load.active && !probe.active &&
                            can6_speed_parse(line, size, rpm) &&
                            can6_speed_start(&staged, rpm, now);
                    armed_at = now;
                    vcp_tx_str(armed ? "CAN6 SPEED ARMED\r\n" : "CAN6 SPEED REJECT\r\n");
                } else if (size == 3u && !memcmp(line, "GO6", 3)) {
                    if (armed && !cancel && now - armed_at < 1000000u &&
                        !load.active && !probe.active && bitrate == 500u &&
                        can6_speed_start(&speed, staged.rpm, now))
                        vcp_tx_str("CAN6 SPEED START\r\n");
                    else
                        vcp_tx_str("CAN6 SPEED REJECT\r\n");
                    armed = 0;
                } else if (size && !can6_speed_running(&speed)) {
                    armed = 0;
                    can_command(&probe, &load, &bus, line, size, &bitrate, now);
                }
#else
                can_command(&probe, &load, &bus, line, size, &bitrate, board_micros());
#endif
                size = 0;
            } else if (size < sizeof(line)) {
                line[size++] = (char)byte;
            } else {
                size = sizeof(line) + 1u; /* 判废过长行，直到下一个换行。 */
            }
        }
#if BOARD_USB_TEST == 8
        if (cancel)
            armed = 0;
        if (can6_speed_running(&speed))
            can6_speed_tick(&speed, &motor_tx, cancel, board_micros());
#endif
    }
}
#elif BOARD_USB_TEST == 9
/* ---------------------------------------------------------------------------
 * 综合台架（BenchAll）：舵机 + CAN 六电机 + IMU 同一固件，现场不必来回烧录。
 * 上电安全态：舵机三路比较值 0（无脉冲、脱力），电机不使能，CAN 不发任何帧。
 * 命令（每条以 \r 或 \n 结束）：
 *   s<路>:<角度>   舵机 0..2 路 → 0..270°（例 s1:135）；s<角度> 等同 0 路
 *   x / x<路>      三路全脱力 / 单路脱力
 *   q <地址>       查询该电机状态（读转速，地址 1..6）
 *   e <地址> <0|1> 电机失能 / 使能
 *   v <地址> <rpm> 设转速（±120 RPM 内；地址 1-4 扩展帧、5-6 标准帧）
 *   z              急停：当前事务取消，依次给 1..6 发零速并失能，舵机全脱力
 *   ?              打印命令表
 * IMU 每 200 ms 自动上报一行；状态每秒一行。电机结果按完成顺序打印。
 * ------------------------------------------------------------------------- */
#include "usbd_cdc_vcp.h"
#include "servo.h"
#include "imu660ra.h"
#include <stdio.h>

static PD42Bus bench_can;
static PD42Transaction bench_tx;
static int bench_can_ready;
static char bench_tag;
static uint8_t bench_addr;
static uint32_t bench_ok, bench_fault;
static uint8_t stop_addr, stop_stage; /* stop_addr=0 表示急停序列未激活 */

static const char *bench_uint(const char *p, unsigned *v) {
    unsigned n = 0;
    while (*p == ' ')
        p++;
    if (*p < '0' || *p > '9')
        return 0;
    while (*p >= '0' && *p <= '9') {
        n = n * 10u + (unsigned)(*p - '0');
        p++;
    }
    *v = n;
    return p;
}
static const char *bench_int(const char *p, int *v) {
    unsigned n;
    int neg = 0;
    while (*p == ' ')
        p++;
    if (*p == '-') {
        neg = 1;
        p++;
    }
    p = bench_uint(p, &n);
    if (!p)
        return 0;
    *v = neg ? -(int)n : (int)n;
    return p;
}
/* 地址 1-4 走 PD42 扩展帧，5-6 走 PDxx 标准帧（与 CAN6Speed 同口径）。 */
static void bench_motor_start(PD42Request *r, uint8_t addr, char tag, uint32_t now) {
    bench_tag = tag;
    bench_addr = addr;
    if (!bench_can_ready) {
        vcp_tx_str("MOTOR CAN_INIT_ERROR\r\n");
        return;
    }
    if (bench_tx.state != PD42_IDLE) {
        vcp_tx_str("MOTOR BUSY\r\n");
        return;
    }
    if (addr <= 4u)
        pd42_begin(&bench_tx, 0x1000u | addr, 1u, r, now);
    else
        pdxx_begin_standard(&bench_tx, addr, 1u, r, now);
}
static void bench_motor_tick(uint32_t now) {
    char line[56];
    unsigned i;
    int rpm = 0;
    pd42_tick(&bench_tx, now);
    for (i = 0; i < 8u; ++i) {
        uint32_t id;
        uint8_t data[8], len;
        int extended, remote;
        if (board_can_read(&id, &extended, &remote, data, &len) <= 0)
            break;
        pd42_receive(&bench_tx, id, extended, remote, data, len, now);
    }
    if (bench_tx.state != PD42_OK && bench_tx.state != PD42_ERROR)
        return;
    if (bench_tx.state == PD42_OK) {
        ++bench_ok;
        if (bench_tx.request.bytes[2] == 0x29u)
            rpm = pd42_reply_rpm(bench_tx.reply);
    } else {
        ++bench_fault;
    }
    snprintf(line, sizeof(line), "MOTOR %c addr=%u %s rpm=%d\r\n", bench_tag,
             (unsigned)bench_addr, bench_tx.state == PD42_OK ? "OK" : "FAULT", rpm);
    vcp_tx_str(line);
    pd42_transaction_init(&bench_tx, bench_can, now);
}
/* 急停序列：每台先零速再失能，共 12 笔短事务，空闲后自动推进。 */
static void bench_stop_step(uint32_t now) {
    PD42Request r;
    if (!stop_addr || bench_tx.state != PD42_IDLE)
        return;
    if (stop_stage == 0u) {
        if (pd42_speed(&r, stop_addr, 0.0f, 100))
            bench_motor_start(&r, stop_addr, 'Z', now);
        stop_stage = 1u;
        return;
    }
    if (pd42_enable(&r, stop_addr, 0))
        bench_motor_start(&r, stop_addr, 'Z', now);
    stop_stage = 0u;
    if (++stop_addr > 6u)
        stop_addr = 0u;
}
static void bench_help(void) {
    vcp_tx_str("bench: s<ch>:<deg> s<deg> x[ch]\r\n"
               "       q <addr> e <addr> <0|1> v <addr> <rpm> z ?\r\n"
               "       addr 1-4 ext, 5-6 std; rpm -120..120\r\n");
}
static int32_t bench_temp_x10(const Imu660Ra *m) {
    if (m->whoami == 0x42) /* ICM-42605：raw/132.48 + 25 */
        return (int32_t)m->temperature * 1000 / 13248 + 250;
    return (int32_t)m->temperature * 10 / 340 + 365; /* MPU 系：raw/340 + 36.53 */
}
static void bench_servo(const char *line) {
    unsigned ch = 0, deg;
    const char *p = line + 1;
    if (*p >= '0' && *p <= '2' && p[1] == ':') {
        ch = (unsigned)(*p - '0');
        p += 2;
    }
    if (!bench_uint(p, &deg)) {
        vcp_tx_str("SERVO err\r\n");
        return;
    }
    board_servo_set_counts((int)ch, servo_pwm_from_angle((int)deg));
    {
        char msg[32];
        snprintf(msg, sizeof(msg), "SERVO ch=%u deg=%u\r\n", ch, deg);
        vcp_tx_str(msg);
    }
}
static void bench_command(char *line, unsigned len, uint32_t now) {
    char msg[48];
    PD42Request r;
    unsigned addr, on;
    int rpm;
    const char *p;
    if (!len)
        return;
    if (line[0] == '?') {
        bench_help();
        return;
    }
    if (line[0] == 'z') {
        stop_addr = 1u;
        stop_stage = 0u;
        board_servo_set_counts(0, servo_pwm_off());
        board_servo_set_counts(1, servo_pwm_off());
        board_servo_set_counts(2, servo_pwm_off());
        if (bench_tx.state == PD42_TX || bench_tx.state == PD42_ACK)
            pd42_cancel(&bench_tx, now);
        vcp_tx_str("STOP: servo off, motors zero+disable queued\r\n");
        return;
    }
    if (line[0] == 'x') {
        if (len == 1u) {
            board_servo_set_counts(0, servo_pwm_off());
            board_servo_set_counts(1, servo_pwm_off());
            board_servo_set_counts(2, servo_pwm_off());
            vcp_tx_str("SERVO off all\r\n");
        } else if (len == 2u && line[1] >= '0' && line[1] <= '2') {
            board_servo_set_counts((int)(line[1] - '0'), servo_pwm_off());
            snprintf(msg, sizeof(msg), "SERVO off ch=%c\r\n", line[1]);
            vcp_tx_str(msg);
        }
        return;
    }
    if (line[0] == 's') {
        bench_servo(line);
        return;
    }
    if (line[0] == 'q' || line[0] == 'e' || line[0] == 'v') {
        p = bench_uint(line + 1, &addr);
        if (!p || addr < 1u || addr > 6u) {
            vcp_tx_str("MOTOR addr 1..6\r\n");
            return;
        }
        if (line[0] == 'q') {
            if (pdxx_read_match(&r, (uint8_t)addr, 0x29u))
                bench_motor_start(&r, (uint8_t)addr, 'Q', now);
            return;
        }
        if (line[0] == 'e') {
            p = bench_uint(p, &on);
            if (!p || on > 1u) {
                vcp_tx_str("MOTOR e <addr> <0|1>\r\n");
                return;
            }
            if (pd42_enable(&r, (uint8_t)addr, (int)on))
                bench_motor_start(&r, (uint8_t)addr, 'E', now);
            return;
        }
        p = bench_int(p, &rpm);
        if (!p) {
            vcp_tx_str("MOTOR v <addr> <rpm>\r\n");
            return;
        }
        if (rpm > 120 || rpm < -120) {
            vcp_tx_str("MOTOR rpm -120..120\r\n");
            return;
        }
        if (pd42_speed(&r, (uint8_t)addr, (float)rpm, 100))
            bench_motor_start(&r, (uint8_t)addr, 'V', now);
        return;
    }
    vcp_tx_str("? for commands\r\n");
}

int main(void) {
    Imu660Ra imu;
    char line[24];
    char msg[112];
    unsigned size = 0;
    uint8_t byte;
    uint32_t last_imu_rpt = 0, last_status = 0, imu_samples = 0;
    board_init();
    board_servo_init(); /* 比较值 0：三路无脉冲、舵机脱力 */
    board_usb_init();
    bench_can = board_can_bus();
    bench_can_ready = board_can_init();
    pd42_transaction_init(&bench_tx, bench_can, board_micros());
    imu660ra_init(&imu, board_imu_bus(), board_micros());
    diag_line();
    bench_help();
    for (;;) {
        const uint32_t now = board_micros();
        board_watchdog_feed();
        if (imu660ra_tick(&imu, now))
            ++imu_samples;
        if (imu.valid && (uint32_t)(now - last_imu_rpt) >= 200000u) {
            last_imu_rpt = now;
            snprintf(msg, sizeof(msg),
                     "imu g=%ld,%ld,%ld a=%d,%d,%d t=%ld seq=%u\r\n",
                     (long)((int32_t)imu.gyro[0] * 200 / 131),
                     (long)((int32_t)imu.gyro[1] * 200 / 131),
                     (long)((int32_t)imu.gyro[2] * 200 / 131),
                     (int)((int32_t)imu.accel[0] * 125 / 1024),
                     (int)((int32_t)imu.accel[1] * 125 / 1024),
                     (int)((int32_t)imu.accel[2] * 125 / 1024),
                     (long)bench_temp_x10(&imu), (unsigned)imu.seq);
            vcp_tx_str(msg);
        }
        bench_motor_tick(now);
        bench_stop_step(now);
        if ((uint32_t)(now - last_status) >= 1000000u) {
            last_status = now;
            snprintf(msg, sizeof(msg),
                     "bench boot=%lu who=%02X addr=%02X imu=%lu err=%lu can=%u ok=%lu fault=%lu esr=%08lX\r\n",
                     (unsigned long)board_boot_id(), (unsigned)imu.whoami, (unsigned)imu.address,
                     (unsigned long)imu_samples, (unsigned long)imu.errors,
                     (unsigned)bench_can_ready, (unsigned long)bench_ok,
                     (unsigned long)bench_fault, (unsigned long)board_can_esr());
            vcp_tx_str(msg);
        }
        while (board_rx_byte(&byte)) {
            if (byte == '\r' || byte == '\n') {
                line[size < sizeof(line) ? size : sizeof(line) - 1u] = 0;
                bench_command(line, size < sizeof(line) ? size : sizeof(line) - 1u, now);
                size = 0;
            } else if (size < sizeof(line) - 1u) {
                line[size++] = (char)byte;
            } else {
                size = 0; /* 超长行丢弃 */
            }
        }
    }
}
#elif BOARD_USB_TEST == 7
#include "usbd_cdc_vcp.h"
#include "wheel_bench.h"

static void wheel_log(uint8_t phase, int ok, int16_t rpm) {
    char line[56], *p = line;
    memcpy(p, "WHEEL STEP ", 11);
    p = put_u32(p+11, phase);
    *p++ = ' ';
    p = put_u32(p, ok ? 1u : 0u);
    *p++ = ' ';
    p = put_i32(p, rpm);
    *p++ = '\r';
    *p++ = '\n';
    *p = 0;
    vcp_tx_str(line);
}

int main(void) {
    WheelBench wheel = {0};
    PD42Transaction tx;
    int ready, pending = 0, armed = 0, reported = 0;
    uint32_t armed_at = 0;
    unsigned length = 0;
    char line[9];
    board_init();
    board_usb_init();
    ready = board_can_init();
    pd42_transaction_init(&tx, board_can_bus(), board_micros());
    diag_line();
    for (;;) {
        unsigned i;
        uint8_t byte;
        uint32_t now = board_micros();
        int cancel = !board_usb_configured();
        board_watchdog_feed();
        if (board_take_rx_fault()) {
            length = sizeof(line) + 1u;
            cancel = 1;
        }
        for (i = 0; i < 16u && board_rx_byte(&byte); ++i) {
            if (byte == '\r' || byte == '\n') {
                if (length == 6u && !memcmp(line, "WHEEL?", 6)) {
                    vcp_tx_str(ready && wheel.phase == WHEEL_IDLE ? "WHEEL READY 1 20 600\r\n" :
                                                                   "WHEEL UNAVAILABLE\r\n");
                } else if (length == 9u && !memcmp(line, "WHEEL ARM", 9) &&
                           ready && wheel.phase == WHEEL_IDLE && !cancel) {
                    armed = 1;
                    armed_at = now;
                    vcp_tx_str("WHEEL ARMED\r\n");
                } else if (length == 8u && !memcmp(line, "WHEEL GO", 8) &&
                           armed && now-armed_at < 1000000u && wheel.phase == WHEEL_IDLE &&
                           !cancel) {
                    armed = 0;
                    wheel.phase = WHEEL_BASELINE;
                    wheel.due = now;
                } else if (length == 1u && line[0] == 'X') {
                    cancel = 1;
                }
                length = 0;
            } else if (length < sizeof(line)) {
                line[length++] = (char)byte;
            } else {
                length = sizeof(line) + 1u;
            }
        }
        if (cancel)
            armed = 0;
        if ((cancel && wheel.phase > WHEEL_IDLE && wheel.phase < WHEEL_STOP) ||
            (wheel.phase == WHEEL_SAMPLE && now - wheel.spin_start >= WHEEL_BENCH_US)) {
            if (pending) {
                pd42_cancel(&tx, now);
                pd42_transaction_init(&tx, tx.bus, now);
                tx.completed_us = now;
                pending = 0;
            }
            if (cancel)
                wheel_bench_abort(&wheel, now);
            else {
                wheel.phase = WHEEL_STOP;
                wheel.due = now;
            }
        }
        if (ready && !pending) {
            PD42Request request;
            if (wheel_request(&wheel, &request, now) &&
                pd42_begin(&tx, 0x1001u, 1u, &request, now)) {
                pending = 1;
                if (wheel.phase == WHEEL_SPEED)
                    wheel.spin_start = now;
            }
        }
        if (pending)
            pd42_tick(&tx, now);
        if (ready) {
            for (i = 0; i < 8u; ++i) {
                uint32_t id;
                uint8_t len, data[8];
                int ext, remote;
                if (board_can_read(&id, &ext, &remote, data, &len) <= 0)
                    break;
                if (pending)
                    pd42_receive(&tx, id, ext, remote, data, len, board_micros());
            }
        }
        if (pending && (tx.state == PD42_OK || tx.state == PD42_ERROR)) {
            const int ok = tx.state == PD42_OK;
            const int16_t rpm = ok && tx.request.bytes[2] == 0x29 ? pd42_reply_rpm(tx.reply) : 0;
            const uint8_t phase = wheel.phase;
            now = board_micros();
            pd42_transaction_init(&tx, tx.bus, now);
            tx.completed_us = now;
            pending = 0;
            wheel_result(&wheel, ok, rpm, now);
            wheel_log(phase, ok, rpm);
        }
        if (!reported && wheel.phase == WHEEL_DONE) {
            reported = 1;
            if (wheel.stopped < 2u)
                vcp_tx_str("WHEEL RESULT STOP_UNCONFIRMED\r\n");
            else if (wheel.failed || !wheel.observed)
                vcp_tx_str("WHEEL RESULT STOPPED_NO_PASS\r\n");
            else
                vcp_tx_str("WHEEL RESULT PASS\r\n");
        }
    }
}
#endif /* 测试模式选择 */

#endif /* BOARD_USB_TEST */
