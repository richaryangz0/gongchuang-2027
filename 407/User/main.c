/* Bench firmware; original board examples: LXB / ALIENTEK.
 * No CAN/PWM output path. Never auto-start a motor on boot. */
#include "board.h"
#include "stm32f4xx.h"
#include "safety.h"
#include "pd42_sched.h"
#include <string.h>

#if BOARD_USB_TEST
/* ---------------------------------------------------------------------------
 * USB 测试固件 + 枚举诊断（不跑安全核心/上电时序/CAN）。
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
 * 供各测试 main 拼 CDC 文本上报行用；不依赖 printf/浮点，裸机安全。 */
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

extern int vcp_rx_byte(uint8_t *b);
extern void vcp_tx_str(const char *s);

/* 行解析：'s'+数字 → 角度；'x' → 脱力；其余 err。 */
static void servo_cmd_line(char *line, unsigned len) {
    long angle = 0;
    unsigned i, pwm;
    int neg = 0;
    char b[11];
    int n = 10;
    if (len < 1u)
        return;
    if (line[0] == 'x' && len == 1u) {
        board_servo_set_counts(0, servo_pwm_off());
        vcp_tx_str("ok off\r\n");
        return;
    }
    if (line[0] != 's' || len < 2u) {
        vcp_tx_str("err cmd\r\n");
        return;
    }
    i = 1;
    if (line[i] == '-') {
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
    board_servo_set_counts(0, pwm);
    b[10] = 0;
    if (!pwm)
        b[--n] = '0';
    while (pwm && n)
        b[--n] = (char)('0' + (pwm % 10u)), pwm /= 10u;
    vcp_tx_str("ok pwm=");
    vcp_tx_str(&b[n]);
    vcp_tx_str("\r\n");
}

int main(void) {
    char line[16];
    unsigned len = 0;
    uint8_t byte;
    uint32_t last = 0;
    board_init();
    board_servo_init(); /* 比较值 0：无脉冲，舵机脱力 */
    board_usb_init();
    diag_str("\r\nservo-test: s<deg> / x\r\n");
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
 * IMU 测试（MPU6050，硬件 I2C1：PB6=SCL / PB7=SDA，AD0 下拉 → 地址 0x68）：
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
 * 换算（文档）：°/s = raw×2/131，g = raw/8192，°C = raw/340 + 36.53。
 * 初始化失败（I2C 无 ACK / WHO_AM_I≠0x68）时每秒打一次 imu fault，不上报。
 * ------------------------------------------------------------------------- */
#include "mpu6050.h"

extern int vcp_rx_byte(uint8_t *b);
extern void vcp_tx_str(const char *s);

/* 角速度 °/s ×100 = raw×200/131（°/s = raw/65.5，×100 保留两位）。 */
static int32_t gyro_cds(int16_t raw) { return (int32_t)raw * 200 / 131; }
/* 加速度 mg = raw×125/1024（g = raw/8192，×1000 得 mg）。 */
static int32_t accel_mg(int16_t raw) { return (int32_t)raw * 125 / 1024; }
/* 温度 °C ×10 = raw×10/340 + 365（°C = raw/340 + 36.53）。 */
static int32_t temp_x10(int16_t raw) { return (int32_t)raw * 10 / 340 + 365; }

static char *imu_report(char *p, const MPU6050 *m) {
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
    MPU6050 imu;
    char line[80];
    char *p;
    uint32_t last_rpt = 0, last_fault = 0;
    board_init();
    board_usb_init();
    mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
    diag_line();
    vcp_tx_str("\r\nimu-test: report per 200ms\r\n");
    for (;;) {
        board_watchdog_feed();
        mpu6050_tick(&imu, board_micros());
        if (imu.valid && (uint32_t)(board_micros() - last_rpt) >= 200000u) {
            last_rpt = board_micros();
            p = imu_report(line, &imu);
            *p++ = '\r';
            *p++ = '\n';
            *p = 0;
            vcp_tx_str(line);
        }
        if (imu.errors && (uint32_t)(board_micros() - last_fault) >= 1000000u) {
            last_fault = board_micros();
            vcp_tx_str("imu fault\r\n");
        }
    }
}
#endif /* BOARD_USB_TEST */

#else /* 正式台架固件 */

#if BOARD_CAN_SCHED_ENABLE
/* 只读服务：先把 FIFO0 里的回帧分发给调度器，再推它一拍。
 * 这里只会产生"读 RPM"请求，不构造速度/使能指令。 */
static void can_service(PD42Sched *s, Safety *safety) {
    uint32_t id;
    uint8_t data[8], len;
    int extended, remote, r;
    unsigned n;
    for (n = 0; n < 8u; n++) {
        r = board_can_read(&id, &extended, &remote, data, &len);
        if (!r) {
            break;
        }
        if (r < 0) {
            safety_fault(safety, FAULT_CAN); /* bus-off 只能复位恢复，不自动重试 */
            return;
        }
        pd42_sched_receive(s, id, extended, remote, data, len, board_micros());
    }
    pd42_sched_tick(s, board_micros());
}
#endif

#if BOARD_LCD_ENABLE
/* u16 → 十进制字符串（写回 p，返回写后指针）。picked/placed 最大 65535（5 位）。 */
static char *lcd_put_u16(char *p, uint16_t v) {
    char t[5];
    int n = 0;
    do {
        t[n++] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    while (n)
        *p++ = t[--n];
    return p;
}
/* 收到 DISPLAY 帧（task_code[16] + picked u16 + placed u16），拼淘晶驰指令发屏。
 * 屏侧为双页面布局（上位机工程需对齐，见接口契约 DISPLAY 15h）：
 *   page 0 = 任务码页：t0 = 任务码前 8 字符（"452+321+"），t2 = 余下 7 字符（"254+312"）
 *   page 1 = 计数页：静态标签"正确抓取数：/正确放置数："（写死）+ t3 = 抓取数 + t4 = 放置数
 * 时机判据：picked=0 且 placed=0 视为开始（开始时计数占位 0）→ 切 page 0 显任务码；
 * 否则视为结束 → 切 page 1 显计数。两个时机互不残留。
 * 任务码拆两行的原因：≥12mm 字高（96px）下 15 字符单行放不下（15×48px>800），
 * 固定按下标 8 拆分，不依赖屏的自动换行。
 * 屏端全部使用文本控件（.txt 属性）；中文标签由屏侧工程写死，F407 只发 ASCII，
 * 避免 F407 侧 GB2312 编码耦合。 */
static void lcd_show_display(const WireFrame *f) {
    char cmd[40];
    char *p;
    unsigned i;
    uint16_t picked = wire_u16(f->data + 16);
    uint16_t placed = wire_u16(f->data + 18);
    int start = (picked == 0u && placed == 0u);
    if (start) {
        /* 开始时机：切任务码页，填两行任务码 */
        memcpy(cmd, "page 0", 7u);
        board_lcd_send_cmd(cmd);
        memcpy(cmd, "t0.txt=\"", 8u);
        p = cmd + 8;
        for (i = 0; i < 8u && f->data[i]; i++)
            *p++ = (char)f->data[i];
        *p++ = '"';
        *p = 0;
        board_lcd_send_cmd(cmd);
        memcpy(cmd, "t2.txt=\"", 8u);
        p = cmd + 8;
        for (i = 8u; i < 16u && f->data[i]; i++)
            *p++ = (char)f->data[i];
        *p++ = '"';
        *p = 0;
        board_lcd_send_cmd(cmd);
    } else {
        /* 结束时机：切计数页，填抓取数/放置数（十进制） */
        memcpy(cmd, "page 1", 7u);
        board_lcd_send_cmd(cmd);
        memcpy(cmd, "t3.txt=\"", 8u);
        p = cmd + 8;
        p = lcd_put_u16(p, picked);
        *p++ = '"';
        *p = 0;
        board_lcd_send_cmd(cmd);
        memcpy(cmd, "t4.txt=\"", 8u);
        p = cmd + 8;
        p = lcd_put_u16(p, placed);
        *p++ = '"';
        *p = 0;
        board_lcd_send_cmd(cmd);
    }
}
#endif /* BOARD_LCD_ENABLE */

int main(void) {
    Safety safety;
    WireParser parser;
    WireFrame in, out;
    MPU6050 imu;
    Encoder enc1, enc2;
    uint32_t now, last_status = 0, loop_start, last_rx = 0, last_enc = 0;
    uint16_t fault, tx_seq = 0, enc_seq = 0;
    uint8_t byte, caps;
    unsigned budget, i;
    int tx;
#if BOARD_CAN_SCHED_ENABLE
    PD42Sched sched;
#endif
    memset(&parser, 0, sizeof(parser));
    memset(&imu, 0, sizeof(imu));
    board_init();
#if BOARD_USB_ENABLE
    board_usb_init(); /* 主链路：USB CDC（Pi↔F407）；未枚举时收帧退回 USART1 台架通道 */
#endif
#if BOARD_SERVO_ENABLE
    board_servo_init(); /* 比较值 0：无脉冲；仅舵机模块使能时配置 TIM2 三路 */
#endif
    /* 一起上电：编码器（纯输入）与 IMU 直接初始化，无分阶段上电时序。 */
    board_encoder_init();
    encoder_init(&enc1, board_encoder_raw(0), board_encoder_mask(0));
    encoder_init(&enc2, board_encoder_raw(1), board_encoder_mask(1));
#if BOARD_LCD_ENABLE
    board_lcd_init(); /* 屏幕 UART4（PC10/PC11，9600），纯输出 */
#endif
#if BOARD_BT_ENABLE
    /* 蓝牙（USART2 PA2/PA3 + PC0=EN）：接口已就绪留给上层急停/遥控协议。
     * 当前主循环不读 board_bt_rx_byte()；模块空闲自发不发送，接收环不会积压。
     * EN 默认输出低 = 常规透传从机模式（GC407，115200-8-N-1，见引脚使用表）。 */
    board_bluetooth_init();
#endif
#if BOARD_IMU_ENABLE
    mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
#endif
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);
    /* CAN1 外设寄存器初始化不依赖外部供电，上电即做。失败则锁 FAULT。 */
    if (!board_can_init())
        safety_fault(&safety, FAULT_CAN);
#if BOARD_CAN_SCHED_ENABLE
    {
        /* 地址 1..4、上行 ID 0x101..0x104 取自引脚使用表的出厂默认值，逐台上电后固化。
         * 只读轮询，不产生速度/使能指令。 */
        unsigned k;
        pd42_sched_init(&sched, board_can_bus(), board_micros());
        for (k = 0; k < 4u; k++) {
            pd42_sched_add(&sched, (uint8_t)(k + 1u), 0x101u + k);
            pd42_sched_set_job(&sched, k, PD42_JOB_RPM);
        }
    }
#endif
    for (;;) {
        loop_start = board_micros();
        now = loop_start;
        fault = board_take_rx_fault();
        if (fault) {
            safety_fault(&safety, fault);
            parser.used = 0;
            ++parser.errors;
        }
        fault = board_live_faults();
        if ((safety.faults & fault) != fault)
            safety_fault(&safety, fault);
        safety_tick(&safety, now);
        if (parser.used && (uint32_t)(now - last_rx) >= 5000u) {
            parser.used = 0;
            ++parser.errors;
        }
        for (budget = 0; budget < 128u && board_rx_byte(&byte); budget++) {
            last_rx = board_micros();
            if (wire_feed(&parser, byte, &in)) {
#if BOARD_LCD_ENABLE
                if (in.type == MSG_DISPLAY && in.len == 20u)
                    lcd_show_display(&in);
                else
#endif
                    safety_receive(&safety, &in, board_micros(), board_live_faults());
            }
        }
#if BOARD_CAN_SCHED_ENABLE
        /* 只读轮询在故障后停止，避免持续重发把总线拖进 bus-off。 */
        if (!safety.faults)
            can_service(&sched, &safety);
#endif
        caps = BOARD_CAPABILITIES;
        now = board_micros();
        if ((uint32_t)(now - last_status) >= 20000u) {
            if (imu.valid && (uint32_t)(now - imu.sampled_us) <= 20000u)
                caps |= CAP_IMU;
            safety_status(&safety, &out, now, caps, parser.errors);
            out.seq = tx_seq;
            tx = board_tx(&out);
            if (tx > 0) {
                ++tx_seq;
                last_status = now;
            } else if (tx < 0)
                safety_fault(&safety, FAULT_PLATFORM);
        }
#if BOARD_ENC_ENABLE
        /* 编码器原始帧（ENCODER 0x14，200Hz 5ms 节拍，2026-12-10 契约冻结）：
         * ts 打在读 CNT 之前；tot 由 Core 层 Encoder 跨回绕推进，Pi 侧相邻帧
         * 差分得增量（i32 减法覆盖回绕）。与 IMU tick 相邻执行、各带各的 ts，
         * Pi 按 ts 配对融合。enc_seq 每采样加一，TX 忙丢帧表现为跳号。 */
        now = board_micros();
        if ((uint32_t)(now - last_enc) >= 5000u) {
            last_enc = now;
            (void)encoder_update(&enc1, board_encoder_raw(0));
            (void)encoder_update(&enc2, board_encoder_raw(1));
            memset(&out, 0, sizeof(out));
            out.type = MSG_ENC;
            out.len = 24;
            out.seq = tx_seq;
            wire_put32(out.data, now);
            wire_put32(out.data + 4, (uint32_t)enc1.total);
            wire_put32(out.data + 8, (uint32_t)enc2.total);
            wire_put32(out.data + 12, board_encoder_z(0));
            wire_put32(out.data + 16, board_encoder_z(1));
            wire_put16(out.data + 20, enc_seq);
            /* 22..23 reserved=0（memset 已清零） */
            tx = board_tx(&out);
            if (tx > 0) {
                ++tx_seq;
            } else if (tx < 0) {
                safety_fault(&safety, FAULT_PLATFORM);
            }
            ++enc_seq;
        }
#endif
#if BOARD_IMU_ENABLE
        if (mpu6050_tick(&imu, board_micros())) {
            memset(&out, 0, sizeof(out));
            out.type = MSG_IMU;
            out.len = 20;
            out.seq = tx_seq;
            wire_put32(out.data, imu.sampled_us);
            for (i = 0; i < 3; i++) {
                wire_put16(out.data + 4 + 2 * i, (uint16_t)imu.accel[i]);
                wire_put16(out.data + 10 + 2 * i, (uint16_t)imu.gyro[i]);
            }
            wire_put16(out.data + 16, (uint16_t)imu.temperature);
            wire_put16(out.data + 18, imu.seq);
            tx = board_tx(&out);
            if (tx > 0)
                ++tx_seq;
            else if (tx < 0)
                safety_fault(&safety, FAULT_PLATFORM);
        }
#else
        (void)i;
#endif
        now = board_micros();
        safety_tick(&safety, now);
        if ((uint32_t)(now - loop_start) < 10000u)
            board_watchdog_feed();
    }
}
#endif /* BOARD_USB_TEST */
