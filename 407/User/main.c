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
 *     s<角度>  → 舵机转到该角度（0..180，超出截断），如 s90
 *     x        → 停止输出脉冲（舵机脱力）
 *   每条应答 ok/err 一行，回环验证走 USART1 诊断行。
 * 安全口径：这是台架测试固件——脉冲比较值上电为 0（无脉冲，舵机脱力），
 * 收到指令才有输出；PC3 舵机电源开关在 USB 枚举成功后打开（当前台架
 * 舵机为外部直供，此开关只对整车接线生效）。正式固件的舵机路径必须走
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
        board_servo_set_counts(servo_pwm_off());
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
    board_servo_set_counts(pwm);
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
    int powered = 0;
    board_init();
    board_servo_init(); /* 比较值 0：无脉冲，舵机脱力 */
    board_usb_init();
    diag_str("\r\nservo-test: s<deg> / x\r\n");
    for (;;) {
        board_watchdog_feed();
        /* USB 枚举成功后才给舵机供电（PC3） */
        if (!powered && board_usb_configured()) {
            board_power_set(BOARD_PWR_SERVO, 1);
            powered = 1;
            diag_str("usb configured, servo rail on\r\n");
        }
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
#endif /* BOARD_USB_TEST */

#else /* 正式台架固件 */

/* 上电时序：按键才上电；传感器/外设先上电，执行器(电机/舵机)最后上电。 */
enum { PW_OFF = 0, PW_WAIT_PI = 1, PW_ACTUATOR = 2 };

/* 按键消抖：稳定 30ms 才判定（低电平 = 按下）。 */
static uint8_t btn_debounced(void) {
    static uint32_t last_change = 0;
    static uint8_t last_raw = 0, stable = 0;
    uint8_t raw = board_button_pressed();
    if (raw != last_raw) {
        last_raw = raw;
        last_change = board_micros();
    } else if ((uint32_t)(board_micros() - last_change) >= 30000u) {
        stable = raw;
    }
    return stable;
}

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

int main(void) {
    Safety safety;
    WireParser parser;
    WireFrame in, out;
    MPU6050 imu;
    uint32_t now, last_status = 0, loop_start, last_rx = 0;
    uint16_t fault, tx_seq = 0;
    uint8_t byte, caps, pw_stage = PW_OFF, btn = 0, btn_prev = 0;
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
    board_servo_init(); /* 比较值 0：无脉冲；仅舵机模块使能时配置 TIM8/PC6 */
#endif
    safety_init(&safety, board_boot_id());
    if (!board_boot_id())
        safety_fault(&safety, FAULT_PLATFORM);
    /* CAN2 外设寄存器初始化不依赖外部供电，上电即做（CAN2 与 CAN1 共享时钟，
     * 先一起使能时钟再初始化 CAN2）。失败则锁 FAULT，执行器不会上电。 */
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
            if (wire_feed(&parser, byte, &in))
                safety_receive(&safety, &in, board_micros(), board_live_faults());
        }
#if BOARD_CAN_SCHED_ENABLE
        /* 只读轮询在故障后停止，避免持续重发把总线拖进 bus-off。 */
        if (!safety.faults)
            can_service(&sched, &safety);
#endif
        /* ---- 上电时序状态机 ---- */
        btn = btn_debounced();
        if (pw_stage == PW_OFF) {
            if (btn && !btn_prev) {
                /* 先给传感器/外设上电，再初始化依赖供电的 IMU 芯片与编码器 */
                board_power_set(BOARD_PWR_AUX, 1);
                /* 编码器是纯输入，定时器只计数、不驱动外部器件；放在 AUX 上电之后清零 CNT，
                 * 让计数零点对应编码器已经供电的时刻。 */
                board_encoder_init();
#if BOARD_IMU_ENABLE
                mpu6050_init(&imu, board_imu_bus(), 0x68, board_micros());
#endif
                pw_stage = PW_WAIT_PI;
            }
        } else if (pw_stage == PW_WAIT_PI) {
            /* 等 Pi 就绪握手(HELLO 使 safety 进入 READY)后再给执行器上电 */
            if (safety.state == SAFE_READY) {
                board_power_set(BOARD_PWR_ACTUATORS, 1);
                pw_stage = PW_ACTUATOR;
            }
        }
        /* 故障/失联：立即断执行器电源（比赛停机=退赛，不自动恢复上电）。
         * 真正的死机/复位由 IWDG 复位兜底：复位后引脚浮空，开关电路下拉默认断电。 */
        if (safety.faults)
            board_power_set(BOARD_PWR_ACTUATORS, 0);
        btn_prev = btn;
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
