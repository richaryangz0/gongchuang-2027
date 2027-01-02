#include "board.h"
#include "stm32f4xx.h"
#include "safety.h"
#include "servo.h"
#include <string.h>
#if BOARD_UART_LOG
#include "uart_log.h"
extern volatile uint32_t usb_isr_count;
#endif
#if BOARD_USB_ENABLE
#include "usb_core.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc_core.h"
#include "usbd_cdc_vcp.h"
#include "usbd_usr.h"
USB_OTG_CORE_HANDLE USB_OTG_dev; /* OTG_FS_IRQHandler 也要访问 */
#endif
#define RX_SIZE 512u
#define MOTOR_CAN CAN1
#define MOTOR_CAN_FILTER_BANK 0u
#if !BOARD_USB_ENABLE
static volatile uint16_t rx_head, rx_tail, rx_fault;
static uint8_t rx_buffer[RX_SIZE];
static uint32_t tx_started_us;
#endif
static uint8_t tx_buffer[WIRE_MAX_FRAME];
static uint32_t boot_id;
static uint8_t tx_failed;
static volatile uint32_t us_high; /* TIM6 溢出次数（高 16 位），扩展成 32 位微秒 */
/* 时基：TIM6 基本定时器 1MHz。16 位 CNT 每 65.5ms 溢出一次，由溢出中断把
 * 高 16 位累加到 us_high，合成 32 位微秒（语义与原 TIM5 32 位时基一致）。
 * 关中断读，并结算已发生但中断尚未处理的溢出，避免读到回绕瞬间的错值。 */
uint32_t board_micros(void) {
    uint32_t primask = __get_PRIMASK();
    uint32_t hi, cnt;
    __disable_irq();
    do {
        if (TIM6->SR & TIM_SR_UIF) {
            TIM6->SR = (uint16_t)~TIM_SR_UIF;
            us_high++;
        }
        hi = us_high;
        cnt = TIM6->CNT;
    } while (TIM6->SR & TIM_SR_UIF);
    __set_PRIMASK(primask);
    return (hi << 16) | cnt;
}
void TIM6_DAC_IRQHandler(void) {
    if (TIM6->SR & TIM_SR_UIF) {
        TIM6->SR = (uint16_t)~TIM_SR_UIF;
        us_high++;
    }
}
/* 把一组引脚配成「复用功能」（AF = Alternate Function，即把引脚交给某个外设用）。
 * F407 与 F103 的关键差异（你从 103 转过来最容易懵的地方）：
 *   - F103：用 GPIO_PinRemapConfig() 做「重映射」，只能整组脚在少数几种映射里选；
 *   - F407：用 GPIO_PinAFConfig() 给每根脚单独指定「复用编号 AF0~AF15」，
 *           一根脚能连到多个外设，灵活得多（例如 PA0 既可是 TIM5_CH1 也可是 TIM2_CH1）。
 * first/last 是这组脚里第一根和最后一根的引脚编号（0..15），AF 相同时成对配置。
 * 例：gpio_af(GPIOB, GPIO_Pin_8|GPIO_Pin_9, GPIO_AF_CAN1, 8, 9) = 把 PB8/PB9 配成 CAN1。 */
static void gpio_af(GPIO_TypeDef *port, uint16_t pins, uint8_t af, uint8_t first, uint8_t last) {
    GPIO_InitTypeDef g;
    GPIO_StructInit(&g);
    g.GPIO_Pin = pins;
    g.GPIO_Mode = GPIO_Mode_AF;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(port, &g);
    GPIO_PinAFConfig(port, first, af);
    GPIO_PinAFConfig(port, last, af);
}
#if BOARD_ENC_ENABLE
/* ---- 编码器接口模式：TI1 与 TI2 双沿都计数 = A/B 正交四倍频 ----
 * 滤波 3 档（84MHz 采样窗内数拍），对 2MHz 上限的编码器信号余量充足，
 * 可滤掉长线引入的窄毛刺；同时不会吃掉 11.2kHz@0.5m/s 的正常边沿。 */
static void encoder_timer(TIM_TypeDef *tim, uint32_t period) {
    TIM_TimeBaseInitTypeDef t;
    TIM_ICInitTypeDef ic;
    TIM_TimeBaseStructInit(&t);
    t.TIM_Prescaler = 0; /* 每个有效边沿都计数，不再分频 */
    t.TIM_Period = period;
    TIM_TimeBaseInit(tim, &t);
    TIM_EncoderInterfaceConfig(tim, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_ICStructInit(&ic);
    ic.TIM_ICPolarity = TIM_ICPolarity_Rising;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter = 3;
    ic.TIM_Channel = TIM_Channel_1;
    TIM_ICInit(tim, &ic);
    ic.TIM_Channel = TIM_Channel_2;
    TIM_ICInit(tim, &ic);
    TIM_SetCounter(tim, 0);
    TIM_Cmd(tim, ENABLE);
}
#endif
void board_encoder_init(void) {
#if BOARD_ENC_ENABLE
    GPIO_InitTypeDef g;
    EXTI_InitTypeDef e;
    NVIC_InitTypeDef n;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB |
                               RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD,
                           ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM5, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
    gpio_af(BOARD_ENC1_PORT, BOARD_ENC1_PINS, BOARD_ENC1_AF, 4, 5);
    gpio_af(BOARD_ENC2_PORT, BOARD_ENC2_PINS, BOARD_ENC2_AF, 0, 1);
    encoder_timer(BOARD_ENC1_TIM, BOARD_ENC1_MASK);
    encoder_timer(BOARD_ENC2_TIM, BOARD_ENC2_MASK);
    /* Z 相：外部中断（每转 1 个脉冲），输入上拉、下降沿触发（极性未标定）。
     * F407 vs F103：选「外部中断用哪根脚」——
     *   F103 写 AFIO->EXTICR 寄存器；F407 改用 SYSCFG_EXTILineConfig()。 */
    GPIO_StructInit(&g);
    g.GPIO_Pin = BOARD_ENC1_Z_PIN;
    g.GPIO_Mode = GPIO_Mode_IN;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(BOARD_ENC1_Z_PORT, &g);
    GPIO_StructInit(&g);
    g.GPIO_Pin = BOARD_ENC2_Z_PIN;
    g.GPIO_Mode = GPIO_Mode_IN;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(BOARD_ENC2_Z_PORT, &g);
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOD, EXTI_PinSource0);
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOC, EXTI_PinSource1);
    EXTI_StructInit(&e);
    e.EXTI_Line = EXTI_Line0;
    e.EXTI_Mode = EXTI_Mode_Interrupt;
    e.EXTI_Trigger = EXTI_Trigger_Falling;
    e.EXTI_LineCmd = ENABLE;
    EXTI_Init(&e);
    e.EXTI_Line = EXTI_Line1;
    EXTI_Init(&e);
    n.NVIC_IRQChannel = EXTI0_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
    n.NVIC_IRQChannel = EXTI1_IRQn;
    NVIC_Init(&n);
#endif
}
uint32_t board_encoder_raw(int index) {
#if BOARD_ENC_ENABLE
    /* 直接读 CNT：ENC1=16 位 TIM3、ENC2=32 位 TIM5，配合 board_encoder_mask 解回绕。 */
    return index ? (BOARD_ENC2_TIM->CNT & BOARD_ENC2_MASK) : (BOARD_ENC1_TIM->CNT & BOARD_ENC1_MASK);
#else
    (void)index;
    return 0;
#endif
}
uint32_t board_encoder_mask(int index) {
#if BOARD_ENC_ENABLE
    return index ? BOARD_ENC2_MASK : BOARD_ENC1_MASK;
#else
    (void)index;
    return 0;
#endif
}
static volatile uint32_t enc_z_count[2];
uint32_t board_encoder_z(int index) {
#if BOARD_ENC_ENABLE
    return enc_z_count[index ? 1 : 0];
#else
    (void)index;
    return 0;
#endif
}
void EXTI0_IRQHandler(void) { /* 编码器 1 Z 相（PD0） */
    if (EXTI_GetITStatus(EXTI_Line0) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line0);
        enc_z_count[0]++;
    }
}
void EXTI1_IRQHandler(void) { /* 编码器 2 Z 相（PC1） */
    if (EXTI_GetITStatus(EXTI_Line1) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line1);
        enc_z_count[1]++;
    }
}
#if BOARD_SERVO_ENABLE
/* ---- 舵机 PWM：TIM2 三通道，50Hz / 0.5–2.5ms ----
 * CH1=PA15（云台）、CH2=PB3（夹爪）、CH3=PB10（后转盘），全 270° 舵机。
 * 计数时钟目标 500kHz（每计数 2µs），周期 10000 计数 = 20ms。
 * 分频按 RCC 实际时钟运行时计算：即使 HSE 起振失败掉回 HSI，PWM 频率仍正确。
 * TIM2 是通用定时器，不需要 TIM_CtrlPWMOutputs（那是 TIM1/TIM8 高级定时器）。 */
static void servo_oc_init(uint16_t channel) {
    TIM_OCInitTypeDef oc;
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 0; /* 0 = 不输出脉冲：舵机脱力，收到指令才动 */
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    if (channel == TIM_Channel_1)
        TIM_OC1Init(BOARD_SERVO_TIM, &oc);
    else if (channel == TIM_Channel_2)
        TIM_OC2Init(BOARD_SERVO_TIM, &oc);
    else
        TIM_OC3Init(BOARD_SERVO_TIM, &oc);
}
void board_servo_init(void) {
    RCC_ClocksTypeDef c;
    TIM_TimeBaseInitTypeDef t;
    uint32_t timclk;
#if BOARD_DUAL_MODE
    if (boot_mode_role() != BOOT_BENCH)
        return;
#endif
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    gpio_af(BOARD_SERVO1_GPIO, BOARD_SERVO1_PIN, BOARD_SERVO1_AF, 15, 15);
    gpio_af(BOARD_SERVO2_GPIO, BOARD_SERVO2_PIN, BOARD_SERVO2_AF, 3, 3);
    gpio_af(BOARD_SERVO3_GPIO, BOARD_SERVO3_PIN, BOARD_SERVO3_AF, 10, 10);
    RCC_GetClocksFreq(&c);
    timclk = (c.PCLK1_Frequency == c.HCLK_Frequency) ? c.PCLK1_Frequency : 2u * c.PCLK1_Frequency;
    TIM_TimeBaseStructInit(&t);
    t.TIM_Prescaler = (uint16_t)((timclk / 500000u) - 1u); /* -> 500kHz */
    t.TIM_Period = SERVO_PERIOD_COUNTS - 1u;               /* 10000 计数 = 20ms */
    TIM_TimeBaseInit(BOARD_SERVO_TIM, &t);
    servo_oc_init(BOARD_SERVO1_CHANNEL);
    servo_oc_init(BOARD_SERVO2_CHANNEL);
    servo_oc_init(BOARD_SERVO3_CHANNEL);
    TIM_ARRPreloadConfig(BOARD_SERVO_TIM, ENABLE);
    TIM_Cmd(BOARD_SERVO_TIM, ENABLE);
}
void board_servo_set_counts(int channel, unsigned counts) {
#if BOARD_DUAL_MODE
    if (boot_mode_role() != BOOT_BENCH)
        return;
#endif
    if (counts > SERVO_MAX_COUNTS)
        counts = SERVO_MAX_COUNTS;
    if (channel == 0)
        TIM_SetCompare1(BOARD_SERVO_TIM, counts);
    else if (channel == 1)
        TIM_SetCompare2(BOARD_SERVO_TIM, counts);
    else
        TIM_SetCompare3(BOARD_SERVO_TIM, counts);
}
#endif
#if BOARD_BT_ENABLE
/* ---- 蓝牙 HC-05 V3（USART2 PA2 TX / PA3 RX + PC0=EN）----
 * 急停/遥控附加通道：模块作透明串口从机，对端（手机/电脑）主动连它。
 * RX 与 USART1 同套路：RXNE 中断 + 环形缓冲，错误标志只计数不恢复；
 * TX 阻塞发送，9600 下 1ms/字节，急停/遥控短报文可接受，正式协议若提速再改中断/DMA。
 * EN 脚（PC0）默认输出低 = 常规透传模式；拉高进 AT 命令模式（V3 动态切换，
 * 经典模块需 EN 高电平下重新上电，测试固件里用 en1+模块重新上电覆盖这种情况）。 */
#define BT_RX_SIZE 128u /* 2 的幂；9600 波特率下主循环轮询绰绰有余 */
static volatile uint16_t bt_rx_head, bt_rx_tail;
static volatile unsigned bt_rx_fault;
static uint8_t bt_rx_buffer[BT_RX_SIZE];

void board_bluetooth_init(void) {
    GPIO_InitTypeDef g;
    USART_InitTypeDef u;
    NVIC_InitTypeDef n;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE); /* F407：USART2 挂 APB1（F103 亦同） */
    gpio_af(BOARD_BT_PORT, BOARD_BT_PINS, BOARD_BT_AF, 2, 3);
    /* PC0 = EN 脚，推挽输出，默认低电平 → 常规透传模式（从机被动可连）。 */
    GPIO_StructInit(&g);
    g.GPIO_Pin = BOARD_BT_EN_PIN;
    g.GPIO_Mode = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    g.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(BOARD_BT_EN_PORT, &g);
    GPIO_ResetBits(BOARD_BT_EN_PORT, BOARD_BT_EN_PIN);
    USART_StructInit(&u);
    u.USART_BaudRate = BOARD_BT_BAUD;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &u);
    n.NVIC_IRQChannel = USART2_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 2; /* 低于日志口 USART1(1)：9600 慢速不抢中断 */
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_ERR, ENABLE);
    USART_Cmd(USART2, ENABLE);
}
void USART2_IRQHandler(void) {
    uint32_t sr = USART2->SR;
    uint8_t byte;
    uint16_t next;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        byte = (uint8_t)USART2->DR; /* 读 DR 同时清 RXNE 与错误标志 */
        if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
            bt_rx_fault++;
            return;
        }
        next = (uint16_t)((bt_rx_head + 1u) & (BT_RX_SIZE - 1u));
        if (next == bt_rx_tail) {
            bt_rx_fault++;
            return;
        }
        bt_rx_buffer[bt_rx_head] = byte;
        __DMB();
        bt_rx_head = next;
    }
}
int board_bt_rx_byte(uint8_t *byte) {
    if (bt_rx_tail == bt_rx_head)
        return 0;
    *byte = bt_rx_buffer[bt_rx_tail];
    __DMB();
    bt_rx_tail = (uint16_t)((bt_rx_tail + 1u) & (BT_RX_SIZE - 1u));
    return 1;
}
unsigned board_bt_take_rx_fault(void) {
    unsigned f = bt_rx_fault;
    bt_rx_fault = 0;
    return f;
}
void board_bt_tx_bytes(const char *data, unsigned len) {
    unsigned i;
    for (i = 0; i < len; i++) {
        while (!(USART2->SR & USART_SR_TXE)) {
        }
        USART2->DR = (uint8_t)data[i];
    }
}
void board_bt_tx_str(const char *s) { board_bt_tx_bytes(s, (unsigned)strlen(s)); }
void board_bt_set_en(int high) {
    if (high)
        GPIO_SetBits(BOARD_BT_EN_PORT, BOARD_BT_EN_PIN);
    else
        GPIO_ResetBits(BOARD_BT_EN_PORT, BOARD_BT_EN_PIN);
}
void board_bt_set_baud(uint32_t baud) {
    USART_InitTypeDef u;
    USART_Cmd(USART2, DISABLE);
    USART_StructInit(&u);
    u.USART_BaudRate = baud;
    u.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &u); /* 内部按 APB1 时钟重算 BRR */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART2, USART_IT_ERR, ENABLE);
    USART_Cmd(USART2, ENABLE);
}
#endif /* BOARD_BT_ENABLE */

#if BOARD_LCD_ENABLE
/* ---- 屏幕（UART4 PC10=TX / PC11=RX，AF8，9600-8-N-1，纯输出）----
 * 本链路只配置 TX。LCD 状态机按 TXE 拆字节发送，不在主循环等待串口。 */
void board_lcd_init(void) {
    USART_InitTypeDef u;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE); /* F407：UART4 挂 APB1 */
    gpio_af(BOARD_LCD_PORT, BOARD_LCD_PINS, BOARD_LCD_AF, 10, 11);
    USART_StructInit(&u);
    u.USART_BaudRate = BOARD_LCD_BAUD;
    u.USART_Mode = USART_Mode_Tx; /* 只发不收 */
    USART_Init(BOARD_LCD_UART, &u);
    USART_Cmd(BOARD_LCD_UART, ENABLE);
}
int board_lcd_try_write(uint8_t byte) {
    if (!(BOARD_LCD_UART->SR & USART_SR_TXE))
        return 0;
    BOARD_LCD_UART->DR = byte;
    return 1;
}
int board_lcd_tx_idle(void) {
    return (BOARD_LCD_UART->SR & USART_SR_TC) != 0u;
}
#endif /* BOARD_LCD_ENABLE */

void board_init(void) {
    RCC_ClocksTypeDef c;
    TIM_TimeBaseInitTypeDef t;
    USART_InitTypeDef u;
    NVIC_InitTypeDef n;
    uint32_t start;
    SystemCoreClockUpdate();
    RCC_GetClocksFreq(&c);
    /* 时基：TIM6 基本定时器 1MHz（溢出中断扩展 32 位微秒，见 board_micros）。
     * 32 位定时器 TIM2/TIM5 已分给舵机/编码器 2，故改用 TIM6+溢出。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM6, ENABLE);
    TIM_TimeBaseStructInit(&t);
    t.TIM_Prescaler = (uint16_t)(((c.PCLK1_Frequency == c.HCLK_Frequency ? c.PCLK1_Frequency
                                                                         : 2u * c.PCLK1_Frequency) /
                                  1000000u) -
                                 1u);
    t.TIM_Period = 0xFFFFu;
    TIM_TimeBaseInit(TIM6, &t);
    TIM_ITConfig(TIM6, TIM_IT_Update, ENABLE);
    n.NVIC_IRQChannel = TIM6_DAC_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 0;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
    TIM_Cmd(TIM6, ENABLE);
    RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_RNG, ENABLE);
    RNG_Cmd(ENABLE);
    start = board_micros();
    while (RNG_GetFlagStatus(RNG_FLAG_DRDY) == RESET &&
           (uint32_t)(board_micros() - start) < 2000u) {
    }
    if (RNG_GetFlagStatus(RNG_FLAG_DRDY) != RESET && RNG_GetFlagStatus(RNG_FLAG_CECS) == RESET &&
        RNG_GetFlagStatus(RNG_FLAG_SECS) == RESET)
        boot_id = RNG_GetRandomNumber();
    RNG_Cmd(DISABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
#if BOARD_USB_ENABLE
    gpio_af(GPIOA, GPIO_Pin_9, GPIO_AF_USART1, 9, 9); /* PA10 保持复位输入，RE=0。 */
#else
    gpio_af(GPIOA, GPIO_Pin_9 | GPIO_Pin_10, GPIO_AF_USART1, 9, 10);
#endif
    USART_StructInit(&u);
    u.USART_BaudRate = 921600;
#if BOARD_USB_ENABLE
    u.USART_Mode = USART_Mode_Tx; /* USB 配置下 USART1 只保留文本诊断 TX。 */
#endif
    USART_Init(USART1, &u);
#if !BOARD_USB_ENABLE || BOARD_UART_LOG
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);
#endif
#if !BOARD_USB_ENABLE
    n.NVIC_IRQChannel = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART1, USART_IT_ERR, ENABLE);
#endif
    USART_Cmd(USART1, ENABLE);
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(99);
    IWDG_ReloadCounter();
    IWDG_Enable();
}
uint32_t board_boot_id(void) { return boot_id; }
#if BOARD_UART_LOG
static UartLog log_queue;

void board_log_write(const char *line) {
    (void)uart_log_push(&log_queue, boot_id, board_micros(), line);
}

/* USART1_TX = DMA2 Stream7 Channel4。无中断，无轮询等待，日志不参与平台故障判定。 */
static void log_dma_tick(uint32_t now) {
    const uint32_t errors = DMA_HISR_TEIF7 | DMA_HISR_DMEIF7 | DMA_HISR_FEIF7;
    const UartLogLine *line;
    uint32_t enabled, flags;
    UartLogAction action;
    if (!log_queue.count)
        return;
    enabled = DMA2_Stream7->CR & DMA_SxCR_EN;
    flags = DMA2->HISR;
    action = uart_log_step(&log_queue, now, enabled != 0, (flags & DMA_HISR_TCIF7) != 0,
                           (flags & errors) != 0);
    if (action == LOG_ABORT)
        DMA_Cmd(DMA2_Stream7, DISABLE);
    if (action != LOG_START)
        return;
    line = &log_queue.lines[log_queue.head];
    DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                  DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    DMA2_Stream7->CR = DMA_Channel_4 | DMA_DIR_MemoryToPeripheral | DMA_MemoryInc_Enable;
    DMA2_Stream7->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream7->M0AR = (uint32_t)line->data;
    DMA2_Stream7->NDTR = line->len;
    __DMB();
    DMA_Cmd(DMA2_Stream7, ENABLE);
}

int board_log_service(uint32_t now) {
    static uint32_t last;
    static int started;
    static char line[160];
    log_dma_tick(now);
    if (started && (uint32_t)(now - last) < 1000000u)
        return 0;
    started = 1;
    last = now;
    snprintf(line, sizeof(line),
             "uart role=%s usb=%u state=%u isr=%lu sysclk=%lu drop=%lu dmaerr=%lu",
#if BOARD_DUAL_MODE
             boot_mode_role() == BOOT_BENCH ? "bench" : "chassis",
#else
             BOARD_USB_TEST == 9 ? "bench" : (BOARD_CHASSIS_ENABLE ? "chassis" : "inputs"),
#endif
             (unsigned)board_usb_configured(), (unsigned)USB_OTG_dev.dev.device_status,
             (unsigned long)usb_isr_count, (unsigned long)SystemCoreClock,
             (unsigned long)log_queue.dropped, (unsigned long)log_queue.dma_errors);
    board_log_write(line);
    return 1;
}
#endif
#if !BOARD_USB_ENABLE
void USART1_IRQHandler(void) {
    uint32_t sr = USART1->SR;
    uint8_t byte;
    uint16_t next;
    if (sr & (USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
        byte = (uint8_t)USART1->DR;
        if (sr & (USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE)) {
            rx_fault = FAULT_RX;
            return;
        }
        next = (uint16_t)((rx_head + 1u) & (RX_SIZE - 1u));
        if (next == rx_tail) {
            rx_fault = FAULT_RX;
            return;
        }
        rx_buffer[rx_head] = byte;
        __DMB();
        rx_head = next;
    }
}
#endif
int board_rx_byte(uint8_t *byte) {
#if BOARD_USB_ENABLE
    return board_usb_configured() ? vcp_rx_byte(byte) : 0;
#else
    if (rx_tail == rx_head)
        return 0;
    *byte = rx_buffer[rx_tail];
    __DMB();
    rx_tail = (uint16_t)((rx_tail + 1u) & (RX_SIZE - 1u));
    return 1;
#endif
}
uint16_t board_take_rx_fault(void) {
#if BOARD_USB_ENABLE
    return vcp_take_rx_overrun() ? FAULT_RX : 0u;
#else
    uint16_t f;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    f = rx_fault;
    rx_fault = 0;
    if (f)
        rx_tail = rx_head;
    __set_PRIMASK(mask);
    return f;
#endif
}
uint16_t board_live_faults(void) {
    uint16_t fault = (!boot_id || tx_failed) ? FAULT_PLATFORM : 0u;
#if BOARD_USB_ENABLE
    if (vcp_rx_overrun_pending())
        fault |= FAULT_RX;
#else
    fault |= rx_fault;
#endif
    return fault;
}
int board_tx(const WireFrame *f) {
    size_t len;
#if BOARD_USB_ENABLE
    /* 等待 USB 枚举不构成平台故障，也不启动 USART1 备用链路。 */
    if (!board_usb_configured())
        return 0;
    len = wire_encode(tx_buffer, f);
    if (!len) {
        tx_failed = 1;
        return -1;
    }
    vcp_tx_push(tx_buffer, (uint32_t)len);
    return 1;
#else
    DMA_InitTypeDef d;
    if (DMA_GetCmdStatus(DMA2_Stream7) != DISABLE) {
        if ((uint32_t)(board_micros() - tx_started_us) < 2000u)
            return 0;
        DMA_Cmd(DMA2_Stream7, DISABLE);
        tx_failed = 1;
        return -1;
    }
    if (DMA_GetFlagStatus(DMA2_Stream7, DMA_FLAG_TEIF7 | DMA_FLAG_DMEIF7 | DMA_FLAG_FEIF7) != RESET) {
        tx_failed = 1;
        return -1;
    }
    DMA_ClearFlag(DMA2_Stream7, DMA_FLAG_TCIF7 | DMA_FLAG_HTIF7 | DMA_FLAG_TEIF7 | DMA_FLAG_DMEIF7 |
                                    DMA_FLAG_FEIF7);
    len = wire_encode(tx_buffer, f);
    if (!len) {
        tx_failed = 1;
        return -1;
    }
    DMA_StructInit(&d);
    d.DMA_Channel = DMA_Channel_4;
    d.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    d.DMA_Memory0BaseAddr = (uint32_t)tx_buffer;
    d.DMA_DIR = DMA_DIR_MemoryToPeripheral;
    d.DMA_BufferSize = (uint32_t)len;
    d.DMA_MemoryInc = DMA_MemoryInc_Enable;
    d.DMA_Mode = DMA_Mode_Normal;
    d.DMA_Priority = DMA_Priority_High;
    DMA_Init(DMA2_Stream7, &d);
    tx_started_us = board_micros();
    DMA_Cmd(DMA2_Stream7, ENABLE);
    return 1;
#endif
}
void board_watchdog_feed(void) { IWDG_ReloadCounter(); }
#if BOARD_USB_ENABLE
void board_usb_init(void) {
    /* TIM5 时基（延时用）已由 board_init 使能；枚举时钟 48MHz 来自 PLL Q=7。
     * USBD_Init 内部经 USB_OTG_BSP_Init 完成 GPIO/时钟/NVIC。 */
    USBD_Init(&USB_OTG_dev, USB_OTG_FS_CORE_ID, &USR_desc, &USBD_CDC_cb, &USR_cb);
}
#endif
/* ---- 硬件 I2C1（PB6=SCL / PB7=SDA，AF4）----
 * IMU660RA（ICM-42605）地址由驱动探测（0x18/0x19/0x68/0x69）。标准模式 100kHz。
 * 初始化用 SPL 算 CCR/TRISE；传输用寄存器级实现并带 3ms 超时（与旧软件 I2C 一致）。 */
#define I2C_TIMEOUT_US 3000u
#define I2C1_TRANSFER_ERRORS (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)
#define I2C1_SCL GPIO_Pin_6
#define I2C1_SDA GPIO_Pin_7
#define I2C1_PINS (I2C1_SCL | I2C1_SDA)
static uint8_t i2c1_needs_reset;
static void i2c1_configure(void);
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
static uint16_t i2c1_waiting_for;
static uint8_t i2c1_address_byte, i2c1_rx_left;
static uint32_t i2c1_berr_cleared, i2c1_read_retries;
static uint32_t i2c1_arlo_retries, i2c1_arlo_recovered;
static uint32_t i2c1_clear_attempts, i2c1_clear_ok;
static BoardImuFault imu_fault;
const BoardImuFault *board_imu_last_fault(void) { return &imu_fault; }
uint8_t board_imu_line_levels(void) { return (uint8_t)((GPIOB->IDR >> 6) & 3u); }
uint32_t board_imu_berr_cleared(void) { return i2c1_berr_cleared; }
uint32_t board_imu_read_retries(void) { return i2c1_read_retries; }
uint32_t board_imu_arlo_retries(void) { return i2c1_arlo_retries; }
uint32_t board_imu_arlo_recovered(void) { return i2c1_arlo_recovered; }
uint32_t board_imu_clear_attempts(void) { return i2c1_clear_attempts; }
uint32_t board_imu_clear_ok(void) { return i2c1_clear_ok; }
#endif

static int i2c1_wait_sr1(uint32_t flag) {
    uint32_t t = board_micros();
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    i2c1_waiting_for = (uint16_t)flag;
#endif
    for (;;) {
        uint32_t sr1 = I2C1->SR1;
        if (sr1 & (I2C1_TRANSFER_ERRORS & ~I2C_SR1_BERR))
            return 0;
        /* ES0182 §2.10.1: controller transfers may continue with a spurious
         * BERR. Clear it and still require the expected event before timeout. */
        if (sr1 & I2C_SR1_BERR) {
            I2C1->SR1 = (uint16_t)~I2C_SR1_BERR;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
            ++i2c1_berr_cleared;
#endif
        }
        if (sr1 & flag)
            return 1;
        if ((uint32_t)(board_micros() - t) >= I2C_TIMEOUT_US)
            return 0;
    }
}
static int i2c1_start(void) {
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_START;
    return i2c1_wait_sr1(I2C_SR1_SB);
}
/* rx_len=0 for transmitter. With ADDR set the peripheral stretches SCL,
 * so select the receiver's last-byte ACK policy before releasing ADDR. */
static int i2c1_addr(uint8_t addr, uint8_t rx_len) {
    uint32_t mask;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    i2c1_address_byte = addr;
    i2c1_rx_left = rx_len;
#endif
    I2C1->DR = addr;
    if (!i2c1_wait_sr1(I2C_SR1_ADDR))
        return 0;
    mask = __get_PRIMASK();
    __disable_irq();
    if (rx_len == 1u || rx_len == 2u)
        I2C1->CR1 &= (uint16_t)~I2C_CR1_ACK;
    if (rx_len == 2u)
        I2C1->CR1 |= I2C_CR1_POS;
    (void)I2C1->SR2;
    if (rx_len == 1u)
        I2C1->CR1 |= I2C_CR1_STOP;
    __set_PRIMASK(mask);
    return 1;
}
static int i2c1_send(uint8_t b) {
    if (!i2c1_wait_sr1(I2C_SR1_TXE))
        return 0;
    I2C1->DR = b;
    return i2c1_wait_sr1(I2C_SR1_BTF);
}
static void i2c1_stop(void) {
    I2C1->CR1 |= I2C_CR1_STOP;
}
static int i2c1_abort(void) {
    uint32_t sr1 = I2C1->SR1;
    uint32_t sr2 = I2C1->SR2;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    imu_fault.wait_flag = i2c1_waiting_for;
    imu_fault.sr1 = (uint16_t)sr1;
    imu_fault.sr2 = (uint16_t)sr2;
    imu_fault.lines = board_imu_line_levels();
    imu_fault.address_byte = i2c1_address_byte;
    imu_fault.rx_left = i2c1_rx_left;
#endif
    /* 只有仍拥有总线时才发 STOP。不要让本次故障状态污染下次事务。 */
    if ((sr2 & I2C_SR2_MSL) && !(sr1 & I2C_SR1_ARLO))
        i2c1_stop();
    I2C1->SR1 = (uint16_t)~I2C1_TRANSFER_ERRORS;
    i2c1_needs_reset = 1;
    return 0;
}
static void i2c1_pin_mode(GPIOMode_TypeDef mode) {
    GPIO_InitTypeDef g;
    GPIO_StructInit(&g);
    g.GPIO_Pin = I2C1_PINS;
    g.GPIO_Mode = mode;
    g.GPIO_OType = GPIO_OType_OD;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &g);
}
static void i2c1_delay_half_clock(void) {
    uint32_t start = board_micros();
    while ((uint32_t)(board_micros() - start) < 6u) {
    }
}
static int i2c1_wait_scl_high(void) {
    uint32_t start = board_micros();
    while (!(GPIOB->IDR & I2C1_SCL)) {
        if ((uint32_t)(board_micros() - start) >= 100u)
            return 0;
    }
    return 1;
}
static void i2c1_reset(void) {
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_I2C1, ENABLE);
    RCC_APB1PeriphResetCmd(RCC_APB1Periph_I2C1, DISABLE);
    i2c1_configure();
}
/* UM10204 bus clear for the dedicated MPU bus, with SDA released throughout
 * the clock pulses. Only start when SCL is high and SDA is still low. */
static int i2c1_clear_bus(void) {
    unsigned pulse;
    int scl_high, released;
    if ((GPIOB->IDR & I2C1_PINS) != I2C1_SCL)
        return 0;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    ++i2c1_clear_attempts;
#endif
    I2C_Cmd(I2C1, DISABLE);
    GPIO_SetBits(GPIOB, I2C1_PINS); /* Preload released outputs before switching modes. */
    i2c1_pin_mode(GPIO_Mode_OUT);
    scl_high = i2c1_wait_scl_high();
    for (pulse = 0; pulse < 9u && scl_high && !(GPIOB->IDR & I2C1_SDA); ++pulse) {
        GPIO_ResetBits(GPIOB, I2C1_SCL);
        i2c1_delay_half_clock();
        GPIO_SetBits(GPIOB, I2C1_SCL);
        scl_high = i2c1_wait_scl_high();
        i2c1_delay_half_clock();
    }
    if (scl_high && (GPIOB->IDR & I2C1_SDA)) {
        /* Form STOP: pull SDA low with SCL low, then release SCL before SDA. */
        GPIO_ResetBits(GPIOB, I2C1_SCL);
        i2c1_delay_half_clock();
        GPIO_ResetBits(GPIOB, I2C1_SDA);
        i2c1_delay_half_clock();
        GPIO_SetBits(GPIOB, I2C1_SCL);
        scl_high = i2c1_wait_scl_high();
        i2c1_delay_half_clock();
    }
    GPIO_SetBits(GPIOB, I2C1_PINS);
    i2c1_delay_half_clock();
    released = scl_high && (GPIOB->IDR & I2C1_PINS) == I2C1_PINS;
    i2c1_pin_mode(GPIO_Mode_AF);
    i2c1_reset();
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    if (released)
        ++i2c1_clear_ok;
#endif
    return released;
}
static int i2c1_bus_idle(void) {
    return !(I2C1->SR2 & I2C_SR2_BUSY) &&
           (GPIOB->IDR & I2C1_PINS) == I2C1_PINS;
}
static int i2c1_prepare(int passive_retry) {
    uint32_t start;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    i2c1_waiting_for = 0; /* No SR1 event yet: waiting for an idle bus. */
    i2c1_address_byte = i2c1_rx_left = 0;
#endif
    if (passive_retry && !i2c1_bus_idle())
        return i2c1_abort();
    if (i2c1_needs_reset) {
        i2c1_reset();
        i2c1_needs_reset = 0;
    }
    if (passive_retry) {
        if (!i2c1_bus_idle())
            return i2c1_abort();
    } else {
        start = board_micros();
        while (I2C1->SR2 & I2C_SR2_BUSY) {
            if ((uint32_t)(board_micros() - start) >= I2C_TIMEOUT_US) {
                if (!i2c1_clear_bus() || (I2C1->SR2 & I2C_SR2_BUSY))
                    return i2c1_abort();
                break;
            }
        }
    }
    I2C1->CR1 &= (uint16_t)~I2C_CR1_POS;
    return 1;
}
enum { I2C1_RETRY_NACK = -1, I2C1_RETRY_ARLO = -2 };
/* Only retry flagged errors before any read payload was received. */
static int i2c1_read_error(int allow_arlo) {
    uint32_t error = I2C1->SR1 & I2C1_TRANSFER_ERRORS;
    (void)i2c1_abort();
    if (error == I2C_SR1_AF)
        return I2C1_RETRY_NACK;
    if (allow_arlo && error == I2C_SR1_ARLO)
        return I2C1_RETRY_ARLO;
    return 0;
}
static int i2c1_read_register(uint8_t address, uint8_t reg, uint8_t *p, uint8_t n,
                              int passive_retry) {
    if (!i2c1_prepare(passive_retry))
        return 0;
    if (!i2c1_start())
        return i2c1_abort();
    if (!i2c1_addr((uint8_t)(address << 1), 0))
        return i2c1_read_error(0);
    if (!i2c1_send(reg)) {
        /* 寄存器指针还没发出去，payload 未开始：读操作无副作用，单次重试安全。
         * 芯片无关——读失败时从机没收到任何地址/指针，不会有清状态副作用。 */
        return i2c1_read_error(1);
    }
    if (!i2c1_start())
        return i2c1_abort();
    if (!i2c1_addr((uint8_t)((address << 1) | 1u), n))
        return i2c1_read_error(0);
    if (n == 1u) {
        if (!i2c1_wait_sr1(I2C_SR1_RXNE))
            return i2c1_abort();
        p[0] = (uint8_t)I2C1->DR;
        return 1;
    }
    while (n > 3u) {
        if (!i2c1_wait_sr1(I2C_SR1_RXNE))
            return i2c1_abort();
        *p++ = (uint8_t)I2C1->DR;
        --n;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
        i2c1_rx_left = n;
#endif
    }
    if (n == 3u) {
        if (!i2c1_wait_sr1(I2C_SR1_BTF))
            return i2c1_abort();
        I2C1->CR1 &= (uint16_t)~I2C_CR1_ACK;
        *p++ = (uint8_t)I2C1->DR;
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
        i2c1_rx_left = 2u;
#endif
    }
    /* Both final bytes are buffered; STOP before releasing them. */
    if (!i2c1_wait_sr1(I2C_SR1_BTF))
        return i2c1_abort();
    i2c1_stop();
    *p++ = (uint8_t)I2C1->DR;
    *p = (uint8_t)I2C1->DR;
    return 1;
}
static int i2c1_wait_idle_after_arlo(void) {
    uint32_t start = board_micros(), idle_since = start;
    int idle = 0;
    for (;;) {
        uint32_t now = board_micros();
        if ((uint32_t)(now - start) >= I2C_TIMEOUT_US)
            return 0;
        /* Wait passively for BUSY to clear and both lines to remain high
         * for the standard-mode bus-free time. */
        if (!i2c1_bus_idle()) {
            idle = 0;
        } else if (!idle) {
            idle = 1;
            idle_since = now;
        } else if ((uint32_t)(now - idle_since) >= 5u) {
            return 1;
        }
    }
}
static int imu_read(void *ctx, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n) {
    int result, arlo;
    uint32_t started;
    (void)ctx;
    if (!n || !p)
        return 0;
    result = i2c1_read_register(address, reg, p, n, 0);
    if (result >= 0)
        return result;

    arlo = result == I2C1_RETRY_ARLO;
    if (arlo) {
        if (!i2c1_wait_idle_after_arlo())
            return 0;
    } else {
        /* Let STOP complete before resetting the peripheral. */
        started = board_micros();
        while (I2C1->CR1 & I2C_CR1_STOP) {
            if ((uint32_t)(board_micros() - started) >= I2C_TIMEOUT_US)
                return 0;
        }
    }
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    ++i2c1_read_retries;
    if (arlo)
        ++i2c1_arlo_retries;
#endif
    result = i2c1_read_register(address, reg, p, n, arlo);
#if BOARD_USB_TEST == 5 || BOARD_IMU_TRACE
    if (arlo && result > 0)
        ++i2c1_arlo_recovered;
#endif
    return result > 0;
}
static int imu_write(void *ctx, uint8_t address, uint8_t reg, uint8_t value) {
    (void)ctx;
    if (!i2c1_prepare(0))
        return 0;
    if (!i2c1_start() || !i2c1_addr((uint8_t)(address << 1), 0) || !i2c1_send(reg) || !i2c1_send(value))
        return i2c1_abort();
    i2c1_stop();
    return 1;
}
static void i2c1_configure(void) {
    I2C_InitTypeDef i;
    I2C_StructInit(&i);
    i.I2C_Mode = I2C_Mode_I2C;
    /* 2026-12-31 信号完整性实验：装车后 IMU 出现随机 SDA 被拉低 + BERR
     * （抓包 dt 17～28 s 不规律、canrx=0、失败点漂移在 ADDR/读中途/写指针），
     * 台架上 25 分钟才 1 次。先降速验证是否为边沿/上拉不足：50 kHz 下
     * 14 字节连读约 2.7 ms，仍小于 5 ms 采样周期。默认回到 100 kHz 前
     * 需确认失败率已由硬件上拉或走线解决。 */
#ifndef BOARD_IMU_I2C_KHZ
#define BOARD_IMU_I2C_KHZ 50
#endif
    i.I2C_ClockSpeed = (uint32_t)BOARD_IMU_I2C_KHZ * 1000u;
    i.I2C_DutyCycle = I2C_DutyCycle_2;
    i.I2C_OwnAddress1 = 0;
    i.I2C_Ack = I2C_Ack_Enable;
    i.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_Init(I2C1, &i);
    I2C_Cmd(I2C1, ENABLE);
}
Imu660RaBus board_imu_bus(void) {
    Imu660RaBus b;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C1, ENABLE);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_I2C1);
    i2c1_pin_mode(GPIO_Mode_AF);
    i2c1_configure();
    i2c1_needs_reset = 0;
    b.ctx = 0;
    b.read = imu_read;
    b.write = imu_write;
    return b;
}
static int can_send_data(uint32_t id, int extended, const uint8_t *p, uint8_t n) {
    CanTxMsg m;
    uint8_t mb;
    memset(&m, 0, sizeof(m));
    if (extended) {
        m.ExtId = id;
        m.IDE = CAN_Id_Extended;
    } else {
        m.StdId = id;
        m.IDE = CAN_Id_Standard;
    }
    m.RTR = CAN_RTR_Data;
    m.DLC = n;
    memcpy(m.Data, p, n);
    mb = CAN_Transmit(MOTOR_CAN, &m);
    return mb == CAN_TxStatus_NoMailBox ? -1 : mb;
}
#if BOARD_HAS_BENCH
/* 动作发送闸门：仅在显式授权后、且目标为机械臂 5/6 轴时允许发出动作帧。
 * 一次授权只覆盖一笔事务，调用方完成或中止后必须立即 disarm。 */
static int bench_action_gate;
int board_can_action_arm(uint8_t address) {
#if BOARD_DUAL_MODE
    if (boot_mode_role() != BOOT_BENCH)
        return 0;
#endif
    if (address != 5u && address != 6u)
        return 0;
    bench_action_gate = address;
    return 1;
}
void board_can_action_disarm(void) { bench_action_gate = 0; }
#endif
static int can_send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    (void)ctx;
#if BOARD_DUAL_MODE
    if (!boot_mode_allow_tx(id, bench_action_gate))
        return -1;
    return can_send_data(id, boot_mode_role() == BOOT_CHASSIS, p, n);
#elif BOARD_USB_TEST == 9
    /* 装车台架：只读走 board_can_probe_start；动作事务必须先经
     * board_can_action_arm() 授权，且只允许机械臂两轴（标准帧 5/6）。
     * 底盘四轮 1-4 在任何情况下都不接受动作帧。 */
    if ((uint32_t)bench_action_gate != id || (id != 5u && id != 6u)) {
        (void)p;
        (void)n;
        return -1;
    }
    return can_send_data(id, 0, p, n);
#elif BOARD_USB_TEST == 8
    return can_send_data(id, id >= 0x1000u, p, n);
#else
    return can_send_data(id, 1, p, n);
#endif
}
#if BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8 || BOARD_HAS_BENCH
uint32_t board_can_tsr(void) { return MOTOR_CAN->TSR; }
int board_can_probe_start(uint8_t address, int extended, uint8_t function) {
    PD42Request request;
#if BOARD_DUAL_MODE
    if (boot_mode_role() != BOOT_BENCH)
        return -1;
#endif
#if BOARD_HAS_BENCH
    /* 台架只读白名单：版本、0x23~0x32 的读参数组（相电流、母线电压、累计脉冲、转速、
     * 位置、误差、运行状态、堵转、使能、到位）、0x94 回零参数、0x96 回零状态。
     * 其余功能一律拒绝，避免把只读通道变成任意写入。 */
    if (!address || address > 6u || extended != (address <= 4u) ||
        !((function >= 0x23u && function <= 0x32u) || function == 0x20u || function == 0x94u || function == 0x96u))
        return -1;
#endif
    if (address > (extended ? 15u : 127u) || !pdxx_read_match(&request, address, function))
        return -1;
    CAN_ClearFlag(MOTOR_CAN, CAN_FLAG_LEC);
    return can_send_data(extended ? (0x1000u | address) : address, extended,
                         request.bytes, request.len);
}
#endif
static int can_poll(void *ctx, int mb) {
    uint8_t s;
    (void)ctx;
    s = CAN_TransmitStatus(MOTOR_CAN, (uint8_t)mb);
    if (CAN_GetFlagStatus(MOTOR_CAN, CAN_FLAG_BOF) != RESET || s == CAN_TxStatus_Failed)
        return -1;
    return s == CAN_TxStatus_Ok ? 1 : 0;
}
static void can_abort(void *ctx, int mb) {
    (void)ctx;
    CAN_CancelTransmit(MOTOR_CAN, (uint8_t)mb);
}
uint32_t board_can_esr(void) { return MOTOR_CAN->ESR; }
PD42Bus board_can_bus(void) {
    PD42Bus b;
    b.ctx = 0;
    b.send = can_send;
    b.poll = can_poll;
    b.abort = can_abort;
    return b;
}
static uint32_t can_rx_total;
uint32_t board_can_rx_count(void) { return can_rx_total; }
int board_can_read(uint32_t *id, int *extended, int *remote, uint8_t *data, uint8_t *len) {
    CanRxMsg m;
    if (CAN_GetFlagStatus(MOTOR_CAN, CAN_FLAG_BOF) != RESET)
        return -1; /* 总线关闭：无终端电阻/无对端 ACK 时会在反复重发后进入 */
    if (!CAN_MessagePending(MOTOR_CAN, CAN_FIFO0))
        return 0;
    CAN_Receive(MOTOR_CAN, CAN_FIFO0, &m);
    ++can_rx_total; /* IMU 抓包旁证：判断 I2C 失败是否与 CAN 接收中断同期 */
    *extended = m.IDE == CAN_Id_Extended;
    *remote = m.RTR != CAN_RTR_Data;
    *id = *extended ? m.ExtId : m.StdId;
    *len = m.DLC > 8u ? 8u : m.DLC;
    memcpy(data, m.Data, *len);
    return 1;
}
static int can_init_with_prescaler(uint16_t prescaler) {
    CAN_InitTypeDef c;
    CAN_FilterInitTypeDef f;
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    if (clocks.PCLK1_Frequency != 42000000u)
        return 0;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    /* CAN1（电机总线）：PB8=RX / PB9=TX。只用 CAN1 主控制器，滤波器组 0，
     * 不需要 CAN_SlaveStartBank（那是给 CAN2 从控制器切分滤波器组的）。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);
    gpio_af(GPIOB, GPIO_Pin_8 | GPIO_Pin_9, GPIO_AF_CAN1, 8, 9);
    CAN_StructInit(&c);
    c.CAN_Prescaler = prescaler;
    c.CAN_BS1 = CAN_BS1_10tq;
    c.CAN_BS2 = CAN_BS2_3tq;
    c.CAN_NART = ENABLE;
    c.CAN_ABOM = DISABLE;
    c.CAN_TXFP = ENABLE;
    if (CAN_Init(MOTOR_CAN, &c) != CAN_InitStatus_Success)
        return 0;
    memset(&f, 0, sizeof(f));
    f.CAN_FilterNumber = MOTOR_CAN_FILTER_BANK;
    f.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    f.CAN_FilterScale = CAN_FilterScale_32bit;
    f.CAN_FilterMode = CAN_FilterMode_IdMask;
    f.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&f);
    return 1;
}

int board_can_init(void) { return can_init_with_prescaler(6); }

#if BOARD_USB_TEST == 6 || BOARD_USB_TEST == 8
int board_can_probe_bitrate(unsigned kbps) {
    if (kbps != 125u && kbps != 250u && kbps != 500u && kbps != 1000u)
        return 0;
    /* 42 MHz APB1，1 + 10 + 3 = 14 TQ。只在诊断空闲态切换 407 本地波特率。 */
    CAN_DeInit(MOTOR_CAN);
    return can_init_with_prescaler((uint16_t)(3000u / kbps));
}
#endif
