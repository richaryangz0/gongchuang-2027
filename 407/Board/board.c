#include "board.h"
#include "stm32f4xx.h"
#include "safety.h"
#include "servo.h"
#include <string.h>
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
#define MOTOR_CAN CAN2
#define MOTOR_CAN_FILTER_BANK 14u
static volatile uint16_t rx_head, rx_tail, rx_fault;
static uint8_t rx_buffer[RX_SIZE], tx_buffer[WIRE_MAX_FRAME];
static uint32_t boot_id, tx_started_us;
static uint8_t tx_failed;
uint32_t board_micros(void) { return TIM5->CNT; }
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
void board_power_init(void) {
    GPIO_InitTypeDef g;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Pin = BOARD_PWR_ACTUATORS | BOARD_PWR_AUX;
    g.GPIO_Mode = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_ResetBits(BOARD_POWER_PORT, g.GPIO_Pin); /* 上电默认全低：执行器/外设断电 */
    GPIO_Init(BOARD_POWER_PORT, &g);
    GPIO_StructInit(&g);
    g.GPIO_Pin = BOARD_BTN_PIN;
    g.GPIO_Mode = GPIO_Mode_IN;
    g.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(BOARD_BTN_PORT, &g);
}
void board_power_set(uint16_t pins, int on) {
    if (on)
        GPIO_SetBits(BOARD_POWER_PORT, pins);
    else
        GPIO_ResetBits(BOARD_POWER_PORT, pins);
}
int board_button_pressed(void) {
    return GPIO_ReadInputDataBit(BOARD_BTN_PORT, BOARD_BTN_PIN) == Bit_RESET;
}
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
void board_encoder_init(void) {
#if BOARD_ENC_ENABLE
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);
    gpio_af(BOARD_ENC1_PORT, BOARD_ENC1_PINS, BOARD_ENC1_AF, 0, 1);
    gpio_af(BOARD_ENC2_PORT, BOARD_ENC2_PINS, BOARD_ENC2_AF, 6, 7);
    encoder_timer(BOARD_ENC1_TIM, BOARD_ENC1_MASK);
    encoder_timer(BOARD_ENC2_TIM, BOARD_ENC2_MASK);
#endif
}
uint32_t board_encoder_raw(int index) {
#if BOARD_ENC_ENABLE
    /* 直接读 CNT：16 位的 TIM4 高位是 0，配合 board_encoder_mask 交给 encoder_update 解回绕。 */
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
#if BOARD_SERVO_ENABLE
/* ---- 舵机 PWM：TIM8 通道 1（PC6），50Hz / 0.5–2.5ms ----
 * 计数时钟目标 500kHz（每计数 2µs），周期 10000 计数 = 20ms。
 * 分频按 RCC 实际时钟运行时计算（同 TIM5 时基做法）：即使 HSE 起振失败
 * 掉回 HSI，PWM 频率仍正确，只是系统变慢。
 * TIM8 是高级定时器，必须 TIM_CtrlPWMOutputs 打开主输出。 */
void board_servo_init(void) {
    RCC_ClocksTypeDef c;
    TIM_TimeBaseInitTypeDef t;
    TIM_OCInitTypeDef oc;
    uint32_t timclk;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM8, ENABLE);
    gpio_af(BOARD_SERVO1_GPIO, BOARD_SERVO1_PIN, BOARD_SERVO1_AF, 6, 6);
    RCC_GetClocksFreq(&c);
    timclk = (c.PCLK2_Frequency == c.HCLK_Frequency) ? c.PCLK2_Frequency : 2u * c.PCLK2_Frequency;
    TIM_TimeBaseStructInit(&t);
    t.TIM_Prescaler = (uint16_t)((timclk / 500000u) - 1u); /* -> 500kHz */
    t.TIM_Period = SERVO_PERIOD_COUNTS - 1u;               /* 10000 计数 = 20ms */
    TIM_TimeBaseInit(BOARD_SERVO_TIM, &t);
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = 0; /* 0 = 不输出脉冲：舵机脱力，收到指令才动 */
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(BOARD_SERVO_TIM, &oc);
    TIM_OC1PreloadConfig(BOARD_SERVO_TIM, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(BOARD_SERVO_TIM, ENABLE);
    TIM_Cmd(BOARD_SERVO_TIM, ENABLE);
    TIM_CtrlPWMOutputs(BOARD_SERVO_TIM, ENABLE); /* TIM1/TIM8 主输出开关 */
}
void board_servo_set_counts(unsigned counts) {
    if (counts > SERVO_MAX_COUNTS)
        counts = SERVO_MAX_COUNTS;
    TIM_SetCompare1(BOARD_SERVO_TIM, counts);
}
#endif
void board_init(void) {
    RCC_ClocksTypeDef c;
    TIM_TimeBaseInitTypeDef t;
    USART_InitTypeDef u;
    NVIC_InitTypeDef n;
    uint32_t start;
    SystemCoreClockUpdate();
    RCC_GetClocksFreq(&c);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM5, ENABLE);
    TIM_TimeBaseStructInit(&t);
    t.TIM_Prescaler = (uint16_t)(((c.PCLK1_Frequency == c.HCLK_Frequency ? c.PCLK1_Frequency
                                                                         : 2u * c.PCLK1_Frequency) /
                                  1000000u) -
                                 1u);
    t.TIM_Period = 0xffffffffu;
    TIM_TimeBaseInit(TIM5, &t);
    TIM_Cmd(TIM5, ENABLE);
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
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_DMA2, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
    gpio_af(GPIOA, GPIO_Pin_9 | GPIO_Pin_10, GPIO_AF_USART1, 9, 10);
    USART_StructInit(&u);
    u.USART_BaudRate = 921600;
    USART_Init(USART1, &u);
    n.NVIC_IRQChannel = USART1_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 1;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    USART_ITConfig(USART1, USART_IT_ERR, ENABLE);
    USART_Cmd(USART1, ENABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx, ENABLE);
    board_power_init(); /* 电源开关默认全低 + 启动按键输入上拉 */
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload(99);
    IWDG_ReloadCounter();
    IWDG_Enable();
}
uint32_t board_boot_id(void) { return boot_id; }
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
int board_rx_byte(uint8_t *byte) {
#if BOARD_USB_ENABLE
    /* 主链路：USB CDC。未枚举时（无 Pi / 台架只接串口）退回 USART1 环，
     * 保证 tools/f407_link.py 等台架工具在纯串口接线时仍可用。 */
    if (board_usb_configured())
        return vcp_rx_byte(byte);
#endif
    if (rx_tail == rx_head)
        return 0;
    *byte = rx_buffer[rx_tail];
    __DMB();
    rx_tail = (uint16_t)((rx_tail + 1u) & (RX_SIZE - 1u));
    return 1;
}
uint16_t board_take_rx_fault(void) {
    uint16_t f;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    f = rx_fault;
    rx_fault = 0;
    if (f)
        rx_tail = rx_head;
    __set_PRIMASK(mask);
    return f;
}
uint16_t board_live_faults(void) {
    /* A peripheral that has not been recovered cannot be cleared by a packet.
     * This bench profile requires reset after a platform/TX failure. */
    return (uint16_t)((!boot_id || tx_failed ? FAULT_PLATFORM : 0u) | rx_fault);
}
int board_tx(const WireFrame *f) {
    DMA_InitTypeDef d;
    size_t len;
#if BOARD_USB_ENABLE
    /* 主链路：USB CDC。枚举完成后不再往 USART1 写二进制帧（该口定位为日志）。
     * CDC IN 环由 core 的 SOF 回调按 64B/5ms 清空，容量余量约 8 倍。 */
    if (board_usb_configured()) {
        len = wire_encode(tx_buffer, f);
        if (!len) {
            tx_failed = 1;
            return -1;
        }
        vcp_tx_push(tx_buffer, (uint32_t)len);
        return 1;
    }
#endif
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
}
void board_watchdog_feed(void) { IWDG_ReloadCounter(); }
#if BOARD_USB_ENABLE
void board_usb_init(void) {
    /* TIM5 时基（延时用）已由 board_init 使能；枚举时钟 48MHz 来自 PLL Q=7。
     * USBD_Init 内部经 USB_OTG_BSP_Init 完成 GPIO/时钟/NVIC。 */
    USBD_Init(&USB_OTG_dev, USB_OTG_FS_CORE_ID, &USR_desc, &USBD_CDC_cb, &USR_cb);
}
#endif
/* Optional software I2C: whole operation <=3ms including clock stretching. */
static uint32_t i2c_started;
static int i2c_expired(void) { return (uint32_t)(board_micros() - i2c_started) >= 3000u; }
static void i2c_delay(void) {
    uint32_t t = board_micros();
    while ((uint32_t)(board_micros() - t) < 3u) {
    }
}
static void scl(int v) {
    if (v)
        GPIO_SetBits(GPIOB, GPIO_Pin_8);
    else
        GPIO_ResetBits(GPIOB, GPIO_Pin_8);
}
static void sda(int v) {
    if (v)
        GPIO_SetBits(GPIOB, GPIO_Pin_9);
    else
        GPIO_ResetBits(GPIOB, GPIO_Pin_9);
}
static int clock_high(void) {
    scl(1);
    while (!GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_8))
        if (i2c_expired())
            return 0;
    i2c_delay();
    return !i2c_expired();
}
static int i2c_start(void) {
    sda(1);
    if (!clock_high() || !GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9))
        return 0;
    sda(0);
    i2c_delay();
    scl(0);
    return 1;
}
static void i2c_stop(void) {
    scl(0);
    sda(0);
    i2c_delay();
    (void)clock_high();
    sda(1);
    i2c_delay();
}
static int i2c_write_byte(uint8_t b) {
    unsigned i;
    int ack;
    for (i = 0; i < 8; i++) {
        scl(0);
        sda((b & 0x80u) != 0);
        b = (uint8_t)(b << 1);
        i2c_delay();
        if (!clock_high())
            return 0;
    }
    scl(0);
    sda(1);
    i2c_delay();
    if (!clock_high())
        return 0;
    ack = !GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9);
    scl(0);
    return ack;
}
static int i2c_read_byte(uint8_t *b, int last) {
    unsigned i;
    *b = 0;
    sda(1);
    for (i = 0; i < 8; i++) {
        scl(0);
        i2c_delay();
        if (!clock_high())
            return 0;
        *b = (uint8_t)((*b << 1) | GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9));
    }
    scl(0);
    sda(last);
    i2c_delay();
    if (!clock_high())
        return 0;
    scl(0);
    sda(1);
    return 1;
}
static int imu_read(void *ctx, uint8_t address, uint8_t reg, uint8_t *p, uint8_t n) {
    unsigned i;
    int ok;
    (void)ctx;
    i2c_started = board_micros();
    ok = i2c_start() && i2c_write_byte((uint8_t)(address << 1)) && i2c_write_byte(reg) &&
         i2c_start() && i2c_write_byte((uint8_t)((address << 1) | 1u));
    for (i = 0; ok && i < n; i++)
        ok = i2c_read_byte(p + i, i == n - 1u);
    i2c_stop();
    return ok && !i2c_expired();
}
static int imu_write(void *ctx, uint8_t address, uint8_t reg, uint8_t value) {
    int ok;
    (void)ctx;
    i2c_started = board_micros();
    ok = i2c_start() && i2c_write_byte((uint8_t)(address << 1)) && i2c_write_byte(reg) &&
         i2c_write_byte(value);
    i2c_stop();
    return ok && !i2c_expired();
}
MPU6050Bus board_imu_bus(void) {
    GPIO_InitTypeDef g;
    MPU6050Bus b;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    g.GPIO_Mode = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_OD;
    g.GPIO_Speed = GPIO_Speed_25MHz;
    GPIO_SetBits(GPIOB, g.GPIO_Pin);
    GPIO_Init(GPIOB, &g);
    b.ctx = 0;
    b.read = imu_read;
    b.write = imu_write;
    return b;
}
static int can_send(void *ctx, uint32_t id, const uint8_t *p, uint8_t n) {
    CanTxMsg m;
    uint8_t mb;
    (void)ctx;
    memset(&m, 0, sizeof(m));
    m.ExtId = id;
    m.IDE = CAN_Id_Extended;
    m.RTR = CAN_RTR_Data;
    m.DLC = n;
    memcpy(m.Data, p, n);
    mb = CAN_Transmit(MOTOR_CAN, &m);
    return mb == CAN_TxStatus_NoMailBox ? -1 : mb;
}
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
PD42Bus board_can_bus(void) {
    PD42Bus b;
    b.ctx = 0;
    b.send = can_send;
    b.poll = can_poll;
    b.abort = can_abort;
    return b;
}
int board_can_read(uint32_t *id, int *extended, int *remote, uint8_t *data, uint8_t *len) {
    CanRxMsg m;
    if (CAN_GetFlagStatus(MOTOR_CAN, CAN_FLAG_BOF) != RESET)
        return -1; /* 总线关闭：无终端电阻/无对端 ACK 时会在反复重发后进入 */
    if (!CAN_MessagePending(MOTOR_CAN, CAN_FIFO0))
        return 0;
    CAN_Receive(MOTOR_CAN, CAN_FIFO0, &m);
    *extended = m.IDE == CAN_Id_Extended;
    *remote = m.RTR != CAN_RTR_Data;
    *id = *extended ? m.ExtId : m.StdId;
    *len = m.DLC > 8u ? 8u : m.DLC;
    memcpy(data, m.Data, *len);
    return 1;
}
int board_can_init(void) {
    CAN_InitTypeDef c;
    CAN_FilterInitTypeDef f;
    RCC_ClocksTypeDef clocks;
    RCC_GetClocksFreq(&clocks);
    if (clocks.PCLK1_Frequency != 42000000u)
        return 0;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    /* CAN2 uses PB12/PB13 so PA11/PA12 remain available to the core-board USB.
     * bxCAN2 depends on the CAN1 clock and shares CAN1's filter registers. */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1 | RCC_APB1Periph_CAN2, ENABLE);
    gpio_af(GPIOB, GPIO_Pin_12 | GPIO_Pin_13, GPIO_AF_CAN2, 12, 13);
    CAN_StructInit(&c);
    c.CAN_Prescaler = 6;
    c.CAN_BS1 = CAN_BS1_10tq;
    c.CAN_BS2 = CAN_BS2_3tq;
    c.CAN_NART = ENABLE;
    c.CAN_ABOM = DISABLE;
    c.CAN_TXFP = ENABLE;
    if (CAN_Init(MOTOR_CAN, &c) != CAN_InitStatus_Success)
        return 0;
    CAN_SlaveStartBank(MOTOR_CAN_FILTER_BANK);
    memset(&f, 0, sizeof(f));
    f.CAN_FilterNumber = MOTOR_CAN_FILTER_BANK;
    f.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    f.CAN_FilterScale = CAN_FilterScale_32bit;
    f.CAN_FilterMode = CAN_FilterMode_IdMask;
    f.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&f);
    return 1;
}
