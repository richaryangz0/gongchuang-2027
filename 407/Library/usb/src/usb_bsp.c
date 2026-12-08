/**
  ******************************************************************************
  * @file    usb_bsp.c
  * @brief   USB OTG_FS 板级支持（LXBF407VET6 核心板移植版）
  ******************************************************************************
  * 本文件在 ST 例程基础上为 LXBF407VET6 核心板重写：
  *   - 只使用 PA11(DM)/PA12(DP)，AF10；
  *   - 不配置 PA8(SOF)/PA9(VBUS)/PA10(ID)——分别归舵机 PWM 与 USART1 日志；
  *   - 时钟：F4 的 USB FS 内核时钟固定取 PLL Q（本项目 Q=7，336/7=48MHz），
  *     不存在选源 API；外设时钟挂 AHB2（RCC_AHB2Periph_OTG_FS）。
  * ST 原始例程依赖 MCD-ST Liberty SW License Agreement V2：
  *   http://www.st.com/software_license_agreement_liberty_v2
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "usb_bsp.h"
#include "stm32f4xx.h"
#include "board.h"

/**
 * @brief  USB_OTG_BSP_Init
 *         OTG_FS 时钟与 GPIO 初始化。VBUS 检测在 DCD_Init 中按
 *         usb_conf.h 的 VBUS_SENSING_ENABLED 决定，本项目必须保持禁用
 *         （核心板 VBUS 未接 PA9，PA9 是 USART1_TX）。
 */
void USB_OTG_BSP_Init(USB_OTG_CORE_HANDLE *pdev)
{
    GPIO_InitTypeDef g;
    (void)pdev;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_OTG_FS, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12; /* 只动 DM/DP 两脚 */
    g.GPIO_Mode = GPIO_Mode_AF;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &g);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource11, GPIO_AF_OTG_FS);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource12, GPIO_AF_OTG_FS);
}

/**
 * @brief  USB_OTG_BSP_EnableInterrupt
 *         OTG_FS 中断。抢占优先级低于 USART1(1)：串口链路故障标志
 *         不能被 USB 枚举长时间挡住。
 */
void USB_OTG_BSP_EnableInterrupt(USB_OTG_CORE_HANDLE *pdev)
{
    NVIC_InitTypeDef n;
    (void)pdev;
    n.NVIC_IRQChannel = OTG_FS_IRQn;
    n.NVIC_IRQChannelPreemptionPriority = 2;
    n.NVIC_IRQChannelSubPriority = 0;
    n.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&n);
}

/**
 * @brief  USB_OTG_BSP_uDelay / mDelay
 *         用 board_micros()（TIM6 1MHz 时基）阻塞等待，board_init 先于 USB 初始化。
 *         只在枚举/复位时序里短时使用，不进主循环。
 */
void USB_OTG_BSP_uDelay(const uint32_t usec)
{
    uint32_t start = board_micros();
    while ((uint32_t)(board_micros() - start) < usec) {
    }
}

void USB_OTG_BSP_mDelay(const uint32_t msec)
{
    USB_OTG_BSP_uDelay(msec * 1000u);
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
