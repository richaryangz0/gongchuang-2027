#include "stm32f4xx_it.h"
#include "delay.h"
#include "board.h" /* 编译开关（BOARD_USB_ENABLE 等）必须先于下面的 #if 可见；
                     * 曾因 board.h 被包在 #if 里导致 OTG 中断入口整个没编译、
                     * 枚举时跳进启动文件弱默认死循环 → IWDG 复位循环。 */
#if BOARD_USB_ENABLE
#include "usb_dcd_int.h"
extern USB_OTG_CORE_HANDLE USB_OTG_dev;
#endif

/******************************************************************************/
/*            Cortex-M4 处理器异常处理函数                                     */
/******************************************************************************/

void NMI_Handler(void)
{
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  while (1)
  {
  }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
	TimingDelay_Decrement();	//每1ms递减一次延时计数,Delay_ms依赖此中断
}

/******************************************************************************/
/*                 STM32F4xx 外设中断处理函数                                 */
/******************************************************************************/

/*
void PPP_IRQHandler(void)
{
}
*/

#if BOARD_USB_ENABLE
/* USB OTG_FS 中断：入口在 usb_dcd_int.c（USBD_OTG_ISR_Handler），
 * 它回调 usbd_cdc_core 的 SOF/数据端点处理完成整个收发。
 * usb_isr_count 仅用于诊断（枚举失败时区分"中断没进"与"进了但协议没走通"）。 */
volatile uint32_t usb_isr_count = 0;
void OTG_FS_IRQHandler(void)
{
    ++usb_isr_count;
    USBD_OTG_ISR_Handler(&USB_OTG_dev);
}
#endif
