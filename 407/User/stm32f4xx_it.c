#include "stm32f4xx_it.h"
#include "delay.h"
#if BOARD_USB_ENABLE
#include "usb_dcd_int.h"
#include "board.h"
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
 * 它回调 usbd_cdc_core 的 SOF/数据端点处理完成整个收发。 */
void OTG_FS_IRQHandler(void)
{
    USBD_OTG_ISR_Handler(&USB_OTG_dev);
}
#endif
