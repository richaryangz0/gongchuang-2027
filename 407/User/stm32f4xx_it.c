#include "stm32f4xx_it.h"
#include "delay.h"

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
