#ifndef __DELAY_H
#define __DELAY_H

#include "stm32f4xx.h"

void Delay_Init(void);				//延时函数初始化
void Delay_ms(uint32_t nTime);	//毫秒延时函数
void TimingDelay_Decrement(void);	//SysTick中断里调用,递减延时计数(供stm32f4xx_it.c使用)

#endif //__DELAY_H

