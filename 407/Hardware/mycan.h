/***
	*************************************************************************************************
	*	@version V1.0
	*	@author  鹿小班科技
   *************************************************************************************************
   *  @description
	*
	*	实验平台：鹿小班STM32F407VET6核心板 （型号：LXB407VE-P1）
	*	客服微信：19949278543
	*
>>>>> 文件说明：
	*
	*	初始化CAN1，引脚 PA11(RX)/PA12(TX)，波特率默认500Kbps。
	*	提供标准数据帧发送、FIFO0查询接收接口。
	*	波特率计算：APB1(42MHz) / (CAN_BaudRate_Prescaler × (1 + BS1 + BS2))
	*	若无其他CAN节点可把 CAN_Work_Mode 改为 CAN_Mode_Loop_Back 单板自测。
	*
	************************************************************************************************
***/

#ifndef __MYCAN_H
#define __MYCAN_H

#include "stm32f4xx.h"

/*---------------------- CAN1 引脚配置宏 ------------------------*/

#define CAN1_TX_PIN       		GPIO_Pin_12         	 	// CAN1 TX 引脚
#define CAN1_TX_PORT      		GPIOA                  		// CAN1 TX GPIO端口
#define CAN1_TX_CLK       		RCC_AHB1Periph_GPIOA   		// CAN1 TX GPIO端口时钟
#define CAN1_TX_PinSource 		GPIO_PinSource12      		// CAN1 TX 复用源

#define CAN1_RX_PIN       		GPIO_Pin_11         	 	// CAN1 RX 引脚
#define CAN1_RX_PORT      		GPIOA                  		// CAN1 RX GPIO端口
#define CAN1_RX_CLK       		RCC_AHB1Periph_GPIOA   		// CAN1 RX GPIO端口时钟
#define CAN1_RX_PinSource 		GPIO_PinSource11      		// CAN1 RX 复用源

/*---------------------- CAN1 工作配置宏 ------------------------*/

#define CAN_Work_Mode    		CAN_Mode_Normal        	//工作模式：CAN_Mode_Normal / CAN_Mode_Loop_Back(单板自测)

#define CAN_BaudRate_Prescaler  6                      	//波特率分频
#define CAN_SJW_Tq       		CAN_SJW_1tq            	//再同步补偿 1~4tq
#define CAN_BS1_Tq       		CAN_BS1_10tq           	//时段1 1~16tq
#define CAN_BS2_Tq       		CAN_BS2_3tq            	//时段2 1~8tq
/* 波特率 = 42MHz / (6 × (1 + 10 + 3)) = 500Kbps  采样点 = (1+10)/14 = 78.6% */

/*---------------------- 函数声明 ----------------------------*/

void     MYCAN_Init(void);                                              //CAN1初始化
uint8_t  MYCAN_SendMsg(uint32_t ID, uint8_t *Data, uint8_t Len);        //发送扩展数据帧(0~0x1FFFFFFF)
uint8_t  MYCAN_SendLongMsg(uint32_t ID, uint8_t *Data, uint16_t Len);   //长报文发送,超8字节自动分包连发
uint8_t  MYCAN_ReceiveMsg(CanRxMsg *RxMsg);                             //查询接收(FIFO0)

#endif //__MYCAN_H
