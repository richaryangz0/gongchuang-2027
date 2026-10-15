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
	*	1.CAN1初始化：PA11(RX)/PA12(TX)复用、500Kbps、正常模式、过滤器接收所有报文到FIFO0
	*	2.MYCAN_SendMsg：发送标准数据帧，返回0成功
	*	3.MYCAN_ReceiveMsg：查询FIFO0接收，收到返回1并把报文存入RxMsg
	*
	************************************************************************************************
***/

#include "mycan.h"

/*************************************************************************************************
*	函 数 名:	MYCAN_GPIO_Config
*
*	函数功能:	CAN1 IO口初始化(PA11/PA12复用为CAN1)
*
*************************************************************************************************/

static void MYCAN_GPIO_Config(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_AHB1PeriphClockCmd(CAN1_TX_CLK | CAN1_RX_CLK, ENABLE);	//IO口时钟配置
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);		//CAN1时钟配置

	//IO配置
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;   	//复用模式
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;  	//推挽
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;		//上拉
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;	//速度等级

	//初始化 TX 引脚
	GPIO_InitStructure.GPIO_Pin = CAN1_TX_PIN;
	GPIO_Init(CAN1_TX_PORT, &GPIO_InitStructure);
	//初始化 RX 引脚
	GPIO_InitStructure.GPIO_Pin = CAN1_RX_PIN;
	GPIO_Init(CAN1_RX_PORT, &GPIO_InitStructure);

	//IO复用，复用到CAN1
	GPIO_PinAFConfig(CAN1_TX_PORT, CAN1_TX_PinSource, GPIO_AF_CAN1);
	GPIO_PinAFConfig(CAN1_RX_PORT, CAN1_RX_PinSource, GPIO_AF_CAN1);
}

/*************************************************************************************************
*	函 数 名:	MYCAN_Init
*
*	函数功能:	CAN1初始化(波特率/模式/过滤器)，过滤器配置为接收所有报文到FIFO0
*
*************************************************************************************************/

void MYCAN_Init(void)
{
	CAN_InitTypeDef        CAN_InitStructure;
	CAN_FilterInitTypeDef  CAN_FilterInitStructure;

	MYCAN_GPIO_Config();	//IO口初始化

	//CAN工作模式与波特率配置
	CAN_InitStructure.CAN_TTCM = DISABLE;             	//关闭时间触发通信模式
	CAN_InitStructure.CAN_ABOM = DISABLE;             	//关闭自动离线管理
	CAN_InitStructure.CAN_AWUM = DISABLE;             	//关闭自动唤醒
	CAN_InitStructure.CAN_NART = DISABLE;             	//使能自动重传
	CAN_InitStructure.CAN_RFLM = DISABLE;             	//FIFO不锁定，溢出后新报文覆盖旧报文
	CAN_InitStructure.CAN_TXFP = DISABLE;             	//发送优先级由报文标识符决定
	CAN_InitStructure.CAN_Mode = CAN_Work_Mode;       	//工作模式
	CAN_InitStructure.CAN_SJW  = CAN_SJW_Tq;          	//再同步补偿
	CAN_InitStructure.CAN_BS1  = CAN_BS1_Tq;          	//时段1
	CAN_InitStructure.CAN_BS2  = CAN_BS2_Tq;          	//时段2
	CAN_InitStructure.CAN_Prescaler = CAN_BaudRate_Prescaler;	//波特率分频
	CAN_Init(CAN1, &CAN_InitStructure);

	//过滤器配置：掩码全0，接收所有报文到FIFO0
	CAN_FilterInitStructure.CAN_FilterNumber         = 0;	//CAN1使用过滤器0~13
	CAN_FilterInitStructure.CAN_FilterMode           = CAN_FilterMode_IdMask;	//标识符掩码模式
	CAN_FilterInitStructure.CAN_FilterScale          = CAN_FilterScale_32bit;	//32位宽
	CAN_FilterInitStructure.CAN_FilterIdHigh         = 0x0000;
	CAN_FilterInitStructure.CAN_FilterIdLow          = 0x0000;
	CAN_FilterInitStructure.CAN_FilterMaskIdHigh     = 0x0000;
	CAN_FilterInitStructure.CAN_FilterMaskIdLow      = 0x0000;	//掩码全0 = 不筛选，全收
	CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;	//关联到FIFO0
	CAN_FilterInitStructure.CAN_FilterActivation     = ENABLE;
	CAN_FilterInit(&CAN_FilterInitStructure);
}

/*************************************************************************************************
*	函 数 名:	MYCAN_SendMsg
*
*	入口参数:	ID   - 扩展帧标识符(0~0x1FFFFFFF)
*				Data - 待发送数据数组(最多8字节)
*				Len  - 数据长度1~8，超过8按8处理
*
*	返 回 值:	0 - 发送成功  1 - 无空邮箱  2 - 发送超时
*
*	函数功能:	发送扩展数据帧(CAN总线电机只支持扩展帧格式)
*
*************************************************************************************************/

uint8_t MYCAN_SendMsg(uint32_t ID, uint8_t *Data, uint8_t Len)
{
	CanTxMsg TxMsg;
	uint8_t  Mailbox;
	uint16_t Timeout = 0;
	uint8_t  i;

	if (Len > 8) Len = 8;	//CAN单帧最多8字节

	TxMsg.StdId = 0;
	TxMsg.ExtId = ID;             	//扩展帧标识符(29位)
	TxMsg.IDE   = CAN_ID_EXT;     	//扩展帧
	TxMsg.RTR   = CAN_RTR_DATA;   	//数据帧
	TxMsg.DLC   = Len;            	//数据长度
	for (i = 0; i < Len; i++)
	{
		TxMsg.Data[i] = Data[i];
	}

	Mailbox = CAN_Transmit(CAN1, &TxMsg);	//申请空邮箱发送
	if (Mailbox == CAN_TxStatus_NoMailBox) return 1;	//无空邮箱

	while ((CAN_TransmitStatus(CAN1, Mailbox) == CAN_TxStatus_Failed) && (Timeout < 0xFFFF)) Timeout++;	//等待发送完成

	if (Timeout >= 0xFFFF) return 2;	//发送超时
	return 0;	//发送成功
}

/*************************************************************************************************
*	函 数 名:	MYCAN_ReceiveMsg
*
*	入口参数:	RxMsg - 接收报文存放结构体指针
*
*	返 回 值:	1 - 收到报文  0 - 无报文
*
*	函数功能:	查询方式接收FIFO0报文(标准帧/扩展帧均可收到)
*
*************************************************************************************************/

uint8_t MYCAN_ReceiveMsg(CanRxMsg *RxMsg)
{
	if (CAN_MessagePending(CAN1, CAN_FIFO0) == 0) return 0;	//FIFO0无报文

	CAN_Receive(CAN1, CAN_FIFO0, RxMsg);	//读取报文
	return 1;
}

/*************************************************************************************************
*	函 数 名:	MYCAN_SendLongMsg
*
*	入口参数:	ID   - 扩展帧标识符(0~0x1FFFFFFF)
*				Data - 待发送数据数组
*				Len  - 数据总长度(可超过8字节)
*
*	返 回 值:	0 - 发送成功  其他 - 发送失败
*
*	函数功能:	长报文发送,CAN单帧数据段最多8字节,超过8字节按每帧8字节拆包顺序连发,
*				接收方把各帧数据段按顺序拼接后解析
*
*************************************************************************************************/

uint8_t MYCAN_SendLongMsg(uint32_t ID, uint8_t *Data, uint16_t Len)
{
	uint16_t Pos = 0;
	uint8_t  res;
	uint8_t  n;

	while (Pos < Len)
	{
		n = Len - Pos;             	//剩余字节数
		if (n > 8) n = 8;          	//每帧最多8字节

		res = MYCAN_SendMsg(ID, Data + Pos, n);
		if (res != 0) return res;  	//发送失败,直接返回

		Pos += n;
	}
	return 0;
}
