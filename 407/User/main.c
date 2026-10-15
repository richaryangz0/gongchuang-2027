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
	*	1.CAN控制电机：先发送"设置通信速度模式"指令(功能码62)，再发送速度模式指令(功能码F1)
*	  正转、加减速度100、速度60.0RPM，速度用联合体float转uint8_t[4]按大端序填入帧内
*	  运转1秒后再发送一次F1指令(速度0RPM)停车
	*	2.每次发送与接收的数据段都实时显示在SPI LCD(1.54寸)上
	*	3.超过8字节的报文由MYCAN_SendLongMsg自动分包连发
	*
	************************************************************************************************
***/

#include "stm32f4xx.h"
#include "mycan.h"
#include "lcd_spi_154.h"
#include "delay.h"
#include <stdio.h>

/*---------------------- 电机配置宏 ------------------------*/

#define  MOTOR_ID      0x1001    	//电机报文ID(扩展帧)

/*---------------------- 全局变量 ------------------------*/

//设置电机为通信速度模式(0x62设置工作模式,Byte1=0x01通信速度模式)
//校验=C5+01+62+01=0x129→0x29(手册原例是模式0:C5 01 62 00 28 5C,数据改01后校验要+1)
static const uint8_t CmdSetSpeedMode[6] = {0xC5, 0x01, 0x62, 0x01, 0x29, 0x5C};

/* 联合体:float与uint8_t[4]/uint32_t共用同一段4字节内存,实现float按字节拆分/还原 */
typedef union
{
	float    fVal;    	//按浮点数访问
	uint32_t uVal;    	//按32位整数访问
	uint8_t  bVal[4]; 	//按4个字节访问(bVal[0]是最低字节,STM32为小端存储)
} FloatByte;

uint8_t  TxData[16];    	//完整发送帧(帧头+地址+功能码+数据+校验+帧尾)
CanRxMsg RxMsg;         	//CAN接收报文
char     LcdBuf[40];    	//LCD显示缓冲

/*************************************************************************************************
*	函 数 名:	Data_ToHexStr
*
*	函数功能:	把数据段格式化成 "XX XX XX" 十六进制字符串
*
*************************************************************************************************/

void Data_ToHexStr(uint8_t *data, uint8_t len, char *buf)
{
	uint8_t i;

	for (i = 0; i < len; i++)
	{
		sprintf(buf + i * 3, "%02X ", data[i]);
	}
	buf[len * 3 - 1] = '\0';	//去掉末尾空格
}

/*************************************************************************************************
*	函 数 名:	LCD_ShowFrame
*
*	函数功能:	LCD上显示标签行 + 数据段hex行
*
*************************************************************************************************/

void LCD_ShowFrame(uint16_t x, uint16_t y, char *tag, uint8_t *data, uint8_t len)
{
	LCD_DisplayString(x, y, tag);
	Data_ToHexStr(data, len, LcdBuf);
	LCD_DisplayString(x, y + 14, LcdBuf);
}

/*************************************************************************************************
*	函 数 名:	LCD_WaitAndShowFrame
*
*	函数功能:	等待CAN应答并显示数据段,超时显示NO ACK
*				上行帧结构:C5帧头+01地址+功能码+01操作结果+指令数据+校验+5C帧尾
*				Data[3]为操作结果字节,01=成功,在数据行末尾标注OK/NG
*
*************************************************************************************************/

void LCD_WaitAndShowFrame(uint16_t x, uint16_t y, char *tag)
{
	uint32_t t = 0;

	while (MYCAN_ReceiveMsg(&RxMsg) == 0)
	{
		if (++t > 5000000)	//简单超时,电机未上电/未连接时避免死等
		{
			LCD_DisplayString(x, y, tag);
			LCD_DisplayString(x, y + 14, "NO ACK!");
			return;
		}
	}
	LCD_ShowFrame(x, y, tag, RxMsg.Data, RxMsg.DLC);

	//检查操作结果字节(功能码后补的字节):01=操作成功
	if (RxMsg.DLC >= 4 && RxMsg.Data[0] == 0xC5 && RxMsg.Data[3] == 0x01)
	{
		LCD_DisplayString(140, y + 14, "OK");
	}
	else
	{
		LCD_DisplayString(140, y + 14, "NG");
	}
}

/*************************************************************************************************
*	函 数 名:	main
*
*	函数功能:	CAN控制电机,LCD显示收发数据段
*
*************************************************************************************************/

int main(void)
{
	FloatByte speed;
	uint8_t  i;
	uint8_t  checksum;

	Delay_Init();                      		//延时函数初始化(SysTick)
	SPI_LCD_Init();                    		//LCD初始化
	LCD_Clear();
	LCD_SetAsciiFont(&ASCII_Font16);
	LCD_DisplayString(20, 8, "CAN Motor Test");

	MYCAN_Init();                      		//CAN1初始化(500Kbps,扩展帧)

	LCD_SetAsciiFont(&ASCII_Font12);
	LCD_ShowNumMode(Fill_Space);       		//数字显示多余位填空格

	//--- 1.发送"设置通信速度模式"指令(6字节,单帧)并显示 ---
	LCD_ShowFrame(6, 36, "TX1:", (uint8_t *)CmdSetSpeedMode, sizeof(CmdSetSpeedMode));
	MYCAN_SendMsg(MOTOR_ID, (uint8_t *)CmdSetSpeedMode, sizeof(CmdSetSpeedMode));
	LCD_WaitAndShowFrame(6, 64, "RX1:");	//应答 C5 01 62 01 01 2A 5C(校验=C5+01+62+01+01=0x12A→2A)

	Delay_ms(2);                       		//指令间隔至少2ms(厂家时序要求)

	//--- 2.发送速度模式指令:正转/加速度100/速度60.0RPM ---
	speed.fVal = 60.0f;                		//60.0f的IEEE754编码 = 0x42700000

	TxData[0]  = 0xC5;                 		//帧头
	TxData[1]  = 0x01;                 		//从机地址
	TxData[2]  = 0xF1;                 		//功能码:速度模式
	TxData[3]  = 0x00;                 		//Byte1:电机旋转方向,0=正转
	TxData[4]  = 100;                  		//Byte2:加减速度100
	TxData[5]  = speed.bVal[3];        		//Byte3~6:速度float,帧内大端序(高字节在前)
	TxData[6]  = speed.bVal[2];        		//60.0f = 42 70 00 00
	TxData[7]  = speed.bVal[1];
	TxData[8]  = speed.bVal[0];
	TxData[9]  = 0;                    		//校验码,下面计算
	TxData[10] = 0x5C;                 		//帧尾

	checksum = 0;                      		//校验=帧头到数据最后一字节的累加和低8位
	for (i = 0; i < 9; i++)
	{
		checksum += TxData[i];
	}
	TxData[9] = checksum;              		//结果=0xCD

	LCD_ShowFrame(6, 92, "TX2:", TxData, 11);
	MYCAN_SendLongMsg(MOTOR_ID, TxData, 11);	//11字节>8,自动拆成8+3两帧连发
	LCD_WaitAndShowFrame(6, 120, "RX2:");	//应答 C5 01 F1 01 B8 5C

	//--- 3.显示设定速度,电机以60RPM运转1秒 ---
	LCD_DisplayString(6, 148, "Speed:");
	LCD_DisplayDecimals(50, 148, speed.fVal, 6, 1);	//显示60.0
	LCD_DisplayString(104, 148, "RPM");
	Delay_ms(1000);                    		//运转1秒

	/* The third command must encode zero speed before recomputing checksum. */
	speed.fVal = 0.0f;
	TxData[5] = speed.bVal[3];
	TxData[6] = speed.bVal[2];
	TxData[7] = speed.bVal[1];
	TxData[8] = speed.bVal[0];

	checksum = 0;                      		//校验=C5+01+F1+00+64=0x21B→0x1B
	for (i = 0; i < 9; i++)
	{
		checksum += TxData[i];
	}
	TxData[9] = checksum;

	LCD_ShowFrame(6, 176, "TX3:", TxData, 11);
	MYCAN_SendLongMsg(MOTOR_ID, TxData, 11);	//11字节,同样拆成8+3两帧连发
	LCD_WaitAndShowFrame(6, 204, "RX3:");	//应答 C5 01 F1 01 B8 5C

	while (1)
	{
	}
}
