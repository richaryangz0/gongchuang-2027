/**
  ******************************************************************************
  * @file    usbd_usr.c
  * @brief   用户回调（LXBF407VET6 核心板移植版）
  ******************************************************************************
  * ST 原版满篇 LCD_LOG/STM_EVAL 依赖且无 EVAL 宏时触发 #error；
  * 本板没有这些外设，全部回调改为空实现 + 一个可查询的配置标志。
  * ST 原始例程依赖 MCD-ST Liberty SW License Agreement V2：
  *   http://www.st.com/software_license_agreement_liberty_v2
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "usbd_usr.h"

static volatile uint8_t usb_configured;

/**
 * @brief  USBD_USR_Init
 */
void USBD_USR_Init(void)
{
    usb_configured = 0;
}

/**
 * @brief  USBD_USR_DeviceReset / DeviceConfigured / ...
 *         只维护配置标志，供诊断查询；不做任何外设动作。
 */
void USBD_USR_DeviceReset(uint8_t speed)
{
    (void)speed;
    usb_configured = 0;
}

void USBD_USR_DeviceConfigured(void)
{
    usb_configured = 1;
}

void USBD_USR_DeviceSuspended(void)
{
    usb_configured = 0;
}

void USBD_USR_DeviceResumed(void)
{
}

void USBD_USR_DeviceConnected(void)
{
}

void USBD_USR_DeviceDisconnected(void)
{
    usb_configured = 0;
}

USBD_Usr_cb_TypeDef USR_cb =
{
    USBD_USR_Init,
    USBD_USR_DeviceReset,
    USBD_USR_DeviceConfigured,
    USBD_USR_DeviceSuspended,
    USBD_USR_DeviceResumed,
    USBD_USR_DeviceConnected,
    USBD_USR_DeviceDisconnected,
};

/* FS/HS 双套回调本板不用（只用 FS core），按头文件声明补空实例避免链接缺符号。 */
USBD_Usr_cb_TypeDef USR_FS_cb =
{
    USBD_USR_Init,          USBD_USR_DeviceReset, USBD_USR_DeviceConfigured,
    USBD_USR_DeviceSuspended, USBD_USR_DeviceResumed, USBD_USR_DeviceConnected,
    USBD_USR_DeviceDisconnected,
};

USBD_Usr_cb_TypeDef USR_HS_cb =
{
    USBD_USR_Init,          USBD_USR_DeviceReset, USBD_USR_DeviceConfigured,
    USBD_USR_DeviceSuspended, USBD_USR_DeviceResumed, USBD_USR_DeviceConnected,
    USBD_USR_DeviceDisconnected,
};

int board_usb_configured(void)
{
    return usb_configured;
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
