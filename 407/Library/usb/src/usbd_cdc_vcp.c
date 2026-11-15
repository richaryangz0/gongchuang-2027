/**
  ******************************************************************************
  * @file    usbd_cdc_vcp.c
  * @brief   CDC 业务桥接（LXBF407VET6 核心板移植版，回环测试）
  ******************************************************************************
  * ST 原版把 CDC 桥到 EVAL 板的物理串口；本移植第一步只做 USB 回环：
  * 主机发来的数据（OUT 端点）原样写回 IN 通道缓冲，验证枚举与双向通路。
  * 接入正式协议（wire 环缓冲）时只改 VCP_DataRx 的去向，其余不动。
  * ST 原始例程依赖 MCD-ST Liberty SW License Agreement V2：
  *   http://www.st.com/software_license_agreement_liberty_v2
  ******************************************************************************
  */

#ifdef USB_OTG_HS_INTERNAL_DMA_ENABLED
#pragma     data_alignment = 4
#endif /* USB_OTG_HS_INTERNAL_DMA_ENABLED */

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc_vcp.h"

/* Private variables ---------------------------------------------------------*/
LINE_CODING linecoding =
  {
    115200, /* baud rate（CDC 虚拟值，不影响 USB 速率）*/
    0x00,   /* stop bits-1*/
    0x00,   /* parity - none*/
    0x08    /* nb. of bits 8*/
  };

/* CDC core 的 IN 发送环缓冲：写这里的数据会被发往主机。 */
extern uint8_t  APP_Rx_Buffer [];
extern uint32_t APP_Rx_ptr_in;

/* 回环统计：诊断用，PC 侧可对照发送量。 */
volatile uint32_t vcp_rx_bytes, vcp_tx_bytes;

/* Private function prototypes -----------------------------------------------*/
static uint16_t VCP_Init     (void);
static uint16_t VCP_DeInit   (void);
static uint16_t VCP_Ctrl     (uint32_t Cmd, uint8_t* Buf, uint32_t Len);
static uint16_t VCP_DataTx   (void);
static uint16_t VCP_DataRx   (uint8_t* Buf, uint32_t Len);

CDC_IF_Prop_TypeDef VCP_fops =
{
  VCP_Init,
  VCP_DeInit,
  VCP_Ctrl,
  VCP_DataTx,
  VCP_DataRx
};

/* Private functions ---------------------------------------------------------*/

static uint16_t VCP_Init(void)
{
  return USBD_OK;
}

static uint16_t VCP_DeInit(void)
{
  return USBD_OK;
}

/**
 * @brief  VCP_Ctrl
 *         CDC 类请求。LINE_CODING 是虚拟串口参数，本桥不接物理串口，
 *         只存储/回读，波特率对 USB 传输速率无影响。
 */
static uint16_t VCP_Ctrl (uint32_t Cmd, uint8_t* Buf, uint32_t Len)
{
  (void)Len;
  switch (Cmd)
  {
  case SET_LINE_CODING:
    linecoding.bitrate = (uint32_t)(Buf[0] | (Buf[1] << 8) | (Buf[2] << 16) | (Buf[3] << 24));
    linecoding.format = Buf[4];
    linecoding.paritytype = Buf[5];
    linecoding.datatype = Buf[6];
    break;

  case GET_LINE_CODING:
    Buf[0] = (uint8_t)(linecoding.bitrate);
    Buf[1] = (uint8_t)(linecoding.bitrate >> 8);
    Buf[2] = (uint8_t)(linecoding.bitrate >> 16);
    Buf[3] = (uint8_t)(linecoding.bitrate >> 24);
    Buf[4] = linecoding.format;
    Buf[5] = linecoding.paritytype;
    Buf[6] = linecoding.datatype;
    break;

  default:
    break;
  }

  return USBD_OK;
}

/**
 * @brief  VCP_DataTx
 *         原版：物理串口收到字节→塞入 IN 缓冲。本板第一步没有串口桥，
 *         保持为空；数据来源只有回环的 VCP_DataRx。
 */
static uint16_t VCP_DataTx (void)
{
  return USBD_OK;
}

/**
 * @brief  VCP_DataRx
 *         主机→设备（OUT 端点）数据。回环：原样写入 IN 缓冲发回主机。
 *         注意 APP_Rx_Buffer 满时的行为：等待 SOF 周期由 core 排空，
 *         这里满则丢弃（测试阶段可接受，统计计数可见）。
 */
static uint16_t VCP_DataRx (uint8_t* Buf, uint32_t Len)
{
  uint32_t i;

  for (i = 0; i < Len; i++)
  {
    APP_Rx_Buffer[APP_Rx_ptr_in] = Buf[i];
    APP_Rx_ptr_in++;
    if (APP_Rx_ptr_in == APP_RX_DATA_SIZE)
    {
      APP_Rx_ptr_in = 0;
    }
  }
  vcp_rx_bytes += Len;

  return USBD_OK;
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
