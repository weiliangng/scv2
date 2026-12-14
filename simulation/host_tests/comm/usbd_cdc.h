#pragma once
#include "usbd_def.h"

#define CDC_DATA_HS_MAX_PACKET_SIZE 512u
#define CDC_DATA_FS_MAX_PACKET_SIZE 64u

#define CDC_SEND_ENCAPSULATED_COMMAND 0x00u
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01u
#define CDC_SET_COMM_FEATURE 0x02u
#define CDC_GET_COMM_FEATURE 0x03u
#define CDC_CLEAR_COMM_FEATURE 0x04u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u
#define CDC_SEND_BREAK 0x23u

typedef struct _USBD_CDC_Itf
{
  int8_t (*Init)(void);
  int8_t (*DeInit)(void);
  int8_t (*Control)(uint8_t cmd, uint8_t *pbuf, uint16_t length);
  int8_t (*Receive)(uint8_t *Buf, uint32_t *Len);
  int8_t (*TransmitCplt)(uint8_t *Buf, uint32_t *Len, uint8_t epnum);
} USBD_CDC_ItfTypeDef;

typedef struct
{
  uint32_t data[CDC_DATA_HS_MAX_PACKET_SIZE / 4u];
  uint8_t CmdOpCode;
  uint8_t CmdLength;
  uint8_t *RxBuffer;
  uint8_t *TxBuffer;
  uint32_t RxLength;
  uint32_t TxLength;
  volatile uint32_t TxState;
  volatile uint32_t RxState;
} USBD_CDC_HandleTypeDef;

uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff, uint32_t length);
uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff);
uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev);
uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *pdev);
