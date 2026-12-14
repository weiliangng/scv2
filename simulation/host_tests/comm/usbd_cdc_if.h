#pragma once
#include <stdint.h>
#include "usbd_cdc.h"

#define APP_RX_DATA_SIZE CDC_DATA_FS_MAX_PACKET_SIZE

extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;
extern uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];

uint8_t CDC_Transmit_FS(uint8_t *buf, uint16_t len);
void CDC_ResumeRx_FS(void);
void CDC_NotifyRxSpace_FS(void);
