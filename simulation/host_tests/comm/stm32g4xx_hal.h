#pragma once
#include <stdint.h>
#include <stddef.h>

typedef int HAL_StatusTypeDef;
typedef struct
{
  uint32_t state;
} UART_HandleTypeDef;

#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
#define HAL_UART_STATE_READY 0u

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, uint8_t *data, uint16_t len);
uint32_t HAL_UART_GetState(UART_HandleTypeDef *huart);
