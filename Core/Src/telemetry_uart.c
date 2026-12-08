#include "telemetry_uart.h"

#include "FreeRTOS.h"
#include "task.h"

#include <string.h>

enum
{
  TELEMETRY_UART_TX_BUF_SIZE = 640U + 288U,
};

static UART_HandleTypeDef *s_huart;
static uint8_t s_tx_buffer[TELEMETRY_UART_TX_BUF_SIZE];
static TelemetryUartStats s_stats;

void TelemetryUart_Init(UART_HandleTypeDef *huart)
{
  s_huart = huart;
  memset(&s_stats, 0, sizeof(s_stats));
}

bool TelemetryUart_TryWrite(const uint8_t *data, uint16_t len)
{
  return TelemetryUart_TryWritePair(data, len, NULL, 0u);
}

bool TelemetryUart_TryWritePair(const uint8_t *data, uint16_t len,
                               const uint8_t *extra, uint16_t extra_len)
{
  HAL_StatusTypeDef status;
  const uint32_t total = (uint32_t)len + extra_len;
  const uint32_t records = extra_len ? 2u : 1u;

  taskENTER_CRITICAL();
  if ((s_huart == NULL) || (data == NULL) || (len == 0U) ||
      (extra_len && extra == NULL) || (total > sizeof(s_tx_buffer)) ||
      (HAL_UART_GetState(s_huart) != HAL_UART_STATE_READY))
  {
    s_stats.records_dropped += records;
    taskEXIT_CRITICAL();
    return false;
  }

  memcpy(s_tx_buffer, data, len);
  if (extra_len)
    memcpy(s_tx_buffer + len, extra, extra_len);
  status = HAL_UART_Transmit_DMA(s_huart, s_tx_buffer, (uint16_t)total);
  if (status != HAL_OK)
  {
    s_stats.records_dropped += records;
    taskEXIT_CRITICAL();
    return false;
  }

  s_stats.records_queued += records;
  s_stats.bytes_queued += total;
  taskEXIT_CRITICAL();
  return true;
}

void TelemetryUart_GetStats(TelemetryUartStats *stats)
{
  if (stats == NULL)
  {
    return;
  }

  taskENTER_CRITICAL();
  *stats = s_stats;
  taskEXIT_CRITICAL();
}
