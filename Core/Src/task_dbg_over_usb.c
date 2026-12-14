/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : task_dbg_over_usb.c
  * @brief          : Debug output over USB CDC.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

#include "task_dbg_over_usb.h"

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "stream_buffer.h"
#include "task.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"
#include "stm32g4xx_hal.h"

#include <string.h>

extern USBD_HandleTypeDef hUsbDeviceFS;
extern void Error_Handler(void);

#define DBG_TX_CLI_BUF_SIZE 512U
#define DBG_TX_TELEMETRY_BUF_SIZE 1536U
#define DBG_TX_CHUNK_SIZE 512U
#define EV_TX_DONE (1UL << 0)
#define EV_DATA_READY (1UL << 1)

static StreamBufferHandle_t dbg_cli_stream;
static StreamBufferHandle_t dbg_telemetry_stream;
static StaticStreamBuffer_t dbg_cli_stream_struct, dbg_telemetry_stream_struct;
static uint8_t dbg_cli_stream_storage[DBG_TX_CLI_BUF_SIZE];
static uint8_t dbg_telemetry_stream_storage[DBG_TX_TELEMETRY_BUF_SIZE];
/* The USB peripheral retains this address until TxState becomes idle. */
static uint8_t tx_chunk[DBG_TX_CHUNK_SIZE];
static uint16_t tx_len;
static uint8_t tx_in_flight, telemetry_partial;
static volatile uint32_t session_epoch;
static uint32_t observed_session_epoch;
static uint8_t wire_at_newline = 1u;
static TaskHandle_t dbg_tx_task_handle;
static volatile DbgUsbStats dbg_stats;

static uint8_t cdc_tx_ready(void)
{
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return 0u;
  USBD_CDC_HandleTypeDef *cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
  return cdc != NULL && cdc->TxState == 0u;
}

void DbgUsb_RequestService(void)
{
  if (dbg_tx_task_handle != NULL)
    (void)xTaskNotify(dbg_tx_task_handle, EV_DATA_READY, eSetBits);
}

void DbgUsb_Init(void)
{
  dbg_cli_stream = xStreamBufferCreateStatic(DBG_TX_CLI_BUF_SIZE, 1u,
      dbg_cli_stream_storage, &dbg_cli_stream_struct);
  dbg_telemetry_stream = xStreamBufferCreateStatic(DBG_TX_TELEMETRY_BUF_SIZE, 1u,
      dbg_telemetry_stream_storage, &dbg_telemetry_stream_struct);
  if (dbg_cli_stream == NULL || dbg_telemetry_stream == NULL) Error_Handler();
}

void DbgUsb_AttachTask(void)
{
  dbg_tx_task_handle = xTaskGetCurrentTaskHandle();
}

void DbgUsb_Wait(uint32_t timeout_ticks)
{
  uint32_t events;
  /* Events are wakeups only. Hardware TxState is the completion authority,
   * so an old notification can never release a newer transfer's buffer. */
  (void)xTaskNotifyWait(0u, UINT32_MAX, &events, (TickType_t)timeout_ticks);
}

static void dbg_clear_streams(void)
{
  while (xStreamBufferReceive(dbg_cli_stream, tx_chunk, sizeof(tx_chunk), 0u)) {}
  while (xStreamBufferReceive(dbg_telemetry_stream, tx_chunk, sizeof(tx_chunk), 0u)) {}
  telemetry_partial = 0u;
  wire_at_newline = 1u;
}

void dbg_write(const uint8_t *data, uint16_t len)
{
  if (dbg_cli_stream == NULL || data == NULL) return;
  /* Only the CLI task produces this blocking stream. The telemetry/USB owner
   * never calls this function, so a full queue always has a runnable reader. */
  configASSERT(xTaskGetCurrentTaskHandle() != dbg_tx_task_handle);
  while (len != 0u)
  {
    const size_t n = len < DBG_TX_CLI_BUF_SIZE - 1u ? len : DBG_TX_CLI_BUF_SIZE - 1u;
    const size_t sent = xStreamBufferSend(dbg_cli_stream, data, n, portMAX_DELAY);
    if (sent != n) return;
    taskENTER_CRITICAL();
    dbg_stats.cli_bytes_queued += (uint32_t)sent;
    taskEXIT_CRITICAL();
    data += sent;
    len = (uint16_t)(len - sent);
    DbgUsb_RequestService();
  }
}

bool dbg_try_write(const uint8_t *data, uint16_t len)
{
  if (dbg_telemetry_stream == NULL || data == NULL || len == 0u ||
      len >= DBG_TX_TELEMETRY_BUF_SIZE) return false;
  /* One producer (the telemetry owner). Its consumer can only free space
   * between the admission check and the nonblocking whole-record copy. */
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED ||
      xStreamBufferSpacesAvailable(dbg_telemetry_stream) < (size_t)len)
  {
    taskENTER_CRITICAL();
    dbg_stats.telemetry_records_dropped++;
    taskEXIT_CRITICAL();
    return false;
  }
  const size_t sent = xStreamBufferSend(dbg_telemetry_stream, data, len, 0u);
  taskENTER_CRITICAL();
  if (sent == len)
  {
    dbg_stats.telemetry_records_queued++;
    dbg_stats.telemetry_bytes_queued += (uint32_t)sent;
  }
  else dbg_stats.telemetry_records_dropped++;
  taskEXIT_CRITICAL();
  DbgUsb_RequestService();
  return sent == len;
}

void DbgUsb_GetStats(DbgUsbStats *stats)
{
  if (stats == NULL) return;
  taskENTER_CRITICAL();
  *stats = dbg_stats;
  taskEXIT_CRITICAL();
}

void DbgUsb_OnTxCompleteFromISR(void)
{
  BaseType_t hpw = pdFALSE;
  if (dbg_tx_task_handle != NULL)
  {
    (void)xTaskNotifyFromISR(dbg_tx_task_handle, EV_TX_DONE, eSetBits, &hpw);
    portYIELD_FROM_ISR(hpw);
  }
}

static uint16_t dbg_receive_next_chunk(void)
{
  size_t n = 0u;
  const size_t cli_available = xStreamBufferBytesAvailable(dbg_cli_stream);
  /* A CSV record split across USB transfers must finish before CLI bytes
   * can take priority. At a boundary, CLI still wins over the next record. */
  if (!telemetry_partial && cli_available != 0u)
    return (uint16_t)xStreamBufferReceive(dbg_cli_stream, tx_chunk, sizeof(tx_chunk), 0u);
  if (xStreamBufferBytesAvailable(dbg_telemetry_stream) == 0u)
  {
    /* Non-CSV callers cannot indefinitely monopolize the console. Firmware
     * telemetry records are always admitted whole and terminate with LF. */
    telemetry_partial = 0u;
    return 0u;
  }
  if (!telemetry_partial && !wire_at_newline)
  {
    tx_chunk[n++] = '\r';
    tx_chunk[n++] = '\n';
  }
  if (telemetry_partial && cli_available != 0u)
  {
    /* Only the contended tail needs a byte scan. Normal telemetry takes the
     * bulk-copy path; a pending CLI waits at most one complete CSV record. */
    while (n < sizeof(tx_chunk) &&
           xStreamBufferReceive(dbg_telemetry_stream, &tx_chunk[n], 1u, 0u))
      if (tx_chunk[n++] == '\n') break;
  }
  else
    n += xStreamBufferReceive(dbg_telemetry_stream, tx_chunk + n, sizeof(tx_chunk) - n, 0u);
  if (n != 0u) telemetry_partial = tx_chunk[n - 1u] != '\n';
  return (uint16_t)n;
}

void DbgUsb_OnSessionEnd(void)
{
  /* Called by CDC deinit after endpoints close. Remember even a reset and
   * reconfiguration that both occur between two owner-task wakeups. */
  session_epoch++;
}

void DbgUsb_Service(void)
{
  const uint32_t epoch = session_epoch;
  if (epoch != observed_session_epoch)
  {
    tx_in_flight = 0u;
    tx_len = 0u;
    dbg_clear_streams();
    taskENTER_CRITICAL();
    dbg_stats.usb_disconnect_count += epoch - observed_session_epoch;
    taskEXIT_CRITICAL();
    observed_session_epoch = epoch;
  }
  CDC_ResumeRx_FS();
  /* Suspend is temporary backpressure, not a session end: retain the data. */
  if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED) return;
  if (tx_in_flight)
  {
    if (!cdc_tx_ready()) return;
    wire_at_newline = tx_chunk[tx_len - 1u] == '\n';
    tx_in_flight = 0u;
    tx_len = 0u;
  }
  if (!cdc_tx_ready()) return;
  if (tx_len == 0u) tx_len = dbg_receive_next_chunk();
  if (tx_len == 0u) return;
  /* Exclude class deinit while CDC retains the pointer. Never wait here. */
  taskENTER_CRITICAL();
  if (session_epoch == observed_session_epoch && cdc_tx_ready() &&
      CDC_Transmit_FS(tx_chunk, tx_len) == USBD_OK)
    tx_in_flight = 1u;
  taskEXIT_CRITICAL();
}
