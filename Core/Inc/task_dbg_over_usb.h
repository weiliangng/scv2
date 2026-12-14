/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : task_dbg_over_usb.h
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
#ifndef TASK_DBG_OVER_USB_H
#define TASK_DBG_OVER_USB_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
  uint32_t cli_bytes_queued;
  uint32_t telemetry_records_queued;
  uint32_t telemetry_records_dropped;
  uint32_t telemetry_bytes_queued;
  uint32_t usb_disconnect_count;
} DbgUsbStats;

/* The telemetry task is the sole USB TX consumer. It calls AttachTask once,
 * Service between periodic snapshots, and Wait only until its next deadline.
 * Service is nonblocking, including when USB is absent or the host stalls.
 * CLI output has a separate blocking producer and unchanged queue capacity.
 * Telemetry admission is nonblocking and whole-record; overload is counted.
 * Disconnect discards queued output from the old USB session, as before.
 */
void DbgUsb_Init(void);
void DbgUsb_AttachTask(void);
void DbgUsb_Service(void);
void DbgUsb_Wait(uint32_t timeout_ticks);
void DbgUsb_RequestService(void);
/* USB lifecycle callback; nonblocking and safe before scheduler startup. */
void DbgUsb_OnSessionEnd(void);

// Called from the USB CDC TX-complete callback (ISR context) to wake the TX task.
void DbgUsb_OnTxCompleteFromISR(void);

// Enqueue raw bytes for USB CDC transmission from task context. CLI output is
// queued completely before this function returns.
void dbg_write(const uint8_t *data, uint16_t len);
// Attempt to enqueue one complete telemetry record without blocking. Returns
// false when USB is unavailable or the telemetry queue lacks enough space.
bool dbg_try_write(const uint8_t *data, uint16_t len);
// Copy USB-output counters into caller-provided storage.
void DbgUsb_GetStats(DbgUsbStats *stats);

#ifdef __cplusplus
}
#endif

#endif /* TASK_DBG_OVER_USB_H */
