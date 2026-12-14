/* Host harness for the primary agent's communications design.
 *
 * Links the real task_dbg_over_usb.c, usbd_cdc_if.c and telemetry_uart.c
 * against host FreeRTOS/USB/UART stubs.  The real usb_cli.c is intentionally
 * not linked because it pulls the full HAL/control firmware; UsbCli_OnRx is
 * replaced by a capacity-controlled mock so the actual CDC adapter's pending
 * packet and re-arm transitions can still be exercised.
 */
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_def.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "stm32g4xx_hal.h"
#include "usb_cli.h"
#include "task_dbg_over_usb.h"
#include "telemetry_uart.h"
#include "scap_readonly_telemetry.h"

#include <stdbool.h>
#include <string.h>

uint32_t g_host_critical_nesting;
uint32_t g_host_assert_count;
static TaskHandle_t s_current_task;
static uint32_t s_notify_bits;
static uint32_t s_notify_waits;
USBD_HandleTypeDef hUsbDeviceFS;
static USBD_CDC_HandleTypeDef s_cdc;

static uint8_t s_tx_snapshot[512];
static uint16_t s_tx_snapshot_len;
static const uint8_t *s_tx_ptr;
static uint16_t s_tx_ptr_len;
static uint32_t s_tx_count;
static uint32_t s_tx_started_inside_critical;
static uint32_t s_rearm_count;
static uint32_t s_rearm_inside_critical;
static uint8_t s_class_busy;

static uint8_t s_cli_space = 255u;
static uint8_t s_cli_bytes[512];
static uint32_t s_cli_len;
static uint32_t s_cli_calls;
static DbgUsbStats s_stats_base;

void HostAssertFailed(const char *expression)
{
  (void)expression;
  g_host_assert_count++;
}

void Error_Handler(void)
{
}

/* ---- FreeRTOS stream/notification stubs -------------------------------- */

StreamBufferHandle_t xStreamBufferCreateStatic(size_t size, size_t trigger,
                                               uint8_t *storage, StaticStreamBuffer_t *buffer)
{
  (void)trigger;
  buffer->storage = storage;
  buffer->capacity = size;
  buffer->head = 0u;
  buffer->size = 0u;
  return buffer;
}

size_t xStreamBufferSpacesAvailable(StreamBufferHandle_t stream)
{
  /* FreeRTOS stream buffers reserve one byte of index space. */
  if ((stream == NULL) || (stream->capacity == 0u))
  {
    return 0u;
  }
  return stream->capacity - stream->size - 1u;
}

size_t xStreamBufferBytesAvailable(StreamBufferHandle_t stream)
{
  return stream ? stream->size : 0u;
}

size_t xStreamBufferSend(StreamBufferHandle_t stream, const void *data, size_t len, TickType_t timeout)
{
  (void)timeout;
  if ((stream == NULL) || (len > xStreamBufferSpacesAvailable(stream)))
  {
    return 0u;
  }
  const uint8_t *src = (const uint8_t *)data;
  for (size_t i = 0u; i < len; ++i)
  {
    stream->storage[(stream->head + i) % stream->capacity] = src[i];
  }
  stream->head = (stream->head + len) % stream->capacity;
  stream->size += len;
  return len;
}

size_t xStreamBufferSendFromISR(StreamBufferHandle_t stream, const void *data, size_t len, BaseType_t *woken)
{
  const size_t sent = xStreamBufferSend(stream, data, len, 0u);
  if ((sent != 0u) && (woken != NULL))
  {
    *woken = pdTRUE;
  }
  return sent;
}

size_t xStreamBufferReceive(StreamBufferHandle_t stream, void *data, size_t len, TickType_t timeout)
{
  (void)timeout;
  if (stream == NULL)
  {
    return 0u;
  }
  const size_t count = len < stream->size ? len : stream->size;
  uint8_t *dst = (uint8_t *)data;
  const size_t start = (stream->head + stream->capacity - stream->size) % stream->capacity;
  for (size_t i = 0u; i < count; ++i)
  {
    dst[i] = stream->storage[(start + i) % stream->capacity];
  }
  stream->size -= count;
  return count;
}

BaseType_t xTaskNotify(TaskHandle_t task, uint32_t value, int mode)
{
  (void)task;
  (void)mode;
  s_notify_bits |= value;
  return pdTRUE;
}

BaseType_t xTaskNotifyWait(uint32_t clear, uint32_t clear_on_exit, uint32_t *value, TickType_t timeout)
{
  (void)timeout;
  s_notify_waits++;
  if (clear != 0u)
  {
    s_notify_bits &= ~clear;
  }
  if (value != NULL)
  {
    *value = s_notify_bits;
  }
  if (clear_on_exit != 0u)
  {
    s_notify_bits &= ~clear_on_exit;
  }
  else
  {
    s_notify_bits = 0u;
  }
  return pdTRUE;
}

BaseType_t xTaskNotifyFromISR(TaskHandle_t task, uint32_t value, int mode, BaseType_t *woken)
{
  (void)task;
  (void)mode;
  s_notify_bits |= value;
  if (woken != NULL)
  {
    *woken = pdTRUE;
  }
  return pdTRUE;
}

TaskHandle_t xTaskGetCurrentTaskHandle(void)
{
  return s_current_task;
}

void osDelay(uint32_t ms)
{
  (void)ms;
}

/* ---- USB device class stubs -------------------------------------------- */

uint8_t USBD_CDC_SetTxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff, uint32_t length)
{
  if ((pdev == NULL) || (pdev->pClassData == NULL))
  {
    return USBD_FAIL;
  }
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)pdev->pClassData;
  hcdc->TxBuffer = pbuff;
  hcdc->TxLength = length;
  return USBD_OK;
}

uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *pdev, uint8_t *pbuff)
{
  if ((pdev == NULL) || (pdev->pClassData == NULL))
  {
    return USBD_FAIL;
  }
  ((USBD_CDC_HandleTypeDef *)pdev->pClassData)->RxBuffer = pbuff;
  return USBD_OK;
}

uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *pdev)
{
  if ((pdev == NULL) || (pdev->pClassData == NULL))
  {
    return USBD_FAIL;
  }
  s_rearm_count++;
  s_rearm_inside_critical = g_host_critical_nesting;
  return USBD_OK;
}

uint8_t USBD_CDC_TransmitPacket(USBD_HandleTypeDef *pdev)
{
  if ((pdev == NULL) || (pdev->pClassData == NULL) || s_class_busy)
  {
    return USBD_BUSY;
  }
  USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)pdev->pClassData;
  if (hcdc->TxState != 0u)
  {
    return USBD_BUSY;
  }
  if ((hcdc->TxBuffer == NULL) || (hcdc->TxLength == 0u) || (hcdc->TxLength > sizeof(s_tx_snapshot)))
  {
    return USBD_FAIL;
  }
  hcdc->TxState = 1u;
  s_tx_ptr = hcdc->TxBuffer;
  s_tx_ptr_len = (uint16_t)hcdc->TxLength;
  s_tx_snapshot_len = (uint16_t)hcdc->TxLength;
  memcpy(s_tx_snapshot, hcdc->TxBuffer, s_tx_snapshot_len);
  s_tx_count++;
  s_tx_started_inside_critical = g_host_critical_nesting;
  return USBD_OK;
}

/* Capacity-controlled stand-in for the real CLI RX stream admission. */
bool UsbCli_OnRx(const uint8_t *buf, uint32_t len)
{
  s_cli_calls++;
  if (len == 0u)
  {
    return true;
  }
  if ((buf == NULL) || (len > s_cli_space) || (s_cli_len + len > sizeof(s_cli_bytes)))
  {
    return false;
  }
  memcpy(&s_cli_bytes[s_cli_len], buf, len);
  s_cli_len += len;
  s_cli_space = (uint8_t)(s_cli_space - len);
  return true;
}

/* ---- USART telemetry stubs --------------------------------------------- */

static UART_HandleTypeDef s_uart;
static uint8_t s_uart_last[1024];
static uint16_t s_uart_last_len;
static uint32_t s_uart_transmits;

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, uint8_t *data, uint16_t len)
{
  if ((huart == NULL) || (huart->state != HAL_UART_STATE_READY) || (data == NULL) || (len == 0u) ||
      (len > sizeof(s_uart_last)))
  {
    return HAL_BUSY;
  }
  memcpy(s_uart_last, data, len);
  s_uart_last_len = len;
  s_uart_transmits++;
  huart->state = HAL_BUSY;
  return HAL_OK;
}

uint32_t HAL_UART_GetState(UART_HandleTypeDef *huart)
{
  return huart ? huart->state : HAL_BUSY;
}

/* ---- Test controls ----------------------------------------------------- */

uint32_t HostComm_AssertCount(void) { return g_host_assert_count; }
uint32_t HostComm_NotifyBits(void) { return s_notify_bits; }
uint32_t HostComm_NotifyWaits(void) { return s_notify_waits; }
uint32_t HostComm_CriticalNesting(void) { return g_host_critical_nesting; }
uint32_t HostComm_TxCount(void) { return s_tx_count; }
uint32_t HostComm_RearmCount(void) { return s_rearm_count; }
uint32_t HostComm_TxInsideCritical(void) { return s_tx_started_inside_critical; }
uint32_t HostComm_RearmInsideCritical(void) { return s_rearm_inside_critical; }

static void host_set_current(TaskHandle_t task)
{
  s_current_task = task;
}

void HostComm_OnSessionEnd(void);

void HostComm_Reset(void)
{  memset(&hUsbDeviceFS, 0, sizeof(hUsbDeviceFS));
  memset(&s_cdc, 0, sizeof(s_cdc));
  memset(&s_uart, 0, sizeof(s_uart));
  hUsbDeviceFS.pClassData = &s_cdc;
  hUsbDeviceFS.dev_state = 0u;
  s_uart.state = HAL_UART_STATE_READY;
  s_notify_bits = 0u;
  s_notify_waits = 0u;
  s_tx_snapshot_len = 0u;
  s_tx_count = 0u;
  s_tx_started_inside_critical = 0u;
  s_rearm_count = 0u;
  s_rearm_inside_critical = 0u;
  s_class_busy = 0u;
  s_cli_space = 255u;
  s_cli_len = 0u;
  s_cli_calls = 0u;
  s_uart_last_len = 0u;
  s_uart_transmits = 0u;
  g_host_critical_nesting = 0u;
  g_host_assert_count = 0u;
  host_set_current((TaskHandle_t)1);
  (void)USBD_Interface_fops_FS.Init();
  DbgUsb_Init();
  DbgUsb_AttachTask();
  TelemetryUart_Init(&s_uart);
  /* Exercise the production disconnect cleanup before starting a new session.
   * The later production design performs cleanup from the CDC deinit hook, so
   * call the real fops DeInit rather than relying on a dev_state transition. */
  HostComm_OnSessionEnd();
  host_set_current((TaskHandle_t)1);
  DbgUsb_Service();
  hUsbDeviceFS.dev_state = USBD_STATE_CONFIGURED;
  DbgUsb_Service();
  DbgUsb_GetStats(&s_stats_base);
  s_cli_space = 255u;
  s_cli_len = 0u;
  s_cli_calls = 0u;
  s_tx_count = 0u;
  s_tx_snapshot_len = 0u;
}

void HostComm_SetConfigured(uint32_t configured)
{
  hUsbDeviceFS.dev_state = configured ? USBD_STATE_CONFIGURED : 0u;
}

void HostComm_SetClass(uint32_t present)
{
  hUsbDeviceFS.pClassData = present ? &s_cdc : NULL;
}

void HostComm_SetTxState(uint32_t state)
{
  s_cdc.TxState = state;
  if (state == 0u)
  {
    s_class_busy = 0u;
  }
}

void HostComm_SetClassBusy(uint32_t busy)
{
  s_class_busy = busy ? 1u : 0u;
}

void HostComm_Service(void)
{
  host_set_current((TaskHandle_t)1);
  DbgUsb_Service();
}

void HostComm_OnSessionEnd(void)
{
  (void)USBD_Interface_fops_FS.DeInit();
  s_cdc.TxState = 0u;
}

void HostComm_RequestService(void)
{
  DbgUsb_RequestService();
}

void HostComm_Wait(uint32_t ticks)
{
  host_set_current((TaskHandle_t)1);
  DbgUsb_Wait(ticks);
}

void HostComm_NotifyTxComplete(void)
{
  host_set_current((TaskHandle_t)1);
  (void)USBD_Interface_fops_FS.TransmitCplt(NULL, NULL, 0u);
}

void HostComm_CompleteUsb(void)
{
  s_cdc.TxState = 0u;
  s_class_busy = 0u;
  HostComm_NotifyTxComplete();
}

uint32_t HostComm_LastTxLen(void) { return s_tx_snapshot_len; }
uint32_t HostComm_LastTxBytes(uint8_t *out, uint32_t cap)
{
  if (s_tx_snapshot_len > cap) return 0u;
  memcpy(out, s_tx_snapshot, s_tx_snapshot_len);
  return s_tx_snapshot_len;
}
uint32_t HostComm_TxPointerByte(uint32_t index)
{
  return (s_tx_ptr != NULL && index < s_tx_ptr_len) ? s_tx_ptr[index] : 0xFFFFFFFFu;
}
uint32_t HostComm_TxPointerLen(void) { return s_tx_ptr_len; }

void HostComm_WriteCli(const uint8_t *data, uint16_t len)
{
  host_set_current((TaskHandle_t)2);
  dbg_write(data, len);
  host_set_current((TaskHandle_t)1);
}

uint32_t HostComm_TryTelemetry(const uint8_t *data, uint16_t len)
{
  host_set_current((TaskHandle_t)1);
  return dbg_try_write(data, len) ? 1u : 0u;
}

void HostComm_GetStats(DbgUsbStats *stats)
{
  DbgUsb_GetStats(stats);
}

void HostComm_GetStatsSinceReset(DbgUsbStats *stats)
{
  DbgUsbStats now;
  if (stats == NULL) return;
  DbgUsb_GetStats(&now);
  stats->cli_bytes_queued = now.cli_bytes_queued - s_stats_base.cli_bytes_queued;
  stats->telemetry_records_queued = now.telemetry_records_queued - s_stats_base.telemetry_records_queued;
  stats->telemetry_records_dropped = now.telemetry_records_dropped - s_stats_base.telemetry_records_dropped;
  stats->telemetry_bytes_queued = now.telemetry_bytes_queued - s_stats_base.telemetry_bytes_queued;
  stats->usb_disconnect_count = now.usb_disconnect_count - s_stats_base.usb_disconnect_count;
}

uint32_t HostComm_CliCalls(void) { return s_cli_calls; }
uint32_t HostComm_CliLen(void) { return s_cli_len; }
void HostComm_CliSetSpace(uint32_t space) { s_cli_space = (uint8_t)(space > 255u ? 255u : space); }
uint32_t HostComm_CliDrain(uint32_t n)
{
  if (n > s_cli_len) n = s_cli_len;
  memmove(s_cli_bytes, &s_cli_bytes[n], s_cli_len - n);
  s_cli_len -= n;
  s_cli_space = (uint8_t)(s_cli_space + n);
  return n;
}
uint32_t HostComm_CliBytes(uint8_t *out, uint32_t cap)
{
  if (s_cli_len > cap) return 0u;
  memcpy(out, s_cli_bytes, s_cli_len);
  return s_cli_len;
}

int8_t HostComm_CdcReceive(const uint8_t *data, uint32_t len)
{
  uint32_t length = len;
  return USBD_Interface_fops_FS.Receive((uint8_t *)data, &length);
}

void HostComm_FillUserRx(const uint8_t *data, uint32_t len)
{
  if (len > APP_RX_DATA_SIZE)
  {
    len = APP_RX_DATA_SIZE;
  }
  if ((data != NULL) && (len != 0u))
  {
    memcpy(UserRxBufferFS, data, len);
  }
}

uint32_t HostComm_UserRxBytes(uint8_t *out, uint32_t cap)
{
  if (cap < APP_RX_DATA_SIZE)
  {
    return 0u;
  }
  memcpy(out, UserRxBufferFS, APP_RX_DATA_SIZE);
  return APP_RX_DATA_SIZE;
}

int8_t HostComm_CdcReceiveUserRx(uint32_t len)
{
  uint32_t length = len;
  return USBD_Interface_fops_FS.Receive(UserRxBufferFS, &length);
}

void HostComm_CdcResume(void) { CDC_ResumeRx_FS(); }
void HostComm_CdcNotifySpace(void) { CDC_NotifyRxSpace_FS(); }
uint8_t *HostComm_UserRx(void) { return UserRxBufferFS; }

void HostUart_Reset(void)
{
  s_uart.state = HAL_UART_STATE_READY;
  s_uart_last_len = 0u;
  s_uart_transmits = 0u;
  memset(s_uart_last, 0, sizeof(s_uart_last));
  TelemetryUart_Init(&s_uart);
}

void HostUart_SetReady(uint32_t ready)
{
  s_uart.state = ready ? HAL_UART_STATE_READY : HAL_BUSY;
}

void HostUart_Complete(void)
{
  s_uart.state = HAL_UART_STATE_READY;
}

uint32_t HostUart_LastLen(void) { return s_uart_last_len; }
uint32_t HostUart_LastBytes(uint8_t *out, uint32_t cap)
{
  if (s_uart_last_len > cap) return 0u;
  memcpy(out, s_uart_last, s_uart_last_len);
  return s_uart_last_len;
}
uint32_t HostUart_Transmits(void) { return s_uart_transmits; }
void HostUart_GetStats(TelemetryUartStats *stats) { TelemetryUart_GetStats(stats); }
uint32_t HostTelemetry_TryWrite(const uint8_t *data, uint16_t len)
{
  return TelemetryUart_TryWrite(data, len) ? 1u : 0u;
}
uint32_t HostTelemetry_TryWritePair(const uint8_t *a, uint16_t alen, const uint8_t *b, uint16_t blen)
{
  return TelemetryUart_TryWritePair(a, alen, b, blen) ? 1u : 0u;
}

uint32_t HostD1_Format(uint8_t *out, uint32_t cap)
{
  scap_adaptive_evidence_t evidence;
  const uint32_t uid[3] = {0x003A000Eu, 0x34323031u, 0x12345678u};
  memset(&evidence, 0, sizeof(evidence));
  evidence.windows[0] = 5u;
  evidence.windows[1] = 5u;
  evidence.gain_excitation = 0.02f;
  evidence.window_ms = 600u;
  evidence.min_on_s = 0.05f;
  evidence.max_sigma_a = 0.125f;
  return (uint32_t)ScapReadonly_Format((char *)out, cap, &evidence, 123456u, 0x003A000Eu,
                                       uid, 0x08000000u);
}
