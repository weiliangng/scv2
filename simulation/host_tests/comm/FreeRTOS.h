#pragma once
#include <stdint.h>
#include <stddef.h>

typedef int BaseType_t;
typedef uint32_t TickType_t;
typedef uint32_t StackType_t;
typedef void *TaskHandle_t;
typedef struct host_stream StaticStreamBuffer_t;
typedef StaticStreamBuffer_t *StreamBufferHandle_t;

#define pdTRUE 1
#define pdFALSE 0
#define portMAX_DELAY 0xFFFFFFFFu
#define eSetBits 1u
#define pdMS_TO_TICKS(x) (x)

struct host_stream
{
  uint8_t *storage;
  size_t capacity;
  size_t head;
  size_t size;
};

extern uint32_t g_host_critical_nesting;

/* The production code uses configASSERT in dbg_write.  A failed assertion is
 * a test failure, not a host abort, so the harness records it explicitly. */
void HostAssertFailed(const char *expression);
#define configASSERT(x) do { if (!(x)) HostAssertFailed(#x); } while (0)

#define taskENTER_CRITICAL() (g_host_critical_nesting++)
#define taskEXIT_CRITICAL() (g_host_critical_nesting--)
#define portYIELD_FROM_ISR(x) ((void)(x))

StreamBufferHandle_t xStreamBufferCreateStatic(size_t size, size_t trigger,
                                               uint8_t *storage, StaticStreamBuffer_t *buffer);
size_t xStreamBufferSpacesAvailable(StreamBufferHandle_t stream);
size_t xStreamBufferBytesAvailable(StreamBufferHandle_t stream);
size_t xStreamBufferSend(StreamBufferHandle_t stream, const void *data, size_t len, TickType_t timeout);
size_t xStreamBufferSendFromISR(StreamBufferHandle_t stream, const void *data, size_t len, BaseType_t *woken);
size_t xStreamBufferReceive(StreamBufferHandle_t stream, void *data, size_t len, TickType_t timeout);
BaseType_t xTaskNotify(TaskHandle_t task, uint32_t value, int mode);
BaseType_t xTaskNotifyWait(uint32_t clear, uint32_t clear_on_exit, uint32_t *value, TickType_t timeout);
BaseType_t xTaskNotifyFromISR(TaskHandle_t task, uint32_t value, int mode, BaseType_t *woken);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
