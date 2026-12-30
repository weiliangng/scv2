#ifndef TELEMETRY_RTT_H
#define TELEMETRY_RTT_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t records_queued;
  uint32_t records_dropped;
  uint32_t bytes_queued;
} TelemetryRttStats;

extern volatile TelemetryRttStats g_telemetry_rtt_stats;
void TelemetryRtt_Init(void);
/* Single telemetry-task producer. Identical complete CSV records to USART1;
 * neither a missing probe nor a full RTT ring may block the controller. */
bool TelemetryRtt_TryWritePair(const uint8_t *data, uint16_t len,
                             const uint8_t *extra, uint16_t extra_len);
#endif
