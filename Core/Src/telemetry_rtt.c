#include "telemetry_rtt.h"
#include "SEGGER_RTT.h"

static uint8_t s_rtt_ring[1024];
static bool s_rtt_ready;
volatile TelemetryRttStats g_telemetry_rtt_stats;

void TelemetryRtt_Init(void)
{
  SEGGER_RTT_Init();
  s_rtt_ready = SEGGER_RTT_ConfigUpBuffer(1, "SCV2 telemetry", s_rtt_ring,
      sizeof(s_rtt_ring), SEGGER_RTT_MODE_NO_BLOCK_SKIP) == 0;
}

bool TelemetryRtt_TryWritePair(const uint8_t *data, uint16_t len,
                             const uint8_t *extra, uint16_t extra_len)
{
  const unsigned total = (unsigned)len + extra_len;
  const unsigned records = extra_len ? 2u : 1u;
  if (!s_rtt_ready || data == 0 || len == 0 || (extra_len && extra == 0) ||
      total > 928u || SEGGER_RTT_GetAvailWriteSpace(1) < total)
  {
    g_telemetry_rtt_stats.records_dropped += records;
    return false;
  }
  /* The probe can only free space after admission. One task owns both writes;
   * a whole batch always fits, without a staging copy or interrupt masking. */
  (void)SEGGER_RTT_WriteSkipNoLock(1, data, len);
  if (extra_len) (void)SEGGER_RTT_WriteSkipNoLock(1, extra, extra_len);
  g_telemetry_rtt_stats.records_queued += records;
  g_telemetry_rtt_stats.bytes_queued += total;
  return true;
}
