#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#define SCAP_SAVE_QUIET_LOAD_W 10.0f
#define SCAP_SAVE_QUIET_MS 3000u
#define SCAP_SAVE_SAMPLE_GAP_MS 5u

typedef struct
{
  uint32_t since_ms, last_ms;
  bool tracking;
} scap_save_quiet_t;

/* Called on every slow tick, even without a pending save. A missed observation
 * interval cannot qualify as continuously measured idle time. Unsigned elapsed
 * time handles the 32-bit tick wrap. now_ms uses the RTOS millisecond clock. */
static inline bool ScapPersistence_Quiet(scap_save_quiet_t *s, uint32_t now_ms, float load_w)
{
  const bool recent = s->tracking && (uint32_t)(now_ms - s->last_ms) <= SCAP_SAVE_SAMPLE_GAP_MS;
  s->last_ms = now_ms;
  if (!isfinite(load_w) || fabsf(load_w) >= SCAP_SAVE_QUIET_LOAD_W)
  {
    s->tracking = false;
    return false;
  }
  if (!recent)
  {
    s->since_ms = now_ms;
    s->tracking = true;
  }
  return (uint32_t)(now_ms - s->since_ms) >= SCAP_SAVE_QUIET_MS;
}
