#pragma once
#include <stdint.h>

#define TELEMETRY_TASK_PERIOD_MS 10u

typedef struct
{
  uint32_t work_cycles_last, work_cycles_max, skipped_periods, iterations;
} telemetry_task_diagnostics_t;

void TelemetryTask_ReadDiagnostics(telemetry_task_diagnostics_t *out);
