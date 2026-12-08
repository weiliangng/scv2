#pragma once

#include <stdint.h>

void StartSlowAdcTask(void const *argument);
void TelemetrySlowAdcTask_Run(void const *argument);
uint32_t TelemetrySlowAdcTask_GetCanTxEnqueueFailureCount(void);

typedef struct
{
  uint32_t control_cycles_max, tick_gap_cycles_max, gaps_over_2ms;
  uint32_t iterations;
  uint64_t control_cycles_total;
} slow_task_diagnostics_t;
void TelemetrySlowAdcTask_ReadDiagnostics(slow_task_diagnostics_t *out);
