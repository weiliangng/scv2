#ifndef APP_DIAGNOSTICS_H
#define APP_DIAGNOSTICS_H
#include <stdint.h>

typedef struct
{
  uint32_t reason, stalled_sources, tick_ms, adc_sequence;
  uint32_t pc, lr, cfsr, hfsr, clock_hz;
} app_fault_record_t;

void AppDiagnostics_CaptureReset(uint32_t flags, uint32_t watchdog_reset);
void AppDiagnostics_BootJournal(void);
uint32_t AppDiagnostics_BuildTag(void);
uint32_t AppDiagnostics_JournalSaveResult(void);
uint32_t AppDiagnostics_JournalAttempts(void);
uint32_t AppDiagnostics_ResetFlags(void);
uint32_t AppDiagnostics_WatchdogBoot(void);
uint32_t AppDiagnostics_ReadPreviousFault(app_fault_record_t *record);
void AppDiagnostics_RecordWatchdog(uint32_t sources);
/* Reason 4 uses stalled_sources as task identity bits, rather than watchdog
 * progress sources: default, USB TX, telemetry, control, CLI, UART RX, idle. */
void AppDiagnostics_RecordStackOverflow(uint32_t task_mask);
const char *AppDiagnostics_StackTaskName(uint32_t task_mask);
void AppDiagnostics_FaultFromStack(const uint32_t *stack);
#endif
