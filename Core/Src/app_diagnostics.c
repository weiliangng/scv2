#include "app_diagnostics.h"
#include "crash_journal_flash.h"
#include "main.h"
#include "shared_state.h"

#define RECORD_PENDING 0x53434633u
#define RECORD_SAVED 0xacbcb9ccu
#define MAX_SAVE_ATTEMPTS 3u

typedef struct
{
  app_fault_record_t fault;
  uint32_t sequence, reset_flags, build_tag, attempts;
} retained_body_t;

typedef struct
{
  uint32_t magic;
  retained_body_t body;
  uint32_t checksum;
} persistent_fault_t;

_Static_assert(sizeof(persistent_fault_t) == 60u, "Retained record layout");
static volatile persistent_fault_t s_fault __attribute__((section(".noinit")));
static uint32_t s_reset_flags, s_watchdog_boot, s_recorded_this_boot, s_previous_valid;
static uint32_t s_next_sequence, s_save_result = 4u;
static uint32_t s_boot_journal_active;
static app_fault_record_t s_previous;

uint32_t AppDiagnostics_BuildTag(void)
{
  /* ELF GNU SHA-1 build-id: 12-byte note header, 4-byte GNU name, then digest. */
  extern const uint32_t __firmware_build_id[];
  return __firmware_build_id[4];
}

static uint32_t next_sequence(uint32_t current)
{
  return current == UINT32_MAX ? 1u : current + 1u;
}

static uint32_t checksum(const retained_body_t *r)
{
  const uint8_t *bytes = (const uint8_t *)r;
  uint32_t v = 2166136261u;
  for (unsigned i = 0; i < sizeof(*r); ++i)
    v = (v ^ bytes[i]) * 16777619u;
  return v;
}

static uint32_t read_retained(retained_body_t *r)
{
  if (s_fault.magic != RECORD_PENDING && s_fault.magic != RECORD_SAVED)
    return 0u;
  *r = s_fault.body;
  return checksum(r) == s_fault.checksum && r->fault.reason != 0u &&
         r->attempts <= MAX_SAVE_ATTEMPTS;
}

static void retain(const retained_body_t *r)
{
  s_fault.magic = 0u;
  s_fault.body = *r;
  s_fault.checksum = checksum(r);
  __DMB();
  s_fault.magic = RECORD_PENDING;
  __DSB();
}

static void record_fault(const app_fault_record_t *r)
{
  retained_body_t pending;
  if (s_boot_journal_active && read_retained(&pending) && s_fault.magic == RECORD_PENDING)
    return; /* A fault during saving must not reset the original retry limit. */
  const retained_body_t body = {
      .fault = *r, .sequence = s_next_sequence, .build_tag = AppDiagnostics_BuildTag()};
  retain(&body);
  s_recorded_this_boot = 1u;
}

uint32_t AppDiagnostics_ReadPreviousFault(app_fault_record_t *r)
{
  retained_body_t retained;
  if (read_retained(&retained))
    *r = retained.fault;
  else if (s_previous_valid)
    *r = s_previous;
  else
  {
    crash_journal_entry_t entry;
    if (!CrashJournal_ReadNewest(&g_crash_journal_io, 0u, &entry))
      return 0u;
    *r = entry.fault;
  }
  return 1u;
}

void AppDiagnostics_CaptureReset(uint32_t flags, uint32_t watchdog_reset)
{
  s_reset_flags = flags;
  s_watchdog_boot = watchdog_reset;
  retained_body_t previous;
  if (!watchdog_reset && read_retained(&previous))
  {
    s_previous = previous.fault;
    s_previous_valid = 1u;
    if (s_fault.magic == RECORD_SAVED)
      s_fault.magic = 0u;
  }
}

void AppDiagnostics_BootJournal(void)
{
  /* Before HAL/ADC/RTOS startup. Only SWEN is configured, and only as low.
   * No flash erase/program operation is exposed to the running controller. */
  s_boot_journal_active = 1u;
  CrashJournalFlash_BeginBoot();
  retained_body_t body;
  uint32_t retained = read_retained(&body);
  if (s_watchdog_boot && retained && s_fault.magic == RECORD_SAVED)
  {
    /* The deliberate watchdog boot latch can reset repeatedly. Never turn
     * those repeats into additional records or erase/program wear. */
    CrashJournalFlash_EndBoot();
    s_boot_journal_active = 0u;
    return;
  }
  crash_journal_summary_t summary;
  CrashJournal_Scan(&g_crash_journal_io, &summary);
  s_next_sequence = next_sequence(summary.latest_sequence);
  if (s_watchdog_boot && !retained)
  {
    const app_fault_record_t fault = {.reason = 3u, .clock_hz = SystemCoreClock};
    record_fault(&fault);
    retained = read_retained(&body);
  }
  if (retained && s_fault.magic == RECORD_PENDING)
  {
    if (body.attempts >= MAX_SAVE_ATTEMPTS)
      s_save_result = 5u;
    else
    {
      if (!body.sequence)
        body.sequence = s_next_sequence;
      if (!body.reset_flags)
        body.reset_flags = s_reset_flags;
      body.attempts++;
      retain(&body); /* Event identity precedes flash, for idempotent retry. */
      const crash_journal_entry_t entry = {.sequence = body.sequence,
                                           .reset_flags = body.reset_flags,
                                           .build_tag = body.build_tag,
                                           .fault = body.fault};
      s_save_result = (uint32_t)CrashJournal_Append(&g_crash_journal_io, &entry);
      if (s_save_result == CRASH_JOURNAL_OK || s_save_result == CRASH_JOURNAL_ALREADY_SAVED)
      {
        s_previous = body.fault;
        s_previous_valid = 1u;
        __DMB();
        s_fault.magic = s_watchdog_boot ? RECORD_SAVED : 0u;
        __DSB();
      }
      /* Also catches a commit that succeeded but whose verification failed. */
      CrashJournal_Scan(&g_crash_journal_io, &summary);
      s_next_sequence = next_sequence(summary.latest_sequence);
    }
  }
  CrashJournalFlash_EndBoot();
  s_boot_journal_active = 0u;
}

uint32_t AppDiagnostics_JournalSaveResult(void) { return s_save_result; }
uint32_t AppDiagnostics_JournalAttempts(void)
{
  retained_body_t body;
  return read_retained(&body) ? body.attempts : 0u;
}

uint32_t AppDiagnostics_ResetFlags(void) { return s_reset_flags; }
uint32_t AppDiagnostics_WatchdogBoot(void) { return s_watchdog_boot; }

void AppDiagnostics_RecordWatchdog(uint32_t sources)
{
  if (s_recorded_this_boot)
    return;
  app_fault_record_t r = {.reason = 1u,
                          .stalled_sources = sources,
                          .tick_ms = HAL_GetTick(),
                          .adc_sequence = g_adc_seq_count,
                          .clock_hz = SystemCoreClock};
  record_fault(&r);
}

void AppDiagnostics_RecordStackOverflow(uint32_t task_mask)
{
  const app_fault_record_t r = {.reason = 4u,
                                .stalled_sources = task_mask,
                                .tick_ms = HAL_GetTick(),
                                .adc_sequence = g_adc_seq_count,
                                .clock_hz = SystemCoreClock};
  record_fault(&r);
}

const char *AppDiagnostics_StackTaskName(uint32_t task_mask)
{
  switch (task_mask)
  {
  case 1u:
    return "default/watchdog";
  case 2u:
    return "USB TX";
  case 4u:
    return "telemetry";
  case 8u:
    return "control";
  case 16u:
    return "CLI";
  case 32u:
    return "UART RX";
  case 64u:
    return "idle";
  default:
    return "unknown";
  }
}

/* Invoked from exception handlers. Preserve the original PC before the existing
 * watchdog/reset handling takes over; never attempt to resume faulting code. */
__attribute__((used, externally_visible))
void AppDiagnostics_FaultFromStack(const uint32_t *stack)
{
  /* Also reset autonomously if an exception occurred before MX_IWDG_Init.
   * Starting an already running IWDG leaves its runtime timeout unchanged. */
  IWDG->KR = 0xccccu;
  GPIO_SWEN_GPIO_Port->BSRR = (uint32_t)GPIO_SWEN_Pin << 16u;
  app_fault_record_t r = {.reason = 2u,
                          .tick_ms = HAL_GetTick(),
                          .adc_sequence = g_adc_seq_count,
                          .cfsr = SCB->CFSR,
                          .hfsr = SCB->HFSR,
                          .clock_hz = SystemCoreClock};
  const uintptr_t address = (uintptr_t)stack;
  if ((address & 3u) == 0u && address >= 0x20000000u && address <= 0x20007fe0u)
  {
    r.lr = stack[5];
    r.pc = stack[6];
  }
  record_fault(&r);
  while (1)
  {
  }
}
