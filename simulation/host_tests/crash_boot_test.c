/* Test the production boot state machine, retaining only its .noinit slot
 * across simulated resets. Hardware flash is supplied by the Python fixture. */
#include "main.h"
#include "crash_journal_flash.h"
#include "FreeRTOS.h"
#include <setjmp.h>
#include <string.h>

host_gpio_t g_host_gpio;
host_scb_t g_host_scb;
host_iwdg_t g_host_iwdg;
uint32_t g_host_irq_disabled;
volatile uint8_t g_app_watchdog_failed;
uint32_t SystemCoreClock = 16000000u;
volatile uint32_t g_adc_seq_count = 123u;
const uint32_t __firmware_build_id[9] = {4u, 20u, 3u, 0x554e47u, 0x12345678u};
static crash_journal_io_t s_io;
static uint32_t s_boot;

uint32_t HAL_GetTick(void) { return 1234u; }
void CrashJournalFlash_BeginBoot(void) { s_boot = 1u; g_host_gpio.ODR = 0u; }
void CrashJournalFlash_EndBoot(void) { s_boot = 0u; }
static bool read_entry(uint32_t slot, crash_journal_entry_t *entry) { return s_io.read(slot, entry); }
static bool program(uint32_t slot, uint32_t word, uint64_t value)
{
  return s_boot && !g_host_gpio.ODR && s_io.program(slot, word, value);
}
static bool erase(uint32_t page) { return s_boot && !g_host_gpio.ODR && s_io.erase(page); }
const crash_journal_io_t g_crash_journal_io = {read_entry, program, erase};

/* Including the real module allows resetting its BSS without adding firmware
 * test entrypoints or exposing its retained storage in production headers. */
#include "../../Core/Src/app_diagnostics.c"

void HostJournal_SetIo(const crash_journal_io_t *io) { s_io = *io; }
void HostJournal_Reset(uint32_t watchdog, uint32_t cold)
{
  s_reset_flags = s_watchdog_boot = s_recorded_this_boot = s_previous_valid = 0u;
  s_next_sequence = 0u;
  s_boot_journal_active = 0u;
  s_save_result = 4u;
  memset(&s_previous, 0, sizeof(s_previous));
  if (cold)
    memset((void *)&s_fault, 0, sizeof(s_fault));
  AppDiagnostics_CaptureReset(watchdog ? 0x20000000u : 0x08000000u, watchdog);
  AppDiagnostics_BootJournal();
}

/* Execute the real hook, stopping via longjmp immediately after its real
 * retained-record write instead of entering its watchdog wait forever. */
static jmp_buf s_guard_exit;
static void HostGuard_RecordAndJump(uint32_t mask)
{
  AppDiagnostics_RecordStackOverflow(mask);
  longjmp(s_guard_exit, 1);
}
StaticTask_t defaultTaskControlBlock, usbCDCTxTaskControlBlock, telemetryTaskControlBlock;
StaticTask_t myTask04ControlBlock, myTask05ControlBlock, myTask06ControlBlock;
#define AppDiagnostics_RecordStackOverflow HostGuard_RecordAndJump
#include "../../Core/Src/app_freertos.c"
#undef AppDiagnostics_RecordStackOverflow

static StaticTask_t *pxCurrentTCB;
#include "../../Middlewares/Third_Party/FreeRTOS/Source/include/stack_macros.h"

uint32_t HostGuard_Probe(uint32_t task_id, int damaged_word)
{
  static StaticTask_t unknown;
  StaticTask_t *const tasks[] = {&unknown, &defaultTaskControlBlock, &usbCDCTxTaskControlBlock,
    &telemetryTaskControlBlock, &myTask04ControlBlock, &myTask05ControlBlock,
    &myTask06ControlBlock, &xIdleTaskTCBBuffer};
  StackType_t guard[4] = {0xa5a5a5a5u, 0xa5a5a5a5u, 0xa5a5a5a5u, 0xa5a5a5a5u};
  pxCurrentTCB = tasks[task_id < 8u ? task_id : 0u];
  pxCurrentTCB->pxStack = guard;
  pxCurrentTCB->pcTaskName = (char *)1; /* A damaged name must never be read. */
  if (damaged_word >= 0 && damaged_word < 4)
    guard[damaged_word] ^= 1u;
  g_host_irq_disabled = g_host_gpio.BSRR = g_host_iwdg.KR = 0u;
  g_app_watchdog_failed = 0u;
  if (!setjmp(s_guard_exit))
  {
    taskCHECK_FOR_STACK_OVERFLOW();
    return 0u;
  }
  return g_host_irq_disabled && g_app_watchdog_failed &&
         g_host_gpio.BSRR == (GPIO_SWEN_Pin << 16u) && g_host_iwdg.KR == 0xccccu ? 1u : 2u;
}
