/* Compile the production transaction owner against deterministic clock/RTOS I/O.
 * No replica of its ownership, deadline or yield logic lives in this fixture. */
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "eeprom_emul.h"
#include "scap_io_owner.h"
#include "nvm_eeprom.h"
#include "scap_persistence_policy.h"
static scap_save_quiet_t host_quiet;
host_gpio_t host_gpio;
host_dwt_t host_dwt;
uint32_t SystemCoreClock = 96000000u, host_ipsr, host_primask;
volatile uint8_t g_app_watchdog_failed;
osThreadId slowAdcTaskHandle = (void *)1;
static unsigned scheduler, yields, heartbeats, failures, writes;
static uintptr_t current_task = 1;
static bool requested;
int xTaskGetSchedulerState(void) { return (int)scheduler; }
TaskHandle_t xTaskGetCurrentTaskHandle(void) { return (void *)current_task; }
void osDelay(unsigned ticks) { yields++; host_dwt.CYCCNT += ticks * 96000u; }
void AppWatchdog_Heartbeat(int task) { (void)task; heartbeats++; }
void AppWatchdog_FlashFailed(void) { failures++; g_app_watchdog_failed = 1; }
void ScapIo_ReadFastCommand(control_fast_command_t *out) { out->swen_output_request = requested; }
void HAL_FLASH_Unlock(void) {}
void HAL_FLASH_Lock(void) {}
EE_Status EE_Init(unsigned mode) { (void)mode; return EE_OK; }
EE_Status EE_ReadVariable32bits(uint16_t key, uint32_t *value)
{ (void)key; *value = 0; return EE_OK; }
EE_Status EE_WriteVariable32bits(uint16_t key, uint32_t value)
{ (void)key; (void)value; writes++; return EE_OK; }
EE_Status EE_CleanUp(void) { return EE_OK; }

__declspec(dllexport) void Host_Reset(void)
{
  NvmEeprom_EndTransaction();
  host_gpio.ODR = host_dwt.CYCCNT = host_ipsr = host_primask = 0;
  scheduler = taskSCHEDULER_RUNNING; current_task = 1; requested = false;
  g_app_watchdog_failed = 0; yields = heartbeats = failures = writes = 0;
  host_quiet = (scap_save_quiet_t){0};
}
__declspec(dllexport) bool Host_Quiet(uint32_t now_ms, float load_w)
{
  return ScapPersistence_Quiet(&host_quiet, now_ms, load_w);
}
__declspec(dllexport) void Host_Set(unsigned key, unsigned value)
{
  switch (key) {
  case 0: scheduler = value; break;
  case 1: current_task = value; break;
  case 2: host_gpio.ODR = value ? GPIO_SWEN_Pin : 0; break;
  case 3: requested = value != 0; break;
  case 4: host_dwt.CYCCNT += value; break;
  case 5: host_ipsr = value; break;
  case 6: g_app_watchdog_failed = (uint8_t)value; break;
  }
}
__declspec(dllexport) unsigned Host_Get(unsigned key)
{
  switch (key) { case 0: return yields; case 1: return heartbeats;
  case 2: return failures; case 3: return writes; default: return host_primask; }
}
