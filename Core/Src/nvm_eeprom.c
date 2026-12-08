#include "nvm_eeprom.h"

#include "eeprom_emul.h"
#include "stm32g4xx_hal.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "app_watchdog.h"
#include "scap_io_owner.h"

#define NVM_TRANSACTION_BUDGET_MS 250u
#define NVM_COOPERATE_INTERVAL_MS 2u
static volatile bool s_transaction;
static bool s_runtime_transaction, s_transaction_failed;
static TaskHandle_t s_owner;
static uint32_t s_started_cycles, s_last_yield_cycles;
static nvm_eeprom_diagnostics_t s_diagnostics;

static bool runtime_permitted(void)
{
  return s_transaction && s_runtime_transaction && !s_transaction_failed &&
         !g_app_watchdog_failed && __get_IPSR() == 0u && xTaskGetCurrentTaskHandle() == s_owner &&
         !(GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) &&
         (uint32_t)(DWT->CYCCNT - s_started_cycles) <
             (SystemCoreClock / 1000u) * NVM_TRANSACTION_BUDGET_MS;
}

static bool fail_transaction(void)
{
  if (!s_transaction_failed)
  {
    s_diagnostics.failures++;
    s_transaction_failed = true;
    AppWatchdog_FlashFailed();
  }
  return false;
}

bool NvmEeprom_FlashRefreshAllowed(void) { return runtime_permitted(); }

bool NvmEeprom_FlashProgress(void)
{
  if (!s_runtime_transaction)
    return xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED;
  if (!runtime_permitted())
    return fail_transaction();
  const uint32_t now = DWT->CYCCNT;
  if ((uint32_t)(now - s_last_yield_cycles) >=
      (SystemCoreClock / 1000u) * NVM_COOPERATE_INTERVAL_MS)
  {
    /* Only this task owns the paused controller. CLI-owned transactions must
     * not manufacture control progress. Normal supervision still checks ADC
     * and telemetry independently while we yield to the supervisor. */
    extern osThreadId slowAdcTaskHandle;
    if (s_owner == (TaskHandle_t)slowAdcTaskHandle)
      AppWatchdog_Heartbeat(APP_WATCHDOG_TASK_CONTROL);
    s_diagnostics.yields++;
    osDelay(1u);
    s_last_yield_cycles = DWT->CYCCNT;
    if (!runtime_permitted())
      return fail_transaction();
  }
  return true;
}

void NvmEeprom_RecordFlashOperation(bool erase, uint32_t cycles)
{
  if (!s_runtime_transaction)
    return;
  uint32_t *maximum = erase ? &s_diagnostics.max_erase_cycles : &s_diagnostics.max_program_cycles;
  if (cycles > *maximum)
    *maximum = cycles;
}

void NvmEeprom_ReadDiagnostics(nvm_eeprom_diagnostics_t *out)
{
  const uint32_t p = __get_PRIMASK();
  __disable_irq();
  *out = s_diagnostics;
  if (!p)
    __enable_irq();
}

bool NvmEeprom_Init(void)
{
  HAL_FLASH_Unlock();
  EE_Status status = EE_Init(EE_CONDITIONAL_ERASE);
  HAL_FLASH_Lock();
  return status == EE_OK;
}

bool NvmEeprom_ReadU32(uint16_t virt_addr, uint32_t *out_value)
{
  if (out_value == NULL)
  {
    return false;
  }

  EE_Status status = EE_ReadVariable32bits(virt_addr, out_value);
  return status == EE_OK;
}

bool NvmEeprom_WriteU32(uint16_t virt_addr, uint32_t value)
{
  if (!s_transaction || (s_runtime_transaction && !runtime_permitted()))
    return false;
  HAL_FLASH_Unlock();

  EE_Status status = EE_WriteVariable32bits(virt_addr, value);
  if ((status & EE_STATUSMASK_CLEANUP) == EE_STATUSMASK_CLEANUP)
  {
    status |= EE_CleanUp();
  }

  HAL_FLASH_Lock();

  return (status & EE_STATUSMASK_ERROR) == 0U;
}

bool NvmEeprom_TryBeginTransaction(void)
{
  if (__get_IPSR() || xTaskGetSchedulerState() == taskSCHEDULER_SUSPENDED)
    return false;
  const uint32_t p = __get_PRIMASK();
  __disable_irq();
  control_fast_command_t command;
  ScapIo_ReadFastCommand(&command);
  const bool ok = !s_transaction && !(GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) &&
                  !command.swen_output_request && !g_app_watchdog_failed;
  if (ok)
  {
    s_runtime_transaction = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    s_owner = s_runtime_transaction ? xTaskGetCurrentTaskHandle() : NULL;
    s_transaction_failed = false;
    s_started_cycles = DWT->CYCCNT;
    s_last_yield_cycles = s_started_cycles - (SystemCoreClock / 1000u) * NVM_COOPERATE_INTERVAL_MS;
    if (s_runtime_transaction)
      s_diagnostics.transactions++;
    s_transaction = true;
  }
  if (!p)
    __enable_irq();
  return ok;
}
void NvmEeprom_EndTransaction(void)
{
  if (s_runtime_transaction)
  {
    const uint32_t elapsed = DWT->CYCCNT - s_started_cycles;
    if (elapsed > s_diagnostics.max_transaction_cycles)
      s_diagnostics.max_transaction_cycles = elapsed;
    if (!runtime_permitted())
      (void)fail_transaction();
  }
  s_transaction = false;
  s_runtime_transaction = false;
  s_owner = NULL;
}
bool NvmEeprom_IsBusy(void) { return s_transaction; }
