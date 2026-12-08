#pragma once

#include <stdbool.h>
#include <stdint.h>

bool NvmEeprom_Init(void);
bool NvmEeprom_ReadU32(uint16_t virt_addr, uint32_t *out_value);
bool NvmEeprom_WriteU32(uint16_t virt_addr, uint32_t value);

bool NvmEeprom_TryBeginTransaction(void);
void NvmEeprom_EndTransaction(void);
bool NvmEeprom_IsBusy(void);

/* Runtime writes have a bounded, SWEN-off owner and cooperate with the RTOS.
 * Boot-time EE_Init runs before the scheduler and uses the same flash port. */
bool NvmEeprom_FlashProgress(void);
bool NvmEeprom_FlashRefreshAllowed(void);
void NvmEeprom_RecordFlashOperation(bool erase, uint32_t cycles);
typedef struct
{
  uint32_t transactions, yields, failures, max_transaction_cycles, max_program_cycles,
      max_erase_cycles;
} nvm_eeprom_diagnostics_t;
void NvmEeprom_ReadDiagnostics(nvm_eeprom_diagnostics_t *out);
