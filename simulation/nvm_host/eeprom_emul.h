#pragma once
#include <stdint.h>
typedef unsigned EE_Status;
#define EE_OK 0u
#define EE_CONDITIONAL_ERASE 0u
#define EE_STATUSMASK_CLEANUP 2u
#define EE_STATUSMASK_ERROR 1u
EE_Status EE_Init(unsigned mode);
EE_Status EE_ReadVariable32bits(uint16_t key, uint32_t *value);
EE_Status EE_WriteVariable32bits(uint16_t key, uint32_t value);
EE_Status EE_CleanUp(void);
