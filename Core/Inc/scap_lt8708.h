#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* Init before scheduler; thereafter only the existing low-priority CLI task
 * mutates the local estimator. Referee/PI ownership remains in the slow task. */
bool ScapLt8708_Init(uint32_t *generation);
void ScapLt8708_Service1kHz(void);
float ScapLt8708_DacFromIsr(float bus_A, float vc, float vb, bool charge, float fallback);
bool ScapLt8708_IsLimited(void);
bool ScapLt8708_ResetPending(void);
uint32_t ScapLt8708_LockedMask(void);
void ScapLt8708_RequestReset(void);
bool ScapLt8708_Save(uint32_t *generation);
size_t ScapLt8708_Format(char *out, size_t size, unsigned dir, uint32_t now_ms);

