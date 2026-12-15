#pragma once
#include <stdbool.h>
#include <stdint.h>
/* One coherent 100 Hz publication. No double arithmetic or exp in the ISR. */
typedef struct {
  float a, b, c, ratio, r_lo, r_hi;
  uint32_t valid;
} scap_lt8708_fast_leg_t;
bool ScapLt8708Math_Dac(const volatile scap_lt8708_fast_leg_t *p, bool charge,
                       float bus_A, float vc, float vb, float *dac, bool *limited);
