#include "scap_lt8708_math.h"
#include <math.h>

bool ScapLt8708Math_Dac(const volatile scap_lt8708_fast_leg_t *p, bool charge,
                       float bus_A, float vc, float vb, float *dac, bool *limited)
{
  *limited = false;
  if (!p->valid || !isfinite(bus_A) || !isfinite(vc) || !isfinite(vb) ||
      vb < 10.0f || vc < 1.0f || fabsf(bus_A) < 0.2f ||
      (charge != (bus_A > 0.0f)))
    return false;
  const float r = vc / vb;
  /* Ratio-dependent coefficients are cached, not evaluated in the ADC ISR. */
  if (r < p->r_lo || r > p->r_hi || fabsf(r - p->ratio) > 0.005f ||
      !isfinite(p->a) || p->a >= -0.5f || !isfinite(p->b) || !isfinite(p->c))
    return false;
  const float q = bus_A;
  if (charge != (q > 0.0f)) return false;
  float io = fabsf(q) / r;
  if (io > 13.0f) { io = 13.0f; *limited = true; }
  /* The C port's scale is (fullscale+1)/4, NOT the older document's /1000. */
  const float code = 2048.0f + 1024.0f * ((r * io - p->b - p->c * io * io / vb) / p->a);
  if (!isfinite(code)) return false;
  *dac = fminf(4095.0f, fmaxf(0.0f, code));
  *limited |= code != *dac;
  return true;
}
