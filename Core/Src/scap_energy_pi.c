#include "scap_energy_pi.h"
#include <math.h>
#include <string.h>
static float clamp(float x,float lo,float hi){return fminf(hi,fmaxf(lo,x));}

void ScapEnergyPi_Init(scap_energy_pi_t *s, float kp, float ki, float target, float limit)
{
  memset(s, 0, sizeof(*s));
  s->kp = kp;
  s->ki = ki;
  s->target = target;
  s->limit = limit;
  s->recovering = true;
  s->enabled = true;
}

void ScapEnergyPi_SetEnabled(scap_energy_pi_t *s, bool enabled)
{
  s->z = 0.0f;
  s->trim = 0.0f;
  /* Disabled hold paths must not later rebuild z from an old applied trim.
   * Enabled starts from a cleared integral and integrates on the next frame. */
  s->recovering = !enabled;
  s->enabled = enabled;
}

float ScapEnergyPi_Preview(const scap_energy_pi_t *s, float energy_j)
{
  if (!s->enabled)
    return 0.0f;
  return clamp(s->kp * (energy_j - s->target) + s->z, -s->limit, s->limit);
}

void ScapEnergyPi_Hold(scap_energy_pi_t *s, float applied_trim_w)
{
  s->recovering = true;
  s->trim = s->enabled ? clamp(applied_trim_w, -s->limit, s->limit) : 0.0f;
}

void ScapEnergyPi_Observe(scap_energy_pi_t *s, float energy_j, float dt_s, bool integrate,
                          bool controllable)
{
  if (!s->enabled)
  {
    s->z = 0.0f;
    s->trim = 0.0f;
    return;
  }
  if (!controllable || !isfinite(energy_j) || !isfinite(dt_s) || dt_s < 0)
    return;
  const float error = energy_j - s->target;
  const bool recovered = s->recovering;
  if (s->recovering)
  {
    s->z = s->trim - s->kp * error; /* Track the held output, even at an energy rail. */
    s->recovering = false;
  }
  const float trial = s->z + s->ki * error * fminf(dt_s, 0.3f);
  if (integrate && !recovered && fabsf(s->kp * error + trial) <= s->limit)
    s->z = trial;
  s->trim = ScapEnergyPi_Preview(s, energy_j);
}
