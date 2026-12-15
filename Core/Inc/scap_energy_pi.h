#pragma once
#include <stdbool.h>
typedef struct
{
  float z;
  float trim;
  float kp, ki, target, limit;
  bool recovering;
  bool enabled; /* Runtime on/off gate; disabled output and integration are zero. */
} scap_energy_pi_t;

void ScapEnergyPi_Init(scap_energy_pi_t *state, float kp, float ki, float target, float limit);
/* Clear proportional/integral state on a transition. Re-enabling therefore
 * starts from z=0; disabling suppresses output and integration. */
void ScapEnergyPi_SetEnabled(scap_energy_pi_t *state, bool enabled);
float ScapEnergyPi_Preview(const scap_energy_pi_t *state, float energy_j);
void ScapEnergyPi_Observe(scap_energy_pi_t *state, float energy_j, float dt_s, bool integrate,
                          bool controllable);
void ScapEnergyPi_Hold(scap_energy_pi_t *state, float applied_trim_w);

