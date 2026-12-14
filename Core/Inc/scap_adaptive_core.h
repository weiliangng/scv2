#ifndef SCAP_ADAPTIVE_CORE_H
#define SCAP_ADAPTIVE_CORE_H

#include <stdbool.h>
#include <stdint.h>
#include "scap_adaptive_math.h"

/* HAL-free controller state. All quantities are SI, except timestamps in ms.
 * Used by the MCU slow task and by the simulator's native backend. */
typedef struct
{
  float theta[4]; /* charge gain/offset, discharge gain/offset */
  float prior[4];
  scap_adaptive_information_t fit;
  float excitation[2][3];
  uint32_t windows[2];
  uint32_t accepted;
  uint32_t rejected;
  double anchor_totals[11];
  float anchor_energy;
  uint32_t anchor_ms;
  bool anchor_valid;
  float last_sigma;
  float last_weight;
  float last_residual;
  uint32_t rejection; /* 1 unknown, 2 energy rail, 3 ontime, 4 uncertainty, 5 solve */
  uint32_t window_ms;
  float capacity, quantum, sensor_rms, correlation_s, delay_s;
  float max_sigma_a, min_on_s, max_offset, offset_step, gain_excitation;
} scap_adaptive_core_t;

typedef struct
{
  float z;
  float trim;
  float kp, ki, target, limit;
  bool recovering;
  bool enabled; /* Runtime on/off gate; disabled output and integration are zero. */
} scap_energy_pi_t;

uint32_t ScapAdaptiveCore_Size(void);
void ScapAdaptiveCore_Init(scap_adaptive_core_t *state);
bool ScapAdaptiveCore_Observe(scap_adaptive_core_t *state, uint32_t sample_ms, float energy_j,
                              const double totals[11], bool learn_gain);
bool ScapAdaptiveCore_Validate(const scap_adaptive_core_t *state);
void ScapEnergyPi_Init(scap_energy_pi_t *state, float kp, float ki, float target, float limit);
/* Clear proportional/integral state on a transition. Re-enabling therefore
 * starts from z=0; disabling suppresses output and integration. */
void ScapEnergyPi_SetEnabled(scap_energy_pi_t *state, bool enabled);
float ScapEnergyPi_Preview(const scap_energy_pi_t *state, float energy_j);
void ScapEnergyPi_Observe(scap_energy_pi_t *state, float energy_j, float dt_s, bool integrate,
                          bool controllable);
void ScapEnergyPi_Hold(scap_energy_pi_t *state, float applied_trim_w);

#endif
