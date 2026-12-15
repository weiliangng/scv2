#ifndef SCAP_ADAPTIVE_H
#define SCAP_ADAPTIVE_H

#include <stdbool.h>
#include <stdint.h>
#include "scap_adaptive_core.h"

/* T2 learn_flags additions. Bits 0-7 retain their existing meanings. */
enum
{
  SCAP_ADAPTIVE_FLAG_PI_CONTROL_SUPPORTED = 1u << 8,
  SCAP_ADAPTIVE_FLAG_PI_ENABLED = 1u << 9,
  SCAP_ADAPTIVE_FLAG_CAP_POWER_MODEL = 1u << 10,
};

typedef struct
{
  uint32_t algorithm, feedback, flags, map_version, checkpoint_generation;
  float budget, pi_trim, pi_z;
  float theta[4], coefficients[4];
  uint32_t windows[2], accepted, rejected;
  float sigma;
} scap_adaptive_status_t;

/* Bounded read-only evidence snapshot, not a copy of the 312-byte fitting core.
 * Raw moments are copied atomically; square roots/formatting happen unlocked. */
typedef struct
{
  float excitation[2][3];
  uint32_t windows[2], accepted, rejected;
  float gain_excitation, min_on_s, max_sigma_a;
  uint32_t window_ms;
  float sigma, residual, weight;
  uint32_t rejection;
} scap_adaptive_evidence_t;

void ScapAdaptive_Init(void);
void ScapAdaptive_DiagnosticObserver(uint32_t *minimum, uint32_t *mean, uint32_t *maximum);
uint32_t ScapAdaptive_Algorithm(void);
float ScapAdaptive_Preview(float energy);
void ScapAdaptive_SetAlgorithm(uint32_t algorithm);
/* Runtime PI on/off. The slow-task owner applies requested transitions,
 * clears z/trim and publishes confirmed state in learn_flags bits 8-9. */
void ScapAdaptive_SetPiEnabled(bool enabled);
bool ScapAdaptive_PiEnabled(void);
/* Returns continuous-mode trim; only new energy frames can update PI/learning. */
float ScapAdaptive_Control(uint32_t now_ms, uint32_t source, uint32_t energy_stamp, uint32_t phase,
                           bool enabled, float budget, float energy, bool continuous,
                           bool controllable, bool unlimited);
void ScapAdaptive_AccumulateFromIsr(uint32_t cycles, float vb, float vc, float il,
                                    float current_limit, bool adc_valid);
/* Called inside the IO owner's existing atomic command publication. */
void ScapAdaptive_CommitMap(void);
void ScapAdaptive_ReadStatus(scap_adaptive_status_t *status);
void ScapAdaptive_ReadEvidenceSummary(scap_adaptive_evidence_t *summary);
void ScapAdaptive_ReadEvidence(scap_adaptive_core_t *state);
void ScapAdaptive_ServicePersistence(uint32_t now_ms);
void ScapAdaptive_SaveFromLowPriority(uint32_t now_ms);
void ScapAdaptive_RequestSave(void);
bool ScapAdaptive_SetMap(float gp, float bp, float gn, float bn);
void ScapAdaptive_AdoptCalibration(void);

#endif
