#include "scap_adaptive_core.h"

#include <math.h>
#include <string.h>

static float clamp(float v, float lo, float hi)
{
  return fminf(hi, fmaxf(lo, v));
}

uint32_t ScapAdaptiveCore_Size(void)
{
  return (uint32_t)sizeof(scap_adaptive_core_t);
}

void ScapAdaptiveCore_Init(scap_adaptive_core_t *s)
{
  memset(s, 0, sizeof(*s));
  s->theta[0] = s->theta[2] = 1.0f;
  s->prior[0] = s->prior[2] = 1.0f;
  s->window_ms = 600u;
  s->capacity = 60.0f;
  s->quantum = 1.0f;
  s->sensor_rms = 20.0f;
  s->correlation_s = 0.002f;
  s->delay_s = 0.002f;
  s->max_sigma_a = 0.5f;
  s->min_on_s = 0.05f;
  s->max_offset = 1.5f;
  s->offset_step = 0.05f;
  s->gain_excitation = 0.6f;
}

bool ScapAdaptiveCore_Validate(const scap_adaptive_core_t *s)
{
  for (unsigned i = 0; i < 4; ++i)
  {
    if (!isfinite(s->theta[i]) || !isfinite(s->prior[i]) || !isfinite(s->fit.rhs[i]))
      return false;
    const float lo = (i & 1u) ? -1.5f : 0.8f;
    const float hi = (i & 1u) ? 1.5f : 1.2f;
    if (s->theta[i] < lo || s->theta[i] > hi || s->prior[i] < lo || s->prior[i] > hi)
      return false;
    if (s->fit.information[i][i] < 0.0f)
      return false;
    for (unsigned j = 0; j < 4; ++j)
      if (!isfinite(s->fit.information[i][j]) ||
          fabsf(s->fit.information[i][j] - s->fit.information[j][i]) >
              1e-5f * fmaxf(1.0f, fabsf(s->fit.information[i][j])))
        return false;
  }
  for (unsigned d = 0; d < 2; ++d)
    for (unsigned k = 0; k < 3; ++k)
      if (!isfinite(s->excitation[d][k]))
        return false;
  return true;
}

/* Equilibrate the free-variable block before Cholesky. Fixed parameters have
 * identity rows. This also handles the initial offset-only two-variable fit. */
static bool solve_candidate(const scap_adaptive_core_t *s, uint32_t free_mask, float candidate[4])
{
  static const float precision[4] = {100.0f, 1.0f, 100.0f, 1.0f};
  float matrix[4][4] = {{0.0f}};
  float rhs[4], scale[4], solution[4];
  for (unsigned i = 0; i < 4; ++i)
    scale[i] = (free_mask & (1u << i)) ? sqrtf(s->fit.information[i][i] + precision[i]) : 1.0f;
  for (unsigned i = 0; i < 4; ++i)
  {
    if (!(free_mask & (1u << i)))
    {
      matrix[i][i] = 1.0f;
      rhs[i] = s->theta[i];
      continue;
    }
    rhs[i] = s->fit.rhs[i] + precision[i] * s->prior[i];
    for (unsigned j = 0; j < 4; ++j)
    {
      if (!(free_mask & (1u << j)))
        rhs[i] -= s->fit.information[i][j] * s->theta[j];
      else
        matrix[i][j] =
            (s->fit.information[i][j] + (i == j ? precision[i] : 0.0f)) / (scale[i] * scale[j]);
    }
    rhs[i] /= scale[i];
  }
  if (!ScapAdaptiveMath_Solve((const float (*)[4])matrix, rhs, solution))
    return false;
  for (unsigned i = 0; i < 4; ++i)
    candidate[i] = (free_mask & (1u << i)) ? solution[i] / scale[i] : s->theta[i];
  return true;
}

static bool reject(scap_adaptive_core_t *s, uint32_t reason)
{
  s->rejected++;
  s->last_weight = 0.0f;
  s->rejection = reason;
  return false;
}

bool ScapAdaptiveCore_Observe(scap_adaptive_core_t *s, uint32_t sample_ms, float energy_j,
                              const double totals[11], bool learn_gain)
{
  if (!isfinite(energy_j))
  {
    s->anchor_valid = false;
    return reject(s, 2u);
  }
  for (unsigned i = 0; i < 11; ++i)
    if (!isfinite(totals[i]))
    {
      s->anchor_valid = false;
      return reject(s, 1u);
    }
  if (!s->anchor_valid)
  {
    memcpy(s->anchor_totals, totals, sizeof(s->anchor_totals));
    s->anchor_energy = energy_j;
    s->anchor_ms = sample_ms;
    s->anchor_valid = true;
    return false;
  }
  const uint32_t elapsed_ms = sample_ms - s->anchor_ms;
  if (elapsed_ms < s->window_ms)
    return false;
  float delta[11];
  for (unsigned i = 0; i < 11; ++i)
    delta[i] = (float)(totals[i] - s->anchor_totals[i]);
  const float y = delta[4] - (energy_j - s->anchor_energy);
  const bool rails = energy_j <= 2.0f || energy_j >= s->capacity - 2.0f ||
                     s->anchor_energy <= 2.0f || s->anchor_energy >= s->capacity - 2.0f;
  const float bound = fmaxf(0.0f, delta[6]) + fmaxf(0.0f, delta[7]) +
                      s->delay_s * (float)(totals[8] + s->anchor_totals[8]);
  memcpy(s->anchor_totals, totals, sizeof(s->anchor_totals));
  s->anchor_energy = energy_j;
  s->anchor_ms = sample_ms;
  if (delta[5] > 1e-8f)
    return reject(s, 1u);
  if (rails)
    return reject(s, 2u);
  if (delta[9] + delta[10] < s->min_on_s)
    return reject(s, 3u);
  const float variance =
      s->quantum * s->quantum / 6.0f +
      2.0f * s->sensor_rms * s->sensor_rms * s->correlation_s * ((float)elapsed_ms * 0.001f) +
      bound * bound / 3.0f + 0.0025f;
  s->last_sigma = sqrtf(variance);
  const float h = delta[1] + delta[3];
  if (h <= 1e-6f || s->last_sigma / h > s->max_sigma_a)
    return reject(s, 4u);
  const float weight = 1.0f / variance;
  if (!ScapAdaptiveMath_Accumulate(&s->fit, delta, y, weight))
    return reject(s, 5u);
  s->last_weight = weight;
  s->rejection = 0u;
  uint32_t active = 0u, free_mask = (1u << 1) | (1u << 3);
  for (unsigned d = 0; d < 2; ++d)
  {
    if (delta[9 + d] >= s->min_on_s)
    {
      active |= 1u << d;
      const float x = delta[2 * d] / delta[2 * d + 1];
      const float ex = weight * delta[2 * d + 1] * delta[2 * d + 1];
      s->excitation[d][0] += ex;
      s->excitation[d][1] += ex * x;
      s->excitation[d][2] += ex * x * x;
    }
    const float w = s->excitation[d][0];
    const float mean = w > 0 ? s->excitation[d][1] / w : 0;
    const float variance_x = w > 0 ? fmaxf(0, s->excitation[d][2] / w - mean * mean) : 0;
    if (learn_gain && s->windows[d] >= 5u && variance_x >= s->gain_excitation * s->gain_excitation)
      free_mask |= 1u << (2 * d);
  }
  float candidate[4];
  if (!solve_candidate(s, free_mask, candidate))
    return reject(s, 5u);
  s->last_residual = y;
  for (unsigned i = 0; i < 4; ++i)
    s->last_residual -= delta[i] * s->theta[i];
  bool changed = false;
  for (unsigned d = 0; d < 2; ++d)
  {
    if (!(active & (1u << d)))
      continue;
    const unsigned b = 2 * d + 1, g = 2 * d;
    const float offset =
        clamp(s->theta[b] + clamp(candidate[b] - s->theta[b], -s->offset_step, s->offset_step),
              -s->max_offset, s->max_offset);
    changed |= offset != s->theta[b];
    s->theta[b] = offset;
    if (free_mask & (1u << g))
    {
      const float gain =
          clamp(s->theta[g] + clamp(candidate[g] - s->theta[g], -0.005f, 0.005f), 0.8f, 1.2f);
      changed |= gain != s->theta[g];
      s->theta[g] = gain;
    }
    s->windows[d]++;
  }
  s->accepted++;
  return changed;
}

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
