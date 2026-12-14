#include "scap_adaptive.h"
#include "scap_adaptive_core.h"
#include "scap_adaptive_checkpoint.h"
#include "scap_power_policy.h"
#include "scap_io_owner.h"
#include "scap_persistence_policy.h"
#include "app_constants.h"
#include "nvm_eeprom.h"
#include "shared_state.h"
#include "main.h"
#include "cmsis_os.h"

#include <math.h>
#include <string.h>

typedef struct
{
  double totals[11];
  uint32_t ms;
} observation_snapshot_t;
static observation_snapshot_t s_history[12];
static unsigned s_history_next, s_history_count;
static uint32_t s_history_ms;
static double s_totals[11];
static float s_block[11]; /* ISR-local sums, drained every slow tick. */
static uint32_t s_last_cycles;
static float s_inv_clock, s_seed[4], s_inv_b[2], s_map[4], s_published_theta[4];
static float s_saved_theta[4];
static float s_previous_u;
static bool s_previous_on;
static unsigned s_previous_dir;
static volatile bool s_collect;
static volatile float s_budget;
static scap_adaptive_core_t s_core;
static scap_energy_pi_t s_pi;
static volatile uint32_t s_requested_algorithm = 2u;
static volatile bool s_map_requested, s_adopt_requested;
static volatile bool s_requested_pi_enabled = true;
static float s_requested_map[4], s_requested_seed[4];
static volatile uint32_t s_algorithm = 2u; /* 0 legacy, 1 PI, 2 adaptive */
static uint32_t s_source, s_energy_stamp, s_energy_ms, s_generation, s_last_save;
static uint32_t s_phase, s_version;
static bool s_restored, s_dirty, s_pending, s_save_failed, s_pi_active, s_burst;
static volatile bool s_save_requested;
static volatile bool s_pi_enabled = true;
static float s_energy;
static scap_adaptive_status_t s_status;
static scap_save_quiet_t s_save_quiet;

static uint32_t lock(void)
{
  uint32_t p = __get_PRIMASK();
  __disable_irq();
  return p;
}
static void unlock(uint32_t p)
{
  if (!p)
    __enable_irq();
}
static float clamp(float v, float lo, float hi) { return fminf(hi, fmaxf(lo, v)); }

static bool make_map(void)
{
  float next[4];
  if (!ScapAdaptiveMath_Inverse(s_seed[0], s_seed[1], s_core.theta[0], s_core.theta[1], &next[0],
                                &next[1]) ||
      !ScapAdaptiveMath_Inverse(s_seed[2], s_seed[3], s_core.theta[2], s_core.theta[3], &next[2],
                                &next[3]))
    return false;
  memcpy(s_map, next, sizeof(next));
  s_pending = true;
  return true;
}

void ScapAdaptive_Init(void)
{
  memset(&s_save_quiet, 0, sizeof(s_save_quiet));
  s_collect = false;
  s_seed[0] = A_INP;
  s_seed[1] = B_INP;
  s_seed[2] = A_INN;
  s_seed[3] = B_INN;
  s_inv_b[0] = s_seed[1] != 0 ? 1.0f / s_seed[1] : 0;
  s_inv_b[1] = s_seed[3] != 0 ? 1.0f / s_seed[3] : 0;
  ScapAdaptiveCore_Init(&s_core);
  s_restored = ScapAdaptiveCheckpoint_Load(&s_core, s_seed, &s_generation, NvmEeprom_ReadU32);
  /* 10 ms ring spacing contributes endpoint timing uncertainty. */
  s_core.delay_s = 0.012f;
  memcpy(s_saved_theta, s_core.theta, sizeof(s_saved_theta));
  s_requested_pi_enabled = true;
  s_pi_enabled = true;
  ScapEnergyPi_Init(&s_pi, 1.0f, 0.4f, 30.0f, 25.0f);
  s_inv_clock = 1.0f / (float)SystemCoreClock;
  s_history_count = 0;
  s_history_next = 0;
  s_last_cycles = 0;
  memset(s_totals, 0, sizeof(s_totals));
  memset(s_block, 0, sizeof(s_block));
  if (!make_map())
  {
    ScapAdaptiveCore_Init(&s_core);
    (void)make_map();
  }
}

uint32_t ScapAdaptive_Algorithm(void) { return s_algorithm; }
float ScapAdaptive_Preview(float energy)
{
  return s_algorithm ? ScapEnergyPi_Preview(&s_pi, energy) : 0.0f;
}
void ScapAdaptive_SetAlgorithm(uint32_t algorithm)
{
  if (algorithm <= 2u)
    s_requested_algorithm = algorithm;
}

void ScapAdaptive_SetPiEnabled(bool enabled) { s_requested_pi_enabled = enabled; }
bool ScapAdaptive_PiEnabled(void) { return s_pi_enabled; }

/* All model, PI and calibration-state mutation stays with the slow-task owner. */
static void apply_requests(void)
{
  const bool pi_enabled = s_requested_pi_enabled;
  if (pi_enabled != s_pi_enabled)
  {
    s_pi_enabled = pi_enabled;
    ScapEnergyPi_SetEnabled(&s_pi, pi_enabled);
    s_pi_active = false;
  }
  if (s_requested_algorithm != s_algorithm)
  {
    s_algorithm = s_requested_algorithm;
    s_collect = false;
    s_core.anchor_valid = false;
    s_pi.recovering = true;
  }
  if (s_adopt_requested)
  {
    const uint32_t p = lock();
    memcpy(s_seed, s_requested_seed, sizeof(s_seed));
    s_adopt_requested = false;
    unlock(p);
    s_inv_b[0] = s_seed[1] != 0 ? 1.0f / s_seed[1] : 0;
    s_inv_b[1] = s_seed[3] != 0 ? 1.0f / s_seed[3] : 0;
    ScapAdaptiveCore_Init(&s_core);
    s_core.delay_s = 0.012f;
    s_collect = false;
    s_pi.recovering = true;
    (void)make_map();
    s_dirty = true;
  }
  if (s_map_requested)
  {
    float values[4];
    const uint32_t p = lock();
    memcpy(values, s_requested_map, sizeof(values));
    s_map_requested = false;
    unlock(p);
    if (ScapIo_IsUvloLockout() && !(GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin))
    {
      s_collect = false;
      ScapAdaptiveCore_Init(&s_core);
      s_core.delay_s = 0.012f;
      memcpy(s_core.theta, values, sizeof(values));
      memcpy(s_core.prior, values, sizeof(values));
      s_dirty = true;
      (void)make_map();
    }
  }
}

static inline float max_sample(float a, float b) { return a > b ? a : b; }
static inline void accumulate_sample(float block[11], bool on, unsigned dir, float nominal,
                                     float dt, float vb, float vc, float il, float current_limit,
                                     float budget, float *previous_u, bool *previous_on,
                                     unsigned *previous_dir)
{
  const float u = on ? nominal : 0.0f;
  block[4] += (budget - vb * il) * dt;
  if (on)
  {
    block[2 * dir] += vb * nominal * dt;
    block[2 * dir + 1] += vb * dt;
    block[9 + dir] += dt;
    float risk =
        max_sample(0.0f, max_sample(fabsf(nominal) + 1.0f - current_limit, 1.0f - fabsf(nominal)));
    if (vc >= SCAP_VCAP_MAX_V - 0.15f || vc <= SCAP_VCAP_MAX_V * SCAP_VCAP_LOW_RATIO + 0.15f)
      risk = max_sample(risk, fabsf(nominal) + 1.0f);
    block[6] += vb * risk * dt;
  }
  if (on != (*previous_on) || ((on || (*previous_on)) && dir != (*previous_dir)))
    block[7] += vb * (fabsf(u) + fabsf((*previous_u)) + 1.0f) * 0.0002f;
  block[8] = fabsf(budget - vb * il - vb * u);
  (*previous_u) = u;
  (*previous_on) = on;
  (*previous_dir) = dir;
}

/* Added observation work only: fast current/DIR/DAC algebra is unchanged.
 * Float block sums stay small; double cumulative sums live in the slow task,
 * avoiding loss of tiny 20 us increments after long robot runs. */
void ScapAdaptive_AccumulateFromIsr(uint32_t cycles, float vb, float vc, float il,
                                    float current_limit, bool adc_valid)
{
  const uint32_t previous = s_last_cycles;
  s_last_cycles = cycles;
  if (!previous)
    return;
  const float dt = (float)(cycles - previous) * s_inv_clock;
  if (!s_collect || !adc_valid || !isfinite(vb) || !isfinite(vc) || !isfinite(il) || dt > 0.0001f)
  {
    s_block[5] += dt;
    return;
  }
  const bool on = (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) != 0u;
  const unsigned dir = (GPIO_DIR_GPIO_Port->ODR & GPIO_DIR_Pin) != 0u ? 0u : 1u;
  const float nominal = ((float)(DAC1->DOR1 & 4095u) - s_seed[2 * dir]) * s_inv_b[dir];
  accumulate_sample(s_block, on, dir, nominal, dt, vb, vc, il, current_limit, s_budget,
                    &s_previous_u, &s_previous_on, &s_previous_dir);
}

static void drain_observations(uint32_t now_ms)
{
  float block[11];
  const uint32_t p = lock();
  memcpy(block, s_block, sizeof(block));
  memset(s_block, 0, sizeof(s_block));
  unlock(p);
  for (unsigned i = 0; i < 11; ++i)
    if (i == 8)
      s_totals[i] = block[i];
    else
      s_totals[i] += (double)block[i];
  if (s_history_count && (uint32_t)(now_ms - s_history_ms) < 10u)
    return;
  s_history_ms = now_ms;
  observation_snapshot_t *entry = &s_history[s_history_next];
  memcpy(entry->totals, s_totals, sizeof(s_totals));
  entry->ms = now_ms;
  s_history_next = (s_history_next + 1u) % 12u;
  if (s_history_count < 12u)
    s_history_count++;
}

float ScapAdaptive_Control(uint32_t now_ms, uint32_t source, uint32_t energy_stamp, uint32_t phase,
                           bool enabled, float budget, float energy, bool continuous,
                           bool controllable, bool unlimited)
{
  apply_requests();
  drain_observations(now_ms);
  s_phase = phase;
  s_budget = budget;
  s_energy = energy;
  const bool feedback = enabled && phase == SCAP_FEEDBACK_FRESH;
  s_collect = feedback && s_algorithm == 2u;
  s_pi_active = s_pi_enabled && feedback && s_algorithm != 0u && continuous && controllable;
  s_burst = feedback && !continuous;
  if (source != s_source)
  {
    s_core.anchor_valid = false;
    s_pi.recovering = true;
    s_energy_stamp = 0u;
    s_source = source;
  }
  if (!feedback)
  {
    s_core.anchor_valid = false;
    ScapEnergyPi_Hold(&s_pi, phase == SCAP_FEEDBACK_HELD ? -5.0f : 0.0f);
    return s_pi.trim;
  }
  if (energy_stamp != s_energy_stamp)
  {
    const float interval = s_energy_stamp ? (float)(uint32_t)(now_ms - s_energy_ms) * 0.001f : 0.1f;
    s_energy_stamp = energy_stamp;
    s_energy_ms = now_ms;
    if (s_algorithm)
      ScapEnergyPi_Observe(&s_pi, energy, interval, unlimited && controllable && continuous,
                           controllable && continuous);
    const uint32_t target = now_ms - 100u;
    const observation_snapshot_t *snapshot = NULL;
    for (unsigned i = 0; i < s_history_count; ++i)
    {
      const observation_snapshot_t *entry = &s_history[(s_history_next + 11u - i) % 12u];
      if ((int32_t)(target - entry->ms) >= 0)
      {
        snapshot = entry;
        break;
      }
    }
    /* A clipped referee frame anywhere in a window invalidates its balance,
     * even if both eventual 600 ms endpoints would be back in range. */
    if (energy <= 2.0f || energy >= s_core.capacity - 2.0f)
      s_core.anchor_valid = false;
    else if (s_algorithm == 2u && snapshot)
    {
      float old[4];
      memcpy(old, s_core.theta, sizeof(old));
      const uint32_t before = s_core.accepted;
      const bool changed =
          ScapAdaptiveCore_Observe(&s_core, snapshot->ms, energy, snapshot->totals, true);
      if (s_core.accepted != before)
        s_dirty = true;
      if (changed && make_map() && continuous && controllable && s_pi_enabled)
      {
        const unsigned d = g_latest.dir ? 0u : 1u;
        const float requested = g_latest.i_conv;
        const float delta = (s_core.theta[2 * d] / old[2 * d]) * (requested - old[2 * d + 1]) +
                            s_core.theta[2 * d + 1] - requested;
        s_pi.z = clamp(s_pi.z + g_latest.v_bus * delta, -55.0f, 55.0f);
        s_pi.trim = clamp(s_pi.trim + g_latest.v_bus * delta, -25.0f, 25.0f);
      }
    }
  }
  if (continuous && controllable && s_algorithm)
  {
    if (s_pi.recovering)
      ScapEnergyPi_Observe(&s_pi, energy, 0.0f, false, true);
    s_pi.trim = ScapEnergyPi_Preview(&s_pi, energy);
  }
  return s_algorithm ? ScapEnergyPi_Preview(&s_pi, energy) : 0.0f;
}

void ScapAdaptive_CommitMap(void)
{
  if (s_pending)
  {
    A_INP = s_map[0];
    B_INP = s_map[1];
    A_INN = s_map[2];
    B_INN = s_map[3];
    memcpy(s_published_theta, s_core.theta, sizeof(s_published_theta));
    s_version++;
    s_pending = false;
  }
  s_status.algorithm = s_algorithm;
  s_status.feedback = s_phase;
  s_status.flags = (s_collect ? 1u : 0u) | (s_dirty ? 2u : 0u) | (s_restored ? 4u : 0u) |
                   (s_save_requested ? 8u : 0u) |
                   ((s_map_requested || s_adopt_requested) ? 16u : 0u) |
                   (s_save_failed ? 32u : 0u) | (s_pi_active ? 64u : 0u) | (s_burst ? 128u : 0u) |
                   SCAP_ADAPTIVE_FLAG_PI_CONTROL_SUPPORTED |
                   (s_pi_enabled ? SCAP_ADAPTIVE_FLAG_PI_ENABLED : 0u);
  s_status.map_version = s_version;
  s_status.checkpoint_generation = s_generation;
  s_status.budget = s_budget;
  s_status.pi_trim = s_pi.trim;
  s_status.pi_z = s_pi.z;
  memcpy(s_status.theta, s_published_theta, sizeof(s_published_theta));
  s_status.coefficients[0] = A_INP;
  s_status.coefficients[1] = B_INP;
  s_status.coefficients[2] = A_INN;
  s_status.coefficients[3] = B_INN;
  s_status.windows[0] = s_core.windows[0];
  s_status.windows[1] = s_core.windows[1];
  s_status.accepted = s_core.accepted;
  s_status.rejected = s_core.rejected;
  s_status.sigma = s_core.last_sigma;
}

void ScapAdaptive_ReadStatus(scap_adaptive_status_t *status)
{
  const uint32_t p = lock();
  *status = s_status;
  unlock(p);
}

void ScapAdaptive_ReadEvidence(scap_adaptive_core_t *state)
{
  const uint32_t p = lock();
  *state = s_core;
  unlock(p);
}

void ScapAdaptive_ReadEvidenceSummary(scap_adaptive_evidence_t *out)
{
  const uint32_t p = lock();
  memcpy(out->excitation, s_core.excitation, sizeof(out->excitation));
  memcpy(out->windows, s_core.windows, sizeof(out->windows));
  out->accepted = s_core.accepted;
  out->rejected = s_core.rejected;
  out->gain_excitation = s_core.gain_excitation;
  out->min_on_s = s_core.min_on_s;
  out->max_sigma_a = s_core.max_sigma_a;
  out->window_ms = s_core.window_ms;
  out->sigma = s_core.last_sigma;
  out->residual = s_core.last_residual;
  out->weight = s_core.last_weight;
  out->rejection = s_core.rejection;
  unlock(p);
}

void ScapAdaptive_RequestSave(void) { s_save_requested = true; }

bool ScapAdaptive_SetMap(float gp, float bp, float gn, float bn)
{
  if (NvmEeprom_IsBusy() || !ScapIo_IsUvloLockout() || (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin))
    return false;
  const float values[4] = {gp, bp, gn, bn};
  for (unsigned i = 0; i < 4; ++i)
    if (!isfinite(values[i]) ||
        ((i & 1u) ? fabsf(values[i]) > 1.5f : values[i] < 0.8f || values[i] > 1.2f))
      return false;
  const uint32_t p = lock();
  memcpy(s_requested_map, values, sizeof(values));
  s_map_requested = true;
  unlock(p);
  return true;
}

void ScapAdaptive_AdoptCalibration(void)
{
  const uint32_t p = lock();
  s_requested_seed[0] = A_INP;
  s_requested_seed[1] = B_INP;
  s_requested_seed[2] = A_INN;
  s_requested_seed[3] = B_INN;
  s_adopt_requested = true;
  unlock(p);
}

void ScapAdaptive_ServicePersistence(uint32_t now_ms)
{
  /* Update even while there is nothing to save. Use the same 1 kHz RTOS clock
   * as this owner, independent of the HAL timer's clock rounding. */
  const bool quiet = ScapPersistence_Quiet(&s_save_quiet, osKernelSysTick(), g_latest.p_chassis);
  bool moved = false;
  for (unsigned i = 0; i < 4; ++i)
    moved = moved || fabsf(s_core.theta[i] - s_saved_theta[i]) > ((i & 1u) ? 0.02f : 0.002f);
  const uint32_t elapsed = now_ms - s_last_save;
  const bool automatic = s_dirty && s_core.accepted >= 6u && (!s_save_failed || elapsed >= 5000u) &&
                         (ScapIo_IsUvloLockout() || (s_last_save == 0u && !s_save_failed) ||
                          (elapsed >= 5000u && moved) || elapsed >= 60000u);
  if (!s_save_requested && !automatic)
    return;
  if (!quiet)
    return;
  control_fast_command_t command;
  ScapIo_ReadFastCommand(&command);
  if (command.swen_output_request || (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin))
    return;
  if (!ScapIo_IsUvloLockout() &&
      !(s_phase == SCAP_FEEDBACK_FRESH && s_energy >= 25.0f))
    return;
  if (!NvmEeprom_TryBeginTransaction())
    return;
  s_collect = false;
  s_core.anchor_valid = false;
  const bool saved =
      ScapAdaptiveCheckpoint_Save(&s_core, s_seed, &s_generation, NvmEeprom_WriteU32);
  NvmEeprom_EndTransaction();
  s_save_failed = !saved;
  if (saved)
  {
    memcpy(s_saved_theta, s_core.theta, sizeof(s_saved_theta));
    s_dirty = false;
    s_save_requested = false;
    s_last_save = now_ms;
  }
  else
  {
    s_save_requested = false;
    s_last_save = now_ms;
  }
}

/* Isolated synthetic on-state observer samples: no operational accumulator,
 * calibration, pin or DAC writes. Includes ordinary interrupt preemption. */
void ScapAdaptive_DiagnosticObserver(uint32_t *minimum, uint32_t *mean, uint32_t *maximum)
{
  float block[11] = {0};
  float previous_u = 0;
  bool previous_on = false;
  unsigned previous_dir = 0;
  volatile float inputs[7] = {SCAP_ADC_ISR_INTERVAL_S, 24.0f, 20.0f, 4.0f, 10.0f, 80.0f, 3.0f};
  uint32_t total = 0;
  *minimum = UINT32_MAX;
  *maximum = 0;
  for (unsigned i = 0; i < 64; ++i)
  {
    const uint32_t start = DWT->CYCCNT;
    accumulate_sample(block, true, i & 1u, inputs[6], inputs[0], inputs[1], inputs[2], inputs[3],
                      inputs[4], inputs[5], &previous_u, &previous_on, &previous_dir);
    const uint32_t elapsed = DWT->CYCCNT - start;
    if (elapsed < *minimum)
      *minimum = elapsed;
    if (elapsed > *maximum)
      *maximum = elapsed;
    total += elapsed;
  }
  *mean = total / 64u;
  /* Observable use prevents deleting the synthetic arithmetic. */
  if (!isfinite(block[4]))
    *maximum = UINT32_MAX;
}
