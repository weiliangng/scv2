#include "scap_power_policy.h"

#include "app_constants.h"

scap_packet_policy_t ScapPowerPolicy_Packets(bool bus_healthy, bool seen, bool fresh, bool enabled,
                                             bool energy_disabled, float budget_w)
{
  scap_packet_policy_t out = {0.0f, 0.0f, SCAP_FEEDBACK_DOWN, false, false};
  if (!bus_healthy)
    return out;
  out.budget_w = seen ? budget_w : 50.0f;
  out.active = !seen || enabled;
  if (!out.active)
    out.phase = SCAP_FEEDBACK_COMMAND_DISABLED;
  else if (!seen)
    out.phase = SCAP_FEEDBACK_STARTUP;
  else if (!fresh)
  {
    out.phase = SCAP_FEEDBACK_HELD;
    out.trim_w = -5.0f;
  }
  else if (energy_disabled)
    out.phase = SCAP_FEEDBACK_ENERGY_DISABLED;
  else
  {
    out.phase = SCAP_FEEDBACK_FRESH;
    out.feedback = true;
  }
  return out;
}

_Static_assert(SCAP_BURST_ENERGY_LOW_EXTREME_J < SCAP_BURST_ENERGY_LOW_J,
               "Low-energy reversal threshold must be below the restart threshold");
_Static_assert(SCAP_BURST_ENERGY_LOW_J < SCAP_BURST_ENERGY_HIGH_J,
               "Burst energy thresholds must be ordered");
_Static_assert(SCAP_BURST_ENERGY_HIGH_J < SCAP_BURST_ENERGY_HIGH_EXTREME_J,
               "High-energy reversal threshold must exceed the restart threshold");

void ScapPowerPolicy_Reset(scap_power_policy_t *policy)
{
  policy->burst = false;
  policy->burst_state = BURST_UNSEEDED_IDLE;
}

static scap_burst_state_t BurstController_Step(scap_power_policy_t *policy, uint16_t energy_j)
{
  switch (policy->burst_state)
  {
  case BURST_UNSEEDED_IDLE:
    if (energy_j >= SCAP_BURST_ENERGY_HIGH_J)
    {
      policy->burst_state = BURST_CHARGING;
    }
    else if (energy_j <= SCAP_BURST_ENERGY_LOW_J)
    {
      policy->burst_state = BURST_DISCHARGING;
    }
    break;

  case BURST_CHARGING:
    if (energy_j <= SCAP_BURST_ENERGY_LOW_J)
    {
      policy->burst_state = BURST_IDLE_AFTER_CHARGE;
    }
    break;

  case BURST_IDLE_AFTER_CHARGE:
    if (energy_j >= SCAP_BURST_ENERGY_HIGH_J)
    {
      policy->burst_state = BURST_CHARGING;
    }
    else if (energy_j <= SCAP_BURST_ENERGY_LOW_EXTREME_J)
    {
      policy->burst_state = BURST_DISCHARGING;
    }
    break;

  case BURST_DISCHARGING:
    if (energy_j >= SCAP_BURST_ENERGY_HIGH_J)
    {
      policy->burst_state = BURST_IDLE_AFTER_DISCHARGE;
    }
    break;

  case BURST_IDLE_AFTER_DISCHARGE:
    if (energy_j <= SCAP_BURST_ENERGY_LOW_J)
    {
      policy->burst_state = BURST_DISCHARGING;
    }
    else if (energy_j >= SCAP_BURST_ENERGY_HIGH_EXTREME_J)
    {
      policy->burst_state = BURST_CHARGING;
    }
    break;

  default:
    policy->burst_state = BURST_UNSEEDED_IDLE;
    break;
  }

  return policy->burst_state;
}

scap_power_policy_output_t ScapPowerPolicy_Step(scap_power_policy_t *policy, float budget_w,
                                                uint16_t energy_j, float p_chassis_w, bool dir,
                                                bool charge_allowed, bool discharge_allowed,
                                                bool use_pi_trim, float pi_trim_w)
{
  scap_power_policy_output_t output = {budget_w, false};
  const float delta_w = budget_w - p_chassis_w;
  const float abs_delta_w = delta_w < 0.0f ? -delta_w : delta_w;

  /* Select mode from the untrimmed budget and existing 2 ms load average. */
  if (!policy->burst && abs_delta_w <= SCAP_LP_BURST_ENTER_DELTA_W)
  {
    policy->burst = true;
  }
  else if (policy->burst && abs_delta_w >= SCAP_LP_BURST_EXIT_DELTA_W)
  {
    policy->burst = false;
  }

  if (policy->burst)
  {
    const scap_burst_state_t state = BurstController_Step(policy, energy_j);
    output.p_set_w = p_chassis_w;
    if (state == BURST_CHARGING)
    {
      output.p_set_w += SCAP_LP_BURST_POWER_W;
      output.swen_allowed = charge_allowed;
    }
    else if (state == BURST_DISCHARGING)
    {
      output.p_set_w -= SCAP_LP_BURST_POWER_W;
      output.swen_allowed = discharge_allowed;
    }
  }
  else
  {
    const bool can_charge = charge_allowed && dir;
    const bool can_discharge = discharge_allowed && !dir;
    output.swen_allowed = can_charge || can_discharge;
    if (use_pi_trim)
    {
      /* Keep the candidate while blocked so the ISR can reverse latched DIR.
       * The caller bounds/validates trim and holds PI integration when blocked. */
      output.p_set_w += pi_trim_w;
    }
    else if (can_charge)
    {
      output.p_set_w +=
          energy_j > SCAP_ENERGY_CHARGE_J ? SCAP_POWER_HYSTERESIS : -2 * SCAP_POWER_HYSTERESIS;
    }
    else if (can_discharge)
    {
      output.p_set_w +=
          energy_j < SCAP_ENERGY_DISCHARGE_J ? -SCAP_POWER_HYSTERESIS : 2 * SCAP_POWER_HYSTERESIS;
    }
  }
  return output;
}
