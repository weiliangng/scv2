#ifndef SCAP_POWER_POLICY_H
#define SCAP_POWER_POLICY_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  BURST_UNSEEDED_IDLE = 0,
  BURST_CHARGING,
  BURST_IDLE_AFTER_CHARGE,
  BURST_DISCHARGING,
  BURST_IDLE_AFTER_DISCHARGE,
} scap_burst_state_t;

typedef struct
{
  bool burst;
  scap_burst_state_t burst_state;
} scap_power_policy_t;

typedef struct
{
  float p_set_w;
  bool swen_allowed;
} scap_power_policy_output_t;

enum
{
  SCAP_FEEDBACK_DOWN = 0u,
  SCAP_FEEDBACK_FRESH = 1u,
  SCAP_FEEDBACK_STARTUP = 2u,
  SCAP_FEEDBACK_HELD = 3u,
  SCAP_FEEDBACK_ENERGY_DISABLED = 4u,
  SCAP_FEEDBACK_COMMAND_DISABLED = 5u,
};

typedef struct
{
  float budget_w;
  float trim_w;
  uint32_t phase;
  bool active;
  bool feedback;
} scap_packet_policy_t;

scap_packet_policy_t ScapPowerPolicy_Packets(bool bus_healthy, bool command_seen,
                                             bool command_fresh, bool command_enabled,
                                             bool energy_disabled, float last_budget_w);

/* Slow-task owner only. Source arbitration, voltage locks, safety and SWEN dwell
 * remain in ScapIo. No HAL or shared globals are accessed by this policy. */
void ScapPowerPolicy_Reset(scap_power_policy_t *policy);
scap_power_policy_output_t ScapPowerPolicy_Step(scap_power_policy_t *policy, float budget_w,
                                                uint16_t energy_j, float p_chassis_w, bool dir,
                                                bool charge_allowed, bool discharge_allowed,
                                                bool use_pi_trim, float pi_trim_w);

#endif /* SCAP_POWER_POLICY_H */
