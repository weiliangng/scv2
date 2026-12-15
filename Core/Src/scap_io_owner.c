#include "scap_io_owner.h"
#include "scap_power_policy.h"
#include "scap_referee.h"
#include "scap_lt8708.h"
#include <math.h>

#include "main.h"

#include "app_constants.h"
#include "can_protocol.h"
#include "capacitor_monitor.h"
#include "command_inputs.h"
#include "shared_state.h"
#include "nvm_eeprom.h"

static control_fast_command_t s_fast_commands[2];
static volatile uint8_t s_fast_command_index;
static volatile control_mode_request_t s_mode_request = CONTROL_MODE_EXTERNAL_SET;
static volatile uint8_t s_fault_latched;
static volatile uint8_t s_fault_bits;
static volatile uint8_t s_fault_clear_request;
static volatile uint8_t s_uvlo_lockout;
static volatile uint8_t s_first_button_consumed;
static control_status_t s_status;
static control_decision_t s_last_decision = CONTROL_DECISION_IDLE;
static bool s_swen_observed_on;
static uint32_t s_swen_transition_ms;

_Static_assert(SCAP_BURST_ENERGY_HIGH_EXTREME_J <= COMMAND_ENERGY_MAX_J,
               "High-energy reversal threshold must be reachable by command input");

static scap_power_policy_t s_power_policy;

static void gpio_write_masked_bsrr(GPIO_TypeDef *port, uint16_t affect_mask, uint16_t desired)
{
  const uint16_t set_mask = (uint16_t)(desired & affect_mask);
  const uint16_t reset_mask = (uint16_t)((~desired) & affect_mask);
  port->BSRR = ((uint32_t)reset_mask << 16) | (uint32_t)set_mask;
}

static void publish_fast_command(const control_fast_command_t *command)
{
  const uint32_t p = __get_PRIMASK();
  __disable_irq();
  ScapReferee_PublishStatus();
  const uint8_t next = (uint8_t)(s_fast_command_index ^ 1u);
  s_fast_commands[next] = *command;
  __DMB();
  s_fast_command_index = next;
  if (!p)
    __enable_irq();
}

static bool SwenObserveOutput(uint32_t now_ms)
{
  const bool output_on = (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) != 0u;
  if (output_on != s_swen_observed_on)
  {
    s_swen_observed_on = output_on;
    s_swen_transition_ms = now_ms;
  }
  return output_on;
}

static bool SwenMinOnOff1kHz(bool request_on, bool output_on, uint32_t now_ms)
{
  if (request_on == output_on)
  {
    return output_on;
  }

  const uint32_t elapsed_ms = (uint32_t)(now_ms - s_swen_transition_ms);
  const uint32_t minimum_ms = output_on ? SCAP_SWEN_MIN_ON_MS : SCAP_SWEN_MIN_OFF_MS;
  return elapsed_ms >= minimum_ms ? request_on : output_on;
}

void ScapIo_Init(void)
{
  const control_fast_command_t disabled = {
      .decision = CONTROL_DECISION_IDLE,
      .p_set_w = 0.0f,
      .swen_output_request = false,
  };
  ScapReferee_Init();
  ScapReferee_PublishStatus();
  s_fast_commands[0] = disabled;
  s_fast_commands[1] = disabled;
  s_fast_command_index = 0u;
  s_mode_request = CONTROL_MODE_EXTERNAL_SET;
  s_fault_latched = 0u;
  s_fault_bits = 0u;
  s_fault_clear_request = 0u;
  s_uvlo_lockout = 0u;
  s_first_button_consumed = 0u;
  s_status.mode_request = CONTROL_MODE_EXTERNAL_SET;
  s_status.decision = CONTROL_DECISION_IDLE;
  s_status.swen_request = false;
  s_last_decision = CONTROL_DECISION_IDLE;
  ScapPowerPolicy_Reset(&s_power_policy);

  /* HCM is the normal algorithm mode.  Direct mode leaves these pins alone. */
  gpio_write_masked_bsrr(GPIOB, GPIO_MODEMSB_Pin | GPIO_MODELSB_Pin, GPIO_MODELSB_Pin);
  gpio_write_masked_bsrr(GPIOB, GPIO_DIR_Pin | GPIO_SWEN_Pin, 0u);
  gpio_write_masked_bsrr(GPIO_LED_GPIO_Port, GPIO_LED_Pin, 0u);
  s_swen_observed_on = false;
  s_swen_transition_ms = HAL_GetTick();
}

void ScapIo_SetModeRequest(control_mode_request_t mode)
{
  if (mode > CONTROL_MODE_DIRECT_GPIO)
  {
    return;
  }
  s_mode_request = mode;
  CommandInputs_ResetPushbuttonForModeChange(HAL_GetTick());
}

bool ScapIo_IsDirectMode(void)
{
  return s_mode_request == CONTROL_MODE_DIRECT_GPIO;
}

void ScapIo_ReadStatus(control_status_t *status)
{
  if (status == NULL)
  {
    return;
  }
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *status = s_status;
  if (primask == 0u)
  {
    __enable_irq();
  }
}

void ScapIo_ReadFastCommand(control_fast_command_t *command)
{
  if (command == NULL)
  {
    return;
  }
  const uint8_t index = s_fast_command_index;
  __DMB();
  *command = s_fast_commands[index];
}

const char *ScapIo_DecisionName(control_decision_t decision)
{
  switch (decision)
  {
  case CONTROL_DECISION_DISABLE:
    return "fault";
  case CONTROL_DECISION_IDLE:
    return "idle";
  case CONTROL_DECISION_NO_SOURCE:
    return "no-source";
  case CONTROL_DECISION_MANUAL_SET_ALGO:
    return "manual";
  case CONTROL_DECISION_CAN_ALGO:
    return "can";
  case CONTROL_DECISION_UART_ALGO:
    return "uart";
  case CONTROL_DECISION_MEASURE:
    return "measure";
  case CONTROL_DECISION_DIRECT_GPIO:
    return "direct";
  default:
    return "unknown";
  }
}

bool ScapIo_IsFaultLatched(void)
{
  return s_fault_latched != 0u;
}

bool ScapIo_IsUvloLockout(void)
{
  return s_uvlo_lockout != 0u;
}

uint8_t ScapIo_FastUpdateSafety(uint8_t fault_bits, float v_bus)
{
  if (fault_bits != 0u)
  {
    s_fault_bits |= fault_bits;
    s_fault_latched = 1u;
    s_fault_clear_request = 0u;
  }
  else if ((s_fault_latched != 0u) && (s_fault_clear_request != 0u))
  {
    s_fault_bits = 0u;
    s_fault_latched = 0u;
    s_fault_clear_request = 0u;
  }

  if (s_uvlo_lockout != 0u)
  {
    if (v_bus >= SCAP_UVLO_EXIT_V)
    {
      s_uvlo_lockout = 0u;
    }
  }
  else if (v_bus <= SCAP_UVLO_ENTER_V)
  {
    s_uvlo_lockout = 1u;
  }

  uint8_t state = 0u;
  if (s_fault_latched != 0u)
  {
    state |= SCAP_FAST_SAFETY_FAULT_LATCHED;
  }
  if (s_uvlo_lockout != 0u)
  {
    state |= SCAP_FAST_SAFETY_UVLO_LOCKOUT;
  }
  return state;
}

void ScapIo_HandlePushbuttonFromIsr(uint32_t timestamp_ms)
{
  if (s_first_button_consumed == 0u)
  {
    s_first_button_consumed = 1u;
    s_mode_request = CONTROL_MODE_MANUAL_SET;
    CommandInputs_ResetPushbuttonForModeChange(timestamp_ms);
    return;
  }

  if (s_mode_request == CONTROL_MODE_MANUAL_SET)
  {
    CommandInputs_TogglePushbuttonSwenFromIsr(timestamp_ms);
  }
}

void ScapIo_Resolve1kHz(void)
{
  can_command_state_t can_command;
  uart_command_state_t uart_command;
  manual_command_state_t manual_command;
  pushbutton_command_state_t pushbutton_command;
  control_fast_command_t command = {
      .decision = CONTROL_DECISION_IDLE,
      .p_set_w = 0.0f,
      .swen_output_request = false,
  };
  uint16_t energy_j = 0u;
  bool energy_valid = false;
  uint32_t feedback_phase = SCAP_FEEDBACK_DOWN, energy_stamp = 0u;
  bool swen_request = false;
  bool energy_swen_allowed = false;
  const uint32_t now_ms = HAL_GetTick();
  const control_mode_request_t mode = s_mode_request;

  CanProtocol_ReadCommandSnapshot(&can_command);
  CommandInputs_ReadUartSnapshot(&uart_command);
  CommandInputs_ReadManualSnapshot(&manual_command);
  CommandInputs_ReadPushbuttonSnapshot(&pushbutton_command);

  const bool can_fresh = CommandInputs_IsFresh(
      can_command.can_cmd_timestamp != 0u ? can_command.can_cmd_timestamp : 0u,
      can_command.can_cmd_timestamp != 0u, now_ms, SCAP_COMMAND_FRESH_TIMEOUT_MS);
  const bool uart_power_fresh =
      CommandInputs_IsFresh(uart_command.power_w.timestamp_ms, uart_command.power_w.present, now_ms,
                            SCAP_COMMAND_FRESH_TIMEOUT_MS);
  const bool uart_energy_fresh =
      CommandInputs_IsFresh(uart_command.energy_j.timestamp_ms, uart_command.energy_j.present,
                            now_ms, SCAP_COMMAND_FRESH_TIMEOUT_MS);
  const bool fault_latched = ScapIo_IsFaultLatched();
  const bool uvlo_lockout = ScapIo_IsUvloLockout();
  static uint16_t healthy_ms;
  static uint8_t charge_vcap_lockout;
  static uint8_t discharge_vcap_lockout;

  if (fault_latched)
  {
    if (g_is_safe)
    {
      if (healthy_ms < SCAP_FAULT_RECOVERY_MS)
      {
        healthy_ms++;
      }
    }
    else
    {
      healthy_ms = 0u;
    }
    if (healthy_ms >= SCAP_FAULT_RECOVERY_MS)
    {
      s_fault_clear_request = 1u;
    }
    command.decision = CONTROL_DECISION_DISABLE;
  }
  else if (uvlo_lockout)
  {
    healthy_ms = 0u;
    command.decision = CONTROL_DECISION_IDLE;
  }
  else
  {
    healthy_ms = 0u;
    switch (mode)
    {
    case CONTROL_MODE_DIRECT_GPIO:
      command.decision = CONTROL_DECISION_DIRECT_GPIO;
      break;
    case CONTROL_MODE_MEASURE:
      command.decision = CONTROL_DECISION_MEASURE;
      break;
    case CONTROL_MODE_MANUAL_SET:
      command.decision = CONTROL_DECISION_MANUAL_SET_ALGO;
      command.p_set_w = manual_command.power_w.present ? (float)manual_command.power_w.value
                                                       : SCAP_MANUAL_DEFAULT_POWER_W;
      if (pushbutton_command.swen.present &&
          (!manual_command.swen.present ||
           ((uint32_t)(pushbutton_command.swen.timestamp_ms - manual_command.swen.timestamp_ms) <
            0x80000000u)))
      {
        swen_request = pushbutton_command.swen.value;
      }
      else
      {
        swen_request = manual_command.swen.present && manual_command.swen.value;
      }
      break;
    case CONTROL_MODE_EXTERNAL_SET:
    default:
      if (uart_power_fresh && uart_energy_fresh)
      {
        command.decision = CONTROL_DECISION_UART_ALGO;
        command.p_set_w = (float)uart_command.power_w.value;
        energy_j = uart_command.energy_j.value;
        energy_valid = true;
        feedback_phase = SCAP_FEEDBACK_FRESH;
        energy_stamp = uart_command.energy_j.timestamp_ms;
        swen_request = true;
      }
      else if (CanProtocol_IsLinkHealthy(now_ms))
      {
        const scap_packet_policy_t packet = ScapPowerPolicy_Packets(
            true, can_command.can_cmd_timestamp != 0u, can_fresh, can_command.can_swen,
            can_command.can_energy_disabled, (float)can_command.can_power);
        command.decision = CONTROL_DECISION_CAN_ALGO;
        command.p_set_w = packet.budget_w;
        energy_j = can_command.can_energy;
        energy_valid = packet.feedback;
        feedback_phase = packet.phase;
        energy_stamp = can_command.can_cmd_timestamp;
        swen_request = packet.active;
      }
      else
      {
        command.decision = CONTROL_DECISION_NO_SOURCE;
      }
      break;
    }
  }

  const bool external_algo = (command.decision == CONTROL_DECISION_CAN_ALGO) ||
                             (command.decision == CONTROL_DECISION_UART_ALGO);
  if (external_algo && swen_request)
  {
    const float v_cap = g_latest.v_cap;
    const float v_cap_max = CapacitorMonitor_GetVcapMaxV();
    const float v_cap_low = SCAP_VCAP_LOW_RATIO * v_cap_max;
    const float charge_resume_v = v_cap_max - SCAP_VCAP_HYSTERESIS_V;
    const float discharge_resume_v = v_cap_low + SCAP_VCAP_HYSTERESIS_V;
    const float p_chassis = g_latest.p_chassis;

    // add hysteresis around cap UVLO/cap burst mode emulation
    if (charge_vcap_lockout != 0u)
    {
      if (v_cap <= charge_resume_v)
      {
        charge_vcap_lockout = 0u;
      }
    }
    else if (v_cap >= v_cap_max)
    {
      charge_vcap_lockout = 1u;
    }

    if (discharge_vcap_lockout != 0u)
    {
      if (v_cap >= discharge_resume_v)
      {
        discharge_vcap_lockout = 0u;
      }
    }
    else if (v_cap <= v_cap_low)
    {
      discharge_vcap_lockout = 1u;
    }

    const bool transfer_allowed =
        g_latest.dir ? charge_vcap_lockout == 0u : discharge_vcap_lockout == 0u;
    const float delta = command.p_set_w - p_chassis;
    const bool burst =
        energy_valid && (s_power_policy.burst ? fabsf(delta) < SCAP_LP_BURST_EXIT_DELTA_W
                                              : fabsf(delta) <= SCAP_LP_BURST_ENTER_DELTA_W);
    const float vb = fmaxf(g_latest.v_bus, 0.1f);
    const float wanted =
        (command.p_set_w + ScapReferee_Preview((float)energy_j)) / vb - g_latest.i_load;
    const float limit = fminf(I_CONV_CLAMP_ABS_A, g_latest.v_cap * I_CAP_CLAMP_ABS_A / vb);
    const bool direction_allowed =
        wanted > 0 ? charge_vcap_lockout == 0u : discharge_vcap_lockout == 0u;
    const bool unlimited = (GPIO_SWEN_GPIO_Port->ODR & GPIO_SWEN_Pin) && fabsf(wanted) < limit &&
                           fabsf(g_latest.i_conv) < limit - 0.1f && !ScapLt8708_IsLimited();
    const float trim = ScapReferee_Control(
        now_ms, (uint32_t)command.decision, energy_stamp, feedback_phase, true, command.p_set_w,
        (float)energy_j, !burst, transfer_allowed && direction_allowed, unlimited);
    if (energy_valid)
    {
      const scap_power_policy_output_t power =
          ScapPowerPolicy_Step(&s_power_policy, command.p_set_w, energy_j, p_chassis, g_latest.dir,
                               charge_vcap_lockout == 0u, discharge_vcap_lockout == 0u,
                               ScapReferee_Algorithm() != 0u, trim);
      command.p_set_w = power.p_set_w;
      energy_swen_allowed = power.swen_allowed;
    }
    else
    {
      ScapPowerPolicy_Reset(&s_power_policy);
      command.p_set_w += feedback_phase == SCAP_FEEDBACK_HELD ? -5.0f : 0.0f;
      energy_swen_allowed = transfer_allowed;
    }
  }
  else
  {
    ScapPowerPolicy_Reset(&s_power_policy);
    (void)ScapReferee_Control(now_ms, 0u, 0u, feedback_phase, false, command.p_set_w, 0.0f, false,
                               false, false);
  }

  if (command.decision != s_last_decision)
  {
    CommandInputs_ResetPushbuttonForModeChange(now_ms);
    s_last_decision = command.decision;
  }

  if (command.decision != CONTROL_DECISION_DIRECT_GPIO)
  {
    gpio_write_masked_bsrr(GPIOB, GPIO_MODEMSB_Pin | GPIO_MODELSB_Pin, GPIO_MODELSB_Pin);
  }

  const bool swen_output_on = SwenObserveOutput(now_ms);
  if ((command.decision == CONTROL_DECISION_DISABLE) || uvlo_lockout ||
      (command.decision == CONTROL_DECISION_MEASURE))
  {
    /* Fast safety and measure-mode shutdown bypass the minimum-ON interval. */
    command.swen_output_request = false;
  }
  else if (command.decision == CONTROL_DECISION_DIRECT_GPIO)
  {
    /* The ISR leaves SWEN alone in direct mode; track its externally applied state. */
    command.swen_output_request = swen_output_on;
  }
  else
  {
    bool swen_policy_request = false;
    if (command.decision == CONTROL_DECISION_MANUAL_SET_ALGO)
    {
      swen_policy_request = swen_request;
    }
    else if ((command.decision == CONTROL_DECISION_CAN_ALGO) ||
             (command.decision == CONTROL_DECISION_UART_ALGO))
    {
      swen_policy_request = swen_request && energy_swen_allowed;
    }
    command.swen_output_request = SwenMinOnOff1kHz(swen_policy_request, swen_output_on, now_ms);
  }

  if (NvmEeprom_IsBusy())
  {
    /* Also hold outputs off when CLI-owned persistence yields to this task.
     * Adaptive persistence owns this task and retains its existing off command. */
    command.decision = CONTROL_DECISION_MEASURE;
    command.swen_output_request = false;
  }
  g_latest.p_set = command.p_set_w;
  publish_fast_command(&command);

  s_status.mode_request = mode;
  s_status.decision = command.decision;
  s_status.swen_request = swen_request;
  s_status.can_fresh = can_fresh;
  s_status.uart_power_fresh = uart_power_fresh;
  s_status.uart_energy_fresh = uart_energy_fresh;
  s_status.uvlo_lockout = uvlo_lockout;
  s_status.fault_latched = fault_latched;
  s_status.fault_bits = s_fault_bits;
  s_status.fault_healthy_ms = healthy_ms;
}
