/* Referee energy PI and local-checkpoint policy. No referee regression. */
#include "scap_referee.h"
#include "scap_energy_pi.h"
#include "scap_lt8708.h"
#include "scap_power_policy.h"
#include "scap_io_owner.h"
#include "scap_persistence_policy.h"
#include "app_constants.h"
#include "nvm_eeprom.h"
#include "shared_state.h"
#include "main.h"
#include "cmsis_os.h"
#include <string.h>
static scap_energy_pi_t s_pi;
static scap_referee_status_t s_status;
static scap_save_quiet_t s_save_quiet;
static volatile uint32_t s_requested_algorithm=2u;
static uint32_t s_algorithm=2u,s_source,s_energy_stamp,s_energy_ms,s_generation,s_last_save,s_phase;
static volatile bool s_requested_pi_enabled=true,s_reset_requested,s_dirty,s_save_requested;
static volatile bool s_quiet_ready;
static bool s_pi_enabled=true,s_restored,s_save_failed,s_pi_active,s_burst;
static float s_budget,s_energy;
static uint32_t lock(void){uint32_t p=__get_PRIMASK();__disable_irq();return p;}
static void unlock(uint32_t p){if(!p)__enable_irq();}
void ScapReferee_Init(void){
  memset(&s_save_quiet,0,sizeof(s_save_quiet));
  s_restored=ScapLt8708_Init(&s_generation);
  s_requested_pi_enabled=true;s_pi_enabled=true;
  ScapEnergyPi_Init(&s_pi,1.0f,.4f,30.0f,25.0f);
}
uint32_t ScapReferee_Algorithm(void){return s_algorithm;}
void ScapReferee_SetAlgorithm(uint32_t x){if(x<=2u)s_requested_algorithm=x;}
float ScapReferee_Preview(float energy){return s_algorithm?ScapEnergyPi_Preview(&s_pi,energy):0;}
void ScapReferee_SetPiEnabled(bool enabled){s_requested_pi_enabled=enabled;}
bool ScapReferee_PiEnabled(void){return s_pi_enabled;}
void ScapReferee_AdoptCalibration(void){s_reset_requested=true;}
void ScapReferee_RequestSave(void){s_save_requested=true;}
void ScapReferee_ModelChanged(void){s_dirty=true;}
float ScapReferee_Control(uint32_t now_ms,uint32_t source,uint32_t energy_stamp,uint32_t phase,
                         bool enabled,float budget,float energy,bool continuous,
                         bool controllable,bool unlimited){
  if(s_requested_pi_enabled!=s_pi_enabled){
    s_pi_enabled=s_requested_pi_enabled;ScapEnergyPi_SetEnabled(&s_pi,s_pi_enabled);
  }
  if(s_requested_algorithm!=s_algorithm){s_algorithm=s_requested_algorithm;s_pi.recovering=true;}
  if(s_reset_requested){
    s_reset_requested=false;ScapLt8708_RequestReset();s_pi.recovering=true;s_dirty=true;
  }
  s_phase=phase;s_budget=budget;s_energy=energy;
  const bool feedback=enabled && phase==SCAP_FEEDBACK_FRESH;
  s_pi_active=s_pi_enabled && feedback && s_algorithm!=0u && continuous && controllable;
  s_burst=feedback && !continuous;
  if(source!=s_source){s_pi.recovering=true;s_energy_stamp=0;s_source=source;}
  if(!feedback){ScapEnergyPi_Hold(&s_pi,phase==SCAP_FEEDBACK_HELD?-5.0f:0);return s_pi.trim;}
  if(energy_stamp!=s_energy_stamp){
    const float interval=s_energy_stamp?(float)(uint32_t)(now_ms-s_energy_ms)*.001f:.1f;
    s_energy_stamp=energy_stamp;s_energy_ms=now_ms;
    if(s_algorithm)ScapEnergyPi_Observe(&s_pi,energy,interval,
        unlimited && controllable && continuous,controllable && continuous);
  }
  if(continuous && controllable && s_algorithm){
    if(s_pi.recovering)ScapEnergyPi_Observe(&s_pi,energy,0,false,true);
    s_pi.trim=ScapEnergyPi_Preview(&s_pi,energy);
  }
  return s_algorithm?ScapEnergyPi_Preview(&s_pi,energy):0;
}
void ScapReferee_PublishStatus(void){
  s_status.algorithm=s_algorithm;s_status.feedback=s_phase;
  s_status.flags=(s_dirty?2u:0u)|(s_restored?4u:0u)|(s_save_requested?8u:0u)|
      ((s_reset_requested || ScapLt8708_ResetPending())?16u:0u)|(s_save_failed?32u:0u)|(s_pi_active?64u:0u)|(s_burst?128u:0u)|
      SCAP_REFEREE_FLAG_PI_CONTROL_SUPPORTED|SCAP_REFEREE_FLAG_LOCAL_ONLY|
      (s_pi_enabled?SCAP_REFEREE_FLAG_PI_ENABLED:0u);
  s_status.checkpoint_generation=s_generation;s_status.budget=s_budget;
  s_status.pi_trim=s_pi.trim;s_status.pi_z=s_pi.z;
  s_status.coefficients[0]=A_INP;s_status.coefficients[1]=B_INP;
  s_status.coefficients[2]=A_INN;s_status.coefficients[3]=B_INN;
}
void ScapReferee_ReadStatus(scap_referee_status_t *out){uint32_t p=lock();*out=s_status;unlock(p);}
void ScapReferee_ServicePersistence(uint32_t now_ms){
  (void)now_ms;s_quiet_ready=ScapPersistence_Quiet(&s_save_quiet,osKernelSysTick(),g_latest.p_chassis);
}
void ScapReferee_SaveFromLowPriority(uint32_t now_ms){
  const uint32_t elapsed=now_ms-s_last_save;
  const bool automatic=s_dirty && elapsed>=60000u && (!s_save_failed || elapsed>=5000u);
  if((!s_save_requested && !automatic)||!s_quiet_ready||ScapLt8708_ResetPending())return;
  control_fast_command_t command;ScapIo_ReadFastCommand(&command);
  if(command.swen_output_request||(GPIO_SWEN_GPIO_Port->ODR&GPIO_SWEN_Pin))return;
  if(!ScapIo_IsUvloLockout() && !(s_phase==SCAP_FEEDBACK_FRESH && s_energy>=25.0f))return;
  if(!NvmEeprom_TryBeginTransaction())return;
  const bool saved=ScapLt8708_Save(&s_generation);NvmEeprom_EndTransaction();
  s_save_failed=!saved;s_save_requested=false;s_last_save=now_ms;
  if(saved)s_dirty=false;
}
