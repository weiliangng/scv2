#pragma once
#include <stdbool.h>
#include <stdint.h>
enum {
  SCAP_REFEREE_FLAG_PI_CONTROL_SUPPORTED=1u<<8,
  SCAP_REFEREE_FLAG_PI_ENABLED=1u<<9,
  SCAP_REFEREE_FLAG_LOCAL_ONLY=1u<<11
};
typedef struct {
  uint32_t algorithm, feedback, flags, checkpoint_generation;
  float budget, pi_trim, pi_z, coefficients[4];
} scap_referee_status_t;
void ScapReferee_Init(void);
uint32_t ScapReferee_Algorithm(void);
void ScapReferee_SetAlgorithm(uint32_t algorithm);
float ScapReferee_Preview(float energy);
void ScapReferee_SetPiEnabled(bool enabled);
bool ScapReferee_PiEnabled(void);
float ScapReferee_Control(uint32_t now_ms,uint32_t source,uint32_t energy_stamp,uint32_t phase,
                         bool enabled,float budget,float energy,bool continuous,
                         bool controllable,bool unlimited);
void ScapReferee_PublishStatus(void);
void ScapReferee_ReadStatus(scap_referee_status_t *status);
void ScapReferee_ServicePersistence(uint32_t now_ms);
void ScapReferee_SaveFromLowPriority(uint32_t now_ms);
void ScapReferee_RequestSave(void);
void ScapReferee_ModelChanged(void);
void ScapReferee_AdoptCalibration(void);
