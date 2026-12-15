/* No hardware libraries. Link the actual MCU adapter, referee runtime, core
 * and inverse against deterministic peripherals/EEPROM. Test-only hooks give
 * a known locked local map; discovery itself is covered by the capture suite. */
#include "main.h"
#include "scap_io_owner.h"
#include "shared_state.h"
#include "app_constants.h"
#include "scap_lt8708_math.h"
#include "scap_referee.h"
#include <string.h>
#include <math.h>
#include "../../Core/Src/scap_lt8708.c"
#define API __declspec(dllexport)
GPIO_TypeDef test_gpio;
DAC_TypeDef test_dac;
DWT_Type test_dwt;
uint32_t SystemCoreClock=170000000;
static uint32_t test_ms, test_generation, ee[128];
static unsigned char ee_present[128];
static int ee_budget=-1;
volatile latest_values_t g_latest;
volatile uint16_t g_adc2_dma_buf[3];
float A_VBUS=.01f,B_VBUS=0,A_VCAP=.01f,B_VCAP=0,A_ILOAD=.01f,B_ILOAD=0,MIDPOINT=2048;
float A_OP=.01f,B_OP=0,A_ON=-.01f,B_ON=0,A_INP=2700,B_INP=-125,A_INN=2800,B_INN=125;
uint32_t HAL_GetTick(void) {return test_ms;}
uint32_t osKernelSysTick(void) {return test_ms;}
bool NvmEeprom_ReadU32(uint16_t a,uint32_t *v) {if(a>=128||!ee_present[a])return false;*v=ee[a];return true;}
bool NvmEeprom_WriteU32(uint16_t a,uint32_t v) {
  if(a<32||a>=128||ee_budget==0)return false;
  if(ee_budget>0)ee_budget--;ee[a]=v;ee_present[a]=1;return true;
}
bool NvmEeprom_IsBusy(void) {return false;}
bool NvmEeprom_TryBeginTransaction(void) {return false;}
void NvmEeprom_EndTransaction(void) {}
bool ScapIo_IsDirectMode(void) {return false;}
bool ScapIo_IsUvloLockout(void) {return !(test_gpio.ODR&1u);}
void ScapIo_ReadFastCommand(control_fast_command_t *out) {memset(out,0,sizeof(*out));}
float CapacitorMonitor_GetVcapMaxV(void) {return 26.3f;}

API void Test_Init(void) {
  ScapReferee_Init();ScapReferee_PublishStatus();
  for(unsigned d=0;d<2;d++) {
    lt8708_leg_t *g=&s_local.leg[d];g->locked=1;g->base_slope_valid=1;
    g->base_slope=-8;g->base_intercept=5.2f;g->th[0]=-8;g->th[1]=5.2;
    g->th0[0]=-8;g->th0[1]=5.2;g->r_min_at_lock=.4f;g->r_max_at_lock=1.12f;
    g->r_min_seen=.4f;g->r_max_seen=1.12f;g->r_min_active=.15f;
    for(unsigned i=0;i<7;i++) {g->H[i][i]=50;g->g[i]=50*g->th[i];}
  }
  for(unsigned i=0;i<3;i++)g_adc2_dma_buf[i]=2048;
}
API void Test_Run(unsigned ms,unsigned charge,float io,float gain,float offset) {
  const float r=20.0f/24.0f;
  const float q=(charge?1:-1)*r*io;
  const float effective=gain*q+offset;
  test_gpio.ODR=1u|(charge?2u:0u);
  g_latest.v_cap=20;g_latest.v_bus=24;g_latest.i_out_p=io;g_latest.i_out_n=-io;
  g_latest.i_out=(charge?io:-io);g_latest.i_conv=effective;
  g_latest.i_load=10-effective;g_latest.p_chassis=24*g_latest.i_load;g_latest.dir=charge!=0;
  test_dac.DOR1=(uint32_t)(2048+1024*(r*io-5.2f)/-8.0f);
  for(unsigned t=0;t<ms;t++) {
    test_ms++;
    ScapReferee_Control(test_ms,4,1u+test_ms/100,1,true,240,30,true,true,true);
    ScapReferee_PublishStatus();ScapReferee_ServicePersistence(test_ms);ScapLt8708_Service1kHz();
  }
}
API float Test_Trim(void){scap_referee_status_t s;ScapReferee_ReadStatus(&s);return s.pi_trim;}
API unsigned Test_Flags(void){scap_referee_status_t s;ScapReferee_ReadStatus(&s);return s.flags;}
API float Test_LiveDac(float request,int charge,unsigned feedback){
  ScapReferee_Control(test_ms,4,1u+test_ms/100,feedback,feedback==1,240,30,true,true,true);
  ScapReferee_PublishStatus();publish(20,24);s_last_ms=test_ms;
  return ScapLt8708_DacFromIsr(request,20,24,charge!=0,2500);
}
API void Test_Energy(float energy,unsigned ms){
  test_ms+=ms;ScapReferee_Control(test_ms,4,test_ms,1,true,240,energy,true,true,true);
  ScapReferee_PublishStatus();
}
API void Test_PiEnabled(unsigned enabled){ScapReferee_SetPiEnabled(enabled!=0);Test_Energy(40,100);}
API void Test_ResetRequest(void){ScapReferee_AdoptCalibration();Test_Energy(30,100);}
API unsigned Test_Locks(void){return ScapLt8708_LockedMask();}
API void Test_LocalTick(void){test_ms+=10;ScapLt8708_Service1kHz();}
API int Test_LowVoltage(float vc,int charge){
  Test_Init();
  s_local.leg[0].r_min_active=.5f;s_local.leg[0].r_min_at_lock=.5f;
  s_local.leg[1].r_min_active=.6f;s_local.leg[1].r_min_at_lock=.6f;
  publish(vc,24);float dac;bool limited;
  return ScapLt8708Math_Dac(&s_fast[charge?1:0],charge!=0,charge?3:-3,vc,24,&dac,&limited);
}
API int Test_RangeKeepsCalibration(void){
  Test_Init();
  s_local.leg[1].r_min_active=.6f;s_local.leg[1].r_min_at_lock=.6f;
  lt8708_cal_blob_t before,after;
  lt8708_est_export_cal(&s_local,&before);
  publish(13.2f,24.0f);
  lt8708_est_export_cal(&s_local,&after);
  float dac;bool limited;
  const bool allowed=ScapLt8708Math_Dac(&s_fast[1],true,3,13.2f,24,&dac,&limited);
  return allowed && !memcmp(&before,&after,sizeof(before));
}
API float Test_Inverse(const scap_lt8708_fast_leg_t *p,int ch,float bus,float vc,float vb,int *valid,int *limited) {
  float dac=0;bool lim;*valid=ScapLt8708Math_Dac(p,ch!=0,bus,vc,vb,&dac,&lim);*limited=lim;return dac;
}
API unsigned Test_Frame(char *out,unsigned n,unsigned d) {return (unsigned)ScapLt8708_Format(out,n,d,test_ms);}
API int Test_Save(int budget){
  ee_budget=budget;int ok=ScapLt8708_Save(&test_generation);ee_budget=-1;return ok;
}
API unsigned Test_Restore(void){uint32_t generation=0;return ScapLt8708_Init(&generation)?generation:0;}
API void Test_OldCheckpoint(void){ee[32+47]=ee[80+47]=0x4c544133u;}
API void Test_Corrupt(unsigned address) {ee[address]^=1;}
API void Test_ChangeCalibration(void) {A_OP+=.001f;}
API float Test_StaleFallback(unsigned ms) {test_ms+=ms;return ScapLt8708_DacFromIsr(3,20,24,true,1234);}
