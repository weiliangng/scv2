#include "scap_lt8708.h"
#include "scap_lt8708_math.h"
#include "lt8708_dual_estimator.h"
#include "scap_referee.h"
#include "scap_io_owner.h"
#include "scap_text_writer.h"
#include "capacitor_monitor.h"
#include "app_constants.h"
#include "shared_state.h"
#include "nvm_eeprom.h"
#include "main.h"
#include "cmsis_os.h"
#include <limits.h>
#include <math.h>
#include <string.h>

static lt8708_est_t s_local;
static lt8708_p1_scratch_t s_scratch;
static volatile scap_lt8708_fast_leg_t s_fast[2];
static volatile uint32_t s_last_ms;
static bool s_tick_started;
static uint32_t s_last_os, s_max_cycles, s_missed, s_status[2];
static float s_bias[2], s_huber[2];
static volatile uint32_t s_reset;
static volatile bool s_limited, s_used;
static volatile float s_ff, s_trim;

static uint32_t lock(void) { uint32_t p=__get_PRIMASK(); __disable_irq(); return p; }
static void unlock(uint32_t p) { if (!p) __enable_irq(); }

/* Local-only checkpoint replaces ADP1/LTA3. Two 48-word slots occupy 32..127 exactly.
 * No old nominal-DAC correction can be interpreted as an ADC power correction. */
typedef union {
  struct { lt8708_cal_blob_t local; uint32_t fingerprint, generation, crc; } v;
  uint32_t word[40];
} checkpoint_t;
_Static_assert(sizeof(checkpoint_t)==160, "Versioned checkpoint ABI changed");
#define COMMIT 0x4c544134u /* LTA4: local only, never import combined LTA3 */
static uint32_t crc(const void *data, size_t n) {
  const unsigned char *p=data; uint32_t c=~0u;
  while(n--) { c^=*p++; for(unsigned k=0;k<8;k++) c=(c>>1)^((c&1u)?0xedb88320u:0u); }
  return ~c;
}
static uint32_t fingerprint(void) {
  const float cal[]={A_VBUS,B_VBUS,A_VCAP,B_VCAP,A_ILOAD,B_ILOAD,MIDPOINT,
    A_OP,B_OP,A_ON,B_ON,A_INP,B_INP,A_INN,B_INN};
  return crc(cal,sizeof(cal));
}
static bool read_slot(unsigned slot, checkpoint_t *r) {
  uint32_t commit; const uint16_t base=(uint16_t)(32u+48u*slot);
  if(!NvmEeprom_ReadU32(base+47u,&commit)||commit!=COMMIT) return false;
  for(unsigned i=0;i<40;i++) if(!NvmEeprom_ReadU32(base+i,&r->word[i]))return false;
  if(r->v.fingerprint!=fingerprint() || !r->v.generation ||
      r->v.crc!=crc(r,offsetof(checkpoint_t,v.crc))) return false;
  if(r->v.local.magic!=LT8708_CAL_MAGIC || r->v.local.version!=LT8708_CAL_VERSION ||
     r->v.local.crc32!=crc(&r->v.local,offsetof(lt8708_cal_blob_t,crc32)))return false;
  /* Harden the supplied CRC-only import against semantically invalid payloads. */
  for(unsigned d=0;d<2;d++) {
    if(!r->v.local.leg[d].locked)continue;
    if(r->v.local.leg[d].wall_mask>3 || !isfinite(r->v.local.leg[d].w_sig) ||
       r->v.local.leg[d].w_sig<.001f || r->v.local.leg[d].w_sig>.1f ||
       !isfinite(r->v.local.leg[d].r_min_seen) || !isfinite(r->v.local.leg[d].r_max_seen) ||
       r->v.local.leg[d].r_min_seen<.1f || r->v.local.leg[d].r_max_seen>2.0f ||
       r->v.local.leg[d].r_min_seen>r->v.local.leg[d].r_max_seen)return false;
    for(unsigned i=0;i<7;i++)if(!isfinite(r->v.local.leg[d].th[i]))return false;
  }
  return true;
}
bool ScapLt8708_Init(uint32_t *generation) {
  memset((void*)s_fast,0,sizeof(s_fast));s_last_ms=0;s_last_os=0;s_tick_started=false;s_used=false;s_limited=false;
  memset(s_bias,0,sizeof(s_bias));memset(s_huber,0,sizeof(s_huber));
  lt8708_est_init(&s_local,NULL,&s_scratch,&s_scratch);
  lt8708_est_set_envelope_relock(&s_local,1,.02f,20u);
  checkpoint_t r; unsigned chosen=2; uint32_t newest=0;
  for(unsigned s=0;s<2;s++) if(read_slot(s,&r) &&
     (chosen==2 || (int32_t)(r.v.generation-newest)>0)) {chosen=s;newest=r.v.generation;}
  *generation=0;
  if(chosen==2 || !read_slot(chosen,&r) || !lt8708_est_import_cal(&s_local,&r.v.local))return false;
  *generation=r.v.generation; return true;
}
bool ScapLt8708_Save(uint32_t *generation) {
  checkpoint_t r;
  lt8708_est_export_cal(&s_local,&r.v.local);
  r.v.fingerprint=fingerprint();
  r.v.generation=*generation+1u; if(!r.v.generation)r.v.generation=1u;
  r.v.crc=crc(&r,offsetof(checkpoint_t,v.crc));
  const uint16_t base=(uint16_t)(32u+48u*(r.v.generation&1u));
  if(!NvmEeprom_WriteU32(base+47u,0))return false;
  for(unsigned i=0;i<40;i++)if(!NvmEeprom_WriteU32(base+i,r.word[i]))return false;
  if(!NvmEeprom_WriteU32(base+47u,COMMIT))return false;
  *generation=r.v.generation; return true;
}
void ScapLt8708_RequestReset(void) {
  const uint32_t p=lock();s_reset=1;s_fast[0].valid=0;s_fast[1].valid=0;unlock(p);
}
uint32_t ScapLt8708_LockedMask(void) { return (s_local.leg[0].locked?1u:0u)|(s_local.leg[1].locked?2u:0u); }
bool ScapLt8708_ResetPending(void) { return s_reset!=0; }
bool ScapLt8708_IsLimited(void) { return s_limited; }

float ScapLt8708_DacFromIsr(float bus, float vc, float vb, bool charge, float fallback) {
  const unsigned d=charge?1u:0u;
  float result; bool limited;
  if(ScapReferee_Algorithm()!=2u || (uint32_t)(HAL_GetTick()-s_last_ms)>30u ||
      !ScapLt8708Math_Dac(&s_fast[d],charge,bus,vc,vb,&result,&limited)) {
    s_used=false;s_limited=false;s_ff=fallback;return fallback;
  }
  /* Bound first-use/model-change authority; PI can trim while commissioning.
   * Keep direction handling, direct mode, UVLO and all hardware limits outside. */
  const float bounded=fminf(fallback+256.0f,fmaxf(fallback-256.0f,result));
  s_limited=limited || bounded!=result; s_used=true;s_ff=bounded;
  return bounded;
}

/* No learned state is read in the ISR until this short, coherent publication. */
static void publish(float vc,float vb) {
  scap_lt8708_fast_leg_t next[2];
  const float r=vb>1?vc/vb:0;
  for(unsigned d=0;d<2;d++) {
    const lt8708_leg_t *g=&s_local.leg[d];
    const float s1=(g->wall_mask&1u)?1.0f/(1.0f+expf((r-g->knots[0])/g->w_sig)):0;
    const float s2=(g->wall_mask&2u)?1.0f/(1.0f+expf((g->knots[1]-r)/g->w_sig)):0;
    next[d]=(scap_lt8708_fast_leg_t){
      .a=(float)(g->th[0]+(d?g->th[5]*r:g->th[5]*s1+g->th[6]*s2)),
      .b=(float)(g->th[1]+g->th[3]*s1+g->th[4]*s2+(d?g->th[6]*r*(1-r):0)),
      .c=(float)g->th[2], .ratio=r,
      /* Trial: fitted low-r cutoffs gate training, not feedforward inference.
       * Physical voltage/current limits and cache freshness remain active. */
      .r_lo=0.0f, .r_hi=g->r_max_at_lock+.03f,
      .valid=!s_reset && g->locked};
  }
  const uint32_t p=lock();for(unsigned d=0;d<2;d++)s_fast[d]=next[d];unlock(p);
}
void ScapLt8708_Service1kHz(void) {
  const uint32_t os=osKernelSysTick();
  if(s_tick_started && (uint32_t)(os-s_last_os)<10u)return;
  if(s_tick_started && (uint32_t)(os-s_last_os)>20u) {s_missed++;lt8708_est_reset_guard(&s_local);}
  s_last_os=os;s_tick_started=true;
  const uint32_t start=DWT->CYCCNT;
  if(s_reset) {
    const uint32_t p=lock();memset((void*)s_fast,0,sizeof(s_fast));unlock(p);
    lt8708_est_init(&s_local,NULL,&s_scratch,&s_scratch);
    lt8708_est_set_envelope_relock(&s_local,1,.02f,20u);
    memset(s_bias,0,sizeof(s_bias));memset(s_huber,0,sizeof(s_huber));
    s_reset=0;
  }
  const uint32_t p=lock();
  const uint32_t sample_ms=HAL_GetTick();
  const float vc=g_latest.v_cap,vb=g_latest.v_bus,ip=g_latest.i_out_p,in=g_latest.i_out_n;
  const float dac=(float)(DAC1->DOR1&4095u);
  const unsigned dir=(GPIO_DIR_GPIO_Port->ODR&GPIO_DIR_Pin)?1u:0u;
  const bool on=(GPIO_SWEN_GPIO_Port->ODR&GPIO_SWEN_Pin)!=0 && !ScapIo_IsDirectMode();
  const float requested=g_latest.i_conv;
  unlock(p);
  const int status=lt8708_est_update(&s_local,vc,vb,ip,in,dac,on,dir,CapacitorMonitor_GetVcapMaxV(),1);
  s_status[dir]=(uint32_t)status;
  if(status==LT8708_STATUS_P2_UPDATED) {
    s_bias[dir]=.98f*s_bias[dir]+.02f*s_local.leg[dir].last_innov;
    s_huber[dir]=.98f*s_huber[dir]+.02f*(s_local.leg[dir].last_huber_w<1);
  }
  if(status==LT8708_STATUS_P2_UPDATED)ScapReferee_ModelChanged();
  if(status==LT8708_STATUS_LOCKED_NOW || status==LT8708_STATUS_RELOCKED_NOW)
    ScapReferee_RequestSave();
  scap_referee_status_t ref;ScapReferee_ReadStatus(&ref);publish(vc,vb);
  float untrimmed; bool bounded;
  const bool trim_ok=vb>10 && ScapLt8708Math_Dac(&s_fast[dir],dir!=0,
      requested-ref.pi_trim/vb,vc,vb,&untrimmed,&bounded);
  s_trim=trim_ok?dac-untrimmed:NAN;
  /* Timestamp the sampled measurements, not the end of a potentially long
   * discovery search. An overrun expires the cache instead of looking fresh. */
  s_last_ms=sample_ms;
  const uint32_t cycles=DWT->CYCCNT-start;if(cycles>s_max_cycles)s_max_cycles=cycles;
  ScapReferee_SaveFromLowPriority(HAL_GetTick());
}

static int32_t scale(float f,float n) {
  f*=n;if(!isfinite(f))return INT32_MIN;
  if(f>=2147483520.0f)return INT32_MAX;
  if(f<=-2147483520.0f)return -2147483647;
  return (int32_t)f;
}
size_t ScapLt8708_Format(char *out,size_t size,unsigned d,uint32_t now) {
  lt8708_debug_leg_t x;
  uint32_t gates[6],status,cycles,missed,last;float bias,rate,ff,trim,ar;bool used;
  const uint32_t p=lock();
  lt8708_est_get_debug_leg(&s_local,(int)d,&x);
  gates[0]=s_local.gate_rej_guard;gates[1]=s_local.gate_rej_swen;gates[2]=s_local.gate_rej_slew;
  gates[3]=s_local.gate_rej_rail;gates[4]=s_local.gate_rej_curr;gates[5]=s_local.gate_rej_cv;
  status=s_status[d];cycles=s_max_cycles;missed=s_missed;last=s_last_ms;
  bias=s_bias[d];rate=s_huber[d];ff=s_ff;trim=s_trim;used=s_used;
  unlock(p);
  ar=x.base_slope!=0?s_fast[d].a/x.base_slope:NAN;
  scap_text_writer_t w;ScapText_Begin(&w,out,size,"L1");
#define U(v) ScapText_U32(&w,(uint32_t)(v))
#define F(v,n) ScapText_I32(&w,scale((v),(n)))
  U(now);U(d);U(status);U(x.locked);U(x.wall_mask);U(x.p1_n_seen);U(x.p2_accepted);U(x.last_lock_fail_mask);
  F(x.r1,1e6f);F(x.r2,1e6f);F(x.sigma_ema,1e6f);F(bias,1e6f);F(rate,1e6f);U(x.solve_rejects);
  U(x.collapse_rejects);F(x.r_min_active,1e6f);U(x.env_exceed_cnt);U(x.relock_active);U(x.relock_done);U(x.relock_count);
  F(x.p1_dac_std,1000);F(x.p1_n_eff,1000);F(x.p1_rmse_fit,1e6f);F(x.p1_dbic_r1,1000);F(x.p1_dbic_r2,1000);
  F(x.r_min_at_lock,1e6f);F(x.r_max_at_lock,1e6f);F(x.last_y_pred,1e6f);F(x.last_innov,1e6f);F(x.last_huber_w,1e6f);
  F(ar,1e6f);F(ff,1000);F(trim,1000);U(used);U(cycles);U(missed);U(last);
  for(unsigned i=0;i<6;i++)U(gates[i]);
  for(unsigned i=0;i<7;i++)F(x.th[i],1e6f);
#undef U
#undef F
  return ScapText_End(&w);
}
