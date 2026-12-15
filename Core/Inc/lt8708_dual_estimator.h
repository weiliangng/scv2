#ifndef LT8708_DUAL_ESTIMATOR_H
#define LT8708_DUAL_ESTIMATOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(LT8708_BUILD_DLL)
#define LT8708_API __declspec(dllexport)
#else
#define LT8708_API
#endif

#define LT8708_DIR_DCHG       0
#define LT8708_DIR_CHG        1

#define LT8708_N_COARSE       13
#define LT8708_N_FINE         70
#define LT8708_N_BINS         (LT8708_N_COARSE + LT8708_N_FINE + 1) /* 84 bins */
#define LT8708_N_FEATURES     7

#define LT8708_WALL_NONE      0x00u
#define LT8708_WALL_R1        0x01u
#define LT8708_WALL_R2        0x02u
#define LT8708_WALL_BOTH      0x03u

#define LT8708_CAL_MAGIC      0x4C543837u /* "LT87" */
#define LT8708_CAL_VERSION    1u
#define LT8708_CAL_FLAG_RELOCK_DCHG (1u << 0)
#define LT8708_CAL_FLAG_RELOCK_CHG  (1u << 1)

/* Update return status */
typedef enum {
    LT8708_STATUS_GATED          = 0,
    LT8708_STATUS_P1_COLLECTING  = 1,
    LT8708_STATUS_P1_WAITING     = 2, /* Sequential mode: waiting for other leg to lock */
    LT8708_STATUS_LOCKED_NOW     = 3,
    LT8708_STATUS_P2_UPDATED     = 4,
    LT8708_STATUS_LOW_R_COLLAPSE = 5,
    LT8708_STATUS_RELOCKED_NOW   = 6  /* One-time shadow envelope re-lock completed */
} lt8708_status_t;

/* Bitmask explaining why Phase 1 try_lock() did not lock yet (debug telemetry) */
enum {
    LT8708_LOCK_OK               = 0u,
    LT8708_LOCK_FAIL_NO_SCRATCH  = (1u << 0),
    LT8708_LOCK_FAIL_FEW_BINS    = (1u << 1), /* < 8 active bins */
    LT8708_LOCK_FAIL_FEW_SAMPLES = (1u << 2), /* N < 300 (or 60 forced) */
    LT8708_LOCK_FAIL_LOW_NEFF    = (1u << 3), /* n_eff < 6.0 */
    LT8708_LOCK_FAIL_R_MIN_SPAN  = (1u << 4), /* r_min > 0.80 */
    LT8708_LOCK_FAIL_R_MAX_SPAN  = (1u << 5), /* r_max < 1.07 */
    LT8708_LOCK_FAIL_LOW_R_CNT   = (1u << 6), /* < 40 samples below r=0.85 */
    LT8708_LOCK_FAIL_HIGH_R_CNT  = (1u << 7), /* < 10 samples above r=1.05 */
    LT8708_LOCK_FAIL_DAC_EXCITE  = (1u << 8), /* dac_std < 0.5% FS */
    LT8708_LOCK_FAIL_BASE_SLOPE  = (1u << 9), /* |base_slope| < 0.5 or singular */
    LT8708_LOCK_FAIL_NO_CAND     = (1u << 10),
    LT8708_LOCK_FAIL_RELOCK_SPAN = (1u << 11) /* Shadow re-lock awaiting expanded-envelope bins */
};

/* Deterministic schematic / peripheral parameters */
typedef struct {
    float i_hw_limit_A;
    float dac_fullscale;
    float vb_uvlo_V;
    float vc_min_V;
    float sample_rate_hz;

    float i_min_frac;
    float i_max_frac;
    float dac_rail_margin_frac;
    float dac_slew_guard_frac;
    float cv_margin_frac;

    float mode_guard_s;
    float forgetting_tau_s;
    float solve_period_s;
} lt8708_hw_spec_t;

/* 3,408 B Phase-1 sufficient-statistics scratchpad (share 1x sequential or use 2x parallel) */
typedef struct {
    float    stats[LT8708_N_BINS][10]; /* [n, sd, se, sdd, sde, see, sy, sdy, sey, syy] */
    uint32_t n_seen;
    double   dac_mean;
    double   dac_m2;
    float    dac_std;
    float    r_min_raw;
    float    r_max_raw;
} lt8708_p1_scratch_t;

/* Per-direction (DCHG=0, CHG=1) estimator state */
typedef struct {
    /* Phase-2 normal equations & parameters (FP64 for numerical stability) */
    double   H[LT8708_N_FEATURES][LT8708_N_FEATURES];
    double   g[LT8708_N_FEATURES];
    double   th[LT8708_N_FEATURES];
    double   th0[LT8708_N_FEATURES];
    double   lam[LT8708_N_FEATURES];

    /* Discovered structural geometry */
    uint8_t  locked;
    uint8_t  wall_mask;           /* 0b00, 0b01, 0b10, 0b11 */
    uint8_t  base_slope_valid;
    uint8_t  relock_active;       /* 1 while shadow Phase-1 re-lock is collecting */
    uint8_t  relock_done;         /* 1 once the single allowed re-lock has been armed */
    uint8_t  relock_trigger_mask; /* LT8708_WALL_R1 / R2 side that triggered re-lock */
    uint8_t  pad0[2];
    float    knots[2];            /* [r1, r2] */
    float    w_sig;
    float    r_min_active;
    float    base_slope;
    float    base_intercept;

    /* Online bounds & robust adaptation state */
    float    r_min_seen;
    float    r_max_seen;
    float    r_min_at_lock;
    float    r_max_at_lock;
    float    sigma_ema;
    uint32_t accepted;
    uint32_t pending;

    /* Diagnostics & telemetry */
    float    p1_rmse_fit;
    float    p1_n_eff;
    float    p1_dbic_r1;
    float    p1_dbic_r2;
    float    last_y_meas;
    float    last_y_pred;
    float    last_innov;
    float    last_huber_w;
    uint32_t lock_sample_idx;
    uint32_t lock_attempts;
    uint32_t last_lock_fail_mask;
    uint32_t collapse_rejects;
    uint32_t huber_downweights;
    uint32_t solve_rejects;
    uint32_t low_r_rejects;
    uint32_t env_exceed_cnt;
    uint32_t env_exceed_hi;
    uint32_t env_exceed_lo;
    uint32_t relock_count;
} lt8708_leg_t;

/* Top-level dual-direction estimator instance */
typedef struct {
    lt8708_hw_spec_t     hw;
    /* Precomputed hardware thresholds */
    float                i_min_A;
    float                i_max_A;
    float                dac_mid;
    float                dac_norm_scale;
    float                dac_min_cnt;
    float                dac_max_cnt;
    float                dac_slew_guard_cnt;
    uint32_t             mode_guard_ticks;
    double               dac_forgetting;
    uint32_t             solve_stride;

    /* Mode-transition, slew guard & optional one-time envelope re-lock config */
    uint8_t              prev_valid;
    uint8_t              prev_swen;
    uint8_t              prev_dir;
    uint8_t              shared_scratch;         /* 1 if both legs share one scratchpad */
    int8_t               scratch_owner;          /* -1=free, 0=DCHG, 1=CHG */
    uint8_t              envelope_relock_enable; /* 0=off (default), 1=1-shot shadow re-lock */
    uint8_t              pad1[2];
    uint32_t             guard_rem;
    float                prev_dac;
    float                relock_r_margin;        /* default 0.02 */
    uint32_t             relock_min_samples;     /* default 20 */

    /* Gate rejection breakdown counters */
    uint32_t             gate_rej_guard;
    uint32_t             gate_rej_swen;
    uint32_t             gate_rej_slew;
    uint32_t             gate_rej_rail;
    uint32_t             gate_rej_curr;
    uint32_t             gate_rej_cv;

    lt8708_p1_scratch_t *scratch[2];             /* [0]=DCHG, [1]=CHG */
    lt8708_leg_t         leg[2];                 /* [0]=DCHG, [1]=CHG */
} lt8708_est_t;

/* Compact NVM / Flash calibration record (~164 B) */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint16_t flags; /* Bit 0: DCHG relock_done, Bit 1: CHG relock_done */
    struct {
        uint8_t locked;
        uint8_t wall_mask;
        uint8_t pad[2];
        float   r1;
        float   r2;
        float   w_sig;
        float   r_min_active;
        float   base_slope;
        float   base_intercept;
        float   sigma_ema;
        float   r_min_seen;
        float   r_max_seen;
        float   th[LT8708_N_FEATURES];
    } leg[2];
    uint32_t crc32;
} lt8708_cal_blob_t;

/* Flat ABI-safe debug snapshot for telemetry / RTT / live watch */
typedef struct {
    float    th[LT8708_N_FEATURES];
    float    r1;
    float    r2;
    float    w_sig;
    float    r_min_active;
    float    base_slope;
    float    base_intercept;
    float    r_min_seen;
    float    r_max_seen;
    float    r_min_at_lock;
    float    r_max_at_lock;
    float    sigma_ema;
    float    p1_rmse_fit;
    float    p1_n_eff;
    float    p1_dbic_r1;
    float    p1_dbic_r2;
    float    p1_dac_std;
    float    last_y_meas;
    float    last_y_pred;
    float    last_innov;
    float    last_huber_w;
    uint32_t p1_n_seen;
    uint32_t p2_accepted;
    uint32_t lock_sample_idx;
    uint32_t lock_attempts;
    uint32_t last_lock_fail_mask;
    uint32_t collapse_rejects;
    uint32_t huber_downweights;
    uint32_t solve_rejects;
    uint32_t low_r_rejects;
    uint32_t env_exceed_cnt;
    uint32_t relock_count;
    uint8_t  locked;
    uint8_t  wall_mask;
    uint8_t  owns_scratch;
    uint8_t  relock_active;
    uint8_t  relock_done;
    uint8_t  pad0[3];
} lt8708_debug_leg_t;

/* --- Public API --- */

LT8708_API void   lt8708_hw_spec_default(lt8708_hw_spec_t *hw);

/* Pass scratch_chg == scratch_dchg for 3.4 KB sequential mode, or two buffers for parallel mode. */
LT8708_API void   lt8708_est_init(lt8708_est_t *est,
                                  const lt8708_hw_spec_t *hw,
                                  lt8708_p1_scratch_t *scratch_chg,
                                  lt8708_p1_scratch_t *scratch_dchg);

/* Override forgetting factor (e.g., 1.0 for pure cumulative bench fits). */
LT8708_API void   lt8708_est_set_forgetting(lt8708_est_t *est, double dac_forgetting);

/* Enable/disable optional one-time shadow envelope-expansion re-lock.
 * Pass r_margin <= 0.0f for default (0.02f) and min_samples == 0 for default (20). */
LT8708_API void   lt8708_est_set_envelope_relock(lt8708_est_t *est,
                                                 int enable,
                                                 float r_margin,
                                                 uint32_t min_samples);

/* Call on session boundary or after deliberate fault clear. */
LT8708_API void   lt8708_est_reset_guard(lt8708_est_t *est);

/* Main 100 Hz sample update. Returns lt8708_status_t. */
LT8708_API int    lt8708_est_update(lt8708_est_t *est,
                                    float vc, float vb,
                                    float iop, float ion,
                                    float dac_counts,
                                    int swen, int direction,
                                    float vc_max,
                                    int auto_lock);

/* Manually force Phase-1 lock on accumulated scratchpad (also finishes active shadow re-lock). */
LT8708_API int    lt8708_est_force_lock(lt8708_est_t *est, int direction);

/* Re-open Phase 1 for a leg (resets relock_done so factory/rework commissioning starts fresh). */
LT8708_API void   lt8708_est_reopen_phase1(lt8708_est_t *est, int direction);

/* Force immediate Phase-2 Cholesky solve for both locked legs. */
LT8708_API void   lt8708_est_solve_all(lt8708_est_t *est);

/* Predict bus-referred current y = r * i_out (returns 0.0f if unlocked). */
LT8708_API float  lt8708_est_predict_y(const lt8708_est_t *est,
                                       int direction,
                                       float dac_counts,
                                       float vc, float vb,
                                       float i_out_pos);

/* Analytical inverse: compute feedforward DAC counts for desired positive output current. */
LT8708_API int    lt8708_est_predict_dac(const lt8708_est_t *est,
                                         int direction,
                                         float i_out_target_pos,
                                         float vc, float vb,
                                         float *dac_out);

/* Flash calibration export / import (CRC32 checked). */
LT8708_API void   lt8708_est_export_cal(const lt8708_est_t *est, lt8708_cal_blob_t *blob);
LT8708_API int    lt8708_est_import_cal(lt8708_est_t *est, const lt8708_cal_blob_t *blob);

/* Populate flat debug snapshot for telemetry / live watch. */
LT8708_API void   lt8708_est_get_debug_leg(const lt8708_est_t *est,
                                           int direction,
                                           lt8708_debug_leg_t *out);

/* Size helpers (also used by Python ctypes verification harness). */
LT8708_API size_t lt8708_est_sizeof_est(void);
LT8708_API size_t lt8708_est_sizeof_scratch(void);
LT8708_API size_t lt8708_est_sizeof_cal(void);
LT8708_API size_t lt8708_est_sizeof_debug_leg(void);

#ifdef __cplusplus
}
#endif

#endif /* LT8708_DUAL_ESTIMATOR_H */
