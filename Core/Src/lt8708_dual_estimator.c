#include "lt8708_dual_estimator.h"

#include <float.h>
#include <math.h>
#include <string.h>

#define R_ABS_MIN               0.15
#define R_FINE_LO               0.80
#define R_FINE_HI               1.15
#define DR_COARSE               0.05
#define DR_FINE                 0.005
#define RELOCK_DEFAULT_MARGIN   0.02f
#define RELOCK_DEFAULT_SAMPLES  20u
#define RELOCK_MIN_EXP_BINSAMP  15.0

static const double kW_CANDIDATES[3] = {0.008, 0.012, 0.018};
static const double kLAM_BASE[3]     = {1e-4, 1e-4, 0.05};
static const double kLAM_P1_FULL[7]  = {1e-4, 1e-4, 0.05, 0.20, 0.20, 0.20, 0.20};
static const double kLAM_P2[7]       = {0.25, 0.02, 0.05, 0.20, 0.20, 0.20, 0.20};

/* --- Internal Math Helpers --- */

static double clamp_d(double x, double lo, double hi) {
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

static double sigmoid_d(double x) {
    x = clamp_d(x, -40.0, 40.0);
    /* M4F accelerates expf's surrounding arithmetic. Information matrices and
     * Cholesky remain double. The full capture/parity suite guards this change. */
    return 1.0 / (1.0 + (double)expf((float)-x));
}

static double bin_lo_at(int b) {
    if (b < LT8708_N_COARSE) return R_ABS_MIN + (double)b * DR_COARSE;
    if (b < LT8708_N_COARSE + LT8708_N_FINE) return R_FINE_LO + (double)(b - LT8708_N_COARSE) * DR_FINE;
    return R_FINE_HI;
}

static double bin_hi_at(int b) {
    if (b < LT8708_N_COARSE) return R_ABS_MIN + (double)(b + 1) * DR_COARSE;
    if (b < LT8708_N_COARSE + LT8708_N_FINE) return R_FINE_LO + (double)(b - LT8708_N_COARSE + 1) * DR_FINE;
    return 1.20;
}

static double bin_center_at(int b) {
    return 0.5 * (bin_lo_at(b) + bin_hi_at(b));
}

static int bin_index_for(double r) {
    if (r < R_ABS_MIN) return -1;
    if (r < R_FINE_LO) {
        int b = (int)((r - R_ABS_MIN) / DR_COARSE);
        if (b < 0) b = 0;
        if (b >= LT8708_N_COARSE) b = LT8708_N_COARSE - 1;
        return b;
    }
    if (r < R_FINE_HI) {
        int b = LT8708_N_COARSE + (int)((r - R_FINE_LO) / DR_FINE);
        if (b < LT8708_N_COARSE) b = LT8708_N_COARSE;
        if (b >= LT8708_N_COARSE + LT8708_N_FINE) b = LT8708_N_COARSE + LT8708_N_FINE - 1;
        return b;
    }
    return LT8708_N_BINS - 1;
}

/* Cholesky SPD solver for n <= 7 (A is row-major n x n). */
static bool chol_solve(int n, const double *A, const double *b, double *x) {
    double L[LT8708_N_FEATURES][LT8708_N_FEATURES];
    double y[LT8708_N_FEATURES];
    int i, j, k;

    for (i = 0; i < n; i++) {
        for (j = 0; j <= i; j++) {
            double sum = A[i * n + j];
            for (k = 0; k < j; k++) {
                sum -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (!(sum > 1e-12) || !isfinite(sum)) {
                    return false;
                }
                L[i][j] = sqrt(sum);
            } else {
                L[i][j] = sum / L[j][j];
            }
        }
    }
    for (i = 0; i < n; i++) {
        double sum = b[i];
        for (k = 0; k < i; k++) sum -= L[i][k] * y[k];
        y[i] = sum / L[i][i];
    }
    for (i = n - 1; i >= 0; i--) {
        double sum = y[i];
        for (k = i + 1; k < n; k++) sum -= L[k][i] * x[k];
        x[i] = sum / L[i][i];
        if (!isfinite(x[i])) return false;
    }
    return true;
}

static uint32_t crc32_ieee(const void *data, size_t len) {
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    size_t i;
    int bit;
    for (i = 0; i < len; i++) {
        crc ^= (uint32_t)p[i];
        for (bit = 0; bit < 8; bit++) {
            uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

static void reset_scratch(lt8708_p1_scratch_t *sc) {
    if (!sc) return;
    memset(sc, 0, sizeof(*sc));
    sc->r_min_raw = 10.0f;
    sc->r_max_raw = 0.0f;
}

static void reset_leg(lt8708_leg_t *lg) {
    int i;
    memset(lg, 0, sizeof(*lg));
    for (i = 0; i < LT8708_N_FEATURES; i++) lg->lam[i] = kLAM_P2[i];
    lg->wall_mask     = LT8708_WALL_NONE;
    lg->knots[0]      = 1.0f;
    lg->knots[1]      = 1.0f;
    lg->w_sig         = 0.012f;
    lg->r_min_active  = (float)R_ABS_MIN;
    lg->r_min_seen    = 1.0f;
    lg->r_max_seen    = 1.0f;
    lg->r_min_at_lock = 1.0f;
    lg->r_max_at_lock = 1.0f;
    lg->sigma_ema     = 0.05f;
    lg->p1_dbic_r1    = NAN;
    lg->p1_dbic_r2    = NAN;
    lg->last_huber_w  = 1.0f;
}

static bool push_scratch_sample(const lt8708_est_t *est,
                                lt8708_p1_scratch_t *sc,
                                float dac_counts, float vc, float vb, double i_out) {
    double vb_s = ((double)vb > 1.0) ? (double)vb : 1.0;
    double r_s  = (double)vc / vb_s;
    int b = bin_index_for(r_s);
    if (b < 0) return false;

    double dn = ((double)dac_counts - (double)est->dac_mid) / (double)est->dac_norm_scale;
    double e  = (i_out * i_out) / vb_s;
    double y  = r_s * i_out;

    float *st = sc->stats[b];
    st[0] += 1.0f;
    st[1] += (float)dn;
    st[2] += (float)e;
    st[3] += (float)(dn * dn);
    st[4] += (float)(dn * e);
    st[5] += (float)(e * e);
    st[6] += (float)y;
    st[7] += (float)(dn * y);
    st[8] += (float)(e * y);
    st[9] += (float)(y * y);

    sc->n_seen++;
    double delta = (double)dac_counts - sc->dac_mean;
    sc->dac_mean += delta / (double)sc->n_seen;
    sc->dac_m2   += delta * ((double)dac_counts - sc->dac_mean);
    if (sc->n_seen > 1u) {
        sc->dac_std = (float)sqrt(sc->dac_m2 / (double)(sc->n_seen - 1u));
    }
    if ((float)r_s < sc->r_min_raw) sc->r_min_raw = (float)r_s;
    if ((float)r_s > sc->r_max_raw) sc->r_max_raw = (float)r_s;
    return true;
}

/* --- Phase 1 Discovery Core (Exact 10-Float-Per-Bin Hierarchical BIC) --- */

typedef struct {
    bool    valid;
    uint8_t mask;
    double  r1;
    double  r2;
    double  w;
    double  th[LT8708_N_FEATURES];
    double  sse;
    double  mse_bin;
    double  k_eff;
    double  bic;
} p1_cand_t;

typedef struct {
    int    dir;
    int    n_act;
    int    idx[LT8708_N_BINS];
    double n_eff;
    double base_slope;
    const lt8708_p1_scratch_t *sc;
} p1_ctx_t;

static double detect_low_r_cutoff(const lt8708_p1_scratch_t *sc) {
    double H[9], g[3], th[3];
    double yTy = 0.0, N_mid = 0.0;
    int b, pass;

    for (pass = 0; pass < 2; pass++) {
        double lo = (pass == 0) ? 0.55 : 0.45;
        double hi = (pass == 0) ? 0.85 : 0.92;
        double min_n = (pass == 0) ? 30.0 : 20.0;
        memset(H, 0, sizeof(H));
        memset(g, 0, sizeof(g));
        yTy = 0.0;
        N_mid = 0.0;
        for (b = 0; b < LT8708_N_BINS; b++) {
            double nb = sc->stats[b][0];
            double c  = bin_center_at(b);
            if (nb >= 3.0 && c >= lo && c < hi) {
                const float *s = sc->stats[b];
                H[0] += s[3]; H[1] += s[1]; H[2] += s[4];
                H[3] += s[1]; H[4] += s[0]; H[5] += s[2];
                H[6] += s[4]; H[7] += s[2]; H[8] += s[5];
                g[0] += s[7]; g[1] += s[6]; g[2] += s[8];
                yTy  += s[9];
                N_mid += nb;
            }
        }
        if (N_mid >= min_n) break;
    }
    if (N_mid < 20.0) return R_ABS_MIN;

    {
        double A[9];
        memcpy(A, H, sizeof(A));
        A[0] += kLAM_BASE[0];
        A[4] += kLAM_BASE[1];
        A[8] += kLAM_BASE[2];
        if (!chol_solve(3, A, g, th)) return R_ABS_MIN;
    }

    double quad = 0.0;
    for (int i = 0; i < 3; i++) {
        double row = 0.0;
        for (int j = 0; j < 3; j++) row += H[i * 3 + j] * th[j];
        quad += th[i] * row;
    }
    double sse_mid = yTy - 2.0 * (g[0] * th[0] + g[1] * th[1] + g[2] * th[2]) + quad;
    if (sse_mid < 1e-12) sse_mid = 1e-12;
    double sig_mid = sqrt(sse_mid / N_mid);
    if (sig_mid < 0.025) sig_mid = 0.025;

    double rmse_thr = fmax(0.15, 4.5 * sig_mid);
    double bias_thr = fmax(0.12, 4.0 * sig_mid);
    double r_cut    = R_ABS_MIN;

    for (b = LT8708_N_COARSE - 1; b >= 0; b--) {
        if (bin_center_at(b) >= 0.55) continue;
        const float *s = sc->stats[b];
        double nb = s[0];
        if (nb < 5.0) continue;

        double c0 = th[0], c1 = th[1], c2 = th[2];
        double q  = s[9];
        double lin = c0 * s[7] + c1 * s[6] + c2 * s[8];
        double qb  = c0 * (c0 * s[3] + c1 * s[1] + c2 * s[4])
                   + c1 * (c0 * s[1] + c1 * s[0] + c2 * s[2])
                   + c2 * (c0 * s[4] + c1 * s[2] + c2 * s[5]);
        double sse_b = q - 2.0 * lin + qb;
        if (sse_b < 0.0) sse_b = 0.0;
        double rmse_b = sqrt(sse_b / nb);
        double mean_res_b = (s[6] - (c0 * s[1] + c1 * nb + c2 * s[2])) / nb;
        if (rmse_b > rmse_thr || fabs(mean_res_b) > bias_thr) {
            r_cut = bin_hi_at(b) + DR_COARSE;
            break;
        }
    }
    return r_cut;
}

static bool eval_model(const p1_ctx_t *ctx, uint8_t mask,
                       double r1, double r2, double w,
                       p1_cand_t *out,
                       double H_out[LT8708_N_FEATURES][LT8708_N_FEATURES],
                       double g_out[LT8708_N_FEATURES]) {
    const bool use1 = (mask & LT8708_WALL_R1) != 0;
    const bool use2 = (mask & LT8708_WALL_R2) != 0;
    int bi, i, j;

    if (use1 && use2) {
        if (r2 - r1 < 0.050) return false;
        int bm = 0; double nm = 0.0;
        for (bi = 0; bi < ctx->n_act; bi++) {
            double r = bin_center_at(ctx->idx[bi]);
            if (r >= r1 && r <= r2) { bm++; nm += ctx->sc->stats[ctx->idx[bi]][0]; }
        }
        if (bm < 3 || nm < 20.0) return false;
    }
    if (use1) {
        int bl = 0, bge = 0; double nl = 0.0, nge = 0.0;
        for (bi = 0; bi < ctx->n_act; bi++) {
            double nb = ctx->sc->stats[ctx->idx[bi]][0];
            if (bin_center_at(ctx->idx[bi]) < r1) { bl++; nl += nb; }
            else                   { bge++; nge += nb; }
        }
        if (bl < 2 || nl < 20.0 || bge < 3 || nge < 20.0) return false;
    }
    if (use2) {
        int br = 0, ble = 0; double nr = 0.0, nle = 0.0;
        for (bi = 0; bi < ctx->n_act; bi++) {
            double nb = ctx->sc->stats[ctx->idx[bi]][0];
            if (bin_center_at(ctx->idx[bi]) > r2) { br++; nr += nb; }
            else                   { ble++; nle += nb; }
        }
        if (br < 1 || nr < 3.0 || ble < 3 || nle < 20.0) return false;
    }

    static const int col_chg[7]  = {0, 1, 2, 1, 1, 0, 1};
    static const int col_dchg[7] = {0, 1, 2, 1, 1, 0, 0};
    const int *col = (ctx->dir == LT8708_DIR_CHG) ? col_chg : col_dchg;

    double H[7][7];
    double g[7];
    double yTy = 0.0;
    memset(H, 0, sizeof(H));
    memset(g, 0, sizeof(g));

    for (bi = 0; bi < ctx->n_act; bi++) {
        const float *s = ctx->sc->stats[ctx->idx[bi]];
        double r = bin_center_at(ctx->idx[bi]);
        double s1 = use1 ? sigmoid_d((r1 - r) / w) : 0.0;
        double s2 = use2 ? sigmoid_d((r - r2) / w) : 0.0;

        double m[7];
        m[0] = 1.0; m[1] = 1.0; m[2] = 1.0;
        m[3] = s1;  m[4] = s2;
        if (ctx->dir == LT8708_DIR_CHG) {
            m[5] = r;
            m[6] = r * (1.0 - r);
        } else {
            m[5] = s1;
            m[6] = s2;
        }

        double G[3][3] = {
            {s[3], s[1], s[4]},
            {s[1], s[0], s[2]},
            {s[4], s[2], s[5]}
        };
        double v[3] = {s[7], s[6], s[8]};
        yTy += s[9];

        for (i = 0; i < 7; i++) {
            double mi = m[i];
            if (mi == 0.0) continue;
            int ci = col[i];
            g[i] += mi * v[ci];
            for (j = i; j < 7; j++) {
                double mj = m[j];
                if (mj == 0.0) continue;
                H[i][j] += mi * mj * G[ci][col[j]];
            }
        }
    }
    for (i = 0; i < 7; i++) {
        for (j = 0; j < i; j++) H[i][j] = H[j][i];
    }

    double A[49];
    for (i = 0; i < 7; i++) {
        for (j = 0; j < 7; j++) {
            A[i * 7 + j] = H[i][j] + ((i == j) ? kLAM_P1_FULL[i] : 0.0);
        }
    }

    double th[7];
    if (!chol_solve(7, A, g, th)) return false;

    if (!use1) {
        th[3] = 0.0;
        if (ctx->dir == LT8708_DIR_DCHG) th[5] = 0.0;
    }
    if (!use2) {
        th[4] = 0.0;
        if (ctx->dir == LT8708_DIR_DCHG) th[6] = 0.0;
    }

    double probes[5];
    int n_probes = 3;
    probes[0] = bin_center_at(ctx->idx[0]);
    probes[1] = 0.5 * (bin_center_at(ctx->idx[0]) + bin_center_at(ctx->idx[ctx->n_act - 1]));
    probes[2] = bin_center_at(ctx->idx[ctx->n_act - 1]);
    if (use1) probes[n_probes++] = r1;
    if (use2) probes[n_probes++] = r2;

    double a_abs = fabs(ctx->base_slope);
    for (i = 0; i < n_probes; i++) {
        double rp = probes[i];
        double a_eff;
        if (ctx->dir == LT8708_DIR_CHG) {
            a_eff = th[0] + th[5] * rp;
        } else {
            a_eff = th[0]
                  + (use1 ? th[5] * sigmoid_d((r1 - rp) / w) : 0.0)
                  + (use2 ? th[6] * sigmoid_d((rp - r2) / w) : 0.0);
        }
        if (!isfinite(a_eff)
                || (a_eff * ctx->base_slope <= 0.0)
                || (fabs(a_eff) < 0.35 * a_abs)
                || (fabs(a_eff) > 2.20 * a_abs)) {
            return false;
        }
    }

    double quad_tot = 0.0, g_th = 0.0;
    for (i = 0; i < 7; i++) {
        double row = 0.0;
        g_th += g[i] * th[i];
        for (j = 0; j < 7; j++) row += H[i][j] * th[j];
        quad_tot += th[i] * row;
    }
    double sse = yTy - 2.0 * g_th + quad_tot;
    if (sse < 1e-12) sse = 1e-12;

    double num_bin = 0.0;
    for (bi = 0; bi < ctx->n_act; bi++) {
        const float *s = ctx->sc->stats[ctx->idx[bi]];
        double r  = bin_center_at(ctx->idx[bi]);
        double s1 = use1 ? sigmoid_d((r1 - r) / w) : 0.0;
        double s2 = use2 ? sigmoid_d((r - r2) / w) : 0.0;
        double c0, c1, c2;
        if (ctx->dir == LT8708_DIR_CHG) {
            c0 = th[0] + th[5] * r;
            c1 = th[1] + th[3] * s1 + th[4] * s2 + th[6] * r * (1.0 - r);
            c2 = th[2];
        } else {
            c0 = th[0] + th[5] * s1 + th[6] * s2;
            c1 = th[1] + th[3] * s1 + th[4] * s2;
            c2 = th[2];
        }
        double lin = c0 * s[7] + c1 * s[6] + c2 * s[8];
        double qb  = c0 * (c0 * s[3] + c1 * s[1] + c2 * s[4])
                   + c1 * (c0 * s[1] + c1 * s[0] + c2 * s[2])
                   + c2 * (c0 * s[4] + c1 * s[2] + c2 * s[5]);
        double sse_b = s[9] - 2.0 * lin + qb;
        if (sse_b < 0.0) sse_b = 0.0;
        num_bin += (ctx->sc->stats[ctx->idx[bi]][0] / ((double)ctx->sc->stats[ctx->idx[bi]][0] + 5.0)) * (sse_b / (double)s[0]);
    }
    double mse_bin = num_bin / ctx->n_eff;
    if (mse_bin < 1e-8) mse_bin = 1e-8;

    int n_walls = (use1 ? 1 : 0) + (use2 ? 1 : 0);
    double k_eff = (ctx->dir == LT8708_DIR_CHG)
                 ? (5.0 + 2.0 * (double)n_walls)
                 : (3.0 + 3.0 * (double)n_walls);
    double bic = ctx->n_eff * log(mse_bin) + k_eff * log(ctx->n_eff);

    out->valid   = true;
    out->mask    = mask;
    out->r1      = use1 ? r1 : 1.0;
    out->r2      = use2 ? r2 : 1.0;
    out->w       = w;
    memcpy(out->th, th, sizeof(th));
    out->sse     = sse;
    out->mse_bin = mse_bin;
    out->k_eff   = k_eff;
    out->bic     = bic;

    if (H_out) memcpy(H_out, H, sizeof(H));
    if (g_out) memcpy(g_out, g, sizeof(g));
    return true;
}

static p1_cand_t search_1wall(const p1_ctx_t *ctx, uint8_t mask, double r_lo, double r_hi) {
    p1_cand_t best;
    memset(&best, 0, sizeof(best));
    if (r_lo > r_hi + 1e-9) return best;

    int n_steps = (int)floor((r_hi - r_lo) / 0.005 + 1e-6) + 1;
    for (int wi = 0; wi < 3; wi++) {
        double w = kW_CANDIDATES[wi];
        for (int si = 0; si < n_steps; si++) {
            double rv = r_lo + (double)si * 0.005;
            p1_cand_t c;
            double r1 = (mask == LT8708_WALL_R1) ? rv : 1.0;
            double r2 = (mask == LT8708_WALL_R2) ? rv : 1.0;
            if (eval_model(ctx, mask, r1, r2, w, &c, NULL, NULL)) {
                if (!best.valid || c.mse_bin < best.mse_bin) best = c;
            }
        }
    }
    return best;
}

static p1_cand_t search_2wall(const p1_ctx_t *ctx,
                              double r1_lo, double r1_hi,
                              double r2_lo, double r2_hi,
                              bool has_seed, double seed_r1, double seed_r2) {
    p1_cand_t best;
    memset(&best, 0, sizeof(best));
    if (r1_lo > r1_hi + 1e-9 || r2_lo > r2_hi + 1e-9) return best;

    double w_init = kW_CANDIDATES[1];
    int n1 = (int)floor((r1_hi - r1_lo) / 0.020 + 1e-6) + 1;
    int n2 = (int)floor((r2_hi - r2_lo) / 0.020 + 1e-6) + 1;

    for (int i1 = 0; i1 < n1; i1++) {
        double r1 = r1_lo + (double)i1 * 0.020;
        for (int i2 = 0; i2 < n2; i2++) {
            double r2 = r2_lo + (double)i2 * 0.020;
            p1_cand_t c;
            if (eval_model(ctx, LT8708_WALL_BOTH, r1, r2, w_init, &c, NULL, NULL)) {
                if (!best.valid || c.mse_bin < best.mse_bin) best = c;
            }
        }
    }
    if (has_seed && seed_r1 >= r1_lo - 1e-9 && seed_r1 <= r1_hi + 1e-9
            && seed_r2 >= r2_lo - 1e-9 && seed_r2 <= r2_hi + 1e-9) {
        p1_cand_t c;
        if (eval_model(ctx, LT8708_WALL_BOTH, seed_r1, seed_r2, w_init, &c, NULL, NULL)) {
            if (!best.valid || c.mse_bin < best.mse_bin) best = c;
        }
    }
    if (!best.valid) return best;

    double r1_cur = best.r1, r2_cur = best.r2;
    for (int iter = 0; iter < 2; iter++) {
        double lo1 = fmax(r1_lo, r1_cur - 0.030), hi1 = fmin(r1_hi, r1_cur + 0.030);
        int s1 = (int)floor((hi1 - lo1) / 0.005 + 1e-6) + 1;
        for (int k = 0; k < s1; k++) {
            p1_cand_t c;
            if (eval_model(ctx, LT8708_WALL_BOTH, lo1 + k * 0.005, r2_cur, w_init, &c, NULL, NULL)) {
                if (c.mse_bin < best.mse_bin) best = c;
            }
        }
        r1_cur = best.r1;

        double lo2 = fmax(r2_lo, r2_cur - 0.030), hi2 = fmin(r2_hi, r2_cur + 0.030);
        int s2 = (int)floor((hi2 - lo2) / 0.005 + 1e-6) + 1;
        for (int k = 0; k < s2; k++) {
            p1_cand_t c;
            if (eval_model(ctx, LT8708_WALL_BOTH, r1_cur, lo2 + k * 0.005, w_init, &c, NULL, NULL)) {
                if (c.mse_bin < best.mse_bin) best = c;
            }
        }
        r2_cur = best.r2;
    }

    p1_cand_t best_w = best;
    for (int wi = 0; wi < 3; wi++) {
        p1_cand_t c;
        if (eval_model(ctx, LT8708_WALL_BOTH, r1_cur, r2_cur, kW_CANDIDATES[wi], &c, NULL, NULL)) {
            if (c.mse_bin < best_w.mse_bin) best_w = c;
        }
    }
    best = best_w;
    double w_star = best.w;
    r1_cur = best.r1;
    r2_cur = best.r2;

    {
        double lo1 = fmax(r1_lo, r1_cur - 0.010), hi1 = fmin(r1_hi, r1_cur + 0.010);
        int s1 = (int)floor((hi1 - lo1) / 0.005 + 1e-6) + 1;
        for (int k = 0; k < s1; k++) {
            p1_cand_t c;
            if (eval_model(ctx, LT8708_WALL_BOTH, lo1 + k * 0.005, r2_cur, w_star, &c, NULL, NULL)) {
                if (c.mse_bin < best.mse_bin) best = c;
            }
        }
        r1_cur = best.r1;

        double lo2 = fmax(r2_lo, r2_cur - 0.010), hi2 = fmin(r2_hi, r2_cur + 0.010);
        int s2 = (int)floor((hi2 - lo2) / 0.005 + 1e-6) + 1;
        for (int k = 0; k < s2; k++) {
            p1_cand_t c;
            if (eval_model(ctx, LT8708_WALL_BOTH, r1_cur, lo2 + k * 0.005, w_star, &c, NULL, NULL)) {
                if (c.mse_bin < best.mse_bin) best = c;
            }
        }
    }
    return best;
}

static bool try_lock_leg(lt8708_est_t *est, int d, bool force_eval) {
    lt8708_leg_t *lg = &est->leg[d];
    const lt8708_p1_scratch_t *sc = est->scratch[d];
    const bool is_relock = (lg->relock_active != 0u);
    if (lg->locked && !is_relock && !force_eval) return true;

    lg->lock_attempts++;
    if (!sc || (est->shared_scratch && est->scratch_owner != d)) {
        lg->last_lock_fail_mask = LT8708_LOCK_FAIL_NO_SCRATCH;
        return false;
    }

    double r_cut = detect_low_r_cutoff(sc);
    p1_ctx_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.dir = d;
    ctx.sc  = sc;

    double N = 0.0, n_lo = 0.0, n_hi = 0.0;
    double n_above_lock = 0.0, n_below_lock = 0.0;
    for (int b = 0; b < LT8708_N_BINS; b++) {
        double nb = sc->stats[b][0];
        if (nb >= 1.0 && bin_lo_at(b) >= r_cut - 1e-9) {
            int k = ctx.n_act++;
            double c = bin_center_at(b);
            double wb = nb / (nb + 5.0);
            ctx.idx[k] = b;
            ctx.n_eff += wb;
            N += nb;
            if (c < 0.85) n_lo += nb;
            if (c > 1.05) n_hi += nb;
            if (c > (double)lg->r_max_at_lock) n_above_lock += nb;
            if (c < (double)lg->r_min_at_lock) n_below_lock += nb;
        }
    }

    uint32_t fail = LT8708_LOCK_OK;
    if (ctx.n_act < 8) fail |= LT8708_LOCK_FAIL_FEW_BINS;
    if (N < (force_eval ? 60.0 : 300.0)) fail |= LT8708_LOCK_FAIL_FEW_SAMPLES;
    if (ctx.n_eff < 6.0) fail |= LT8708_LOCK_FAIL_LOW_NEFF;

    if (!force_eval && ctx.n_act > 0) {
        if (bin_center_at(ctx.idx[0]) > 0.80) fail |= LT8708_LOCK_FAIL_R_MIN_SPAN;
        if (bin_center_at(ctx.idx[ctx.n_act - 1]) < 1.07) fail |= LT8708_LOCK_FAIL_R_MAX_SPAN;
        if (n_lo < 40.0) fail |= LT8708_LOCK_FAIL_LOW_R_CNT;
        if (n_hi < 10.0) fail |= LT8708_LOCK_FAIL_HIGH_R_CNT;
        if ((double)sc->dac_std < 0.005 * (double)est->hw.dac_fullscale) {
            fail |= LT8708_LOCK_FAIL_DAC_EXCITE;
        }
        /* During shadow re-lock, wait until the expanded side is genuinely populated */
        if (is_relock) {
            double half_m = 0.5 * (double)est->relock_r_margin;
            if ((lg->relock_trigger_mask & LT8708_WALL_R2) != 0u) {
                double need_hi = fmax(1.07, (double)lg->r_max_at_lock + half_m);
                if ((double)sc->r_max_raw < need_hi || n_above_lock < RELOCK_MIN_EXP_BINSAMP) {
                    fail |= LT8708_LOCK_FAIL_RELOCK_SPAN;
                }
            }
            if ((lg->relock_trigger_mask & LT8708_WALL_R1) != 0u) {
                double need_lo = fmin(0.80, (double)lg->r_min_at_lock - half_m);
                if ((double)sc->r_min_raw > need_lo || n_below_lock < RELOCK_MIN_EXP_BINSAMP) {
                    fail |= LT8708_LOCK_FAIL_RELOCK_SPAN;
                }
            }
        }
    }
    if (fail != LT8708_LOCK_OK) {
        lg->last_lock_fail_mask = fail;
        return false;
    }

    double H3[9], g3[3], th_base[3];
    memset(H3, 0, sizeof(H3));
    memset(g3, 0, sizeof(g3));
    for (int bi = 0; bi < ctx.n_act; bi++) {
        const float *s = sc->stats[ctx.idx[bi]];
        H3[0] += s[3]; H3[1] += s[1]; H3[2] += s[4];
        H3[3] += s[1]; H3[4] += s[0]; H3[5] += s[2];
        H3[6] += s[4]; H3[7] += s[2]; H3[8] += s[5];
        g3[0] += s[7]; g3[1] += s[6]; g3[2] += s[8];
    }
    H3[0] += kLAM_BASE[0]; H3[4] += kLAM_BASE[1]; H3[8] += kLAM_BASE[2];
    if (!chol_solve(3, H3, g3, th_base) || fabs(th_base[0]) < 0.5) {
        lg->last_lock_fail_mask = LT8708_LOCK_FAIL_BASE_SLOPE;
        return false;
    }
    ctx.base_slope = th_base[0];

    double r_obs_min = bin_center_at(ctx.idx[0]);
    double r_obs_max = bin_center_at(ctx.idx[ctx.n_act - 1]);
    double r1_lo = fmax(R_FINE_LO + 0.015, floor((r_obs_min + 0.020) / 0.005) * 0.005);
    double r1_hi = fmin(1.000, ceil((r_obs_max - 0.020) / 0.005) * 0.005);
    double r2_lo = fmax(1.005, floor((r_obs_min + 0.020) / 0.005) * 0.005);
    double r2_hi = fmin(R_FINE_HI, floor((r_obs_max - 0.001) / 0.005) * 0.005);

    p1_cand_t by_mask[4];
    memset(by_mask, 0, sizeof(by_mask));

    eval_model(&ctx, LT8708_WALL_NONE, 1.0, 1.0, kW_CANDIDATES[1], &by_mask[0], NULL, NULL);
    by_mask[1] = search_1wall(&ctx, LT8708_WALL_R1, r1_lo, r1_hi);
    by_mask[2] = search_1wall(&ctx, LT8708_WALL_R2, r2_lo, r2_hi);
    by_mask[3] = search_2wall(&ctx, r1_lo, fmin(r1_hi, 1.000), fmax(r2_lo, 1.005), r2_hi,
                              (by_mask[1].valid && by_mask[2].valid),
                              by_mask[1].r1, by_mask[2].r2);

    int best_m = -1;
    for (int m = 0; m < 4; m++) {
        if (by_mask[m].valid) {
            if (best_m < 0 || by_mask[m].bic < by_mask[best_m].bic) best_m = m;
        }
    }
    if (best_m < 0) {
        lg->last_lock_fail_mask = LT8708_LOCK_FAIL_NO_CAND;
        return false;
    }

    p1_cand_t win = by_mask[best_m];

    double warm_H[7][7], warm_g[7];
    p1_cand_t win_full;
    if (!eval_model(&ctx, win.mask, win.r1, win.r2, win.w, &win_full, warm_H, warm_g)) {
        lg->last_lock_fail_mask = LT8708_LOCK_FAIL_NO_CAND;
        return false;
    }

    uint8_t mw = win_full.mask;
    if (mw & LT8708_WALL_R1) {
        uint8_t sub = (uint8_t)(mw & ~LT8708_WALL_R1);
        lg->p1_dbic_r1 = by_mask[sub].valid ? (float)(by_mask[sub].bic - win_full.bic) : NAN;
    } else {
        uint8_t sup = (uint8_t)(mw | LT8708_WALL_R1);
        lg->p1_dbic_r1 = by_mask[sup].valid ? (float)(win_full.bic - by_mask[sup].bic) : NAN;
    }
    if (mw & LT8708_WALL_R2) {
        uint8_t sub = (uint8_t)(mw & ~LT8708_WALL_R2);
        lg->p1_dbic_r2 = by_mask[sub].valid ? (float)(by_mask[sub].bic - win_full.bic) : NAN;
    } else {
        uint8_t sup = (uint8_t)(mw | LT8708_WALL_R2);
        lg->p1_dbic_r2 = by_mask[sup].valid ? (float)(win_full.bic - by_mask[sup].bic) : NAN;
    }

    memcpy(lg->H, warm_H, sizeof(warm_H));
    memcpy(lg->g, warm_g, sizeof(warm_g));
    memcpy(lg->th, win_full.th, sizeof(win_full.th));
    memset(lg->th0, 0, sizeof(lg->th0));
    lg->th0[0] = th_base[0];
    lg->th0[1] = th_base[1];
    for (int i = 0; i < LT8708_N_FEATURES; i++) lg->lam[i] = kLAM_P2[i];

    double rmse_fit = sqrt(win_full.sse / N);
    lg->locked              = 1u;
    lg->wall_mask           = mw;
    lg->knots[0]            = (float)win_full.r1;
    lg->knots[1]            = (float)win_full.r2;
    lg->w_sig               = (float)win_full.w;
    lg->r_min_active        = (float)r_cut;
    lg->base_slope          = (float)th_base[0];
    lg->base_intercept      = (float)th_base[1];
    lg->base_slope_valid    = 1u;
    double r_raw_lo = fmax((double)sc->r_min_raw, bin_lo_at(ctx.idx[0]));
    double r_raw_hi = (double)sc->r_max_raw;
    lg->r_min_seen          = (float)r_raw_lo;
    lg->r_max_seen          = (float)r_raw_hi;
    lg->r_min_at_lock       = (float)r_raw_lo;
    lg->r_max_at_lock       = (float)r_raw_hi;
    lg->accepted            = (uint32_t)N;
    lg->pending             = 0u;
    lg->sigma_ema           = (float)fmax(0.02, rmse_fit);
    lg->p1_rmse_fit         = (float)rmse_fit;
    lg->p1_n_eff            = (float)ctx.n_eff;
    lg->lock_sample_idx     = sc->n_seen;
    lg->last_lock_fail_mask = LT8708_LOCK_OK;

    if (is_relock) {
        lg->relock_active       = 0u;
        lg->relock_done         = 1u;
        lg->relock_trigger_mask = LT8708_WALL_NONE;
        lg->relock_count++;
    }

    if (est->shared_scratch && est->scratch_owner == d) {
        reset_scratch(est->scratch[d]);
        est->scratch_owner = -1;
    }
    return true;
}

/* --- Phase 2 Features & Solver --- */

static void compute_features(const lt8708_est_t *est, int d,
                             double dac_counts, double vc, double vb, double i_out,
                             double phi[LT8708_N_FEATURES]) {
    const lt8708_leg_t *lg = &est->leg[d];
    double vb_s = (vb > 1.0) ? vb : 1.0;
    double r    = vc / vb_s;
    double dn   = (dac_counts - (double)est->dac_mid) / (double)est->dac_norm_scale;
    double esr  = (i_out * i_out) / vb_s;
    double w    = (double)lg->w_sig;
    double k1   = (double)lg->knots[0];
    double k2   = (double)lg->knots[1];
    uint8_t m   = lg->wall_mask;

    double s1 = (m & LT8708_WALL_R1) ? sigmoid_d((k1 - r) / w) : 0.0;
    double s2 = (m & LT8708_WALL_R2) ? sigmoid_d((r - k2) / w) : 0.0;

    phi[0] = dn;
    phi[1] = 1.0;
    phi[2] = esr;
    phi[3] = s1;
    phi[4] = s2;
    if (d == LT8708_DIR_CHG) {
        phi[5] = r * dn;
        phi[6] = r * (1.0 - r);
    } else {
        phi[5] = s1 * dn;
        phi[6] = s2 * dn;
    }
}

static void solve_leg(lt8708_est_t *est, int d) {
    lt8708_leg_t *lg = &est->leg[d];
    if (!lg->locked || lg->accepted == 0u) return;

    double A[49], b[7], cand[7];
    for (int i = 0; i < 7; i++) {
        b[i] = lg->g[i] + lg->lam[i] * lg->th0[i];
        for (int j = 0; j < 7; j++) {
            A[i * 7 + j] = lg->H[i][j] + ((i == j) ? lg->lam[i] : 0.0);
        }
    }
    if (!chol_solve(7, A, b, cand)) {
        lg->solve_rejects++;
        return;
    }

    uint8_t m = lg->wall_mask;
    if (!(m & LT8708_WALL_R1)) {
        cand[3] = 0.0;
        if (d == LT8708_DIR_DCHG) cand[5] = 0.0;
    }
    if (!(m & LT8708_WALL_R2)) {
        cand[4] = 0.0;
        if (d == LT8708_DIR_DCHG) cand[6] = 0.0;
    }

    double a_ref = lg->base_slope_valid ? (double)lg->base_slope : cand[0];
    if (fabs(a_ref) < 0.5) {
        lg->solve_rejects++;
        return;
    }

    double k1 = (double)lg->knots[0], k2 = (double)lg->knots[1], w = (double)lg->w_sig;
    double probes[5];
    int np = 3;
    probes[0] = (double)lg->r_min_seen;
    probes[1] = 0.5 * ((double)lg->r_min_seen + (double)lg->r_max_seen);
    probes[2] = (double)lg->r_max_seen;
    if (m & LT8708_WALL_R1) probes[np++] = k1;
    if (m & LT8708_WALL_R2) probes[np++] = k2;

    double a_abs = fabs(a_ref);
    for (int i = 0; i < np; i++) {
        double rp = probes[i];
        double a_eff;
        if (d == LT8708_DIR_CHG) {
            a_eff = cand[0] + cand[5] * rp;
        } else {
            a_eff = cand[0]
                  + ((m & LT8708_WALL_R1) ? cand[5] * sigmoid_d((k1 - rp) / w) : 0.0)
                  + ((m & LT8708_WALL_R2) ? cand[6] * sigmoid_d((rp - k2) / w) : 0.0);
        }
        if (!isfinite(a_eff)
                || (a_eff * a_ref <= 0.0)
                || (fabs(a_eff) < 0.35 * a_abs)
                || (fabs(a_eff) > 2.20 * a_abs)) {
            lg->solve_rejects++;
            return;
        }
    }

    memcpy(lg->th, cand, sizeof(cand));
    lg->pending = 0u;
    if (!lg->base_slope_valid && lg->accepted >= 100u) {
        lg->base_slope = (float)cand[0];
        lg->base_slope_valid = 1u;
    }
}

/* --- Public API Implementation --- */

LT8708_API void lt8708_hw_spec_default(lt8708_hw_spec_t *hw) {
    hw->i_hw_limit_A         = 13.0f;
    hw->dac_fullscale        = 4095.0f;
    hw->vb_uvlo_V            = 10.0f;
    hw->vc_min_V             = 1.0f;
    hw->sample_rate_hz       = 100.0f;
    hw->i_min_frac           = 0.115f;
    hw->i_max_frac           = 0.885f;
    hw->dac_rail_margin_frac = 0.10f;
    hw->dac_slew_guard_frac  = 0.085f;
    hw->cv_margin_frac       = 0.014f;
    hw->mode_guard_s         = 0.04f;
    hw->forgetting_tau_s     = 20.0f;
    hw->solve_period_s       = 0.20f;
}

LT8708_API void lt8708_est_init(lt8708_est_t *est,
                                const lt8708_hw_spec_t *hw,
                                lt8708_p1_scratch_t *scratch_chg,
                                lt8708_p1_scratch_t *scratch_dchg) {
    memset(est, 0, sizeof(*est));
    if (hw) est->hw = *hw;
    else    lt8708_hw_spec_default(&est->hw);

    est->i_min_A            = est->hw.i_min_frac * est->hw.i_hw_limit_A;
    est->i_max_A            = est->hw.i_max_frac * est->hw.i_hw_limit_A;
    est->dac_mid            = 0.5f * (est->hw.dac_fullscale + 1.0f);
    est->dac_norm_scale     = 0.25f * (est->hw.dac_fullscale + 1.0f);
    est->dac_min_cnt        = est->hw.dac_rail_margin_frac * est->hw.dac_fullscale;
    est->dac_max_cnt        = (1.0f - est->hw.dac_rail_margin_frac) * est->hw.dac_fullscale;
    est->dac_slew_guard_cnt = est->hw.dac_slew_guard_frac * est->hw.dac_fullscale;

    long mg = lround((double)est->hw.mode_guard_s * (double)est->hw.sample_rate_hz);
    est->mode_guard_ticks = (mg > 1) ? (uint32_t)mg : 1u;

    double tau_n = fmax(1.0, (double)est->hw.forgetting_tau_s * (double)est->hw.sample_rate_hz);
    est->dac_forgetting = exp(-1.0 / tau_n);

    long ss = lround((double)est->hw.solve_period_s * (double)est->hw.sample_rate_hz);
    est->solve_stride = (ss > 1) ? (uint32_t)ss : 1u;

    est->envelope_relock_enable = 0u;
    est->relock_r_margin        = RELOCK_DEFAULT_MARGIN;
    est->relock_min_samples     = RELOCK_DEFAULT_SAMPLES;

    est->scratch[LT8708_DIR_CHG]  = scratch_chg;
    est->scratch[LT8708_DIR_DCHG] = scratch_dchg;
    est->shared_scratch = (scratch_chg != NULL && scratch_chg == scratch_dchg) ? 1u : 0u;
    est->scratch_owner  = -1;

    reset_scratch(scratch_chg);
    if (!est->shared_scratch) reset_scratch(scratch_dchg);

    reset_leg(&est->leg[LT8708_DIR_DCHG]);
    reset_leg(&est->leg[LT8708_DIR_CHG]);
    lt8708_est_reset_guard(est);
}

LT8708_API void lt8708_est_set_forgetting(lt8708_est_t *est, double dac_forgetting) {
    est->dac_forgetting = clamp_d(dac_forgetting, 0.90, 1.0);
}

LT8708_API void lt8708_est_set_envelope_relock(lt8708_est_t *est,
                                               int enable,
                                               float r_margin,
                                               uint32_t min_samples) {
    est->envelope_relock_enable = enable ? 1u : 0u;
    if (r_margin > 0.0f) est->relock_r_margin = r_margin;
    else                 est->relock_r_margin = RELOCK_DEFAULT_MARGIN;
    if (min_samples > 0u) est->relock_min_samples = min_samples;
    else                  est->relock_min_samples = RELOCK_DEFAULT_SAMPLES;
}

LT8708_API void lt8708_est_reset_guard(lt8708_est_t *est) {
    est->prev_valid = 0u;
    est->prev_swen  = 0u;
    est->prev_dir   = 0u;
    est->guard_rem  = 0u;
    est->prev_dac   = est->dac_mid;
}

#if defined(__GNUC__)
__attribute__((noinline))
#endif
LT8708_API int lt8708_est_update(lt8708_est_t *est,
                                 float vc, float vb,
                                 float iop, float ion,
                                 float dac_counts,
                                 int swen, int direction,
                                 float vc_max,
                                 int auto_lock) {
    uint8_t u_swen = swen ? 1u : 0u;
    uint8_t u_dir  = (direction == LT8708_DIR_CHG) ? 1u : 0u;
    bool slew_spike = false;

    if (!est->prev_valid) {
        est->prev_valid = 1u;
        est->guard_rem  = est->mode_guard_ticks;
    } else {
        if (u_swen != est->prev_swen || u_dir != est->prev_dir) {
            est->guard_rem = est->mode_guard_ticks;
        }
        if (fabsf(dac_counts - est->prev_dac) > est->dac_slew_guard_cnt) {
            slew_spike = true;
        }
    }
    est->prev_swen = u_swen;
    est->prev_dir  = u_dir;
    est->prev_dac  = dac_counts;

    if (est->guard_rem > 0u) {
        est->guard_rem--;
        est->gate_rej_guard++;
        return LT8708_STATUS_GATED;
    }
    if (!u_swen) {
        est->gate_rej_swen++;
        return LT8708_STATUS_GATED;
    }
    if (slew_spike) {
        est->gate_rej_slew++;
        return LT8708_STATUS_GATED;
    }
    if (vb < est->hw.vb_uvlo_V || vc < est->hw.vc_min_V
            || dac_counts <= est->dac_min_cnt || dac_counts >= est->dac_max_cnt) {
        est->gate_rej_rail++;
        return LT8708_STATUS_GATED;
    }

    double r = (double)vc / (double)vb;
    double i_out = (u_dir == LT8708_DIR_CHG) ? (double)iop : -(double)ion;
    if (i_out < (double)est->i_min_A || i_out >= (double)est->i_max_A) {
        est->gate_rej_curr++;
        return LT8708_STATUS_GATED;
    }
    if (u_dir == LT8708_DIR_CHG && vc >= vc_max * (1.0f - est->hw.cv_margin_frac)) {
        est->gate_rej_cv++;
        return LT8708_STATUS_GATED;
    }

    int d = (int)u_dir;
    lt8708_leg_t *lg = &est->leg[d];

    /* --- Phase 1: Initial Binned Sufficient Statistics --- */
    if (!lg->locked) {
        lt8708_p1_scratch_t *sc = est->scratch[d];
        if (!sc) return LT8708_STATUS_P1_WAITING;

        if (est->shared_scratch) {
            if (est->scratch_owner < 0) {
                reset_scratch(sc);
                est->scratch_owner = (int8_t)d;
            } else if (est->scratch_owner != d) {
                lt8708_leg_t *owner_lg = &est->leg[est->scratch_owner];
                if (owner_lg->locked && owner_lg->relock_active) {
                    /* Initial Phase 1 for an unlocked leg outranks a background shadow re-lock */
                    owner_lg->relock_active = 0u;
                    owner_lg->relock_done   = 0u; /* Re-arms once this leg locks & frees scratch */
                    reset_scratch(sc);
                    est->scratch_owner = (int8_t)d;
                } else {
                    return LT8708_STATUS_P1_WAITING;
                }
            }
        }

        if (!push_scratch_sample(est, sc, dac_counts, vc, vb, i_out)) {
            lg->low_r_rejects++;
            return LT8708_STATUS_GATED;
        }

        if (auto_lock && (sc->n_seen % 50u == 0u) && sc->n_seen >= 300u) {
            if (try_lock_leg(est, d, false)) {
                return LT8708_STATUS_LOCKED_NOW;
            }
        }
        return LT8708_STATUS_P1_COLLECTING;
    }

    /* --- Phase 2: Online Robust Adaptation --- */
    if (r < (double)lg->r_min_active) {
        lg->low_r_rejects++;
        return LT8708_STATUS_GATED;
    }

    double phi[LT8708_N_FEATURES];
    compute_features(est, d, (double)dac_counts, (double)vc, (double)vb, i_out, phi);
    double y = r * i_out;

    double y_pred = 0.0;
    for (int i = 0; i < 7; i++) y_pred += lg->th[i] * phi[i];
    double shortfall = y_pred - y;
    double innov     = fabs(shortfall);

    lg->last_y_meas = (float)y;
    lg->last_y_pred = (float)y_pred;
    lg->last_innov  = (float)shortfall;

    double w = 1.0;
    if (lg->accepted >= 100u && lg->base_slope_valid) {
        if (d == LT8708_DIR_DCHG && r < 0.60
                && shortfall > fmax(0.35, 6.0 * (double)lg->sigma_ema)) {
            lg->collapse_rejects++;
            double new_min = fmin(0.55, r + 0.05);
            if (new_min > (double)lg->r_min_active) {
                lg->r_min_active = (float)new_min;
            }
            lg->last_huber_w = 0.0f;
            return LT8708_STATUS_LOW_R_COLLAPSE;
        }
        double huber_c = fmax(0.15, 3.0 * (double)lg->sigma_ema);
        if (innov > huber_c) {
            w = huber_c / innov;
            lg->huber_downweights++;
        }
        lg->sigma_ema = (float)(0.98 * (double)lg->sigma_ema
                              + 0.02 * fmin(innov, 2.0 * huber_c));
    }
    lg->last_huber_w = (float)w;

    if (est->dac_forgetting < 0.999999) {
        double alpha = clamp_d(1.0 - est->dac_forgetting, 0.0, 0.05) * w;
        double u[7], s = 0.0;
        for (int i = 0; i < 7; i++) {
            double acc = 0.0;
            for (int j = 0; j < 7; j++) acc += lg->H[i][j] * phi[j];
            u[i] = acc;
            s += phi[i] * acc;
        }
        if (s > 1e-4) {
            double phi_g = 0.0;
            for (int i = 0; i < 7; i++) phi_g += phi[i] * lg->g[i];
            double c_H = alpha / s;
            double c_g = (alpha * phi_g) / s;
            for (int i = 0; i < 7; i++) {
                lg->g[i] -= c_g * u[i];
                for (int j = 0; j < 7; j++) {
                    lg->H[i][j] -= c_H * u[i] * u[j];
                }
            }
        }
    }

    for (int i = 0; i < 7; i++) {
        lg->g[i] += w * y * phi[i];
        for (int j = 0; j < 7; j++) {
            lg->H[i][j] += w * phi[i] * phi[j];
        }
    }
    lg->accepted++;
    lg->pending++;
    if ((float)r < lg->r_min_seen) lg->r_min_seen = (float)r;
    if ((float)r > lg->r_max_seen) lg->r_max_seen = (float)r;

    if (est->solve_stride > 0u && lg->pending >= est->solve_stride) {
        solve_leg(est, d);
    }

    /* --- Optional One-Time Shadow Envelope-Expansion Re-Lock --- */
    if (est->envelope_relock_enable) {
        if (!lg->relock_active && !lg->relock_done && lg->wall_mask != LT8708_WALL_BOTH) {
            bool exp_hi = !(lg->wall_mask & LT8708_WALL_R2)
                       && ((double)lg->r_max_at_lock < R_FINE_HI)
                       && (r > (double)lg->r_max_at_lock + (double)est->relock_r_margin);
            bool exp_lo = !(lg->wall_mask & LT8708_WALL_R1)
                       && ((double)lg->r_min_at_lock > R_FINE_LO)
                       && (r < (double)lg->r_min_at_lock - (double)est->relock_r_margin);
            if (exp_hi) lg->env_exceed_hi++;
            if (exp_lo) lg->env_exceed_lo++;
            lg->env_exceed_cnt = (lg->env_exceed_hi > lg->env_exceed_lo)
                               ? lg->env_exceed_hi : lg->env_exceed_lo;

            uint8_t trig = LT8708_WALL_NONE;
            if (lg->env_exceed_hi >= est->relock_min_samples) trig |= LT8708_WALL_R2;
            if (lg->env_exceed_lo >= est->relock_min_samples) trig |= LT8708_WALL_R1;

            if (trig != LT8708_WALL_NONE) {
                lt8708_p1_scratch_t *sc = est->scratch[d];
                bool scratch_free = (sc != NULL)
                                 && (!est->shared_scratch
                                     || est->scratch_owner < 0
                                     || est->scratch_owner == d);
                if (scratch_free) {
                    reset_scratch(sc);
                    if (est->shared_scratch) est->scratch_owner = (int8_t)d;
                    lg->relock_trigger_mask = trig;
                    lg->relock_active       = 1u;
                    lg->relock_done         = 1u; /* Strictly one-time per leg */
                }
            }
        }

        if (lg->relock_active) {
            lt8708_p1_scratch_t *sc = est->scratch[d];
            if (sc && (!est->shared_scratch || est->scratch_owner == d)) {
                if (push_scratch_sample(est, sc, dac_counts, vc, vb, i_out)) {
                    if (auto_lock && (sc->n_seen % 50u == 0u) && sc->n_seen >= 300u) {
                        if (try_lock_leg(est, d, false)) {
                            return LT8708_STATUS_RELOCKED_NOW;
                        }
                    }
                }
            }
        }
    }

    return LT8708_STATUS_P2_UPDATED;
}

LT8708_API int lt8708_est_force_lock(lt8708_est_t *est, int direction) {
    int d = (direction == LT8708_DIR_CHG) ? LT8708_DIR_CHG : LT8708_DIR_DCHG;
    return try_lock_leg(est, d, true) ? 1 : 0;
}

LT8708_API void lt8708_est_reopen_phase1(lt8708_est_t *est, int direction) {
    int d = (direction == LT8708_DIR_CHG) ? LT8708_DIR_CHG : LT8708_DIR_DCHG;
    reset_leg(&est->leg[d]);
    if (est->scratch[d]) {
        if (!est->shared_scratch) {
            reset_scratch(est->scratch[d]);
        } else if (est->scratch_owner == d) {
            reset_scratch(est->scratch[d]);
            est->scratch_owner = -1;
        }
    }
}

LT8708_API void lt8708_est_solve_all(lt8708_est_t *est) {
    solve_leg(est, LT8708_DIR_CHG);
    solve_leg(est, LT8708_DIR_DCHG);
}

LT8708_API float lt8708_est_predict_y(const lt8708_est_t *est,
                                      int direction,
                                      float dac_counts,
                                      float vc, float vb,
                                      float i_out_pos) {
    int d = (direction == LT8708_DIR_CHG) ? LT8708_DIR_CHG : LT8708_DIR_DCHG;
    if (!est->leg[d].locked) return 0.0f;

    double phi[LT8708_N_FEATURES];
    double io = (i_out_pos > 0.0f) ? (double)i_out_pos : 0.0;
    compute_features(est, d, (double)dac_counts, (double)vc, (double)vb, io, phi);

    double sum = 0.0;
    for (int i = 0; i < 7; i++) sum += est->leg[d].th[i] * phi[i];
    return (float)sum;
}

LT8708_API int lt8708_est_predict_dac(const lt8708_est_t *est,
                                      int direction,
                                      float i_out_target_pos,
                                      float vc, float vb,
                                      float *dac_out) {
    int d = (direction == LT8708_DIR_CHG) ? LT8708_DIR_CHG : LT8708_DIR_DCHG;
    const lt8708_leg_t *lg = &est->leg[d];
    if (!lg->locked || !dac_out) return 0;

    double vb_s = ((double)vb > 1.0) ? (double)vb : 1.0;
    double r    = (double)vc / vb_s;
    double io   = (i_out_target_pos > 0.0f) ? (double)i_out_target_pos : 0.0;
    double esr  = (io * io) / vb_s;
    double w    = (double)lg->w_sig;
    double s1   = (lg->wall_mask & LT8708_WALL_R1) ? sigmoid_d(((double)lg->knots[0] - r) / w) : 0.0;
    double s2   = (lg->wall_mask & LT8708_WALL_R2) ? sigmoid_d((r - (double)lg->knots[1]) / w) : 0.0;

    double a_eff, b_eff;
    if (d == LT8708_DIR_CHG) {
        a_eff = lg->th[0] + lg->th[5] * r;
        b_eff = lg->th[1] + lg->th[2] * esr + lg->th[3] * s1 + lg->th[4] * s2
              + lg->th[6] * r * (1.0 - r);
    } else {
        a_eff = lg->th[0] + lg->th[5] * s1 + lg->th[6] * s2;
        b_eff = lg->th[1] + lg->th[2] * esr + lg->th[3] * s1 + lg->th[4] * s2;
    }
    if (fabs(a_eff) < 1e-3 || !isfinite(a_eff)) return 0;

    double y_target = r * io;
    double dn = (y_target - b_eff) / a_eff;
    double dac = (double)est->dac_mid + (double)est->dac_norm_scale * dn;
    *dac_out = (float)clamp_d(dac, 0.0, (double)est->hw.dac_fullscale);
    return 1;
}

LT8708_API void lt8708_est_export_cal(const lt8708_est_t *est, lt8708_cal_blob_t *blob) {
    memset(blob, 0, sizeof(*blob));
    blob->magic   = LT8708_CAL_MAGIC;
    blob->version = LT8708_CAL_VERSION;
    if (est->leg[LT8708_DIR_DCHG].relock_done) blob->flags |= LT8708_CAL_FLAG_RELOCK_DCHG;
    if (est->leg[LT8708_DIR_CHG].relock_done)  blob->flags |= LT8708_CAL_FLAG_RELOCK_CHG;

    for (int d = 0; d < 2; d++) {
        const lt8708_leg_t *lg = &est->leg[d];
        blob->leg[d].locked         = lg->locked;
        blob->leg[d].wall_mask      = lg->wall_mask;
        blob->leg[d].r1             = lg->knots[0];
        blob->leg[d].r2             = lg->knots[1];
        blob->leg[d].w_sig          = lg->w_sig;
        blob->leg[d].r_min_active   = lg->r_min_active;
        blob->leg[d].base_slope     = lg->base_slope;
        blob->leg[d].base_intercept = lg->base_intercept;
        blob->leg[d].sigma_ema      = lg->sigma_ema;
        blob->leg[d].r_min_seen     = lg->r_min_seen;
        blob->leg[d].r_max_seen     = lg->r_max_seen;
        for (int i = 0; i < LT8708_N_FEATURES; i++) {
            blob->leg[d].th[i] = (float)lg->th[i];
        }
    }
    blob->crc32 = crc32_ieee(blob, offsetof(lt8708_cal_blob_t, crc32));
}

LT8708_API int lt8708_est_import_cal(lt8708_est_t *est, const lt8708_cal_blob_t *blob) {
    if (!blob || blob->magic != LT8708_CAL_MAGIC || blob->version != LT8708_CAL_VERSION) {
        return 0;
    }
    uint32_t expected = crc32_ieee(blob, offsetof(lt8708_cal_blob_t, crc32));
    if (expected != blob->crc32) return 0;

    for (int d = 0; d < 2; d++) {
        lt8708_leg_t *lg = &est->leg[d];
        reset_leg(lg);
        if (!blob->leg[d].locked) continue;

        lg->locked           = 1u;
        lg->wall_mask        = blob->leg[d].wall_mask & LT8708_WALL_BOTH;
        lg->knots[0]         = blob->leg[d].r1;
        lg->knots[1]         = blob->leg[d].r2;
        lg->w_sig            = (blob->leg[d].w_sig > 1e-4f) ? blob->leg[d].w_sig : 0.012f;
        lg->r_min_active     = blob->leg[d].r_min_active;
        lg->base_slope       = blob->leg[d].base_slope;
        lg->base_intercept   = blob->leg[d].base_intercept;
        lg->base_slope_valid = (fabsf(lg->base_slope) >= 0.5f) ? 1u : 0u;
        lg->sigma_ema        = (blob->leg[d].sigma_ema > 0.01f) ? blob->leg[d].sigma_ema : 0.05f;
        lg->r_min_seen       = blob->leg[d].r_min_seen;
        lg->r_max_seen       = blob->leg[d].r_max_seen;
        lg->r_min_at_lock    = blob->leg[d].r_min_seen;
        lg->r_max_at_lock    = blob->leg[d].r_max_seen;
        lg->relock_done      = ((blob->flags & (uint16_t)(1u << d)) != 0u) ? 1u : 0u;
        lg->th0[0]           = (double)lg->base_slope;
        lg->th0[1]           = (double)lg->base_intercept;

        for (int i = 0; i < LT8708_N_FEATURES; i++) {
            bool active = true;
            if (i == 3 || (d == LT8708_DIR_DCHG && i == 5)) active = (lg->wall_mask & LT8708_WALL_R1) != 0;
            if (i == 4 || (d == LT8708_DIR_DCHG && i == 6)) active = (lg->wall_mask & LT8708_WALL_R2) != 0;
            lg->th[i] = active ? (double)blob->leg[d].th[i] : 0.0;
            if (active) {
                lg->H[i][i] = 50.0;
                lg->g[i]    = 50.0 * lg->th[i];
            }
        }
        lg->accepted = 100u;
    }
    est->scratch_owner = -1;
    return 1;
}

LT8708_API void lt8708_est_get_debug_leg(const lt8708_est_t *est,
                                         int direction,
                                         lt8708_debug_leg_t *out) {
    int d = (direction == LT8708_DIR_CHG) ? LT8708_DIR_CHG : LT8708_DIR_DCHG;
    const lt8708_leg_t *lg = &est->leg[d];
    const lt8708_p1_scratch_t *sc = est->scratch[d];
    int owns = (sc != NULL) && (!est->shared_scratch || est->scratch_owner == d);

    memset(out, 0, sizeof(*out));
    for (int i = 0; i < LT8708_N_FEATURES; i++) out->th[i] = (float)lg->th[i];
    out->r1                  = lg->knots[0];
    out->r2                  = lg->knots[1];
    out->w_sig               = lg->w_sig;
    out->r_min_active        = lg->r_min_active;
    out->base_slope          = lg->base_slope;
    out->base_intercept      = lg->base_intercept;
    out->r_min_seen          = lg->r_min_seen;
    out->r_max_seen          = lg->r_max_seen;
    out->r_min_at_lock       = lg->r_min_at_lock;
    out->r_max_at_lock       = lg->r_max_at_lock;
    out->sigma_ema           = lg->sigma_ema;
    out->p1_rmse_fit         = lg->p1_rmse_fit;
    out->p1_n_eff            = lg->p1_n_eff;
    out->p1_dbic_r1          = lg->p1_dbic_r1;
    out->p1_dbic_r2          = lg->p1_dbic_r2;
    out->p1_dac_std          = owns ? sc->dac_std : 0.0f;
    out->last_y_meas         = lg->last_y_meas;
    out->last_y_pred         = lg->last_y_pred;
    out->last_innov          = lg->last_innov;
    out->last_huber_w        = lg->last_huber_w;
    out->p1_n_seen           = owns ? sc->n_seen : 0u;
    out->p2_accepted         = lg->accepted;
    out->lock_sample_idx     = lg->lock_sample_idx;
    out->lock_attempts       = lg->lock_attempts;
    out->last_lock_fail_mask = lg->last_lock_fail_mask;
    out->collapse_rejects    = lg->collapse_rejects;
    out->huber_downweights   = lg->huber_downweights;
    out->solve_rejects       = lg->solve_rejects;
    out->low_r_rejects       = lg->low_r_rejects;
    out->env_exceed_cnt      = lg->env_exceed_cnt;
    out->relock_count        = lg->relock_count;
    out->locked              = lg->locked;
    out->wall_mask           = lg->wall_mask;
    out->owns_scratch        = (uint8_t)(owns ? 1u : 0u);
    out->relock_active       = lg->relock_active;
    out->relock_done         = lg->relock_done;
}

LT8708_API size_t lt8708_est_sizeof_est(void)       { return sizeof(lt8708_est_t); }
LT8708_API size_t lt8708_est_sizeof_scratch(void)   { return sizeof(lt8708_p1_scratch_t); }
LT8708_API size_t lt8708_est_sizeof_cal(void)       { return sizeof(lt8708_cal_blob_t); }
LT8708_API size_t lt8708_est_sizeof_debug_leg(void) { return sizeof(lt8708_debug_leg_t); }
