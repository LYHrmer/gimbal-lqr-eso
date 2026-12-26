#include "nonparametric_id.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

#define NP_PI 3.14159265358979323846
#define NP_RAD_TO_DEG 57.2957795130823208768

static void reset_slot_dft(NonparamId *np, uint32_t slot)
{
    uint32_t m;
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        np->seg_r_re[slot][m] = 0.0;
        np->seg_r_im[slot][m] = 0.0;
        np->seg_t_re[slot][m] = 0.0;
        np->seg_t_im[slot][m] = 0.0;
        np->seg_w_re[slot][m] = 0.0;
        np->seg_w_im[slot][m] = 0.0;
    }
}

static void update_rotor_steps(NonparamId *np, double dt)
{
    uint32_t m;
    const double hann_ang = 2.0 * NP_PI * dt / (double)np->segment_s;
    np->cached_dt = dt;
    np->hann_step_re = cos(hann_ang);
    np->hann_step_im = sin(hann_ang);
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        const double ang = -2.0 * NP_PI * (double)np->freq_hz[m] * dt;
        np->step_re[m] = cos(ang);
        np->step_im[m] = sin(ang);
    }
}

static void commit_slot(NonparamId *np, uint32_t slot)
{
    uint32_t m;
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        const double rr = np->seg_r_re[slot][m];
        const double ri = np->seg_r_im[slot][m];
        const double tr = np->seg_t_re[slot][m];
        const double ti = np->seg_t_im[slot][m];
        const double wr = np->seg_w_re[slot][m];
        const double wi = np->seg_w_im[slot][m];

        /* Global phase e^{jw t_start} cancels identically in R*Omega and R*Tau */
        np->s_rw_re[m] += rr * wr + ri * wi;
        np->s_rw_im[m] += rr * wi - ri * wr;
        np->s_rt_re[m] += rr * tr + ri * ti;
        np->s_rt_im[m] += rr * ti - ri * tr;
        np->s_rr[m] += rr * rr + ri * ri;
        np->s_ww[m] += wr * wr + wi * wi;
    }
    if (np->segments_completed < 255U) {
        np->segments_completed++;
    }
    reset_slot_dft(np, slot);
}

int nonparam_id_init(NonparamId *np, float window_s, float segment_s)
{
    static const float default_freqs_hz[NONPARAM_NUM_FREQS] = {
        0.40f, 0.65f, 1.00f, 1.45f, 2.10f, 3.00f, 4.20f, 5.80f
    };
    uint32_t m;

    if (np == NULL || !isfinite(window_s) || window_s <= 0.0f ||
        !isfinite(segment_s) || segment_s < 1.0f) {
        if (np != NULL) {
            memset(np, 0, sizeof(*np));
        }
        return 0;
    }
    memset(np, 0, sizeof(*np));
    np->window_s = window_s;
    np->segment_s = segment_s;
    np->hann_re = 1.0;
    np->hann_im = 0.0;
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        np->freq_hz[m] = default_freqs_hz[m];
        np->osc_re[m] = 1.0;
        np->osc_im[m] = 0.0;
    }
    np->initialized = 1U;
    return 1;
}

void nonparam_id_push_sample(NonparamId *np, float prbs_nm, float torque_nm,
                             float omega_rad_s, float dt_s)
{
    double dt;
    double w0;
    double w1;
    double r_dt;
    double t_dt;
    double o_dt;
    double next_hre;
    double next_him;
    uint32_t m;

    if (np == NULL || np->initialized != 1U) {
        return;
    }
    if (!isfinite(prbs_nm) || !isfinite(torque_nm) || !isfinite(omega_rad_s) ||
        !isfinite(dt_s) || dt_s <= 0.0f) {
        return;
    }

    dt = (double)dt_s;
    if (np->cached_dt <= 0.0 || fabs(dt - np->cached_dt) > 1e-7) {
        update_rotor_steps(np, dt);
    }

    /* Slot 0 Hann weight: 0.5*(1 - cos(2*pi*t0/L)); Slot 1 shifted by L/2 => 1 - w0 */
    w0 = 0.5 * (1.0 - np->hann_re);
    w1 = 0.5 * (1.0 + np->hann_re);
    r_dt = (double)prbs_nm * dt;
    t_dt = (double)torque_nm * dt;
    o_dt = (double)omega_rad_s * dt;

    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        const double c = np->osc_re[m];
        const double s = np->osc_im[m];
        const double rw0 = w0 * r_dt;
        const double tw0 = w0 * t_dt;
        const double ow0 = w0 * o_dt;
        const double next_re = c * np->step_re[m] - s * np->step_im[m];
        const double next_im = s * np->step_re[m] + c * np->step_im[m];

        np->seg_r_re[0][m] += rw0 * c;
        np->seg_r_im[0][m] += rw0 * s;
        np->seg_t_re[0][m] += tw0 * c;
        np->seg_t_im[0][m] += tw0 * s;
        np->seg_w_re[0][m] += ow0 * c;
        np->seg_w_im[0][m] += ow0 * s;

        if (np->slot1_active != 0U) {
            const double rw1 = w1 * r_dt;
            const double tw1 = w1 * t_dt;
            const double ow1 = w1 * o_dt;
            np->seg_r_re[1][m] += rw1 * c;
            np->seg_r_im[1][m] += rw1 * s;
            np->seg_t_re[1][m] += tw1 * c;
            np->seg_t_im[1][m] += tw1 * s;
            np->seg_w_re[1][m] += ow1 * c;
            np->seg_w_im[1][m] += ow1 * s;
        }

        np->osc_re[m] = next_re;
        np->osc_im[m] = next_im;
    }

    next_hre = np->hann_re * np->hann_step_re - np->hann_im * np->hann_step_im;
    next_him = np->hann_im * np->hann_step_re + np->hann_re * np->hann_step_im;
    np->hann_re = next_hre;
    np->hann_im = next_him;

    np->elapsed_s += dt;
    np->slot0_time += dt;
    if (np->slot1_active != 0U) {
        np->slot1_time += dt;
    }

    /* Periodic unit-circle renormalization eliminates long-run rotor drift */
    np->renorm_count++;
    if (np->renorm_count >= 256U) {
        double h_inv;
        np->renorm_count = 0U;
        h_inv = 1.0 / sqrt(np->hann_re * np->hann_re + np->hann_im * np->hann_im);
        np->hann_re *= h_inv;
        np->hann_im *= h_inv;
        for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
            const double inv =
                1.0 / sqrt(np->osc_re[m] * np->osc_re[m] + np->osc_im[m] * np->osc_im[m]);
            np->osc_re[m] *= inv;
            np->osc_im[m] *= inv;
        }
    }

    if (np->slot1_active == 0U &&
        np->elapsed_s + 1e-6 >= 0.5 * (double)np->segment_s) {
        np->slot1_active = 1U;
        np->slot1_time = 0.0;
        reset_slot_dft(np, 1U);
    }
    if (np->slot0_time + 1e-6 >= (double)np->segment_s) {
        commit_slot(np, 0U);
        np->slot0_time = 0.0;
        np->hann_re = 1.0;
        np->hann_im = 0.0;
    }
    if (np->slot1_active != 0U &&
        np->slot1_time + 1e-6 >= (double)np->segment_s) {
        commit_slot(np, 1U);
        np->slot1_time = 0.0;
    }
}

void nonparam_id_push_window(NonparamId *np, float prbs_nm,
                             float omega_avg_rad_s, float enc_delta_rad,
                             float omega_int_rad)
{
    uint32_t lag;

    if (np == NULL || np->initialized != 1U) {
        return;
    }
    if (!isfinite(prbs_nm) || !isfinite(omega_avg_rad_s) ||
        !isfinite(enc_delta_rad) || !isfinite(omega_int_rad)) {
        return;
    }

    /* 1) Gyro vs encoder consistency accumulation */
    np->fit_enc2 += (double)enc_delta_rad * (double)enc_delta_rad;
    np->fit_enc_gyro += (double)enc_delta_rad * (double)omega_int_rad;
    np->fit_gyro2 += (double)omega_int_rad * (double)omega_int_rad;

    /* 2) Time-domain closed-loop cross-correlation h_{r->omega}[l] */
    for (lag = NONPARAM_MAX_LAG - 1U; lag > 0U; --lag) {
        np->r_hist[lag] = np->r_hist[lag - 1U];
    }
    np->r_hist[0] = prbs_nm;
    np->sum_r2 += (double)prbs_nm * (double)prbs_nm;
    for (lag = 0U; lag < NONPARAM_MAX_LAG; ++lag) {
        if (np->win_count >= lag) {
            np->corr_rw[lag] += (double)np->r_hist[lag] * (double)omega_avg_rad_s;
        }
    }
    np->win_count++;
}

void nonparam_id_finalize(NonparamId *np)
{
    uint32_t lag;
    uint32_t m;
    double den_gyro;
    float best_abs = -1.0f;
    uint8_t best_lag = 0U;
    double coh_sum = 0.0;
    uint32_t coh_valid = 0U;

    if (np == NULL || np->initialized != 1U) {
        return;
    }

    /* 1) Gyro vs encoder self-check */
    if (np->fit_enc2 > 1e-18) {
        np->gyro_scale = (float)(np->fit_enc_gyro / np->fit_enc2);
    } else {
        np->gyro_scale = 0.0f;
    }
    den_gyro = sqrt(np->fit_enc2 * np->fit_gyro2);
    np->gyro_corr = (den_gyro > 1e-18) ? (float)(np->fit_enc_gyro / den_gyro) : 0.0f;
    np->gyro_check_available = (np->fit_enc2 > 1e-18 && den_gyro > 1e-18 &&
                                isfinite(den_gyro) && isfinite(np->gyro_scale) &&
                                isfinite(np->gyro_corr)) ? 1U : 0U;

    /* 2) Normalized impulse response h_{r->omega}[l] */
    for (lag = 0U; lag < NONPARAM_MAX_LAG; ++lag) {
        const double h = (np->sum_r2 > 1e-18) ? (np->corr_rw[lag] / np->sum_r2) : 0.0;
        const float hf = (float)h;
        np->impulse_ir[lag] = hf;
        if (fabsf(hf) > best_abs) {
            best_abs = fabsf(hf);
            best_lag = (uint8_t)lag;
        }
    }
    np->peak_lag = best_lag;

    /* 3) Indirect closed-loop FRF G_hat = S_{r,omega} / S_{r,tau} and coherence */
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        const double nr = np->s_rw_re[m];
        const double ni = np->s_rw_im[m];
        const double dr = np->s_rt_re[m];
        const double di = np->s_rt_im[m];
        const double d_norm2 = dr * dr + di * di;
        const double c_den = np->s_rr[m] * np->s_ww[m];

        if (d_norm2 > 1e-18) {
            const double gr = (nr * dr + ni * di) / d_norm2;
            const double gi = (ni * dr - nr * di) / d_norm2;
            np->frf_re[m] = (float)gr;
            np->frf_im[m] = (float)gi;
            np->frf_mag[m] = (float)sqrt(gr * gr + gi * gi);
            np->frf_phase_deg[m] = (float)(atan2(gi, gr) * NP_RAD_TO_DEG);
        } else {
            np->frf_re[m] = 0.0f;
            np->frf_im[m] = 0.0f;
            np->frf_mag[m] = 0.0f;
            np->frf_phase_deg[m] = 0.0f;
        }

        if (c_den > 1e-18) {
            double c2 = (nr * nr + ni * ni) / c_den;
            if (c2 < 0.0) {
                c2 = 0.0;
            }
            if (c2 > 1.0) {
                c2 = 1.0;
            }
            np->coherence[m] = (float)c2;
            coh_sum += c2;
            coh_valid++;
        } else {
            np->coherence[m] = 0.0f;
        }
    }

    np->coherence_mean = (coh_valid > 0U) ? (float)(coh_sum / (double)coh_valid) : 0.0f;
    np->ready = (np->segments_completed >= 2U) ? 1U : 0U;

    /* Quick model-free physical reads via inverse FRF: 1/G(jw) = B + jw*J */
    if (np->ready) {
        double b_sum = 0.0;
        uint32_t b_cnt = 0U;
        double j_sum = 0.0;
        uint32_t j_cnt = 0U;
        for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
            const double gr = (double)np->frf_re[m];
            const double gi = (double)np->frf_im[m];
            const double mag2 = gr * gr + gi * gi;
            if (mag2 <= 1e-12 || np->coherence[m] < 0.5f) {
                continue;
            }
            if (m <= 2U) {
                b_sum += gr / mag2;
                b_cnt++;
            }
            if (m >= 4U) {
                const double w = 2.0 * NP_PI * (double)np->freq_hz[m];
                if (w > 1e-6) {
                    j_sum += (-gi / mag2) / w;
                    j_cnt++;
                }
            }
        }
        np->nonparam_b_lf_est = (b_cnt > 0U) ? (float)(b_sum / (double)b_cnt) : 0.0f;
        np->nonparam_j_hf_est = (j_cnt > 0U) ? (float)(j_sum / (double)j_cnt) : 0.0f;
    } else {
        np->nonparam_b_lf_est = 0.0f;
        np->nonparam_j_hf_est = 0.0f;
    }
}

float nonparam_id_compare_parametric_frf(const NonparamId *np,
                                         float j_kg_m2, float b_nm_s_rad,
                                         float min_coherence)
{
    return nonparam_id_compare_parametric_frf_detail(np, j_kg_m2, b_nm_s_rad,
                                                     min_coherence, NULL);
}

float nonparam_id_compare_parametric_frf_detail(const NonparamId *np,
                                                float j_kg_m2, float b_nm_s_rad,
                                                float min_coherence,
                                                NonparamFrfComparison *detail)
{
    uint32_t m;
    double err_sum = 0.0;
    uint32_t used = 0U;

    if (detail != NULL) {
        detail->count = 0U;
        for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
            detail->error_pct[m] = -1.0f;
        }
    }
    if (np == NULL || np->ready != 1U ||
        !isfinite(j_kg_m2) || j_kg_m2 <= 0.0f ||
        !isfinite(b_nm_s_rad) || b_nm_s_rad < 0.0f ||
        !isfinite(min_coherence)) {
        return -1.0f;
    }

    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        double w;
        double den;
        double param_re;
        double param_im;
        double diff_re;
        double diff_im;
        double rel_err;
        if (!isfinite(np->coherence[m]) || np->coherence[m] < min_coherence ||
            !isfinite(np->frf_mag[m]) || np->frf_mag[m] <= 1e-6f ||
            !isfinite(np->frf_re[m]) || !isfinite(np->frf_im[m]) ||
            !isfinite(np->freq_hz[m]) || np->freq_hz[m] <= 0.0f) {
            continue;
        }
        w = 2.0 * NP_PI * (double)np->freq_hz[m];
        den = (double)b_nm_s_rad * (double)b_nm_s_rad +
              (w * (double)j_kg_m2) * (w * (double)j_kg_m2);
        if (den <= 1e-18) {
            continue;
        }
        param_re = (double)b_nm_s_rad / den;
        param_im = -(w * (double)j_kg_m2) / den;
        diff_re = param_re - (double)np->frf_re[m];
        diff_im = param_im - (double)np->frf_im[m];
        rel_err = sqrt(diff_re * diff_re + diff_im * diff_im) / (double)np->frf_mag[m];
        if (detail != NULL) {
            detail->error_pct[m] = (float)(100.0 * rel_err);
            detail->count++;
        }
        err_sum += rel_err;
        used++;
    }
    if (used == 0U) {
        return -1.0f;
    }
    return (float)(100.0 * err_sum / (double)used);
}
