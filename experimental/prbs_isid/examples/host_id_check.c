/*
 * PC 3-stage closed-loop verification harness for experimental/prbs_isid.
 *
 * Compiles the exact embedded C11 3-stage pipeline:
 *   Stage 1: prbs_excitation.c  (Inverse-repeat 7-stage PRBS design)
 *   Stage 2: nonparametric_id.c (Impulse response, 8-bin indirect FRF, coherence)
 *   Stage 3: parametric_isid.c  (ISID centered double-precision LS + FRF cross-check)
 * against a generic synthetic single-axis gimbal plant.
 *
 * Usage:
 *   host_id_check [pitch|yaw] [g_scale] [g_offset_deg] [C_true] [B_true] [J_true] [--details]
 */
#include "prbs_isid.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT_S 0.001f
#define RAD_TO_DEG 57.29577951308232f
#define DEG_TO_RAD 0.017453292519943295f
#define HOST_PI 3.14159265358979323846

/* Generic synthetic pitch gravity model matching G(theta) = A*cos + B*sin. */
static float synthetic_pitch_gravity_nm(float deg)
{
    const float rad = deg * DEG_TO_RAD;
    return -(0.35f * cosf(rad) + 0.08f * sinf(rad));
}

static void print_three_stage_report(const PrbsIsid *id, float j_true,
                                     float b_true, float c_true, int details)
{
    printf("\n=== Run %u (valid=%u, fail=%u, sat=%u%%, fit_n=%u/%u) ===",
           (unsigned)id->run_count, (unsigned)id->valid, (unsigned)id->fail_reason,
           (unsigned)id->sat_pct, (unsigned)id->fit_n, (unsigned)id->all_windows);
    if (!details && id->valid) {
        printf(" J=%.6f B=%.6f bias=%+.4f VAF3=%.2f%%", (double)id->j_kg_m2,
               (double)id->b_nm_s_rad, (double)id->bias_nm, (double)id->vaf_percent);
    }
    putchar('\n');
    printf("[Cross-check] %s | published_run=%u | flags=0x%02X",
           id->quality == PRBS_ISID_QUALITY_OK ? "OK" :
           id->quality == PRBS_ISID_QUALITY_REVIEW ? "REVIEW" : "REJECTED",
           (unsigned)id->published_run, (unsigned)id->review_flags);
    if (id->review_flags & PRBS_ISID_REVIEW_FRF_ERROR) printf(" FRF_ERROR");
    if (id->review_flags & PRBS_ISID_REVIEW_FRF_COVERAGE) printf(" FRF_COVERAGE");
    if (id->review_flags & PRBS_ISID_REVIEW_GYRO_SCALE) printf(" GYRO_SCALE");
    if (id->review_flags & PRBS_ISID_REVIEW_GYRO_CORR) printf(" GYRO_CORR");
    if (id->review_flags & PRBS_ISID_REVIEW_GYRO_UNAVAILABLE) printf(" GYRO_UNAVAILABLE");
    if (id->review_flags & PRBS_ISID_REVIEW_INVALID_CONFIG) printf(" INVALID_CONFIG");
    printf(" | model_ready=%d\n", prbs_isid_model_ready(id));
    if (!details) {
        return;
    }

    uint32_t m;
    const float j_err_pct = 100.0f * (id->j_live - j_true) / j_true;
    const float b_err_pct = 100.0f * (id->b_live - b_true) / b_true;
    printf("[Stage 1: PRBS Excitation]\n");
    printf("  amp=%.4f N.m | mean=%+.5f N.m | rms=%.4f N.m | clocks=%u (%ux%u, %.0f ms/clk)\n",
           (double)id->prbs_amp_nm, (double)id->prbs_mean_nm,
           (double)id->prbs_rms_nm, (unsigned)id->stage1_prbs.run_clocks,
           (unsigned)id->config.prbs_cycles,
           (unsigned)(id->config.prbs_half_clocks * 2U),
           (double)(id->config.window_s * 1000.0f));

    printf("[Stage 2: Non-parametric ID (Model-Free Pre-check)]\n");
    printf("  segments=%u | coherence_mean=%.4f | peak_lag=%u (%.0f ms) | gyro_scale=%.3f corr=%.3f\n",
           (unsigned)id->stage2_nonparam.segments_completed,
           (double)id->nonparam_coherence_mean,
           (unsigned)id->nonparam_peak_lag,
           (double)id->nonparam_peak_lag * (double)id->config.window_s * 1000.0,
           (double)id->gyro_scale, (double)id->gyro_corr);
    printf("  inverse-FRF rough reads: J_frf=%.5f kg.m^2, B_frf=%.4f N.m.s/rad\n",
           (double)id->nonparam_j_est, (double)id->nonparam_b_est);
    printf("  idx  freq(Hz)   |G_hat|   phase(deg)  coh(g^2)  |G_param|  phase_p(deg)  error(%%)\n");
    for (m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        const double w = 2.0 * HOST_PI * (double)id->stage2_nonparam.freq_hz[m];
        printf("   %2u   %6.2f    %6.3f     %7.2f     %.4f",
               (unsigned)(m + 1U),
               (double)id->stage2_nonparam.freq_hz[m],
               (double)id->stage2_nonparam.frf_mag[m],
               (double)id->stage2_nonparam.frf_phase_deg[m],
               (double)id->stage2_nonparam.coherence[m]);
        if (id->frf_comparison.error_pct[m] >= 0.0f) {
            const double real = (double)id->b_live;
            const double imag = w * (double)id->j_live;
            printf("     %6.3f      %7.2f    %7.2f\n", 1.0 / hypot(real, imag),
                   -atan2(imag, real) * (double)RAD_TO_DEG,
                   (double)id->frf_comparison.error_pct[m]);
        } else {
            printf("          -            -          -\n");
        }
    }

    printf("[Stage 3: Parametric ISID (Double-Precision Centered LS)]\n");
    printf("  3-param this run: J=%.6f (true %.6f, %+.2f%%) | B=%.6f (true %.6f, %+.2f%%) | bias=%+.4f | VAF3=%.2f%%\n",
           (double)id->j_live, (double)j_true, (double)j_err_pct,
           (double)id->b_live, (double)b_true, (double)b_err_pct,
           (double)id->bias_live, (double)id->vaf_percent);
    printf("  4-param ref     : C_ref=%.4f (true %.4f) | VAF4=%.2f%%\n",
           (double)id->coulomb_nm, (double)c_true, (double)id->vaf_c4_percent);
    if (id->frf_comparison.count > 0U) {
        printf("  Stage 2 vs 3 FRF: complex relative mismatch = %.2f%% (%u bins, coh >= 0.50)\n",
               (double)id->frf_match_err_pct, (unsigned)id->frf_comparison.count);
    } else {
        printf("  Stage 2 vs 3 FRF: unavailable\n");
    }
}

int main(int argc, char **argv)
{
    int yaw_mode = 0;
    float g_scale = 1.0f;
    float g_offset_deg = 0.0f;
    float c_true = 0.06f;
    float b_true = 0.25f;
    float j_true = 0.035f;
    float k_theta;
    float k_omega;
    PrbsIsidConfig cfg;
    PrbsIsid id;
    float theta = 9.6f * DEG_TO_RAD;
    float omega = 0.0f;
    float target_deg = 10.0f;
    uint8_t prev_state = (uint8_t)PRBS_ISID_STATE_IDLE;
    uint16_t prev_runs = 0U;
    uint8_t yaw_rearm_ticks = 0U;
    uint32_t k;
    const int details = argc > 1 && strcmp(argv[argc - 1], "--details") == 0;

    if (details) {
        --argc;
    }
    if (argc > 1 && strcmp(argv[1], "yaw") == 0) {
        yaw_mode = 1;
        j_true = 0.038f;
        b_true = 0.24f;
    }
    if (argc > 2) {
        g_scale = (float)atof(argv[2]);
    }
    if (argc > 3) {
        g_offset_deg = (float)atof(argv[3]);
    }
    if (argc > 4) {
        c_true = (float)atof(argv[4]);
    }
    if (argc > 5) {
        b_true = (float)atof(argv[5]);
    }
    if (argc > 6) {
        j_true = (float)atof(argv[6]);
    }

    cfg = yaw_mode ? prbs_isid_default_yaw_config() : prbs_isid_default_pitch_config();
    k_theta = yaw_mode ? 20.0f : 28.0f;
    k_omega = yaw_mode ? 1.30f : 1.45f;
    if (!prbs_isid_init(&id, &cfg)) {
        fprintf(stderr, "Failed to initialize PrbsIsid\n");
        return 1;
    }

    printf("Mode=%s | Synthetic Truth: J=%.6f B=%.6f C=%.4f | Gravity FF x%.2f offset=%+.1f deg | K=[%.2f, %.2f]\n",
           yaw_mode ? "YAW" : "PITCH", (double)j_true, (double)b_true, (double)c_true,
           (double)g_scale, (double)g_offset_deg, (double)k_theta, (double)k_omega);

    for (k = 1U; k <= 60000U; ++k) {
        const float theta_deg = theta * RAD_TO_DEG;
        const float g_true = yaw_mode ? 0.0f : synthetic_pitch_gravity_nm(theta_deg);
        const float g_model =
            yaw_mode ? 0.0f : g_scale * synthetic_pitch_gravity_nm(theta_deg + g_offset_deg);
        const float err = target_deg * DEG_TO_RAD - theta;
        const float tau_lqr = k_theta * err - k_omega * omega - g_model;
        const float tau_cmd = prbs_isid_apply(&id, tau_lqr, theta_deg, g_model);
        const float friction = c_true * tanhf(omega / 0.02f);

        omega += (tau_cmd - b_true * omega - friction + g_true) / j_true * DT_S;
        theta += omega * DT_S;
        prbs_isid_update(&id, tau_cmd, omega, theta_deg, DT_S);

        if (id.run_count != prev_runs) {
            prev_runs = id.run_count;
            print_three_stage_report(&id, j_true, b_true, c_true, details);
            if (id.run_count == 2U) {
                break; /* Do not start another attempt before printing the result. */
            }
        }
        if (id.state != prev_state) {
            if (yaw_mode) {
                if (id.state == (uint8_t)PRBS_ISID_STATE_WAIT) {
                    prbs_isid_set_enable(&id, 0U);
                    yaw_rearm_ticks = 10U;
                }
            } else {
                if (id.state == (uint8_t)PRBS_ISID_STATE_WAIT) {
                    target_deg = 26.0f;
                } else if (id.state == (uint8_t)PRBS_ISID_STATE_IDLE) {
                    target_deg = 12.0f;
                }
            }
            prev_state = id.state;
        }
        if (yaw_mode && yaw_rearm_ticks > 0U) {
            yaw_rearm_ticks--;
            if (yaw_rearm_ticks == 0U) {
                prbs_isid_set_enable(&id, 1U);
            }
        }
    }

    if (id.published_run > 0U) {
        printf("\nPublished from run %u: J=%.6f B=%.6f bias=%+.4f\n",
               (unsigned)id.published_run, (double)id.j_kg_m2,
               (double)id.b_nm_s_rad, (double)id.bias_nm);
    } else {
        printf("\nNo model published.\n");
    }
    return (id.run_count >= 2U && id.valid == 1U) ? 0 : 1;
}
