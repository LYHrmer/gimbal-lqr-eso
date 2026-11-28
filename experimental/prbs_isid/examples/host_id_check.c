/*
 * PC closed-loop verification harness for experimental/prbs_isid.
 *
 * Compiles the exact embedded C11 source (src/prbs_isid.c) against a generic
 * synthetic single-axis gimbal plant (cosine-sine gravity, Coulomb friction,
 * and closed-loop LQR + feedforward) so identification accuracy and bias
 * sources can be checked before touching real hardware.
 *
 * Usage:
 *   host_id_check [pitch|yaw] [g_scale] [g_offset_deg] [C_true] [B_true] [J_true]
 */
#include "prbs_isid.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DT_S 0.001f
#define RAD_TO_DEG 57.29577951308232f
#define DEG_TO_RAD 0.017453292519943295f

/* Generic synthetic pitch gravity model matching G(theta) = A*cos + B*sin. */
static float synthetic_pitch_gravity_nm(float deg)
{
    const float rad = deg * DEG_TO_RAD;
    return -(0.35f * cosf(rad) + 0.08f * sinf(rad));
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
            printf("Run %2u: valid=%u J=%.6f(true %.6f) B=%.6f(true %.6f) C_ref=%.4f(true %.4f) "
                   "bias=%+.4f VAF3=%.2f%% VAF4=%.2f%% alpha=%.3f corr=%.3f sat=%u%% fail=%u fit_n=%u\n",
                   (unsigned)id.run_count, (unsigned)id.valid,
                   (double)id.j_live, (double)j_true,
                   (double)id.b_live, (double)b_true,
                   (double)id.coulomb_live, (double)c_true,
                   (double)id.bias_live, (double)id.vaf_percent, (double)id.vaf_c4_percent,
                   (double)id.gyro_scale, (double)id.gyro_corr,
                   (unsigned)id.sat_pct, (unsigned)id.fail_reason, (unsigned)id.fit_n);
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

    printf("Published: J=%.6f B=%.6f C_ref=%.4f\n",
           (double)id.j_kg_m2, (double)id.b_nm_s_rad, (double)id.coulomb_nm);
    return (id.run_count >= 2U && id.valid == 1U) ? 0 : 1;
}
