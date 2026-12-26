#ifndef NONPARAMETRIC_ID_H
#define NONPARAMETRIC_ID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define NONPARAM_NUM_FREQS 8U
#define NONPARAM_MAX_LAG 16U

/*
 * Stage 2: Non-parametric System Identification (Model-free Pre-check)
 *
 * Before fitting a parametric J/B model, inspect the plant directly from data:
 * 1) Closed-loop cross-correlation impulse response h_{r->omega}[l] (l = 0..15)
 *    at PRBS clock resolution: reveals response delay (peak_lag) and decay
 *    without assuming any parametric structure.
 * 2) Streaming 2-slot 50%-overlapping Welch-Hann indirect closed-loop Frequency
 *    Response Function (FRF) at 8 log-spaced frequencies (0.40 .. 5.80 Hz):
 *      G_hat(jw) = S_{r,omega}(jw) / S_{r,tau}(jw)
 *    Sampling at full control rate (e.g. 1 kHz) avoids 40 ms window aliasing,
 *    the Hann taper suppresses start/stop transients and PRBS ramp leakage,
 *    using exogenous PRBS r as instrumental variable removes closed-loop bias,
 *    and averaging across K overlapping segments (K=7 over 20.32 s) produces
 *    genuine coherence gamma^2_{r,omega}(w) in [0, 1] with zero ring buffers.
 * 3) Gyro vs motor-encoder consistency check (alpha, corr): verifies velocity
 *    channel integrity before trusting inertial estimates.
 */
typedef struct {
    /* Configuration */
    float segment_s;                         /* Welch Hann segment length, s (default 5.08 s) */
    float window_s;                          /* PRBS clock window length, s (default 0.04 s) */

    /* Published non-parametric results (readable in Live Watch / reports) */
    float freq_hz[NONPARAM_NUM_FREQS];
    float frf_re[NONPARAM_NUM_FREQS];
    float frf_im[NONPARAM_NUM_FREQS];
    float frf_mag[NONPARAM_NUM_FREQS];       /* |G(jw)| in rad/(s.N.m) */
    float frf_phase_deg[NONPARAM_NUM_FREQS]; /* arg(G(jw)) in deg */
    float coherence[NONPARAM_NUM_FREQS];     /* gamma^2_{r,omega}(w) in [0, 1] */
    float coherence_mean;                    /* Mean coherence across 8 bins */
    float impulse_ir[NONPARAM_MAX_LAG];      /* Cross-corr h_{r->omega}[l] */
    uint8_t peak_lag;                        /* Lag index of max |impulse_ir| */
    uint8_t segments_completed;              /* Completed Welch-Hann segments */
    float gyro_scale;                        /* alpha = sum(dtheta_enc * int_w) / sum(dtheta_enc^2) */
    float gyro_corr;                         /* Correlation between enc and gyro */
    float nonparam_j_hf_est;                 /* Model-free J from Im(1/G(jw))/w on mid/high bins */
    float nonparam_b_lf_est;                 /* Model-free B from Re(1/G(jw)) on low bins */
    uint8_t ready;                           /* 1 once >= 2 segments finalized */

    /* Internal streaming accumulators (zero heap, zero ring buffer) */
    uint8_t initialized;
    uint8_t slot1_active;
    uint16_t renorm_count;
    uint32_t win_count;
    double elapsed_s;
    double slot0_time;
    double slot1_time;
    double cached_dt;

    /* Shared carrier phasor e^{-jw_m t} and per-tick rotor step e^{-jw_m dt} */
    double osc_re[NONPARAM_NUM_FREQS];
    double osc_im[NONPARAM_NUM_FREQS];
    double step_re[NONPARAM_NUM_FREQS];
    double step_im[NONPARAM_NUM_FREQS];

    /* Hann window rotor for slot0 (slot1 = 1 - slot0 due to half-period shift) */
    double hann_re;
    double hann_im;
    double hann_step_re;
    double hann_step_im;

    /* 2 overlapping Welch-Hann segment banks */
    double seg_r_re[2][NONPARAM_NUM_FREQS];
    double seg_r_im[2][NONPARAM_NUM_FREQS];
    double seg_t_re[2][NONPARAM_NUM_FREQS];
    double seg_t_im[2][NONPARAM_NUM_FREQS];
    double seg_w_re[2][NONPARAM_NUM_FREQS];
    double seg_w_im[2][NONPARAM_NUM_FREQS];

    /* Cross-spectral & auto-spectral averages */
    double s_rw_re[NONPARAM_NUM_FREQS];
    double s_rw_im[NONPARAM_NUM_FREQS];
    double s_rt_re[NONPARAM_NUM_FREQS];
    double s_rt_im[NONPARAM_NUM_FREQS];
    double s_rr[NONPARAM_NUM_FREQS];
    double s_ww[NONPARAM_NUM_FREQS];

    /* Window-rate impulse response & gyro/encoder consistency accumulators */
    float r_hist[NONPARAM_MAX_LAG];
    double corr_rw[NONPARAM_MAX_LAG];
    double sum_r2;
    double fit_enc2;
    double fit_enc_gyro;
    double fit_gyro2;
    uint8_t gyro_check_available;            /* Both integrated gyro and encoder moved */
} NonparamId;

typedef struct {
    float error_pct[NONPARAM_NUM_FREQS];     /* Relative complex errors, -1 for skipped bins */
    uint8_t count;                           /* Bins contributing to the arithmetic mean */
} NonparamFrfComparison;

/* Initialize Stage 2 non-parametric estimator for window_s (0.04 s) and segment_s (5.08 s). */
int nonparam_id_init(NonparamId *np, float window_s, float segment_s);

/*
 * Push one control-rate sample (e.g. 1 kHz) into the streaming 2-slot
 * Welch-Hann FRF & coherence estimator.
 */
void nonparam_id_push_sample(NonparamId *np, float prbs_nm, float torque_nm,
                             float omega_rad_s, float dt_s);

/*
 * Push one completed PRBS clock window (e.g. 40 ms) into the impulse-response
 * cross-correlator and gyro-vs-encoder consistency self-check.
 */
void nonparam_id_push_window(NonparamId *np, float prbs_nm,
                             float omega_avg_rad_s, float enc_delta_rad,
                             float omega_int_rad);

/* Compute latest FRF, coherence, impulse response, inverse-FRF reads, and gyro self-check. */
void nonparam_id_finalize(NonparamId *np);

/*
 * Cross-validate a Stage 3 parametric model G(jw) = 1 / (jw*J + B) against
 * Stage 2 non-parametric FRF on bins where coherence >= min_coherence.
 * Returns mean relative complex FRF error |G_param - G_hat| / |G_hat| in
 * percent (checks both magnitude and phase), or -1.0f if unavailable.
 */
float nonparam_id_compare_parametric_frf(const NonparamId *np,
                                         float j_kg_m2, float b_nm_s_rad,
                                         float min_coherence);

/* Same comparison with optional per-bin evidence. */
float nonparam_id_compare_parametric_frf_detail(const NonparamId *np,
                                                float j_kg_m2, float b_nm_s_rad,
                                                float min_coherence,
                                                NonparamFrfComparison *detail);

#ifdef __cplusplus
}
#endif

#endif
