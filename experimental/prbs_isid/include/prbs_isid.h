#ifndef PRBS_ISID_H
#define PRBS_ISID_H

#include <stdint.h>

#include "nonparametric_id.h"
#include "parametric_isid.h"
#include "prbs_excitation.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    PRBS_ISID_MODE_DISABLED = 0,
    PRBS_ISID_MODE_PITCH = 1,
    PRBS_ISID_MODE_YAW = 2
} PrbsIsidMode;

typedef enum {
    PRBS_ISID_STATE_IDLE = 0,
    PRBS_ISID_STATE_RUN = 1,
    PRBS_ISID_STATE_WAIT = 2
} PrbsIsidState;

typedef enum {
    PRBS_ISID_FAIL_NONE = 0,
    PRBS_ISID_FAIL_INSUFFICIENT_OR_SINGULAR = 1,
    PRBS_ISID_FAIL_LOW_VAF = 2,
    PRBS_ISID_FAIL_INERTIA_BOUNDS = 3,
    PRBS_ISID_FAIL_DAMPING_BOUNDS = 4,
    PRBS_ISID_FAIL_LOW_COHERENCE = 5,
    PRBS_ISID_FAIL_SATURATION = 6
} PrbsIsidFailReason;

/* Advisory only. Publication remains governed by valid/fail_reason. */
typedef enum {
    PRBS_ISID_QUALITY_PENDING = 0,
    PRBS_ISID_QUALITY_OK = 1,
    PRBS_ISID_QUALITY_REVIEW = 2,
    PRBS_ISID_QUALITY_REJECTED = 3,
    PRBS_ISID_QUALITY_ABORTED = 4
} PrbsIsidQuality;

typedef enum {
    PRBS_ISID_REVIEW_FRF_ERROR = 1U,
    PRBS_ISID_REVIEW_FRF_COVERAGE = 2U,
    PRBS_ISID_REVIEW_GYRO_SCALE = 4U,
    PRBS_ISID_REVIEW_GYRO_CORR = 8U,
    PRBS_ISID_REVIEW_GYRO_UNAVAILABLE = 16U,
    PRBS_ISID_REVIEW_INVALID_CONFIG = 32U
} PrbsIsidReviewFlag;

typedef struct {
    uint8_t mode;                  /* PrbsIsidMode: PITCH or YAW (DISABLED = pass-through) */
    float window_s;                /* ISID window == PRBS clock period (default 0.04 s) */
    float max_step_s;              /* Max allowed dt before aborting active run (0.01 s) */
    uint16_t prbs_half_clocks;     /* 7-stage m-sequence length (127); inverse-repeat = 2x */
    uint16_t prbs_cycles;          /* Full inverse-repeat periods per run (default 2 => 508) */
    uint16_t ramp_clocks;          /* Linear start/stop ramp clocks (default 10 => 0.4 s) */
    float start_min_deg;           /* Pitch start band lower bound, deg */
    float start_max_deg;           /* Pitch start band upper bound, deg */
    float abort_min_deg;           /* Pitch abort band lower bound, deg */
    float abort_max_deg;           /* Pitch abort band upper bound, deg */
    float yaw_travel_max_deg;      /* Yaw max excursion from start angle, deg */
    float arm_rate_max_rad_s;      /* Max |omega| to arm, rad/s */
    float abort_rate_max_rad_s;    /* Max |omega| during run before abort, rad/s */
    uint16_t arm_hold_cycles;      /* Consecutive control ticks required to arm */
    float torque_limit_nm;         /* Actuator torque clamp used in budget and sat check */
    float loop_reaction_reserve_nm;/* Reserve for closed-loop LQR/PID reaction torque */
    float prbs_amp_min_nm;         /* Minimum PRBS amplitude, N.m */
    float prbs_amp_max_nm;         /* Maximum PRBS amplitude, N.m */
    float j_min_kg_m2;             /* Quality gate lower bound for inertia J */
    float j_max_kg_m2;             /* Quality gate upper bound for inertia J */
    float b_min_nm_s_rad;          /* Quality gate lower bound for positive damping B */
    float b_max_nm_s_rad;          /* Quality gate upper bound for damping B */
    float coherence_min;           /* Stage 2 mean coherence gate in [0, 1] (default 0.50) */
    float sat_frac_max;            /* Max allowed saturated window fraction (0.05 = 5%) */
    uint32_t min_fit_windows;      /* Minimum unsaturated regression windows required */
    float vaf_min_percent;         /* Minimum 3-param VAF (%) to publish J/B */
    float sign_eps_rad_s;          /* Smoothing scale for tanh(omega / eps) Coulomb term */
    /* Example review thresholds. Zero-initialized extensions use bench defaults. */
    float review_frf_max_pct;      /* Mean relative complex error, percent */
    float review_scale_tol;        /* Max distance from expected signed unit scale */
    float review_corr_min;         /* Minimum sign-aligned gyro/encoder correlation */
    uint8_t review_min_bins;       /* Minimum number of usable frequency bins */
    int8_t gyro_encoder_sign;       /* +1 same direction, -1 opposite, 0 defaults to +1 */
} PrbsIsidConfig;

/*
 * Unified 3-stage bench system identification pipeline (pure C11, zero heap,
 * zero HAL/RTOS dependency):
 *
 *   Stage 1 (prbs_excitation.h/.c):
 *     Inverse-repeat 7-stage PRBS design & generation (zero DC, amp budget, ramp).
 *   Stage 2 (nonparametric_id.h/.c):
 *     Model-free pre-check: closed-loop cross-correlation impulse response,
 *     8-bin indirect closed-loop FRF G_hat(jw) = S_{r,omega}/S_{r,tau} with
 *     K-segment coherence gamma^2(w), and gyro-vs-encoder consistency check.
 *   Stage 3 (parametric_isid.h/.c):
 *     Integral-form rigid-body regression (ISID) + double-precision centered
 *     3-param publish / 4-param reference solver + Stage 2 FRF cross-validation
 *     + multi-layer safety & quality gates.
 *
 * Each stage can also be invoked standalone via its own header.
 *
 * Safety boundary: this module injects bounded torque excitation ONLY when
 * mode != DISABLED, enable != 0, and safety arming/band gates pass. Do not link
 * or enable it in competition firmware unless explicitly gated off.
 * Do not compile with -ffast-math / -ffinite-math-only / -Ofast.
 */
typedef struct {
    /* ---- Stage 3: Published parametric outputs (Live Watch) ---- */
    float j_kg_m2;               /* Latest gate-passed inertia J (3-param), kg.m^2 */
    float b_nm_s_rad;            /* Latest gate-passed damping B (3-param), N.m.s/rad */
    float coulomb_nm;            /* 4-param Coulomb friction C (reference only), N.m */
    float bias_nm;               /* Latest gate-passed constant bias d, N.m */
    float vaf_percent;           /* Latest run 3-param VAF, % */
    float vaf_c4_percent;        /* Latest run 4-param VAF (reference only), % */
    float frf_match_err_pct;     /* Stage 3 Bode vs Stage 2 FRF complex rel error, % */

    float j_live;                /* Per-window online 3-param J estimate */
    float b_live;                /* Per-window online 3-param B estimate */
    float coulomb_live;          /* Per-window online 4-param C estimate */
    float bias_live;             /* Per-window online 3-param bias d */
    float vaf_live;              /* Per-window online 3-param VAF, % */

    /* ---- Stage 1: PRBS excitation diagnostics (Live Watch) ---- */
    float prbs_nm;               /* Currently injected PRBS torque, N.m */
    float prbs_amp_nm;           /* Budgeted PRBS amplitude for current run, N.m */
    float prbs_mean_nm;          /* Empirical mean of emitted PRBS clocks, N.m */
    float prbs_rms_nm;           /* Empirical RMS of emitted PRBS clocks, N.m */

    /* ---- Stage 2: Non-parametric diagnostics (Live Watch) ---- */
    float nonparam_coherence_mean;/* Mean coherence gamma^2_{r,omega} across 8 bins */
    float nonparam_j_est;        /* Model-free J estimate from Im(1/G_hat)/w */
    float nonparam_b_est;        /* Model-free B estimate from Re(1/G_hat) */
    float gyro_scale;            /* alpha = sum(dtheta_enc * int_omega) / sum(dtheta_enc^2) */
    float gyro_corr;             /* Correlation between encoder & gyro increments */
    uint8_t nonparam_peak_lag;   /* Lag index (windows) of max |impulse_ir| */

    /* ---- Safety FSM & quality gate status (Live Watch) ---- */
    uint8_t enable;              /* Runtime arming switch (write 0 in debugger to stop) */
    uint8_t state;               /* PrbsIsidState: 0=IDLE, 1=RUN, 2=WAIT */
    uint8_t valid;               /* 1 if latest finished run passed all quality gates */
    uint8_t fail_reason;         /* PrbsIsidFailReason of latest finished run */
    uint8_t sat_pct;             /* Saturated window percentage of latest run, 0..100 */
    uint16_t run_count;          /* Completed runs count */
    uint16_t arm_hold;           /* Current arming hold counter */
    uint16_t fit_n;              /* Regression windows used in latest run */

    /* ---- Composed 3-stage sub-modules (inspectable post-run) ---- */
    PrbsExcitation stage1_prbs;
    NonparamId stage2_nonparam;
    ParametricIsid stage3_param;

    /* ---- Configuration & window integrator state ---- */
    PrbsIsidConfig config;
    uint8_t initialized;
    uint8_t seeded;
    uint8_t yaw_rearm_disabled;
    uint8_t window_saturated;    /* Any torque sample in this trapezoidal window >= 98% limit */
    uint16_t sat_windows;
    uint16_t all_windows;

    float start_angle_deg;
    float cur_angle_deg;
    float cur_known_nm;
    float last_torque;
    float last_velocity;
    float last_sign;
    float last_enc_rad;
    float sum_delta_velocity;
    float sum_velocity_dt;
    float sum_sign_dt;
    float sum_torque_dt;
    float sum_enc_rad;
    float window_time;

    /* Cross-checks never alter the controller, excitation, valid or published J/B. */
    uint8_t quality;              /* PrbsIsidQuality of this attempt */
    uint8_t review_flags;         /* OR of PrbsIsidReviewFlag on completion */
    uint16_t published_run;       /* run_count at last publication, zero if none */
    NonparamFrfComparison frf_comparison; /* Last completed run, like frf_match_err_pct */
} PrbsIsid;

/* Default bench configurations matching GM6020 Pitch/Yaw bench parameters. */
PrbsIsidConfig prbs_isid_default_pitch_config(void);
PrbsIsidConfig prbs_isid_default_yaw_config(void);

/* Returns 1 on valid config and clean initialization, 0 otherwise. */
int prbs_isid_init(PrbsIsid *id, const PrbsIsidConfig *config);

/* Recheck recorded summaries with initialized limits. Pass -1 for missing FRF
 * error and NAN for missing gyro checks. This function never publishes a model. */
uint8_t prbs_isid_review_flags(const PrbsIsidConfig *cfg, float frf_error_pct,
                               uint8_t frf_bins, float gyro_scale, float gyro_corr);

/*
 * Stage 1 injection point: superimpose PRBS torque on top of the closed-loop
 * controller output and clamp to [-torque_limit_nm, +torque_limit_nm]. Also
 * updates measured angle and known disturbance torque (e.g. Pitch gravity; pass
 * 0 for Yaw) for safety gating and amplitude budgeting.
 */
float prbs_isid_apply(PrbsIsid *id, float torque_nm, float angle_deg,
                      float known_torque_nm);

/*
 * Advance one control cycle of window integration, safety gating, Stage 2
 * non-parametric accumulation, Stage 3 parametric ISID accumulation, and
 * synchronized Stage 1 PRBS clock stepping.
 * - torque_nm: actual post-clamp torque applied to the target axis (N.m).
 * - gyro_rad_s: raw (unfiltered) angular rate around the target axis (rad/s).
 * - motor_angle_deg: motor encoder joint angle (deg) for Stage 2 gyro/encoder
 *   consistency check only; does NOT enter J/B regression. Pass 0 if absent.
 * - dt_s: actual elapsed time since previous call (s), e.g. from DWT counter.
 */
void prbs_isid_update(PrbsIsid *id, float torque_nm, float gyro_rad_s,
                      float motor_angle_deg, float dt_s);

/* Returns 1 while PRBS excitation is active (caller should latch reference). */
int prbs_isid_active(const PrbsIsid *id);

/* Strict check for an offline tuning candidate at the end of this attempt.
 * Only use when gyro and encoder observe the same motion in calibrated units. */
int prbs_isid_model_ready(const PrbsIsid *id);

/* Abort an active run immediately (e.g. emergency stop or mode switch). */
void prbs_isid_abort(PrbsIsid *id);

/* Set runtime arming enable flag (0 stops active run; Yaw 0->1 rearms WAIT). */
void prbs_isid_set_enable(PrbsIsid *id, uint8_t enable);

#ifdef __cplusplus
}
#endif

#endif
