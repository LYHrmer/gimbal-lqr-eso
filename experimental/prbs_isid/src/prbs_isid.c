#include "prbs_isid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

#define PRBS_DEG_TO_RAD 0.017453292519943295f

static float clampf_range(float value, float low, float high)
{
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

static PrbsExcitationConfig make_prbs_config(const PrbsIsidConfig *cfg)
{
    PrbsExcitationConfig pcfg;
    memset(&pcfg, 0, sizeof(pcfg));
    pcfg.half_clocks = cfg->prbs_half_clocks;
    pcfg.cycles = cfg->prbs_cycles;
    pcfg.ramp_clocks = cfg->ramp_clocks;
    pcfg.torque_limit_nm = cfg->torque_limit_nm;
    pcfg.loop_reaction_reserve_nm = cfg->loop_reaction_reserve_nm;
    pcfg.amp_min_nm = cfg->prbs_amp_min_nm;
    pcfg.amp_max_nm = cfg->prbs_amp_max_nm;
    return pcfg;
}

static void review_defaults(PrbsIsidConfig *cfg)
{
    if (cfg->review_frf_max_pct == 0.0f) {
        cfg->review_frf_max_pct = 30.0f;
    }
    if (cfg->review_scale_tol == 0.0f) {
        cfg->review_scale_tol = 0.15f;
    }
    if (cfg->review_corr_min == 0.0f) {
        cfg->review_corr_min = 0.90f;
    }
    if (cfg->review_min_bins == 0U) {
        cfg->review_min_bins = 4U;
    }
    if (cfg->gyro_encoder_sign == 0) {
        cfg->gyro_encoder_sign = 1;
    }
}

static int review_config_valid(const PrbsIsidConfig *cfg)
{
    return cfg != NULL &&
           isfinite(cfg->review_frf_max_pct) && cfg->review_frf_max_pct > 0.0f &&
           isfinite(cfg->review_scale_tol) && cfg->review_scale_tol > 0.0f &&
           isfinite(cfg->review_corr_min) && cfg->review_corr_min > 0.0f &&
           cfg->review_corr_min <= 1.0f &&
           cfg->review_min_bins > 0U && cfg->review_min_bins <= NONPARAM_NUM_FREQS &&
           (cfg->gyro_encoder_sign == 1 || cfg->gyro_encoder_sign == -1);
}

uint8_t prbs_isid_review_flags(const PrbsIsidConfig *cfg, float frf_error_pct,
                               uint8_t frf_bins, float gyro_scale, float gyro_corr)
{
    uint8_t flags = 0U;
    if (!review_config_valid(cfg)) {
        return PRBS_ISID_REVIEW_INVALID_CONFIG;
    }
    if (!isfinite(frf_error_pct) || frf_error_pct < 0.0f ||
        frf_bins < cfg->review_min_bins || frf_bins > NONPARAM_NUM_FREQS) {
        flags |= PRBS_ISID_REVIEW_FRF_COVERAGE;
    }
    if (isfinite(frf_error_pct) && frf_error_pct > cfg->review_frf_max_pct) {
        flags |= PRBS_ISID_REVIEW_FRF_ERROR;
    }
    if (!isfinite(gyro_scale) || !isfinite(gyro_corr) || fabsf(gyro_corr) > 1.0f) {
        flags |= PRBS_ISID_REVIEW_GYRO_UNAVAILABLE;
    } else {
        const float sign = (float)cfg->gyro_encoder_sign;
        if (fabsf(gyro_scale - sign) > cfg->review_scale_tol) {
            flags |= PRBS_ISID_REVIEW_GYRO_SCALE;
        }
        if (gyro_corr * sign < cfg->review_corr_min) {
            flags |= PRBS_ISID_REVIEW_GYRO_CORR;
        }
    }
    return flags;
}

static int config_valid(const PrbsIsidConfig *cfg)
{
    PrbsExcitationConfig pcfg;
    if (!review_config_valid(cfg)) {
        return 0;
    }
    if (cfg->mode > (uint8_t)PRBS_ISID_MODE_YAW) {
        return 0;
    }
    pcfg = make_prbs_config(cfg);
    if (!prbs_excitation_config_valid(&pcfg) || cfg->prbs_half_clocks < 16U) {
        return 0;
    }
    if (!isfinite(cfg->window_s) || cfg->window_s <= 0.0f ||
        (float)cfg->prbs_half_clocks * cfg->window_s < 1.0f ||
        !isfinite(cfg->max_step_s) || cfg->max_step_s <= 0.0f ||
        cfg->max_step_s > cfg->window_s ||
        !isfinite(cfg->start_min_deg) || !isfinite(cfg->start_max_deg) ||
        !isfinite(cfg->abort_min_deg) || !isfinite(cfg->abort_max_deg) ||
        !isfinite(cfg->yaw_travel_max_deg) || cfg->yaw_travel_max_deg <= 0.0f ||
        !isfinite(cfg->arm_rate_max_rad_s) || cfg->arm_rate_max_rad_s <= 0.0f ||
        !isfinite(cfg->abort_rate_max_rad_s) ||
        cfg->abort_rate_max_rad_s <= cfg->arm_rate_max_rad_s ||
        cfg->arm_hold_cycles == 0U ||
        !isfinite(cfg->j_min_kg_m2) || !isfinite(cfg->j_max_kg_m2) ||
        cfg->j_min_kg_m2 <= 0.0f || cfg->j_min_kg_m2 >= cfg->j_max_kg_m2 ||
        !isfinite(cfg->b_min_nm_s_rad) || !isfinite(cfg->b_max_nm_s_rad) ||
        cfg->b_min_nm_s_rad < 0.0f || cfg->b_min_nm_s_rad >= cfg->b_max_nm_s_rad ||
        !isfinite(cfg->coherence_min) || cfg->coherence_min < 0.0f ||
        cfg->coherence_min > 1.0f ||
        !isfinite(cfg->sat_frac_max) || cfg->sat_frac_max < 0.0f ||
        cfg->sat_frac_max > 1.0f ||
        cfg->min_fit_windows < 4U ||
        !isfinite(cfg->vaf_min_percent) || cfg->vaf_min_percent < 0.0f ||
        cfg->vaf_min_percent > 100.0f ||
        !isfinite(cfg->sign_eps_rad_s) || cfg->sign_eps_rad_s <= 0.0f) {
        return 0;
    }
    if (cfg->mode == (uint8_t)PRBS_ISID_MODE_PITCH) {
        if (cfg->abort_min_deg > cfg->start_min_deg ||
            cfg->start_min_deg >= cfg->start_max_deg ||
            cfg->start_max_deg > cfg->abort_max_deg) {
            return 0;
        }
    }
    return 1;
}

static uint8_t near_torque_limit(const PrbsIsid *id, float torque)
{
    return (fabsf(torque) >= 0.98f * id->config.torque_limit_nm) ? 1U : 0U;
}

static void window_reset(PrbsIsid *id, float torque, float velocity, float enc_rad)
{
    id->seeded = 1U;
    /* The right endpoint is also the first sample of the next trapezoid. */
    id->window_saturated = near_torque_limit(id, torque);
    id->last_torque = torque;
    id->last_velocity = velocity;
    id->last_enc_rad = enc_rad;
    id->last_sign = tanhf(velocity / id->config.sign_eps_rad_s);
    id->sum_delta_velocity = 0.0f;
    id->sum_velocity_dt = 0.0f;
    id->sum_sign_dt = 0.0f;
    id->sum_torque_dt = 0.0f;
    id->sum_enc_rad = 0.0f;
    id->window_time = 0.0f;
}

static void sync_nonparam_summary(PrbsIsid *id)
{
    id->nonparam_coherence_mean = id->stage2_nonparam.coherence_mean;
    id->nonparam_j_est = id->stage2_nonparam.nonparam_j_hf_est;
    id->nonparam_b_est = id->stage2_nonparam.nonparam_b_lf_est;
    id->nonparam_peak_lag = id->stage2_nonparam.peak_lag;
    id->gyro_scale = id->stage2_nonparam.gyro_scale;
    id->gyro_corr = id->stage2_nonparam.gyro_corr;
}

static void run_stop(PrbsIsid *id)
{
    id->state = (uint8_t)PRBS_ISID_STATE_WAIT;
    id->prbs_nm = 0.0f;
    id->stage1_prbs.current_nm = 0.0f;
    id->seeded = 0U;
    id->arm_hold = 0U;
}

static void run_start(PrbsIsid *id)
{
    const PrbsExcitationConfig pcfg = make_prbs_config(&id->config);

    id->sat_windows = 0U;
    id->all_windows = 0U;
    id->quality = PRBS_ISID_QUALITY_PENDING;
    id->review_flags = 0U;
    id->j_live = 0.0f;
    id->b_live = 0.0f;
    id->coulomb_live = 0.0f;
    id->bias_live = 0.0f;
    id->vaf_live = 0.0f;

    /* Stage 1: configure PRBS excitation budget and load clock 0 for window 0 */
    (void)prbs_excitation_init(&id->stage1_prbs, &pcfg, id->cur_known_nm);
    id->prbs_amp_nm = id->stage1_prbs.amplitude_nm;
    id->prbs_nm = prbs_excitation_advance(&id->stage1_prbs);

    /* Stage 2: reset streaming 2-slot Welch-Hann FRF / impulse / gyro estimator
     * with segment_s = half_clocks * window_s (5.08 s => 7 overlapping segments). */
    (void)nonparam_id_init(&id->stage2_nonparam, id->config.window_s,
                           (float)id->config.prbs_half_clocks * id->config.window_s);

    /* Stage 3: reset parametric ISID normal equations */
    parametric_isid_reset(&id->stage3_param);

    id->seeded = 0U;
    id->window_time = 0.0f;
    id->start_angle_deg = id->cur_angle_deg;
    id->state = (uint8_t)PRBS_ISID_STATE_RUN;
}

static void run_finish(PrbsIsid *id)
{
    ParametricThreeResult res3;
    ParametricFourResult res4;
    float sat_pct;
    int solved3;
    int solved4;
    int coherence_ok;
    int ok;

    memset(&res3, 0, sizeof(res3));
    memset(&res4, 0, sizeof(res4));

    /* Stage 1 summary: DC balance & RMS power check */
    id->prbs_mean_nm = prbs_excitation_mean_nm(&id->stage1_prbs);
    id->prbs_rms_nm = prbs_excitation_rms_nm(&id->stage1_prbs);

    /* Stage 2 finalization: impulse response, 8-bin FRF, coherence, gyro check */
    nonparam_id_finalize(&id->stage2_nonparam);
    sync_nonparam_summary(id);

    sat_pct = (id->all_windows > 0U)
                  ? (100.0f * (float)id->sat_windows / (float)id->all_windows)
                  : 100.0f;

    /* Stage 3 solve: centered 3-param publish + 4-param Coulomb reference */
    solved3 = parametric_isid_solve_three(&id->stage3_param,
                                          id->config.min_fit_windows, &res3);
    solved4 = parametric_isid_solve_four(&id->stage3_param,
                                         id->config.min_fit_windows, &res4);
    id->coulomb_nm = solved4 ? res4.coulomb_nm : 0.0f;
    id->vaf_c4_percent = solved4 ? res4.vaf_percent : 0.0f;
    id->sat_pct = (uint8_t)clampf_range(sat_pct + 0.5f, 0.0f, 100.0f);
    id->vaf_percent = solved3 ? res3.vaf_percent : 0.0f;
    id->fit_n = (uint16_t)((id->stage3_param.count > 65535U)
                               ? 65535U
                               : id->stage3_param.count);

    /* Cross-validate Stage 3 parametric model against Stage 2 non-parametric FRF */
    id->frf_match_err_pct = nonparam_id_compare_parametric_frf_detail(
        &id->stage2_nonparam, solved3 ? res3.j_kg_m2 : 0.0f, res3.b_nm_s_rad,
        0.5f, &id->frf_comparison);
    id->review_flags = prbs_isid_review_flags(
        &id->config, id->frf_match_err_pct, id->frf_comparison.count,
        id->stage2_nonparam.gyro_check_available ? id->gyro_scale : NAN,
        id->stage2_nonparam.gyro_check_available ? id->gyro_corr : NAN);

    coherence_ok = (id->config.coherence_min <= 0.0f) ||
                   (id->stage2_nonparam.ready != 0U &&
                    id->nonparam_coherence_mean >= id->config.coherence_min);

    ok = solved3 &&
         coherence_ok &&
         (res3.vaf_percent >= id->config.vaf_min_percent) &&
         (res3.j_kg_m2 > id->config.j_min_kg_m2) &&
         (res3.j_kg_m2 < id->config.j_max_kg_m2) &&
         (res3.b_nm_s_rad > id->config.b_min_nm_s_rad) &&
         (res3.b_nm_s_rad < id->config.b_max_nm_s_rad) &&
         (sat_pct <= 100.0f * id->config.sat_frac_max);

    if (!solved3) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_INSUFFICIENT_OR_SINGULAR;
    } else if (!coherence_ok) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_LOW_COHERENCE;
    } else if (res3.vaf_percent < id->config.vaf_min_percent) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_LOW_VAF;
    } else if (!(res3.j_kg_m2 > id->config.j_min_kg_m2 &&
                 res3.j_kg_m2 < id->config.j_max_kg_m2)) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_INERTIA_BOUNDS;
    } else if (!(res3.b_nm_s_rad > id->config.b_min_nm_s_rad &&
                 res3.b_nm_s_rad < id->config.b_max_nm_s_rad)) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_DAMPING_BOUNDS;
    } else if (sat_pct > 100.0f * id->config.sat_frac_max) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_SATURATION;
    } else {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_NONE;
    }

    if (id->run_count != UINT16_MAX) {
        id->run_count++;
    }
    if (ok) {
        id->j_kg_m2 = res3.j_kg_m2;
        id->b_nm_s_rad = res3.b_nm_s_rad;
        id->bias_nm = res3.bias_nm;
        id->valid = 1U;
        id->published_run = id->run_count;
        id->quality = id->review_flags ? PRBS_ISID_QUALITY_REVIEW : PRBS_ISID_QUALITY_OK;
    } else {
        id->valid = 0U;
        id->quality = PRBS_ISID_QUALITY_REJECTED;
    }
    run_stop(id);
}

static int angle_outside_abort_band(const PrbsIsid *id, float angle_deg)
{
    if (!isfinite(angle_deg)) {
        return 1;
    }
    if (id->config.mode == (uint8_t)PRBS_ISID_MODE_PITCH) {
        return (angle_deg < id->config.abort_min_deg ||
                angle_deg > id->config.abort_max_deg);
    }
    return (fabsf(angle_deg - id->start_angle_deg) > id->config.yaw_travel_max_deg);
}

static void gate_step(PrbsIsid *id, float velocity)
{
    if (id->enable == 0U) {
        id->arm_hold = 0U;
        if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
            prbs_isid_abort(id);
        }
        if (id->config.mode == (uint8_t)PRBS_ISID_MODE_YAW &&
            id->state == (uint8_t)PRBS_ISID_STATE_WAIT) {
            id->yaw_rearm_disabled = 1U;
        }
        return;
    }

    if (id->state == (uint8_t)PRBS_ISID_STATE_IDLE) {
        int start_angle_ok;
        if (id->config.mode == (uint8_t)PRBS_ISID_MODE_PITCH) {
            start_angle_ok = isfinite(id->cur_angle_deg) &&
                             id->cur_angle_deg >= id->config.start_min_deg &&
                             id->cur_angle_deg <= id->config.start_max_deg;
        } else {
            start_angle_ok = isfinite(id->cur_angle_deg);
        }
        if (start_angle_ok && isfinite(velocity) &&
            fabsf(velocity) <= id->config.arm_rate_max_rad_s) {
            id->arm_hold++;
            if (id->arm_hold >= id->config.arm_hold_cycles) {
                run_start(id);
            }
        } else {
            id->arm_hold = 0U;
        }
    } else if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        if (angle_outside_abort_band(id, id->cur_angle_deg) ||
            !isfinite(velocity) ||
            fabsf(velocity) > id->config.abort_rate_max_rad_s) {
            prbs_isid_abort(id);
        }
    } else {
        if (id->config.mode == (uint8_t)PRBS_ISID_MODE_PITCH) {
            if (isfinite(id->cur_angle_deg) &&
                (id->cur_angle_deg < id->config.abort_min_deg ||
                 id->cur_angle_deg > id->config.abort_max_deg)) {
                id->state = (uint8_t)PRBS_ISID_STATE_IDLE;
                id->arm_hold = 0U;
            }
        } else {
            if (id->yaw_rearm_disabled != 0U) {
                id->state = (uint8_t)PRBS_ISID_STATE_IDLE;
                id->arm_hold = 0U;
                id->yaw_rearm_disabled = 0U;
            }
        }
    }
}

PrbsIsidConfig prbs_isid_default_pitch_config(void)
{
    PrbsIsidConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.mode = (uint8_t)PRBS_ISID_MODE_PITCH;
    cfg.window_s = 0.04f;
    cfg.max_step_s = 0.01f;
    cfg.prbs_half_clocks = 127U;
    cfg.prbs_cycles = 2U;
    cfg.ramp_clocks = 10U;
    cfg.start_min_deg = 0.0f;
    cfg.start_max_deg = 18.0f;
    cfg.abort_min_deg = -3.0f;
    cfg.abort_max_deg = 19.0f;
    cfg.yaw_travel_max_deg = 60.0f;
    cfg.arm_rate_max_rad_s = 0.5f;
    cfg.abort_rate_max_rad_s = 3.0f;
    cfg.arm_hold_cycles = 200U;
    cfg.torque_limit_nm = 2.2f;
    cfg.loop_reaction_reserve_nm = 0.6f;
    cfg.prbs_amp_min_nm = 0.10f;
    cfg.prbs_amp_max_nm = 0.70f;
    cfg.j_min_kg_m2 = 0.005f;
    cfg.j_max_kg_m2 = 0.08f;
    cfg.b_min_nm_s_rad = 0.05f;
    cfg.b_max_nm_s_rad = 2.0f;
    cfg.coherence_min = 0.50f;
    cfg.sat_frac_max = 0.05f;
    cfg.min_fit_windows = 100U;
    cfg.vaf_min_percent = 80.0f;
    cfg.sign_eps_rad_s = 0.02f;
    review_defaults(&cfg);
    return cfg;
}

PrbsIsidConfig prbs_isid_default_yaw_config(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    cfg.mode = (uint8_t)PRBS_ISID_MODE_YAW;
    return cfg;
}

int prbs_isid_init(PrbsIsid *id, const PrbsIsidConfig *config)
{
    PrbsIsidConfig copy;
    PrbsExcitationConfig pcfg;
    if (id == NULL) {
        return 0;
    }
    if (config == NULL) {
        memset(id, 0, sizeof(*id));
        return 0;
    }
    copy = *config;
    review_defaults(&copy);
    memset(id, 0, sizeof(*id));
    if (!config_valid(&copy)) {
        return 0;
    }
    id->config = copy;
    id->enable = 1U;
    id->state = (uint8_t)PRBS_ISID_STATE_IDLE;
    id->frf_match_err_pct = -1.0f;
    for (uint32_t m = 0U; m < NONPARAM_NUM_FREQS; ++m) {
        id->frf_comparison.error_pct[m] = -1.0f;
    }
    pcfg = make_prbs_config(&copy);
    (void)prbs_excitation_init(&id->stage1_prbs, &pcfg, 0.0f);
    (void)nonparam_id_init(&id->stage2_nonparam, copy.window_s,
                           (float)copy.prbs_half_clocks * copy.window_s);
    parametric_isid_reset(&id->stage3_param);
    id->initialized = 1U;
    return 1;
}

float prbs_isid_apply(PrbsIsid *id, float torque_nm, float angle_deg,
                      float known_torque_nm)
{
    if (id == NULL || id->initialized != 1U ||
        id->config.mode == (uint8_t)PRBS_ISID_MODE_DISABLED) {
        return torque_nm;
    }
    id->cur_angle_deg = angle_deg;
    id->cur_known_nm = known_torque_nm;

    if (id->enable == 0U && id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        prbs_isid_abort(id);
    }
    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN &&
        angle_outside_abort_band(id, angle_deg)) {
        prbs_isid_abort(id);
    }
    if (id->state != (uint8_t)PRBS_ISID_STATE_RUN) {
        id->prbs_nm = 0.0f;
        return torque_nm;
    }
    if (!isfinite(torque_nm)) {
        prbs_isid_abort(id);
        return 0.0f;
    }
    return clampf_range(torque_nm + id->prbs_nm,
                        -id->config.torque_limit_nm,
                        id->config.torque_limit_nm);
}

void prbs_isid_update(PrbsIsid *id, float torque_nm, float gyro_rad_s,
                      float motor_angle_deg, float dt_s)
{
    float enc_rad;
    float sign_now;
    uint8_t was_running;

    if (id == NULL || id->initialized != 1U ||
        id->config.mode == (uint8_t)PRBS_ISID_MODE_DISABLED) {
        return;
    }
    if (!isfinite(dt_s) || dt_s <= 0.0f || dt_s > id->config.max_step_s ||
        !isfinite(torque_nm) || !isfinite(gyro_rad_s) ||
        !isfinite(motor_angle_deg)) {
        prbs_isid_abort(id);
        id->seeded = 0U;
        return;
    }

    enc_rad = motor_angle_deg * PRBS_DEG_TO_RAD;
    if (id->seeded == 0U) {
        window_reset(id, torque_nm, gyro_rad_s, enc_rad);
        return;
    }

    sign_now = tanhf(gyro_rad_s / id->config.sign_eps_rad_s);
    id->sum_delta_velocity += gyro_rad_s - id->last_velocity;
    id->sum_velocity_dt += 0.5f * (gyro_rad_s + id->last_velocity) * dt_s;
    id->sum_sign_dt += 0.5f * (sign_now + id->last_sign) * dt_s;
    id->sum_torque_dt += 0.5f * (torque_nm + id->last_torque) * dt_s;
    id->window_saturated |= near_torque_limit(id, torque_nm);
    id->sum_enc_rad += enc_rad - id->last_enc_rad;
    id->window_time += dt_s;

    id->last_torque = torque_nm;
    id->last_velocity = gyro_rad_s;
    id->last_sign = sign_now;
    id->last_enc_rad = enc_rad;

    was_running = (id->state == (uint8_t)PRBS_ISID_STATE_RUN) ? 1U : 0U;
    gate_step(id, gyro_rad_s);

    /* Fresh transition into RUN: align Window 0 cleanly with PRBS clock 0. */
    if (was_running == 0U && id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        window_reset(id, torque_nm, gyro_rad_s, enc_rad);
        return;
    }

    /* Stage 2 control-rate Welch-Hann FRF accumulation during active RUN. */
    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        const uint8_t prev_segments = id->stage2_nonparam.segments_completed;
        nonparam_id_push_sample(&id->stage2_nonparam, id->prbs_nm,
                                torque_nm, gyro_rad_s, dt_s);
        if (id->stage2_nonparam.segments_completed != prev_segments) {
            nonparam_id_finalize(&id->stage2_nonparam);
            sync_nonparam_summary(id);
        }
    }

    /* 10 us rounding tolerance prevents 40*0.001f (0.039999988f) slipping to 41 ms. */
    if (id->window_time + 1e-5f < id->config.window_s) {
        return;
    }

    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        const float active_prbs_nm = id->prbs_nm;
        const float omega_avg_rad_s = id->sum_velocity_dt / id->window_time;

        if (id->all_windows != UINT16_MAX) {
            id->all_windows++;
        }

        /* Stage 2 window-rate impulse response & gyro/encoder self-check */
        nonparam_id_push_window(&id->stage2_nonparam, active_prbs_nm,
                                omega_avg_rad_s, id->sum_enc_rad,
                                id->sum_velocity_dt);

        /* Stage 3: push unsaturated windows into ISID normal equations */
        if (id->window_saturated != 0U) {
            if (id->sat_windows != UINT16_MAX) {
                id->sat_windows++;
            }
        } else {
            ParametricThreeResult res3;
            ParametricFourResult res4;

            parametric_isid_push(&id->stage3_param, id->sum_delta_velocity,
                                 id->sum_velocity_dt, id->sum_sign_dt,
                                 id->window_time, id->sum_torque_dt);
            if (parametric_isid_solve_three(&id->stage3_param,
                                            id->config.min_fit_windows, &res3)) {
                id->j_live = res3.j_kg_m2;
                id->b_live = res3.b_nm_s_rad;
                id->bias_live = res3.bias_nm;
                id->vaf_live = res3.vaf_percent;
            }
            if (parametric_isid_solve_four(&id->stage3_param,
                                           id->config.min_fit_windows, &res4)) {
                id->coulomb_live = res4.coulomb_nm;
            }
        }

        /* Stage 1: finish after last window or advance to next PRBS clock */
        if (prbs_excitation_finished(&id->stage1_prbs)) {
            run_finish(id);
        } else {
            id->prbs_nm = prbs_excitation_advance(&id->stage1_prbs);
        }
    }

    window_reset(id, torque_nm, gyro_rad_s, enc_rad);
}

int prbs_isid_active(const PrbsIsid *id)
{
    if (id == NULL || id->initialized != 1U) {
        return 0;
    }
    return (id->state == (uint8_t)PRBS_ISID_STATE_RUN) ? 1 : 0;
}

int prbs_isid_model_ready(const PrbsIsid *id)
{
    return id != NULL && id->initialized == 1U &&
           id->state == (uint8_t)PRBS_ISID_STATE_WAIT &&
           id->valid == 1U && id->quality == PRBS_ISID_QUALITY_OK &&
           id->review_flags == 0U && id->run_count != 0U &&
           id->published_run == id->run_count;
}

void prbs_isid_abort(PrbsIsid *id)
{
    if (id == NULL || id->initialized != 1U) {
        return;
    }
    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        run_stop(id);
        id->valid = 0U;
        id->quality = PRBS_ISID_QUALITY_ABORTED;
    }
}

void prbs_isid_set_enable(PrbsIsid *id, uint8_t enable)
{
    if (id == NULL || id->initialized != 1U) {
        return;
    }
    id->enable = (enable != 0U) ? 1U : 0U;
    if (id->enable == 0U && id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        prbs_isid_abort(id);
    }
    if (id->enable == 0U &&
        id->config.mode == (uint8_t)PRBS_ISID_MODE_YAW &&
        id->state == (uint8_t)PRBS_ISID_STATE_WAIT) {
        id->yaw_rearm_disabled = 1U;
    }
}
