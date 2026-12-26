#include "prbs_isid.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define DT_S 0.001f
#define RAD_TO_DEG 57.29577951308232f
#define DEG_TO_RAD 0.017453292519943295f

/* Generic synthetic pitch gravity model matching G(theta) = A*cos + B*sin. */
static float synthetic_pitch_gravity_nm(float deg)
{
    const float rad = deg * DEG_TO_RAD;
    return -(0.35f * cosf(rad) + 0.08f * sinf(rad));
}

/* Deterministic zero-mean LCG uniform noise in [-1, +1] for repeatable tests. */
static float next_unit_noise(uint32_t *state)
{
    *state = (*state) * 1664525U + 1013904223U;
    return ((float)((*state) >> 8U) / 8388608.0f) - 1.0f;
}

typedef struct {
    int mode;
    float j_true;
    float b_true;
    float c_true;
    float g_scale;
    float g_offset_deg;
    float gyro_scale_inject;
    float gyro_noise_amp;
    uint32_t steps;
} SimCase;

static void run_closed_loop_sim(PrbsIsid *id, const SimCase *sc)
{
    const float k_theta = (sc->mode == PRBS_ISID_MODE_YAW) ? 20.0f : 28.0f;
    const float k_omega = (sc->mode == PRBS_ISID_MODE_YAW) ? 1.30f : 1.45f;
    float theta = 9.6f * DEG_TO_RAD;
    float omega = 0.0f;
    float target_deg = 10.0f;
    uint8_t prev_state = (uint8_t)PRBS_ISID_STATE_IDLE;
    uint8_t yaw_rearm_ticks = 0U;
    uint32_t rng = 0x12345678U;
    uint32_t k;

    for (k = 1U; k <= sc->steps; ++k) {
        const float theta_deg = theta * RAD_TO_DEG;
        const float g_true = (sc->mode == PRBS_ISID_MODE_YAW)
                                 ? 0.0f
                                 : synthetic_pitch_gravity_nm(theta_deg);
        const float g_model =
            (sc->mode == PRBS_ISID_MODE_YAW)
                ? 0.0f
                : sc->g_scale * synthetic_pitch_gravity_nm(theta_deg + sc->g_offset_deg);
        const float err = target_deg * DEG_TO_RAD - theta;
        const float tau_lqr = k_theta * err - k_omega * omega - g_model;
        const float tau_cmd = prbs_isid_apply(id, tau_lqr, theta_deg, g_model);
        const float friction = sc->c_true * tanhf(omega / 0.02f);
        float gyro_meas;

        omega += (tau_cmd - sc->b_true * omega - friction + g_true) / sc->j_true * DT_S;
        theta += omega * DT_S;
        gyro_meas = omega * sc->gyro_scale_inject;
        if (sc->gyro_noise_amp > 0.0f) {
            gyro_meas += sc->gyro_noise_amp * next_unit_noise(&rng);
        }

        prbs_isid_update(id, tau_cmd, gyro_meas, theta_deg, DT_S);

        if (id->state != prev_state) {
            if (sc->mode == PRBS_ISID_MODE_YAW) {
                if (id->state == (uint8_t)PRBS_ISID_STATE_WAIT) {
                    prbs_isid_set_enable(id, 0U);
                    yaw_rearm_ticks = 10U;
                }
            } else {
                if (id->state == (uint8_t)PRBS_ISID_STATE_WAIT) {
                    target_deg = 26.0f;
                } else if (id->state == (uint8_t)PRBS_ISID_STATE_IDLE) {
                    target_deg = 12.0f;
                }
            }
            prev_state = id->state;
        }
        if (sc->mode == PRBS_ISID_MODE_YAW && yaw_rearm_ticks > 0U) {
            yaw_rearm_ticks--;
            if (yaw_rearm_ticks == 0U) {
                prbs_isid_set_enable(id, 1U);
            }
        }
    }
}

static void test_stage1_prbs_excitation(void)
{
    PrbsExcitationConfig cfg = prbs_excitation_default_config();
    PrbsExcitation gen;
    float seq[254];
    uint16_t k;

    /* 65534 clocks fit, 65536 do not. The last product wraps to 65534 in uint32_t. */
    cfg.half_clocks = 32767U;
    cfg.cycles = 1U;
    assert(prbs_excitation_init(&gen, &cfg, 0.0f) == 1);
    assert(prbs_excitation_total_clocks(&gen) == 65534U);
    cfg.half_clocks = 32768U;
    assert(prbs_excitation_config_valid(&cfg) == 0);
    cfg.half_clocks = 32769U;
    cfg.cycles = UINT16_MAX;
    assert(prbs_excitation_init(&gen, &cfg, 0.0f) == 0);
    cfg = prbs_excitation_default_config();

    /* Budget check: 0.6 * (2.2 - |known| - 0.6) clamped to [0.10, 0.70] */
    assert(fabsf(prbs_excitation_amp_budget(&cfg, 0.0f) - 0.70f) < 1e-6f);
    assert(fabsf(prbs_excitation_amp_budget(&cfg, 1.0f) - 0.36f) < 1e-5f);
    assert(fabsf(prbs_excitation_amp_budget(&cfg, 2.0f) - 0.10f) < 1e-6f);

    /* Unramped inverse-repeat PRBS has exact zero DC mean and exact anti-symmetry. */
    cfg.ramp_clocks = 0U;
    assert(prbs_excitation_init(&gen, &cfg, 0.0f) == 1);
    assert(prbs_excitation_total_clocks(&gen) == 508U);
    assert(prbs_excitation_finished(&gen) == 0);
    for (k = 0U; k < 508U; ++k) {
        const float u = prbs_excitation_advance(&gen);
        if (k < 254U) {
            seq[k] = u;
        }
        assert(fabsf(fabsf(u) - gen.amplitude_nm) < 1e-6f);
    }
    for (k = 0U; k < 127U; ++k) {
        assert(fabsf(seq[k] + seq[k + 127U]) < 1e-6f);
    }
    assert(prbs_excitation_finished(&gen) == 1);
    assert(fabsf(prbs_excitation_mean_nm(&gen)) < 1e-6f);
    assert(fabsf(prbs_excitation_rms_nm(&gen) - gen.amplitude_nm) < 1e-5f);

    /* Ramped PRBS starts and ends cleanly at zero torque. */
    cfg = prbs_excitation_default_config();
    assert(prbs_excitation_init(&gen, &cfg, 0.4f) == 1);
    assert(fabsf(prbs_excitation_advance(&gen)) < 1e-6f);
    for (k = 1U; k < 507U; ++k) {
        (void)prbs_excitation_advance(&gen);
    }
    assert(fabsf(prbs_excitation_advance(&gen)) < 1e-6f);
    assert(prbs_excitation_finished(&gen) == 1);
    assert(fabsf(prbs_excitation_mean_nm(&gen)) < 0.01f * gen.amplitude_nm);
}

static void test_stage2_nonparametric_standalone_and_noise(void)
{
    PrbsExcitationConfig pcfg = prbs_excitation_default_config();
    PrbsExcitation gen;
    NonparamId np_clean;
    NonparamId np_noisy;
    const float j_true = 0.035f;
    const float b_true = 0.25f;
    const float window_s = 0.04f;
    float omega = 0.0f;
    uint32_t rng = 0xCAFEBABEU;
    uint16_t clk;
    float err_true;
    float err_wrong;
    NonparamFrfComparison detail;

    pcfg.ramp_clocks = 0U;
    assert(prbs_excitation_init(&gen, &pcfg, 0.0f) == 1);
    assert(nonparam_id_init(&np_clean, window_s, (float)pcfg.half_clocks * window_s) == 1);
    assert(nonparam_id_init(&np_noisy, window_s, (float)pcfg.half_clocks * window_s) == 1);

    for (clk = 0U; clk < prbs_excitation_total_clocks(&gen); ++clk) {
        const float r_nm = prbs_excitation_advance(&gen);
        float sum_omega_dt = 0.0f;
        float last_omega = omega;
        uint32_t sub;

        for (sub = 0U; sub < 40U; ++sub) {
            const float tau_now = r_nm;
            omega += (tau_now - b_true * omega) / j_true * DT_S;
            sum_omega_dt += 0.5f * (omega + last_omega) * DT_S;
            last_omega = omega;
            nonparam_id_push_sample(&np_clean, r_nm, tau_now, omega, DT_S);
            nonparam_id_push_sample(&np_noisy, r_nm, tau_now,
                                    omega + 40.0f * next_unit_noise(&rng), DT_S);
        }
        nonparam_id_push_window(&np_clean, r_nm, sum_omega_dt / window_s,
                                sum_omega_dt, sum_omega_dt);
        nonparam_id_push_window(&np_noisy, r_nm, sum_omega_dt / window_s,
                                sum_omega_dt, sum_omega_dt);
    }

    nonparam_id_finalize(&np_clean);
    nonparam_id_finalize(&np_noisy);

    assert(np_clean.segments_completed == 7U);
    assert(np_clean.ready == 1U);
    assert(np_clean.coherence_mean > 0.99f);
    assert(np_clean.peak_lag <= 1U);
    assert(fabsf(np_clean.gyro_scale - 1.0f) < 1e-4f);
    assert(np_clean.gyro_corr > 0.999f);
    assert(fabsf(np_clean.nonparam_j_hf_est - j_true) / j_true < 0.05f);
    assert(fabsf(np_clean.nonparam_b_lf_est - b_true) / b_true < 0.05f);

    err_true = nonparam_id_compare_parametric_frf(&np_clean, j_true, b_true, 0.5f);
    err_wrong = nonparam_id_compare_parametric_frf(&np_clean, j_true * 2.0f, b_true, 0.5f);
    assert(err_true >= 0.0f && err_true < 5.0f);
    assert(err_wrong > 35.0f);
    assert(nonparam_id_compare_parametric_frf_detail(
               &np_clean, j_true, b_true, 0.5f, &detail) == err_true);
    assert(detail.count == NONPARAM_NUM_FREQS);
    np_clean.coherence[0] = 0.49f;
    np_clean.frf_mag[1] = 0.0f;
    np_clean.frf_re[2] = NAN;
    err_true = nonparam_id_compare_parametric_frf_detail(
        &np_clean, j_true, b_true, 0.5f, &detail);
    assert(detail.count == NONPARAM_NUM_FREQS - 3U);
    assert(detail.error_pct[0] == -1.0f && detail.error_pct[1] == -1.0f &&
           detail.error_pct[2] == -1.0f);
    {
        float sum = 0.0f;
        for (uint32_t i = 3U; i < NONPARAM_NUM_FREQS; ++i) {
            sum += detail.error_pct[i];
        }
        assert(fabsf(sum / (float)detail.count - err_true) < 1e-5f);
    }
    np_clean.ready = 0U;
    assert(nonparam_id_compare_parametric_frf_detail(
               &np_clean, j_true, b_true, 0.5f, &detail) == -1.0f);
    assert(detail.count == 0U && detail.error_pct[7] == -1.0f);

    /* Heavy uncorrelated noise must drop Stage 2 coherence sharply. */
    assert(np_noisy.ready == 1U);
    assert(np_noisy.coherence_mean < 0.65f);
}

static void test_stage3_parametric_standalone(void)
{
    ParametricIsid est;
    ParametricThreeResult r3;
    ParametricFourResult r4;
    const float j_true = 0.036f;
    const float b_true = 0.28f;
    const float c_true = 0.05f;
    const float d_true = -0.32f;
    uint32_t k;

    parametric_isid_reset(&est);
    assert(parametric_isid_solve_three(&est, 10U, &r3) == 0);
    assert(parametric_isid_solve_four(&est, 10U, &r4) == 0);

    for (k = 0U; k < 200U; ++k) {
        const float w_t = 0.04f;
        const float dw = 0.8f * sinf(0.17f * (float)k) + 0.4f * cosf(0.41f * (float)k);
        const float w_dt = 0.05f * cosf(0.11f * (float)k);
        const float s_dt = 0.04f * tanhf((w_dt / w_t) / 0.15f);
        const float tau_dt = j_true * dw + b_true * w_dt + c_true * s_dt + d_true * w_t;
        parametric_isid_push(&est, dw, w_dt, s_dt, w_t, tau_dt);
    }

    assert(parametric_isid_solve_four(&est, 100U, &r4) == 1);
    assert(fabsf(r4.j_kg_m2 - j_true) < 1e-4f);
    assert(fabsf(r4.b_nm_s_rad - b_true) < 1e-4f);
    assert(fabsf(r4.coulomb_nm - c_true) < 1e-4f);
    assert(fabsf(r4.bias_nm - d_true) < 1e-4f);
    assert(r4.vaf_percent > 99.99f);
}

static void test_config_validation_and_disabled_passthrough(void)
{
    PrbsIsid id;
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();

    assert(prbs_isid_init(NULL, &cfg) == 0);
    assert(prbs_isid_init(&id, NULL) == 0);

    cfg.j_min_kg_m2 = -0.01f;
    assert(prbs_isid_init(&id, &cfg) == 0);

    cfg = prbs_isid_default_pitch_config();
    cfg.prbs_half_clocks = 8U;
    assert(prbs_isid_init(&id, &cfg) == 0);

    cfg = prbs_isid_default_pitch_config();
    cfg.coherence_min = 1.5f;
    assert(prbs_isid_init(&id, &cfg) == 0);

    cfg = prbs_isid_default_pitch_config();
    cfg.mode = (uint8_t)PRBS_ISID_MODE_DISABLED;
    assert(prbs_isid_init(&id, &cfg) == 1);
    assert(prbs_isid_active(&id) == 0);
    assert(fabsf(prbs_isid_apply(&id, 1.23f, 10.0f, 0.1f) - 1.23f) < 1e-6f);
    prbs_isid_update(&id, 1.23f, 0.0f, 10.0f, DT_S);
    assert(id.run_count == 0U);
}

static void test_pitch_3stage_pipeline_and_gravity_ff_invariance(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    PrbsIsid base;
    PrbsIsid scaled;
    PrbsIsid offset;
    SimCase sc = {
        PRBS_ISID_MODE_PITCH, 0.035f, 0.25f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 20600U
    };

    assert(prbs_isid_init(&base, &cfg) == 1);
    run_closed_loop_sim(&base, &sc);
    assert(base.run_count == 1U);
    assert(base.valid == 1U);
    assert(base.published_run == 1U);
    assert(base.quality == PRBS_ISID_QUALITY_OK && base.review_flags == 0U);
    assert(base.fail_reason == (uint8_t)PRBS_ISID_FAIL_NONE);

    /* Stage 1 checks */
    assert(fabsf(base.prbs_mean_nm) < 0.01f);
    assert(base.prbs_rms_nm > 0.5f * base.prbs_amp_nm);

    /* Stage 2 non-parametric checks */
    assert(base.stage2_nonparam.segments_completed == 7U);
    assert(base.stage2_nonparam.ready == 1U);
    assert(base.nonparam_coherence_mean > 0.98f);
    assert(base.nonparam_peak_lag <= 1U);
    assert(fabsf(base.nonparam_j_est - sc.j_true) / sc.j_true < 0.05f);
    assert(fabsf(base.nonparam_b_est - sc.b_true) / sc.b_true < 0.08f);
    assert(fabsf(base.gyro_scale - 1.0f) < 0.02f);
    assert(base.gyro_corr > 0.995f);

    /* Stage 3 parametric checks + Stage 2 vs Stage 3 FRF cross-validation */
    assert(base.fit_n == 508U);
    assert(base.vaf_percent > 99.0f);
    assert(fabsf(base.j_kg_m2 - sc.j_true) / sc.j_true < 0.015f);
    assert(fabsf(base.b_nm_s_rad - sc.b_true) / sc.b_true < 0.025f);
    assert(base.frf_match_err_pct >= 0.0f && base.frf_match_err_pct < 8.0f);

    /* Gravity feedforward scaled by 0.7 should barely move J/B (<0.2% / <0.5%). */
    sc.g_scale = 0.7f;
    assert(prbs_isid_init(&scaled, &cfg) == 1);
    run_closed_loop_sim(&scaled, &sc);
    assert(scaled.valid == 1U);
    assert(fabsf(scaled.j_kg_m2 - base.j_kg_m2) / base.j_kg_m2 < 0.002f);
    assert(fabsf(scaled.b_nm_s_rad - base.b_nm_s_rad) / base.b_nm_s_rad < 0.005f);

    /* Gravity feedforward angle offset +2 deg should barely move J/B. */
    sc.g_scale = 1.0f;
    sc.g_offset_deg = 2.0f;
    assert(prbs_isid_init(&offset, &cfg) == 1);
    run_closed_loop_sim(&offset, &sc);
    assert(offset.valid == 1U);
    assert(fabsf(offset.j_kg_m2 - base.j_kg_m2) / base.j_kg_m2 < 0.002f);
    assert(fabsf(offset.b_nm_s_rad - base.b_nm_s_rad) / base.b_nm_s_rad < 0.005f);
}

static void test_coulomb_gyro_check_and_coherence_gate(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    PrbsIsid with_coulomb;
    PrbsIsid attenuated;
    PrbsIsid low_coh;
    SimCase sc = {
        PRBS_ISID_MODE_PITCH, 0.035f, 0.25f, 0.08f, 1.0f, 0.0f, 1.0f, 0.0f, 20600U
    };

    assert(prbs_isid_init(&with_coulomb, &cfg) == 1);
    run_closed_loop_sim(&with_coulomb, &sc);
    assert(with_coulomb.valid == 1U);
    assert(with_coulomb.quality == PRBS_ISID_QUALITY_REVIEW);
    assert(with_coulomb.review_flags == PRBS_ISID_REVIEW_FRF_ERROR);
    assert(with_coulomb.nonparam_coherence_mean > 0.85f);
    /* J stays accurate even with Coulomb friction, while 3-param B inflates. */
    assert(fabsf(with_coulomb.j_kg_m2 - sc.j_true) / sc.j_true < 0.03f);
    assert(with_coulomb.b_nm_s_rad > sc.b_true * 1.4f);
    assert(with_coulomb.coulomb_nm > 0.04f && with_coulomb.coulomb_nm < 0.10f);

    /* Artificially attenuate gyro rate by 0.8x: Stage 2 alpha must catch it. */
    sc.c_true = 0.0f;
    sc.gyro_scale_inject = 0.8f;
    assert(prbs_isid_init(&attenuated, &cfg) == 1);
    run_closed_loop_sim(&attenuated, &sc);
    assert(attenuated.valid == 1U);
    assert(attenuated.quality == PRBS_ISID_QUALITY_REVIEW);
    assert(attenuated.review_flags == PRBS_ISID_REVIEW_GYRO_SCALE);
    assert(fabsf(attenuated.gyro_scale - 0.8f) < 0.02f);
    assert(attenuated.gyro_corr > 0.995f);
    /* Corrected J = measured_J * alpha recovers true inertia closely. */
    assert(fabsf(attenuated.j_kg_m2 * attenuated.gyro_scale - sc.j_true) / sc.j_true < 0.02f);

    /* High gyro noise must be rejected by Stage 2 coherence gate before publishing. */
    cfg.vaf_min_percent = 0.0f;
    cfg.coherence_min = 0.90f;
    cfg.abort_rate_max_rad_s = 60.0f;
    cfg.arm_rate_max_rad_s = 50.0f;
    sc.gyro_scale_inject = 1.0f;
    sc.gyro_noise_amp = 35.0f;
    sc.steps = 20600U;
    assert(prbs_isid_init(&low_coh, &cfg) == 1);
    run_closed_loop_sim(&low_coh, &sc);
    assert(low_coh.run_count == 1U);
    assert(low_coh.valid == 0U);
    assert(low_coh.quality == PRBS_ISID_QUALITY_REJECTED);
    assert(low_coh.published_run == 0U);
    assert(low_coh.fail_reason == (uint8_t)PRBS_ISID_FAIL_LOW_COHERENCE);
}

static void test_advisory_limits_and_missing_data(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_yaw_config();
    PrbsIsid id;
    NonparamId np;
    const uint8_t all_mismatch = PRBS_ISID_REVIEW_FRF_ERROR |
                                 PRBS_ISID_REVIEW_GYRO_SCALE | PRBS_ISID_REVIEW_GYRO_CORR;

    assert(prbs_isid_review_flags(&cfg, 80.0f, 8U, 0.5f, 0.6f) == all_mismatch);
    assert(prbs_isid_review_flags(&cfg, -1.0f, 0U, NAN, NAN) ==
           (PRBS_ISID_REVIEW_FRF_COVERAGE | PRBS_ISID_REVIEW_GYRO_UNAVAILABLE));
    assert(prbs_isid_review_flags(&cfg, 1.0f, 1U, 1.0f, 1.0f) == PRBS_ISID_REVIEW_FRF_COVERAGE);
    assert(nonparam_id_init(&np, 0.04f, 5.08f) == 1);
    nonparam_id_push_window(&np, 1.0f, 0.5f, 0.0f, 0.02f);
    nonparam_id_finalize(&np);
    assert(np.gyro_check_available == 0U);

    cfg.review_scale_tol = 0.25f;
    cfg.review_frf_max_pct = 10.0f;
    cfg.review_corr_min = 0.95f;
    cfg.review_min_bins = 6U;
    cfg.gyro_encoder_sign = -1;
    assert(prbs_isid_review_flags(&cfg, 10.0f, 6U, -0.75f, -0.95f) == 0U);
    assert(prbs_isid_review_flags(&cfg, 10.1f, 5U, -0.75f, -0.94f) ==
           (PRBS_ISID_REVIEW_FRF_ERROR | PRBS_ISID_REVIEW_FRF_COVERAGE | PRBS_ISID_REVIEW_GYRO_CORR));
    cfg.review_corr_min = 1.1f;
    assert(prbs_isid_init(&id, &cfg) == 0);
    cfg.review_corr_min = NAN;
    assert(prbs_isid_init(&id, &cfg) == 0);
    cfg.review_corr_min = 0.0f;
    assert(prbs_isid_init(&id, &cfg) == 1 && id.config.review_corr_min > 0.0f);
    cfg.gyro_encoder_sign = 2;
    assert(prbs_isid_init(&id, &cfg) == 0);
}

static void test_prior_publication_on_failure(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_yaw_config();
    PrbsIsid id;
    SimCase sc = {
        PRBS_ISID_MODE_YAW, 0.038f, 0.24f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 20600U
    };
    float first_j;
    assert(prbs_isid_init(&id, &cfg) == 1);
    assert(id.quality == PRBS_ISID_QUALITY_PENDING && id.published_run == 0U);
    run_closed_loop_sim(&id, &sc);
    assert(id.published_run == 1U && id.quality == PRBS_ISID_QUALITY_OK);
    first_j = id.j_kg_m2;
    /* Complete a second run with no motion and no encoder data. */
    for (uint32_t k = 0U; k < 21000U && id.run_count < 2U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 0.0f, DT_S);
    }
    assert(id.run_count == 2U && id.valid == 0U);
    assert(id.quality == PRBS_ISID_QUALITY_REJECTED);
    assert(id.review_flags == (PRBS_ISID_REVIEW_FRF_COVERAGE | PRBS_ISID_REVIEW_GYRO_UNAVAILABLE));
    assert(id.published_run == 1U && id.j_kg_m2 == first_j && id.j_live == 0.0f);
}

static void test_yaw_mode_rearm_abort_and_safety_gates(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_yaw_config();
    PrbsIsid id;
    SimCase sc = {
        PRBS_ISID_MODE_YAW, 0.038f, 0.24f, 0.0f, 1.0f, 0.0f, 1.0f, 0.0f, 55000U
    };
    uint16_t k;

    assert(prbs_isid_init(&id, &cfg) == 1);
    run_closed_loop_sim(&id, &sc);
    assert(id.run_count >= 2U);
    assert(id.valid == 1U);
    assert(id.quality == PRBS_ISID_QUALITY_PENDING);
    assert(id.nonparam_coherence_mean > 0.98f);
    assert(id.frf_match_err_pct >= 0.0f && id.frf_match_err_pct < 6.0f);
    assert(fabsf(id.j_kg_m2 - sc.j_true) / sc.j_true < 0.015f);
    assert(fabsf(id.b_nm_s_rad - sc.b_true) / sc.b_true < 0.03f);

    /* Explicit abort stops run and enters WAIT. */
    prbs_isid_abort(&id);
    assert(id.quality == PRBS_ISID_QUALITY_ABORTED && id.published_run == 2U);
    assert(prbs_isid_active(&id) == 0);
    assert(id.state == (uint8_t)PRBS_ISID_STATE_WAIT);

    /* Yaw rearm requires enable 0 -> 1. */
    prbs_isid_set_enable(&id, 0U);
    for (k = 0U; k < 5U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    }
    assert(id.state == (uint8_t)PRBS_ISID_STATE_WAIT);
    prbs_isid_set_enable(&id, 1U);
    for (k = 0U; k < 210U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    }
    assert(prbs_isid_active(&id) == 1);

    /* Exceeding Yaw travel limit (> 60 deg) immediately aborts. */
    (void)prbs_isid_apply(&id, 0.0f, 71.0f, 0.0f);
    assert(prbs_isid_active(&id) == 0);
    assert(id.state == (uint8_t)PRBS_ISID_STATE_WAIT);
    assert(id.valid == 0U);

    /* Step-gap timeout (> max_step_s) aborts an active run. */
    prbs_isid_set_enable(&id, 0U);
    prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    prbs_isid_set_enable(&id, 1U);
    for (k = 0U; k < 210U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    }
    assert(prbs_isid_active(&id) == 1);
    prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, 0.025f);
    assert(prbs_isid_active(&id) == 0);
    assert(id.valid == 0U);

    /* Non-finite input must not corrupt state or leave excitation active. */
    prbs_isid_set_enable(&id, 0U);
    prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    prbs_isid_set_enable(&id, 1U);
    for (k = 0U; k < 210U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    }
    assert(prbs_isid_active(&id) == 1);
    assert(prbs_isid_apply(&id, NAN, 10.0f, 0.0f) == 0.0f);
    assert(prbs_isid_active(&id) == 0);
}

int main(void)
{
    test_stage1_prbs_excitation();
    test_stage2_nonparametric_standalone_and_noise();
    test_stage3_parametric_standalone();
    test_config_validation_and_disabled_passthrough();
    test_pitch_3stage_pipeline_and_gravity_ff_invariance();
    test_coulomb_gyro_check_and_coherence_gate();
    test_advisory_limits_and_missing_data();
    test_prior_publication_on_failure();
    test_yaw_mode_rearm_abort_and_safety_gates();
    printf("PASS: test_prbs_isid (all 9 3-stage test suites passed)\n");
    return 0;
}
