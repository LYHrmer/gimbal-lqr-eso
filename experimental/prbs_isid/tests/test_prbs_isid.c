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

typedef struct {
    int mode;
    float j_true;
    float b_true;
    float c_true;
    float g_scale;
    float g_offset_deg;
    float gyro_scale_inject;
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

        omega += (tau_cmd - sc->b_true * omega - friction + g_true) / sc->j_true * DT_S;
        theta += omega * DT_S;

        prbs_isid_update(id, tau_cmd, omega * sc->gyro_scale_inject, theta_deg, DT_S);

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

static void test_config_validation_and_disabled_passthrough(void)
{
    PrbsIsid id;
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();

    assert(prbs_isid_init(NULL, &cfg) == 0);
    assert(prbs_isid_init(&id, NULL) == 0);

    cfg.j_min_kg_m2 = -0.01f;
    assert(prbs_isid_init(&id, &cfg) == 0);

    cfg = prbs_isid_default_pitch_config();
    cfg.mode = (uint8_t)PRBS_ISID_MODE_DISABLED;
    assert(prbs_isid_init(&id, &cfg) == 1);
    assert(prbs_isid_active(&id) == 0);
    assert(fabsf(prbs_isid_apply(&id, 1.23f, 10.0f, 0.1f) - 1.23f) < 1e-6f);
    prbs_isid_update(&id, 1.23f, 0.0f, 10.0f, DT_S);
    assert(id.run_count == 0U);
}

static void test_pitch_recovery_and_gravity_ff_invariance(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    PrbsIsid base;
    PrbsIsid scaled;
    PrbsIsid offset;
    SimCase sc = {
        PRBS_ISID_MODE_PITCH, 0.035f, 0.25f, 0.0f, 1.0f, 0.0f, 1.0f, 30000U
    };

    assert(prbs_isid_init(&base, &cfg) == 1);
    run_closed_loop_sim(&base, &sc);
    assert(base.run_count >= 1U);
    assert(base.valid == 1U);
    assert(base.fail_reason == (uint8_t)PRBS_ISID_FAIL_NONE);
    assert(base.fit_n >= 500U);
    assert(base.vaf_percent > 99.0f);
    assert(fabsf(base.j_kg_m2 - sc.j_true) / sc.j_true < 0.015f);
    assert(fabsf(base.b_nm_s_rad - sc.b_true) / sc.b_true < 0.025f);
    assert(fabsf(base.gyro_scale - 1.0f) < 0.02f);
    assert(base.gyro_corr > 0.995f);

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

static void test_coulomb_friction_and_gyro_attenuation_self_check(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    PrbsIsid with_coulomb;
    PrbsIsid attenuated;
    SimCase sc = {
        PRBS_ISID_MODE_PITCH, 0.035f, 0.25f, 0.08f, 1.0f, 0.0f, 1.0f, 30000U
    };

    assert(prbs_isid_init(&with_coulomb, &cfg) == 1);
    run_closed_loop_sim(&with_coulomb, &sc);
    assert(with_coulomb.valid == 1U);
    /* J stays accurate even with Coulomb friction, while 3-param B inflates. */
    assert(fabsf(with_coulomb.j_kg_m2 - sc.j_true) / sc.j_true < 0.03f);
    assert(with_coulomb.b_nm_s_rad > sc.b_true * 1.4f);
    assert(with_coulomb.coulomb_nm > 0.04f && with_coulomb.coulomb_nm < 0.10f);

    /* Artificially attenuate gyro rate by 0.8x: self-check alpha must catch it. */
    sc.c_true = 0.0f;
    sc.gyro_scale_inject = 0.8f;
    assert(prbs_isid_init(&attenuated, &cfg) == 1);
    run_closed_loop_sim(&attenuated, &sc);
    assert(attenuated.valid == 1U);
    assert(fabsf(attenuated.gyro_scale - 0.8f) < 0.02f);
    assert(attenuated.gyro_corr > 0.995f);
    /* Corrected J = measured_J * alpha recovers true inertia closely. */
    assert(fabsf(attenuated.j_kg_m2 * attenuated.gyro_scale - sc.j_true) / sc.j_true < 0.02f);
}

static void test_yaw_mode_rearm_abort_and_safety_gates(void)
{
    PrbsIsidConfig cfg = prbs_isid_default_yaw_config();
    PrbsIsid id;
    SimCase sc = {
        PRBS_ISID_MODE_YAW, 0.038f, 0.24f, 0.0f, 1.0f, 0.0f, 1.0f, 55000U
    };
    uint16_t k;

    assert(prbs_isid_init(&id, &cfg) == 1);
    run_closed_loop_sim(&id, &sc);
    assert(id.run_count >= 2U);
    assert(id.valid == 1U);
    assert(fabsf(id.j_kg_m2 - sc.j_true) / sc.j_true < 0.015f);
    assert(fabsf(id.b_nm_s_rad - sc.b_true) / sc.b_true < 0.025f);

    /* Explicit abort stops run and enters WAIT. */
    prbs_isid_abort(&id);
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
    test_config_validation_and_disabled_passthrough();
    test_pitch_recovery_and_gravity_ff_invariance();
    test_coulomb_friction_and_gyro_attenuation_self_check();
    test_yaw_mode_rearm_abort_and_safety_gates();
    printf("PASS: test_prbs_isid (all 4 test suites passed)\n");
    return 0;
}
