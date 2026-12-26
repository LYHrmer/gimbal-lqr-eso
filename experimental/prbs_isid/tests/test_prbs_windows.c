#include "prbs_isid.h"

#include <assert.h>
#include <stddef.h>

#define DT_S 0.001f
#define RAD_TO_DEG 57.29577951308232f

static void test_saturation_any_tick_and_shared_endpoint(void)
{
    PrbsIsid id;
    PrbsIsidConfig cfg = prbs_isid_default_pitch_config();
    uint32_t k;

    cfg.arm_hold_cycles = 1U;
    assert(prbs_isid_init(&id, &cfg) == 1);
    for (k = 0U; k < 2U; ++k) {
        (void)prbs_isid_apply(&id, 0.0f, 10.0f, 0.0f);
        prbs_isid_update(&id, 0.0f, 0.0f, 10.0f, DT_S);
    }
    assert(prbs_isid_active(&id) == 1);
    for (k = 1U; k <= 200U; ++k) {
        /* Tick 5 belongs to window 1. Tick 120 is used by both trapezoids
         * at the boundary of windows 3 and 4. Windows 2 and 5 stay clean. */
        const float torque = (k == 5U) ? -cfg.torque_limit_nm :
                             (k == 120U) ? 0.98f * cfg.torque_limit_nm : 0.0f;
        prbs_isid_update(&id, torque, 0.0f, 10.0f, DT_S);
        if (k == 80U) {
            assert(id.sat_windows == 1U);
            assert(id.stage3_param.count == 1U);
        }
    }
    assert(id.all_windows == 5U);
    assert(id.sat_windows == 3U);
    assert(id.stage3_param.count == 2U);
}

/* A linear Yaw plant, with optional one-tick clipping inside the first window. */
static void simulate_attempt(PrbsIsid *id, float encoder_scale, int clip)
{
    const uint16_t previous_runs = id->run_count;
    float theta = 0.0f;
    float omega = 0.0f;
    unsigned active_ticks = 0U;
    unsigned k;

    prbs_isid_set_enable(id, 0U);
    prbs_isid_set_enable(id, 1U);
    for (k = 0U; k < 21000U; ++k) {
        const float angle_deg = theta * RAD_TO_DEG;
        float cmd = -20.0f * theta - 1.30f * omega;
        float torque;
        if (prbs_isid_active(id)) {
            assert(!prbs_isid_model_ready(id));
            ++active_ticks;
            if (clip && active_ticks == 5U) {
                cmd = 2.0f * id->config.torque_limit_nm;
            }
        }
        torque = prbs_isid_apply(id, cmd, angle_deg, 0.0f);
        omega += (torque - 0.24f * omega) / 0.038f * DT_S;
        theta += omega * DT_S;
        prbs_isid_update(id, torque, omega, encoder_scale * angle_deg, DT_S);
        if (id->run_count != previous_runs) {
            return;
        }
    }
    assert(0 && "attempt failed to complete");
}

static void test_latest_model_and_saturation_gate(void)
{
    PrbsIsid id;
    PrbsIsidConfig cfg = prbs_isid_default_yaw_config();
    cfg.sat_frac_max = 0.0f;
    assert(!prbs_isid_model_ready(NULL));
    assert(prbs_isid_init(&id, &cfg));
    assert(!prbs_isid_model_ready(&id));

    simulate_attempt(&id, 1.0f, 0);
    assert(prbs_isid_model_ready(&id));
    assert(id.frf_comparison.count == NONPARAM_NUM_FREQS);
    assert(id.fit_n == 508U);
    const float fit_j = id.j_kg_m2;
    const float fit_b = id.b_nm_s_rad;

    simulate_attempt(&id, 1.0f, 1);
    assert(!prbs_isid_model_ready(&id));
    assert(id.sat_windows == 1U && id.fit_n == 507U);
    assert(id.sat_pct == 0U); /* 1/508 rounds to 0% only for display. */
    assert(id.valid == 0U && id.fail_reason == PRBS_ISID_FAIL_SATURATION);
    assert(id.quality == PRBS_ISID_QUALITY_REJECTED);

    /* Missing encoder evidence affects the strict review alone. */
    simulate_attempt(&id, 0.0f, 0);
    assert(!prbs_isid_model_ready(&id));
    assert(id.valid && id.quality == PRBS_ISID_QUALITY_REVIEW);
    assert(id.review_flags == PRBS_ISID_REVIEW_GYRO_UNAVAILABLE);
    assert(id.published_run == id.run_count && id.fail_reason == PRBS_ISID_FAIL_NONE);
    assert(id.j_kg_m2 == fit_j && id.b_nm_s_rad == fit_b);

    simulate_attempt(&id, -1.0f, 0);
    assert(!prbs_isid_model_ready(&id));
    assert(id.valid && id.quality == PRBS_ISID_QUALITY_REVIEW);
    assert(id.review_flags == (PRBS_ISID_REVIEW_GYRO_SCALE | PRBS_ISID_REVIEW_GYRO_CORR));

    simulate_attempt(&id, 1.0f, 0);
    assert(prbs_isid_model_ready(&id));
    prbs_isid_set_enable(&id, 0U);
    prbs_isid_set_enable(&id, 1U);
    prbs_isid_update(&id, 0.0f, 0.0f, 0.0f, DT_S);
    assert(!prbs_isid_model_ready(&id));
    for (unsigned k = 0U; k <= cfg.arm_hold_cycles; ++k) {
        prbs_isid_update(&id, 0.0f, 0.0f, 0.0f, DT_S);
    }
    assert(prbs_isid_active(&id));
    prbs_isid_abort(&id);
    assert(id.quality == PRBS_ISID_QUALITY_ABORTED);
    assert(!prbs_isid_model_ready(&id));

    /* With the encoder direction accounted for, a stricter FRF limit alone
     * must still prevent a high-VAF fit becoming a tuning candidate. */
    cfg.gyro_encoder_sign = -1;
    cfg.review_frf_max_pct = 1.0f;
    assert(prbs_isid_init(&id, &cfg));
    simulate_attempt(&id, -1.0f, 0);
    assert(id.valid && id.vaf_percent > 99.0f);
    assert(id.review_flags == PRBS_ISID_REVIEW_FRF_ERROR);
    assert(!prbs_isid_model_ready(&id));
}

int main(void)
{
    test_saturation_any_tick_and_shared_endpoint();
    test_latest_model_and_saturation_gate();
    return 0;
}
