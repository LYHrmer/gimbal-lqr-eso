#include "prbs_isid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

#define PRBS_LFSR_SEED 0x7FU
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

static int config_valid(const PrbsIsidConfig *cfg)
{
    if (cfg == NULL) {
        return 0;
    }
    if (cfg->mode > (uint8_t)PRBS_ISID_MODE_YAW) {
        return 0;
    }
    if (!isfinite(cfg->window_s) || cfg->window_s <= 0.0f ||
        !isfinite(cfg->max_step_s) || cfg->max_step_s <= 0.0f ||
        cfg->max_step_s > cfg->window_s ||
        cfg->prbs_half_clocks == 0U || cfg->prbs_cycles == 0U ||
        !isfinite(cfg->start_min_deg) || !isfinite(cfg->start_max_deg) ||
        !isfinite(cfg->abort_min_deg) || !isfinite(cfg->abort_max_deg) ||
        !isfinite(cfg->yaw_travel_max_deg) || cfg->yaw_travel_max_deg <= 0.0f ||
        !isfinite(cfg->arm_rate_max_rad_s) || cfg->arm_rate_max_rad_s <= 0.0f ||
        !isfinite(cfg->abort_rate_max_rad_s) ||
        cfg->abort_rate_max_rad_s <= cfg->arm_rate_max_rad_s ||
        cfg->arm_hold_cycles == 0U ||
        !isfinite(cfg->torque_limit_nm) || cfg->torque_limit_nm <= 0.0f ||
        !isfinite(cfg->loop_reaction_reserve_nm) ||
        cfg->loop_reaction_reserve_nm < 0.0f ||
        !isfinite(cfg->prbs_amp_min_nm) || !isfinite(cfg->prbs_amp_max_nm) ||
        cfg->prbs_amp_min_nm <= 0.0f ||
        cfg->prbs_amp_min_nm > cfg->prbs_amp_max_nm ||
        cfg->prbs_amp_max_nm > cfg->torque_limit_nm ||
        !isfinite(cfg->j_min_kg_m2) || !isfinite(cfg->j_max_kg_m2) ||
        cfg->j_min_kg_m2 <= 0.0f || cfg->j_min_kg_m2 >= cfg->j_max_kg_m2 ||
        !isfinite(cfg->b_min_nm_s_rad) || !isfinite(cfg->b_max_nm_s_rad) ||
        cfg->b_min_nm_s_rad < 0.0f || cfg->b_min_nm_s_rad >= cfg->b_max_nm_s_rad ||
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
    if ((uint32_t)cfg->prbs_half_clocks * 2U * (uint32_t)cfg->prbs_cycles > 65535U) {
        return 0;
    }
    return 1;
}

static uint16_t prbs_period_clocks(const PrbsIsidConfig *cfg)
{
    return (uint16_t)(cfg->prbs_half_clocks * 2U);
}

static uint16_t prbs_run_clocks(const PrbsIsidConfig *cfg)
{
    return (uint16_t)(prbs_period_clocks(cfg) * cfg->prbs_cycles);
}

static float amp_budget(const PrbsIsidConfig *cfg, float known_torque_nm)
{
    const float known_abs = isfinite(known_torque_nm) ? fabsf(known_torque_nm) : 0.0f;
    const float raw_amp =
        0.6f * (cfg->torque_limit_nm - known_abs - cfg->loop_reaction_reserve_nm);
    return clampf_range(raw_amp, cfg->prbs_amp_min_nm, cfg->prbs_amp_max_nm);
}

static void window_reset(PrbsIsid *id, float torque, float velocity, float enc_rad)
{
    id->seeded = 1U;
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

static void fit_reset(PrbsIsid *id)
{
    uint32_t i;
    uint32_t j;
    id->sat_windows = 0U;
    id->all_windows = 0U;
    for (i = 0U; i < 4U; ++i) {
        id->fit_nx[i] = 0.0;
        id->fit_nxy[i] = 0.0;
        for (j = 0U; j < 4U; ++j) {
            id->fit_nxx[i][j] = 0.0;
        }
    }
    id->fit_ny = 0.0;
    id->fit_nyy = 0.0;
    id->fit_count = 0U;
    id->fit_enc2 = 0.0;
    id->fit_enc_gyro = 0.0;
    id->fit_gyro2 = 0.0;
}

static void fit_push(PrbsIsid *id, float delta_omega, float omega_dt,
                     float sign_dt, float window_t, float torque_dt, float enc_dt)
{
    const double p[4] = {
        (double)delta_omega,
        (double)omega_dt,
        (double)sign_dt,
        (double)window_t
    };
    const double y = (double)torque_dt;
    uint32_t i;
    uint32_t j;

    for (i = 0U; i < 4U; ++i) {
        id->fit_nx[i] += p[i];
        id->fit_nxy[i] += p[i] * y;
        for (j = 0U; j < 4U; ++j) {
            id->fit_nxx[i][j] += p[i] * p[j];
        }
    }
    id->fit_ny += y;
    id->fit_nyy += y * y;
    id->fit_enc2 += (double)enc_dt * (double)enc_dt;
    id->fit_enc_gyro += (double)enc_dt * (double)omega_dt;
    id->fit_gyro2 += (double)omega_dt * (double)omega_dt;
    id->fit_count++;
}

static void solve_gyro_scale(PrbsIsid *id)
{
    double den;
    if (id->fit_enc2 > 1e-18) {
        id->gyro_scale = (float)(id->fit_enc_gyro / id->fit_enc2);
    } else {
        id->gyro_scale = 0.0f;
    }
    den = sqrt(id->fit_enc2 * id->fit_gyro2);
    id->gyro_corr = (den > 1e-18) ? (float)(id->fit_enc_gyro / den) : 0.0f;
}

static int solve_three(const PrbsIsid *id, double *j_out, double *b_out,
                       double *d_out, double *vaf_out)
{
    double n;
    double mx0;
    double mx1;
    double m_t;
    double my;
    double c00;
    double c01;
    double c11;
    double r0;
    double r1;
    double det;
    double jd;
    double bd;
    double dd;
    double theta[4];
    double theta_sxy = 0.0;
    double theta_sxx_theta = 0.0;
    double sse;
    double sst;
    uint32_t i;
    uint32_t j;

    if (id->fit_count < id->config.min_fit_windows) {
        return 0;
    }
    n = (double)id->fit_count;
    mx0 = id->fit_nx[0] / n;
    mx1 = id->fit_nx[1] / n;
    m_t = id->fit_nx[3] / n;
    my = id->fit_ny / n;

    c00 = id->fit_nxx[0][0] - n * mx0 * mx0;
    c01 = id->fit_nxx[0][1] - n * mx0 * mx1;
    c11 = id->fit_nxx[1][1] - n * mx1 * mx1;
    r0 = id->fit_nxy[0] - n * mx0 * my;
    r1 = id->fit_nxy[1] - n * mx1 * my;
    det = c00 * c11 - c01 * c01;
    if (!isfinite(det) || fabs(det) < 1e-18) {
        return 0;
    }

    jd = (c11 * r0 - c01 * r1) / det;
    bd = (c00 * r1 - c01 * r0) / det;
    dd = (fabs(m_t) > 1e-9) ? ((my - jd * mx0 - bd * mx1) / m_t) : 0.0;
    if (!isfinite(jd) || !isfinite(bd) || !isfinite(dd)) {
        return 0;
    }

    theta[0] = jd;
    theta[1] = bd;
    theta[2] = 0.0;
    theta[3] = dd;
    for (i = 0U; i < 4U; ++i) {
        theta_sxy += theta[i] * id->fit_nxy[i];
        for (j = 0U; j < 4U; ++j) {
            theta_sxx_theta += theta[i] * theta[j] * id->fit_nxx[i][j];
        }
    }
    sse = id->fit_nyy - 2.0 * theta_sxy + theta_sxx_theta;
    sst = id->fit_nyy - n * my * my;
    *vaf_out = (sst > 1e-18) ? (100.0 * (1.0 - sse / sst)) : 0.0;
    *j_out = jd;
    *b_out = bd;
    *d_out = dd;
    return isfinite(*vaf_out) ? 1 : 0;
}

static int solve_3x3(double a[3][3], const double b[3], double x[3])
{
    double rhs[3] = {b[0], b[1], b[2]};
    uint32_t col;
    uint32_t row;
    uint32_t k;

    for (col = 0U; col < 3U; ++col) {
        uint32_t piv = col;
        double diag;
        for (row = col + 1U; row < 3U; ++row) {
            if (fabs(a[row][col]) > fabs(a[piv][col])) {
                piv = row;
            }
        }
        if (!isfinite(a[piv][col]) || fabs(a[piv][col]) < 1e-30) {
            return 0;
        }
        if (piv != col) {
            double tmp;
            for (k = 0U; k < 3U; ++k) {
                tmp = a[col][k];
                a[col][k] = a[piv][k];
                a[piv][k] = tmp;
            }
            tmp = rhs[col];
            rhs[col] = rhs[piv];
            rhs[piv] = tmp;
        }
        diag = a[col][col];
        for (k = col; k < 3U; ++k) {
            a[col][k] /= diag;
        }
        rhs[col] /= diag;
        for (row = 0U; row < 3U; ++row) {
            double factor;
            if (row == col) {
                continue;
            }
            factor = a[row][col];
            if (factor == 0.0) {
                continue;
            }
            for (k = col; k < 3U; ++k) {
                a[row][k] -= factor * a[col][k];
            }
            rhs[row] -= factor * rhs[col];
        }
    }
    for (k = 0U; k < 3U; ++k) {
        if (!isfinite(rhs[k])) {
            return 0;
        }
        x[k] = rhs[k];
    }
    return 1;
}

static int solve_four(const PrbsIsid *id, float *j_out, float *b_out,
                      float *c_out, float *d_out, float *vaf_out)
{
    double n;
    double mx[4];
    double my;
    double c[3][3];
    double r[3];
    double sol[3] = {0.0, 0.0, 0.0};
    double jd;
    double bd;
    double cd;
    double dd;
    double theta[4];
    double theta_sxy = 0.0;
    double theta_sxx_theta = 0.0;
    double sse;
    double sst;
    double vaf;
    uint32_t i;
    uint32_t j;

    if (id->fit_count < id->config.min_fit_windows) {
        return 0;
    }
    n = (double)id->fit_count;
    for (i = 0U; i < 4U; ++i) {
        mx[i] = id->fit_nx[i] / n;
    }
    my = id->fit_ny / n;

    for (i = 0U; i < 3U; ++i) {
        for (j = 0U; j < 3U; ++j) {
            c[i][j] = id->fit_nxx[i][j] - n * mx[i] * mx[j];
        }
        r[i] = id->fit_nxy[i] - n * mx[i] * my;
    }
    if (!solve_3x3(c, r, sol)) {
        return 0;
    }
    jd = sol[0];
    bd = sol[1];
    cd = sol[2];
    dd = (fabs(mx[3]) > 1e-9)
             ? ((my - jd * mx[0] - bd * mx[1] - cd * mx[2]) / mx[3])
             : 0.0;

    theta[0] = jd;
    theta[1] = bd;
    theta[2] = cd;
    theta[3] = dd;
    for (i = 0U; i < 4U; ++i) {
        theta_sxy += theta[i] * id->fit_nxy[i];
        for (j = 0U; j < 4U; ++j) {
            theta_sxx_theta += theta[i] * theta[j] * id->fit_nxx[i][j];
        }
    }
    sse = id->fit_nyy - 2.0 * theta_sxy + theta_sxx_theta;
    sst = id->fit_nyy - n * my * my;
    vaf = (sst > 1e-18) ? (100.0 * (1.0 - sse / sst)) : 0.0;
    if (!isfinite(dd) || !isfinite(vaf)) {
        return 0;
    }

    *j_out = (float)jd;
    *b_out = (float)bd;
    *c_out = (float)cd;
    *d_out = (float)dd;
    *vaf_out = (float)vaf;
    return 1;
}

static void run_stop(PrbsIsid *id)
{
    id->state = (uint8_t)PRBS_ISID_STATE_WAIT;
    id->prbs_nm = 0.0f;
    id->run_clocks = 0U;
    id->prbs_clk = 0U;
    id->lfsr = PRBS_LFSR_SEED;
    id->seeded = 0U;
    id->arm_hold = 0U;
}

static void run_start(PrbsIsid *id)
{
    fit_reset(id);
    id->run_clocks = 0U;
    id->prbs_clk = 0U;
    id->lfsr = PRBS_LFSR_SEED;
    id->prbs_amp = amp_budget(&id->config, id->cur_known_nm);
    id->prbs_nm = 0.0f;
    id->seeded = 0U;
    id->start_angle_deg = id->cur_angle_deg;
    id->state = (uint8_t)PRBS_ISID_STATE_RUN;
}

static void run_finish(PrbsIsid *id)
{
    float sat_pct;
    double j3 = 0.0;
    double b3 = 0.0;
    double d3 = 0.0;
    double vaf3 = 0.0;
    float j4 = 0.0f;
    float b4 = 0.0f;
    float c4 = 0.0f;
    float d4 = 0.0f;
    float vaf4 = 0.0f;
    int solved;
    int solved4;
    int ok;

    solve_gyro_scale(id);
    sat_pct = (id->all_windows > 0U)
                  ? (100.0f * (float)id->sat_windows / (float)id->all_windows)
                  : 100.0f;

    solved = solve_three(id, &j3, &b3, &d3, &vaf3);
    solved4 = solve_four(id, &j4, &b4, &c4, &d4, &vaf4);
    id->coulomb_nm = solved4 ? c4 : 0.0f;
    id->vaf_c4_percent = solved4 ? vaf4 : 0.0f;
    id->sat_pct = (uint8_t)clampf_range(sat_pct + 0.5f, 0.0f, 100.0f);
    id->vaf_percent = solved ? (float)vaf3 : 0.0f;
    id->fit_n = (uint16_t)((id->fit_count > 65535U) ? 65535U : id->fit_count);

    ok = solved &&
         (vaf3 >= (double)id->config.vaf_min_percent) &&
         (j3 > (double)id->config.j_min_kg_m2) &&
         (j3 < (double)id->config.j_max_kg_m2) &&
         (b3 > (double)id->config.b_min_nm_s_rad) &&
         (b3 < (double)id->config.b_max_nm_s_rad) &&
         (sat_pct <= 100.0f * id->config.sat_frac_max);

    if (!solved) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_INSUFFICIENT_OR_SINGULAR;
    } else if (vaf3 < (double)id->config.vaf_min_percent) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_LOW_VAF;
    } else if (!(j3 > (double)id->config.j_min_kg_m2 &&
                 j3 < (double)id->config.j_max_kg_m2)) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_INERTIA_BOUNDS;
    } else if (!(b3 > (double)id->config.b_min_nm_s_rad &&
                 b3 < (double)id->config.b_max_nm_s_rad)) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_DAMPING_BOUNDS;
    } else if (sat_pct > 100.0f * id->config.sat_frac_max) {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_SATURATION;
    } else {
        id->fail_reason = (uint8_t)PRBS_ISID_FAIL_NONE;
    }

    if (ok) {
        id->j_kg_m2 = (float)j3;
        id->b_nm_s_rad = (float)b3;
        id->bias_nm = (float)d3;
        id->valid = 1U;
    } else {
        id->valid = 0U;
    }
    if (id->run_count != UINT16_MAX) {
        id->run_count++;
    }
    run_stop(id);
}

static void prbs_advance(PrbsIsid *id)
{
    const uint16_t total = prbs_run_clocks(&id->config);
    const uint16_t period = prbs_period_clocks(&id->config);
    float scale = 1.0f;
    float s;
    float sign;
    uint8_t fb;

    if (id->config.ramp_clocks > 0U) {
        if (id->run_clocks < id->config.ramp_clocks) {
            scale = (float)id->run_clocks / (float)id->config.ramp_clocks;
        } else if ((uint32_t)id->run_clocks + (uint32_t)id->config.ramp_clocks >=
                   (uint32_t)total) {
            const uint16_t rem =
                (id->run_clocks < total) ? (uint16_t)(total - 1U - id->run_clocks) : 0U;
            scale = (float)rem / (float)id->config.ramp_clocks;
        }
    }
    s = ((id->lfsr & 0x40U) != 0U) ? 1.0f : -1.0f;
    sign = (id->prbs_clk < id->config.prbs_half_clocks) ? s : -s;
    id->prbs_nm = id->prbs_amp * scale * sign;

    fb = (uint8_t)(((id->lfsr >> 6U) ^ (id->lfsr >> 5U)) & 0x01U);
    id->lfsr = (uint8_t)((((uint32_t)id->lfsr << 1U) | (uint32_t)fb) & 0x7FU);
    id->prbs_clk++;
    if (id->prbs_clk >= period) {
        id->prbs_clk = 0U;
        id->lfsr = PRBS_LFSR_SEED;
    } else if (id->prbs_clk == id->config.prbs_half_clocks) {
        id->lfsr = PRBS_LFSR_SEED;
    }
    id->run_clocks++;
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
            run_stop(id);
            id->valid = 0U;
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
            run_stop(id);
            id->valid = 0U;
        } else if (id->run_clocks >= prbs_run_clocks(&id->config)) {
            run_finish(id);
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
    cfg.sat_frac_max = 0.05f;
    cfg.min_fit_windows = 100U;
    cfg.vaf_min_percent = 80.0f;
    cfg.sign_eps_rad_s = 0.02f;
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
    if (id == NULL) {
        return 0;
    }
    if (!config_valid(config)) {
        memset(id, 0, sizeof(*id));
        return 0;
    }
    copy = *config;
    memset(id, 0, sizeof(*id));
    id->config = copy;
    id->enable = 1U;
    id->state = (uint8_t)PRBS_ISID_STATE_IDLE;
    id->lfsr = PRBS_LFSR_SEED;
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
        run_stop(id);
        id->valid = 0U;
    }
    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN &&
        angle_outside_abort_band(id, angle_deg)) {
        run_stop(id);
        id->valid = 0U;
    }
    if (id->state != (uint8_t)PRBS_ISID_STATE_RUN) {
        id->prbs_nm = 0.0f;
        return torque_nm;
    }
    if (!isfinite(torque_nm)) {
        run_stop(id);
        id->valid = 0U;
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
    id->sum_enc_rad += enc_rad - id->last_enc_rad;
    id->window_time += dt_s;

    id->last_torque = torque_nm;
    id->last_velocity = gyro_rad_s;
    id->last_sign = sign_now;
    id->last_enc_rad = enc_rad;

    gate_step(id, gyro_rad_s);

    if (id->window_time < id->config.window_s) {
        return;
    }

    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        const float sat_thresh = 0.98f * id->config.torque_limit_nm;
        const int saturated = (torque_nm >= sat_thresh) || (torque_nm <= -sat_thresh);
        if (id->all_windows != UINT16_MAX) {
            id->all_windows++;
        }
        if (saturated) {
            if (id->sat_windows != UINT16_MAX) {
                id->sat_windows++;
            }
        } else {
            double j3 = 0.0;
            double b3 = 0.0;
            double d3 = 0.0;
            double vaf3 = 0.0;
            float j4 = 0.0f;
            float b4 = 0.0f;
            float c4 = 0.0f;
            float d4 = 0.0f;
            float vaf4 = 0.0f;

            fit_push(id, id->sum_delta_velocity, id->sum_velocity_dt,
                     id->sum_sign_dt, id->window_time, id->sum_torque_dt,
                     id->sum_enc_rad);
            solve_gyro_scale(id);
            if (solve_three(id, &j3, &b3, &d3, &vaf3)) {
                id->j_live = (float)j3;
                id->b_live = (float)b3;
                id->bias_live = (float)d3;
                id->vaf_live = (float)vaf3;
            }
            if (solve_four(id, &j4, &b4, &c4, &d4, &vaf4)) {
                id->coulomb_live = c4;
            }
        }
        prbs_advance(id);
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

void prbs_isid_abort(PrbsIsid *id)
{
    if (id == NULL || id->initialized != 1U) {
        return;
    }
    if (id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        run_stop(id);
        id->valid = 0U;
    }
}

void prbs_isid_set_enable(PrbsIsid *id, uint8_t enable)
{
    if (id == NULL || id->initialized != 1U) {
        return;
    }
    id->enable = (enable != 0U) ? 1U : 0U;
    if (id->enable == 0U && id->state == (uint8_t)PRBS_ISID_STATE_RUN) {
        run_stop(id);
        id->valid = 0U;
    }
    if (id->enable == 0U &&
        id->config.mode == (uint8_t)PRBS_ISID_MODE_YAW &&
        id->state == (uint8_t)PRBS_ISID_STATE_WAIT) {
        id->yaw_rearm_disabled = 1U;
    }
}
