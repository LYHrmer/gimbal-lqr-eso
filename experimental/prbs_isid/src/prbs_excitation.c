#include "prbs_excitation.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

#define PRBS_LFSR_SEED 0x7FU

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

PrbsExcitationConfig prbs_excitation_default_config(void)
{
    PrbsExcitationConfig cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.half_clocks = 127U;
    cfg.cycles = 2U;
    cfg.ramp_clocks = 10U;
    cfg.torque_limit_nm = 2.2f;
    cfg.loop_reaction_reserve_nm = 0.6f;
    cfg.amp_min_nm = 0.10f;
    cfg.amp_max_nm = 0.70f;
    return cfg;
}

int prbs_excitation_config_valid(const PrbsExcitationConfig *cfg)
{
    if (cfg == NULL) {
        return 0;
    }
    if (cfg->half_clocks == 0U || cfg->cycles == 0U ||
        !isfinite(cfg->torque_limit_nm) || cfg->torque_limit_nm <= 0.0f ||
        !isfinite(cfg->loop_reaction_reserve_nm) ||
        cfg->loop_reaction_reserve_nm < 0.0f ||
        !isfinite(cfg->amp_min_nm) || !isfinite(cfg->amp_max_nm) ||
        cfg->amp_min_nm <= 0.0f || cfg->amp_min_nm > cfg->amp_max_nm ||
        cfg->amp_max_nm > cfg->torque_limit_nm) {
        return 0;
    }
    /* Two uint16_t factors fit in uint32_t. Doubling first can overflow. */
    if ((uint32_t)cfg->half_clocks * cfg->cycles > UINT16_MAX / 2U) {
        return 0;
    }
    return 1;
}

float prbs_excitation_amp_budget(const PrbsExcitationConfig *cfg,
                                 float known_torque_nm)
{
    float known_abs;
    float raw_amp;
    if (!prbs_excitation_config_valid(cfg)) {
        return 0.0f;
    }
    known_abs = isfinite(known_torque_nm) ? fabsf(known_torque_nm) : 0.0f;
    raw_amp = 0.6f * (cfg->torque_limit_nm - known_abs - cfg->loop_reaction_reserve_nm);
    return clampf_range(raw_amp, cfg->amp_min_nm, cfg->amp_max_nm);
}

int prbs_excitation_init(PrbsExcitation *gen, const PrbsExcitationConfig *cfg,
                         float known_torque_nm)
{
    PrbsExcitationConfig copy;
    if (gen == NULL || !prbs_excitation_config_valid(cfg)) {
        if (gen != NULL) {
            memset(gen, 0, sizeof(*gen));
        }
        return 0;
    }
    copy = *cfg;
    memset(gen, 0, sizeof(*gen));
    gen->config = copy;
    gen->lfsr = PRBS_LFSR_SEED;
    gen->amplitude_nm = prbs_excitation_amp_budget(&copy, known_torque_nm);
    gen->initialized = 1U;
    return 1;
}

void prbs_excitation_reset(PrbsExcitation *gen)
{
    if (gen == NULL || gen->initialized != 1U) {
        return;
    }
    gen->lfsr = PRBS_LFSR_SEED;
    gen->prbs_clk = 0U;
    gen->run_clocks = 0U;
    gen->current_nm = 0.0f;
    gen->sum_nm = 0.0;
    gen->sum_sq_nm = 0.0;
}

uint16_t prbs_excitation_total_clocks(const PrbsExcitation *gen)
{
    if (gen == NULL || gen->initialized != 1U) {
        return 0U;
    }
    return (uint16_t)(gen->config.half_clocks * 2U * gen->config.cycles);
}

int prbs_excitation_finished(const PrbsExcitation *gen)
{
    if (gen == NULL || gen->initialized != 1U) {
        return 1;
    }
    return (gen->run_clocks >= prbs_excitation_total_clocks(gen)) ? 1 : 0;
}

float prbs_excitation_advance(PrbsExcitation *gen)
{
    uint16_t total;
    uint16_t period;
    float scale = 1.0f;
    float s;
    float sign;
    uint8_t fb;

    if (gen == NULL || gen->initialized != 1U) {
        return 0.0f;
    }
    total = prbs_excitation_total_clocks(gen);
    period = (uint16_t)(gen->config.half_clocks * 2U);

    if (gen->config.ramp_clocks > 0U) {
        if (gen->run_clocks < gen->config.ramp_clocks) {
            scale = (float)gen->run_clocks / (float)gen->config.ramp_clocks;
        } else if ((uint32_t)gen->run_clocks + (uint32_t)gen->config.ramp_clocks >=
                   (uint32_t)total) {
            const uint16_t rem =
                (gen->run_clocks < total) ? (uint16_t)(total - 1U - gen->run_clocks) : 0U;
            scale = (float)rem / (float)gen->config.ramp_clocks;
        }
    }

    s = ((gen->lfsr & 0x40U) != 0U) ? 1.0f : -1.0f;
    sign = (gen->prbs_clk < gen->config.half_clocks) ? s : -s;
    gen->current_nm = gen->amplitude_nm * scale * sign;
    gen->sum_nm += (double)gen->current_nm;
    gen->sum_sq_nm += (double)gen->current_nm * (double)gen->current_nm;

    fb = (uint8_t)(((gen->lfsr >> 6U) ^ (gen->lfsr >> 5U)) & 0x01U);
    gen->lfsr = (uint8_t)((((uint32_t)gen->lfsr << 1U) | (uint32_t)fb) & 0x7FU);
    gen->prbs_clk++;
    if (gen->prbs_clk >= period) {
        gen->prbs_clk = 0U;
        gen->lfsr = PRBS_LFSR_SEED;
    } else if (gen->prbs_clk == gen->config.half_clocks) {
        gen->lfsr = PRBS_LFSR_SEED;
    }
    gen->run_clocks++;
    return gen->current_nm;
}

float prbs_excitation_mean_nm(const PrbsExcitation *gen)
{
    if (gen == NULL || gen->initialized != 1U || gen->run_clocks == 0U) {
        return 0.0f;
    }
    return (float)(gen->sum_nm / (double)gen->run_clocks);
}

float prbs_excitation_rms_nm(const PrbsExcitation *gen)
{
    if (gen == NULL || gen->initialized != 1U || gen->run_clocks == 0U) {
        return 0.0f;
    }
    return (float)sqrt(gen->sum_sq_nm / (double)gen->run_clocks);
}
