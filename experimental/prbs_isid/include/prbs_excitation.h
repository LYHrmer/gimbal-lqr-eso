#ifndef PRBS_EXCITATION_H
#define PRBS_EXCITATION_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Stage 1: Excitation Signal Design & Generation (Inverse-Repeat 7-stage PRBS)
 *
 * Uses maximal-length LFSR (x^7 + x^6 + 1, half-period 127) followed by its
 * bitwise negation (127 clocks), yielding a 254-clock zero-DC period. Zero
 * net DC prevents closed-loop drift toward mechanical hard stops.
 */
typedef struct {
    uint16_t half_clocks;            /* Half-period clocks (127 for 7-stage m-seq) */
    uint16_t cycles;                 /* Number of full inverse-repeat periods (2 => 508) */
    uint16_t ramp_clocks;            /* Linear start/stop ramp clocks (10 => 0.4 s at 40 ms) */
    float torque_limit_nm;           /* Actuator torque limit used in budget calculation */
    float loop_reaction_reserve_nm;  /* Reserve for closed-loop LQR/PID reaction torque */
    float amp_min_nm;                /* Minimum PRBS amplitude, N.m */
    float amp_max_nm;                /* Maximum PRBS amplitude, N.m */
} PrbsExcitationConfig;

typedef struct {
    PrbsExcitationConfig config;
    uint8_t initialized;
    uint8_t lfsr;
    uint16_t prbs_clk;
    uint16_t run_clocks;
    float amplitude_nm;
    float current_nm;
    double sum_nm;
    double sum_sq_nm;
} PrbsExcitation;

PrbsExcitationConfig prbs_excitation_default_config(void);
int prbs_excitation_config_valid(const PrbsExcitationConfig *cfg);

/* Compute safe PRBS amplitude budget given known disturbance torque (e.g. gravity). */
float prbs_excitation_amp_budget(const PrbsExcitationConfig *cfg,
                                 float known_torque_nm);

/* Initialize / reset generator for a fresh run with budget computed from known_torque_nm. */
int prbs_excitation_init(PrbsExcitation *gen, const PrbsExcitationConfig *cfg,
                         float known_torque_nm);

/* Reset outputs to zero without changing config. */
void prbs_excitation_reset(PrbsExcitation *gen);

/* Advance exactly one PRBS clock (call only at ISID window boundaries). Returns new torque. */
float prbs_excitation_advance(PrbsExcitation *gen);

/* Total clocks in one full run (2 * half_clocks * cycles). */
uint16_t prbs_excitation_total_clocks(const PrbsExcitation *gen);

/* Returns 1 once run_clocks >= total_clocks. */
int prbs_excitation_finished(const PrbsExcitation *gen);

/* Empirical mean and RMS of actually emitted PRBS clocks (DC-balance self-check). */
float prbs_excitation_mean_nm(const PrbsExcitation *gen);
float prbs_excitation_rms_nm(const PrbsExcitation *gen);

#ifdef __cplusplus
}
#endif

#endif
