#ifndef PARAMETRIC_ISID_H
#define PARAMETRIC_ISID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Stage 3: Parametric System Identification (ISID Batch Least Squares)
 *
 * Fits the integral-form rigid-body dynamics over synchronized windows:
 *   integral(tau dt) = J * delta_omega + B * integral(omega dt)
 *                      + C * integral(tanh(omega/eps) dt) + d * T
 *
 * Uses double-precision normal equation accumulation and mean-centered solves:
 * - 3-parameter solve (J, B, d) is the published model (avoids collinearity
 *   between friction and damping that can drive B negative on real hardware).
 * - 4-parameter solve (J, B, C, d) reports Coulomb friction C for reference.
 */
typedef struct {
    double nx[4];
    double nxx[4][4];
    double nxy[4];
    double ny;
    double nyy;
    uint32_t count;
} ParametricIsid;

typedef struct {
    float j_kg_m2;
    float b_nm_s_rad;
    float bias_nm;
    float vaf_percent;
} ParametricThreeResult;

typedef struct {
    float j_kg_m2;
    float b_nm_s_rad;
    float coulomb_nm;
    float bias_nm;
    float vaf_percent;
} ParametricFourResult;

void parametric_isid_reset(ParametricIsid *est);

void parametric_isid_push(ParametricIsid *est, float delta_omega,
                          float omega_dt, float sign_dt,
                          float window_t, float torque_dt);

/* Returns 1 on valid centered double-precision solve, 0 if insufficient/singular. */
int parametric_isid_solve_three(const ParametricIsid *est, uint32_t min_windows,
                                ParametricThreeResult *out);

int parametric_isid_solve_four(const ParametricIsid *est, uint32_t min_windows,
                               ParametricFourResult *out);

#ifdef __cplusplus
}
#endif

#endif
