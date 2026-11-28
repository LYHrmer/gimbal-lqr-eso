#include "parametric_isid.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#if defined(__FAST_MATH__) || (defined(__FINITE_MATH_ONLY__) && __FINITE_MATH_ONLY__ > 0)
#error "Finite-value checks require disabling fast-math and finite-math-only"
#endif

void parametric_isid_reset(ParametricIsid *est)
{
    if (est == NULL) {
        return;
    }
    memset(est, 0, sizeof(*est));
}

void parametric_isid_push(ParametricIsid *est, float delta_omega,
                          float omega_dt, float sign_dt,
                          float window_t, float torque_dt)
{
    double p[4];
    double y;
    uint32_t i;
    uint32_t j;

    if (est == NULL) {
        return;
    }
    if (!isfinite(delta_omega) || !isfinite(omega_dt) || !isfinite(sign_dt) ||
        !isfinite(window_t) || !isfinite(torque_dt)) {
        return;
    }
    p[0] = (double)delta_omega;
    p[1] = (double)omega_dt;
    p[2] = (double)sign_dt;
    p[3] = (double)window_t;
    y = (double)torque_dt;

    for (i = 0U; i < 4U; ++i) {
        est->nx[i] += p[i];
        est->nxy[i] += p[i] * y;
        for (j = 0U; j < 4U; ++j) {
            est->nxx[i][j] += p[i] * p[j];
        }
    }
    est->ny += y;
    est->nyy += y * y;
    est->count++;
}

int parametric_isid_solve_three(const ParametricIsid *est, uint32_t min_windows,
                                ParametricThreeResult *out)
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
    double vaf;
    uint32_t i;
    uint32_t j;

    if (est == NULL || out == NULL || est->count < min_windows || min_windows < 3U) {
        return 0;
    }
    n = (double)est->count;
    mx0 = est->nx[0] / n;
    mx1 = est->nx[1] / n;
    m_t = est->nx[3] / n;
    my = est->ny / n;

    c00 = est->nxx[0][0] - n * mx0 * mx0;
    c01 = est->nxx[0][1] - n * mx0 * mx1;
    c11 = est->nxx[1][1] - n * mx1 * mx1;
    r0 = est->nxy[0] - n * mx0 * my;
    r1 = est->nxy[1] - n * mx1 * my;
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
        theta_sxy += theta[i] * est->nxy[i];
        for (j = 0U; j < 4U; ++j) {
            theta_sxx_theta += theta[i] * theta[j] * est->nxx[i][j];
        }
    }
    sse = est->nyy - 2.0 * theta_sxy + theta_sxx_theta;
    sst = est->nyy - n * my * my;
    vaf = (sst > 1e-18) ? (100.0 * (1.0 - sse / sst)) : 0.0;
    if (!isfinite(vaf)) {
        return 0;
    }

    out->j_kg_m2 = (float)jd;
    out->b_nm_s_rad = (float)bd;
    out->bias_nm = (float)dd;
    out->vaf_percent = (float)vaf;
    return 1;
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

int parametric_isid_solve_four(const ParametricIsid *est, uint32_t min_windows,
                               ParametricFourResult *out)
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

    if (est == NULL || out == NULL || est->count < min_windows || min_windows < 4U) {
        return 0;
    }
    n = (double)est->count;
    for (i = 0U; i < 4U; ++i) {
        mx[i] = est->nx[i] / n;
    }
    my = est->ny / n;

    for (i = 0U; i < 3U; ++i) {
        for (j = 0U; j < 3U; ++j) {
            c[i][j] = est->nxx[i][j] - n * mx[i] * mx[j];
        }
        r[i] = est->nxy[i] - n * mx[i] * my;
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
        theta_sxy += theta[i] * est->nxy[i];
        for (j = 0U; j < 4U; ++j) {
            theta_sxx_theta += theta[i] * theta[j] * est->nxx[i][j];
        }
    }
    sse = est->nyy - 2.0 * theta_sxy + theta_sxx_theta;
    sst = est->nyy - n * my * my;
    vaf = (sst > 1e-18) ? (100.0 * (1.0 - sse / sst)) : 0.0;
    if (!isfinite(dd) || !isfinite(vaf)) {
        return 0;
    }

    out->j_kg_m2 = (float)jd;
    out->b_nm_s_rad = (float)bd;
    out->coulomb_nm = (float)cd;
    out->bias_nm = (float)dd;
    out->vaf_percent = (float)vaf;
    return 1;
}
