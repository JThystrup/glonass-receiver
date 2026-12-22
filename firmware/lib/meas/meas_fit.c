/* meas_fit.c -- see meas_fit.h.  Reference: glonass/observables.py transmit_time_at / resolve_anchor. */
#include "meas_fit.h"

void meas_fit_reset(meas_fit_t *f)
{
    f->have_ref = 0;
    f->j0 = f->n0 = f->j_last = f->n_last = 0;
    f->y_last = 0;
    f->n = 0;
    f->sx = f->sxx = f->sy = f->sxy = f->syy = 0;
}

void meas_fit_push(meas_fit_t *f, uint32_t j, uint32_t epoch_sample, uint32_t code_frac)
{
    int64_t x, r, y;
    if (!f->have_ref) {
        f->have_ref = 1;
        f->j0 = j;
        f->n0 = epoch_sample;
    }
    x = (int64_t)(int32_t)(j - f->j0);
    r = (int64_t)(int32_t)(epoch_sample - f->n0) - x * MEAS_SAMPLES_PER_MS;
    /* y in 2^-32 chip: |r| < 2^31 samples keeps |r * FCW| < 2^58; then to 2^-16 chip */
    y = (int64_t)code_frac - r * (int64_t)MEAS_FCW_NOMINAL;
    y /= (int64_t)1 << MEAS_Y_SHIFT; /* truncation toward zero: 4.5 mm, irrelevant */
    f->sx += x;
    f->sxx += x * x;
    f->sy += y;
    f->sxy += x * y;
    f->syy += y * y;
    f->n++;
    f->j_last = j;
    f->n_last = epoch_sample;
    f->y_last = y;
}

static double wrap_day(double t)
{
    while (t < 0.0)
        t += MEAS_SECONDS_PER_DAY;
    while (t >= MEAS_SECONDS_PER_DAY)
        t -= MEAS_SECONDS_PER_DAY;
    return t;
}

/* sqrt without libm (the module stays freestanding): Newton from a power-of-two seed. */
static double sqrt_nl(double v)
{
    double x;
    int i;
    if (v <= 0.0)
        return 0.0;
    x = v > 1.0 ? v : 1.0;
    for (i = 0; i < 60; i++) {
        double nx = 0.5 * (x + v / x);
        if (nx == x)
            break;
        x = nx;
    }
    return x;
}

int meas_fit_solve(const meas_fit_t *f, uint32_t n_meas, uint32_t anchor_j, double anchor_t_s,
                   double fs_hz, meas_result_t *out)
{
    double n, xN, a, b, yN, var, t;
    const double y_unit_s = 1.0 / ((double)(1 << MEAS_Y_SHIFT) * MEAS_CODE_RATE_HZ);
    if (f->n == 0)
        return -1;
    n = (double)f->n;
    xN = (double)(int32_t)(n_meas - f->n0) / (double)MEAS_SAMPLES_PER_MS;
    if (f->n >= 3) {
        double sx = (double)f->sx, sxx = (double)f->sxx, sy = (double)f->sy, sxy = (double)f->sxy;
        double syy = (double)f->syy;
        double det = n * sxx - sx * sx;
        b = (n * sxy - sx * sy) / det;
        a = (sy - b * sx) / n;
        yN = a + b * xN;
        var = (syy - a * sy - b * sxy) / n;
        if (var < 0.0)
            var = 0.0;
    } else {
        b = 0.0;
        yN = (double)f->y_last;
        var = 0.0;
    }
    t = anchor_t_s + (double)(int32_t)(f->j0 - anchor_j) * 1e-3 + (double)(int32_t)(n_meas - f->n0) / fs_hz
        + yN * y_unit_s;
    out->t_sv_s = wrap_day(t);
    out->rms_m = sqrt_nl(var) * y_unit_s * 299792458.0;
    out->slope_chip_per_ms = b / (double)(1 << MEAS_Y_SHIFT);
    out->n_used = f->n;
    return 0;
}

double meas_anchor_from_coarse(int m, double coarse_sat_time_s)
{
    double r = MEAS_STRING_S * (double)(m - 1);
    double q = (coarse_sat_time_s - r) / MEAS_FRAME_S;
    /* round half away from zero, as Python's round() does for the .5 cases that never occur */
    double qi = q >= 0.0 ? (double)(int64_t)(q + 0.5) : -(double)(int64_t)(-q + 0.5);
    return wrap_day(r + MEAS_FRAME_S * qi);
}

double meas_anchor_from_tk(uint32_t tk_s, uint32_t tk_symbol_index, uint32_t symbol_index)
{
    return wrap_day((double)tk_s + 0.01 * (double)(int32_t)(symbol_index - tk_symbol_index));
}
