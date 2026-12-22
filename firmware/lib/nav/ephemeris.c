/* ephemeris.c -- see ephemeris.h.  Double precision (soft-float on the target); slow path only.
 * The arithmetic mirrors glonass/ephemeris.py operation for operation so that the two agree to
 * rounding (host test: < 1e-6 m over the whole RINEX fixture).
 */
#include <math.h>
#include "ephemeris.h"

/* ------------------------------------------------------------------------------------------ */
/* Conversions                                                                                   */
/* ------------------------------------------------------------------------------------------ */
void glo_eph_from_raw(const nav_eph_raw_t *r, int freq_num, glo_eph_t *e)
{
    e->valid = r->valid;
    e->slot = r->slot;
    e->health = r->health;
    e->ln = r->ln;
    e->age_days = r->age_days;
    e->p = r->p;
    e->p1 = r->p1;
    e->p2 = r->p2;
    e->p3 = r->p3;
    e->p4 = r->p4;
    e->ft = r->ft;
    e->m_type = r->m_type;
    e->has_freq = (uint8_t)(freq_num != GLO_FREQ_UNKNOWN);
    e->freq_num = (int8_t)(e->has_freq ? freq_num : 0);
    e->nt = r->nt;
    e->n4 = r->n4;
    e->tb_s = (double)r->tb_raw * NAV_SCALE_TB_S;
    e->pos[0] = (double)r->x * NAV_SCALE_POS_M;
    e->pos[1] = (double)r->y * NAV_SCALE_POS_M;
    e->pos[2] = (double)r->z * NAV_SCALE_POS_M;
    e->vel[0] = (double)r->vx * NAV_SCALE_VEL_MPS;
    e->vel[1] = (double)r->vy * NAV_SCALE_VEL_MPS;
    e->vel[2] = (double)r->vz * NAV_SCALE_VEL_MPS;
    e->acc[0] = (double)r->ax * NAV_SCALE_ACC_MPS2;
    e->acc[1] = (double)r->ay * NAV_SCALE_ACC_MPS2;
    e->acc[2] = (double)r->az * NAV_SCALE_ACC_MPS2;
    e->tau_n = (double)r->tau_n * NAV_SCALE_TAU_N_S;
    e->gamma_n = (double)r->gamma_n * NAV_SCALE_GAMMA;
    e->delta_tau_n = (double)r->delta_tau_n * NAV_SCALE_DELTA_TAU_S;
    e->has_tk = 1;
    e->tk_s = (double)r->tk_s;
    e->has_tau_c = r->has_s5;
    e->tau_c = r->has_s5 ? (double)r->tau_c * NAV_SCALE_TAU_C_S : 0.0;
    e->tau_gps = r->has_s5 ? (double)r->tau_gps * NAV_SCALE_TAU_GPS_S : 0.0;
    e->day = (r->has_s5 && r->nt >= 1 && r->nt <= 1461 && r->n4 >= 1 && r->n4 <= 31)
                 ? glo_nt_n4_to_day(r->nt, r->n4)
                 : GLO_DAY_UNKNOWN;
}

int glo_eph_healthy(const glo_eph_t *e)
{
    return !(e->health & 0x4u) && !e->ln;
}

double glo_wrap_day_delta(double dt_s)
{
    double v = fmod(dt_s + GLO_HALF_DAY_S, GLO_SECONDS_PER_DAY);
    if (v < 0.0)
        v += GLO_SECONDS_PER_DAY; /* Python % is non-negative for a positive modulus */
    return v - GLO_HALF_DAY_S;
}

double glo_clock_bias(const glo_eph_t *e, double t_s)
{
    return -e->tau_n + e->gamma_n * glo_wrap_day_delta(t_s - e->tb_s);
}

/* ------------------------------------------------------------------------------------------ */
/* Equations of motion and RK4 (ICD 5.1 A.3.1.2 PDF p.57, corrected as in ephemeris.py)          */
/* ------------------------------------------------------------------------------------------ */
static void deriv(const double s[6], const double acc[3], double out[6])
{
    double x = s[0], y = s[1], z = s[2], vx = s[3], vy = s[4], vz = s[5];
    double r2 = x * x + y * y + z * z;
    double r = sqrt(r2);
    double r3 = r2 * r;
    double a = (1.5 * PZ90_J2 * PZ90_MU * PZ90_AE * PZ90_AE) / (r2 * r3); /* 3/2 J2 mu ae^2 / r^5 */
    double b = 5.0 * z * z / r2;
    double c = -PZ90_MU / r3 - a * (1.0 - b);
    double w = PZ90_OMEGA_E;
    double w2 = w * w;
    out[0] = vx;
    out[1] = vy;
    out[2] = vz;
    out[3] = (c + w2) * x + 2.0 * w * vy + acc[0];
    out[4] = (c + w2) * y - 2.0 * w * vx + acc[1];
    out[5] = (c - 2.0 * a) * z + acc[2]; /* -mu/r^3 z - a (3 - b) z */
}

void glo_rk4_step(double s[6], const double acc[3], double h)
{
    double k1[6], k2[6], k3[6], k4[6], tmp[6];
    int i;
    deriv(s, acc, k1);
    for (i = 0; i < 6; i++)
        tmp[i] = s[i] + 0.5 * h * k1[i];
    deriv(tmp, acc, k2);
    for (i = 0; i < 6; i++)
        tmp[i] = s[i] + 0.5 * h * k2[i];
    deriv(tmp, acc, k3);
    for (i = 0; i < 6; i++)
        tmp[i] = s[i] + h * k3[i];
    deriv(tmp, acc, k4);
    for (i = 0; i < 6; i++)
        s[i] = s[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
}

void glo_rk4(double s[6], const double acc[3], double dt, double step_s)
{
    int n, i;
    double h;
    if (dt == 0.0)
        return;
    n = (int)ceil(fabs(dt) / step_s - 1e-12);
    if (n < 1)
        n = 1;
    h = dt / (double)n;
    for (i = 0; i < n; i++)
        glo_rk4_step(s, acc, h);
}

void glo_sat_state(const glo_eph_t *e, double t_s, double step_s, double pos[3], double vel[3], double *clk_s)
{
    double s[6];
    double dt = glo_wrap_day_delta(t_s - e->tb_s);
    int i;
    for (i = 0; i < 3; i++) {
        s[i] = e->pos[i];
        s[3 + i] = e->vel[i];
    }
    glo_rk4(s, e->acc, dt, step_s);
    for (i = 0; i < 3; i++) {
        pos[i] = s[i];
        vel[i] = s[3 + i];
    }
    if (clk_s)
        *clk_s = -e->tau_n + e->gamma_n * dt;
}

void glo_prop_reset(glo_prop_t *p)
{
    p->valid = 0;
}

void glo_sat_state_incremental(glo_prop_t *p, const glo_eph_t *e, double t_s, double step_s, double max_gap_s,
                               double pos[3], double vel[3], double *clk_s)
{
    int i;
    double dt = glo_wrap_day_delta(t_s - e->tb_s);
    if (p->valid && p->slot == e->slot && p->tb_s == e->tb_s) {
        double d = glo_wrap_day_delta(t_s - p->t_s);
        if (fabs(d) <= max_gap_s) {
            glo_rk4(p->s, e->acc, d, step_s);
            p->t_s = t_s;
            for (i = 0; i < 3; i++) {
                pos[i] = p->s[i];
                vel[i] = p->s[3 + i];
            }
            if (clk_s)
                *clk_s = -e->tau_n + e->gamma_n * dt;
            return;
        }
    }
    glo_sat_state(e, t_s, step_s, pos, vel, clk_s);
    p->valid = 1;
    p->slot = e->slot;
    p->tb_s = e->tb_s;
    p->t_s = t_s;
    for (i = 0; i < 3; i++) {
        p->s[i] = pos[i];
        p->s[3 + i] = vel[i];
    }
}

/* ------------------------------------------------------------------------------------------ */
/* Calendar (proleptic Gregorian; days from 1996-01-01)                                          */
/* ------------------------------------------------------------------------------------------ */
static int32_t days_from_civil(int y, int m, int d)
{
    /* H. Hinnant's algorithm, days since 1970-01-01 */
    int32_t era, yoe, doy, doe;
    y -= m <= 2;
    era = (y >= 0 ? y : y - 399) / 400;
    yoe = y - era * 400;
    doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + doe - 719468;
}

#define DAYS_1970_TO_1996 9496 /* days_from_civil(1996, 1, 1) */

int32_t glo_ymd_to_day(int year, int month, int dayofmonth)
{
    return days_from_civil(year, month, dayofmonth) - DAYS_1970_TO_1996;
}

void glo_day_to_ymd(int32_t day, int *year, int *month, int *dayofmonth)
{
    int32_t z = day + DAYS_1970_TO_1996 + 719468;
    int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    int32_t doe = z - era * 146097;
    int32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    int32_t y = yoe + era * 400;
    int32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    int32_t mp = (5 * doy + 2) / 153;
    int32_t d = doy - (153 * mp + 2) / 5 + 1;
    int32_t m = mp + (mp < 10 ? 3 : -9);
    *year = (int)(y + (m <= 2));
    *month = (int)m;
    *dayofmonth = (int)d;
}

int32_t glo_nt_n4_to_day(int nt, int n4)
{
    if (nt < 1 || nt > 1461 || n4 < 1 || n4 > 31)
        return GLO_DAY_UNKNOWN;
    return glo_ymd_to_day(1996 + 4 * (n4 - 1), 1, 1) + (nt - 1);
}

void glo_day_to_nt_n4(int32_t day, int *nt, int *n4)
{
    int y, m, d;
    int32_t start;
    glo_day_to_ymd(day, &y, &m, &d);
    *n4 = (y - 1996) / 4 + 1;
    start = glo_ymd_to_day(1996 + 4 * (*n4 - 1), 1, 1);
    *nt = (int)(day - start) + 1;
}

void glo_glonass_to_utc(int32_t day, double sod, double tau_c, int32_t *utc_day, double *utc_sod)
{
    double t = sod + tau_c - GLO_UTC_OFFSET_S;
    int32_t dd = 0;
    while (t < 0.0) {
        t += GLO_SECONDS_PER_DAY;
        dd--;
    }
    while (t >= GLO_SECONDS_PER_DAY) {
        t -= GLO_SECONDS_PER_DAY;
        dd++;
    }
    *utc_sod = t;
    *utc_day = (day == GLO_DAY_UNKNOWN) ? GLO_DAY_UNKNOWN : day + dd;
}
