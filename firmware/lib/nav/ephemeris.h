/* ephemeris.h -- GLONASS broadcast ephemeris: satellite state and clock at an arbitrary epoch.
 * Double-precision port of glonass/ephemeris.py (the reference), SLOW PATH ONLY.
 *
 * Integrator: ICD 5.1 Appendix A.3.1.2 (PDF p.57) equations of motion in the rotating PZ-90 frame
 * (central + J2 + centrifugal + Coriolis + broadcast lunisolar acceleration), classical RK4 with
 * steps <= step_s, with the two printed-equation corrections documented in ephemeris.py (z-term
 * bracket 3 - 5z^2/r^2, Coriolis sign in the y equation).
 *
 * Time: all epochs are GLONASS system time (MT = UTC(SU) + 3 h), seconds since the GLONASS-day
 * midnight; differences are wrapped into [-12 h, +12 h) so midnight needs no special case.
 * Clock: clock_bias = t_sv - t_GLO = -tau_n + gamma_n (t - tb)  (ICD 5.1 3.3.3 PDF p.22-23).
 */
#ifndef GLONASS_EPHEMERIS_H
#define GLONASS_EPHEMERIS_H

#include <stdint.h>
#include "nav_common.h"
#include "navmsg.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GLO_EPH_VALIDITY_S 900.0   /* |t - tb| <= 15 min nominal (A.3.1.1 PDF p.50) */
#define GLO_EPH_DEFAULT_STEP_S 60.0 /* RK4 step; PDF p.56: 1..5 min steps are equivalent */

typedef struct {
    uint8_t valid;
    uint8_t slot;        /* 1..24 */
    uint8_t health;      /* B_n (3 bits, MSB meaningful) */
    uint8_t ln;          /* l_n */
    uint8_t age_days;    /* E_n */
    uint8_t p, p1, p2, p3, p4, ft, m_type;
    uint8_t has_freq;
    int8_t freq_num;     /* FDMA k, from the almanac / tracking channel (not in strings 1-5) */
    uint8_t has_tk, has_tau_c, n4;
    uint16_t nt;
    int32_t day;         /* GLO_DAY_UNKNOWN, or days since 1996-01-01 of the MT day tb counts from */
    double tb_s;         /* reference instant, GLONASS seconds of day */
    double pos[3];       /* PZ-90 ECEF at tb, m */
    double vel[3];       /* m/s */
    double acc[3];       /* lunisolar acceleration, m/s^2 */
    double tau_n;        /* s */
    double gamma_n;      /* dimensionless */
    double delta_tau_n;  /* s */
    double tk_s, tau_c, tau_gps;
} glo_eph_t;

/* Raw string fields -> SI.  freq_num: -7..6, or GLO_FREQ_UNKNOWN. */
#define GLO_FREQ_UNKNOWN 99
void glo_eph_from_raw(const nav_eph_raw_t *raw, int freq_num, glo_eph_t *out);
int glo_eph_healthy(const glo_eph_t *e); /* neither B_n MSB nor l_n set (ICD Table 5.1) */

double glo_wrap_day_delta(double dt_s); /* into [-43200, 43200) */
double glo_clock_bias(const glo_eph_t *e, double t_s); /* t_sv - t_GLO at GLONASS time t */

/* Position (m), velocity (m/s, ECEF) and clock bias (s) at GLONASS time t (seconds of day),
 * integrating from tb with RK4 steps of at most step_s (n = ceil(|dt|/step_s)). */
void glo_sat_state(const glo_eph_t *e, double t_s, double step_s, double pos[3], double vel[3], double *clk_s);

/* One RK4 step of the ICD equations of motion (exposed for the incremental propagator). */
void glo_rk4_step(double s[6], const double acc[3], double h);
/* Integrate state s over dt with n = ceil(|dt|/step_s) equal steps (dt = 0: no-op). */
void glo_rk4(double s[6], const double acc[3], double dt, double step_s);

/* Incremental propagation for a 1 Hz fix loop: keeps the last integrated state and integrates
 * only the (small) time difference to the new epoch, so one RK4 step per satellite per fix
 * instead of ~15 from tb.  Falls back to a fresh integration from tb when the cache is empty, the
 * ephemeris changed (tb or slot) or |t - t_cache| > max_gap_s.  Accuracy vs glo_sat_state is
 * measured in tests/test_fw_pvt.py (both are RK4 solutions of the same ODE). */
typedef struct {
    uint8_t valid;
    uint8_t slot;
    double tb_s;
    double t_s;
    double s[6];
} glo_prop_t;

void glo_prop_reset(glo_prop_t *p);
void glo_sat_state_incremental(glo_prop_t *p, const glo_eph_t *e, double t_s, double step_s, double max_gap_s,
                               double pos[3], double vel[3], double *clk_s);

/* ---------------------------------------------------------------- calendar helpers */
/* Day numbers count from 1996-01-01 (day 0). */
int32_t glo_ymd_to_day(int year, int month, int dayofmonth);
void glo_day_to_ymd(int32_t day, int *year, int *month, int *dayofmonth);
/* N_T (1..1461) + N_4 (1..31) -> day (ICD 5.1 A.3.1.3 PDF p.57-58); GLO_DAY_UNKNOWN if out of range */
int32_t glo_nt_n4_to_day(int nt, int n4);
void glo_day_to_nt_n4(int32_t day, int *nt, int *n4);
/* GLONASS (day, seconds of day) -> UTC(SU): t_UTC = t_GLO + tau_c - 3 h (ICD 5.1 PDF p.22-23).
 * day may be GLO_DAY_UNKNOWN (then *utc_day is too). */
void glo_glonass_to_utc(int32_t day, double sod, double tau_c, int32_t *utc_day, double *utc_sod);

#ifdef __cplusplus
}
#endif
#endif
