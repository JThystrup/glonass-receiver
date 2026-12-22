/* nav_report.h -- PVT solution -> NMEA fix record (double precision glue, slow path).
 *
 * Converts a pvt_solution_t (GLONASS time, WGS-84 geodetic, ECEF velocity) into the fixed-point
 * nmea_fix_t that nmea.c formats: UTC = GLONASS time - 3 h + tau_c (ICD 5.1 PDF p.22-23), MSL
 * altitude = ellipsoidal height - EGM96 geoid separation (geoid.c), speed/course from the ENU
 * components of the velocity, GSA/GSV satellite lists from the per-satellite diagnostics.
 */
#ifndef GLONASS_NAV_REPORT_H
#define GLONASS_NAV_REPORT_H

#include <stdint.h>
#include "pvt.h"
#include "nmea.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Per-satellite tracking status for GSV (C/N0 and whether it is being tracked). */
typedef struct {
    uint8_t slot;
    uint8_t tracked;
    double cn0_dbhz;
} nav_report_sat_t;

/* rx_day: the Moscow-time day (days since 1996-01-01, glo_nt_n4_to_day) that sol->time_s counts
 * from, GLO_DAY_UNKNOWN -> no date fields.  It is the day of the *receiver* epoch and the caller
 * has to keep it: eph->day (N_T/N_4 from strings 4/5) is the day tb belongs to, and it lags the
 * receiver's day between Moscow midnight and the first tb after it (up to 30 min), so passing
 * eph->day prints yesterday's date for those epochs.  Rule: initialise the counter from the
 * ephemeris (rx_day = eph->day, +1 if sol->time_s < eph->tb_s - 43200, i.e. tb is late yesterday),
 * then increment it whenever consecutive fixes see time_s wrap from near 86400 to near 0.
 * tau_c: from string 5 (0 if unknown; it is < 1 us).
 * view/n_view: tracked-channel list (may be NULL/0 -> use sol->sats only).
 * When sol->status is not OK the record is a "no fix" epoch: it still carries the satellite list
 * (GSV/GSA) but, since the receiver clock bias is unsolved, no UTC time or date fields either
 * (sol->solution_valid, set for the fitted-but-rejected statuses, keeps them). */
void nav_report_fix(const pvt_solution_t *sol, int32_t rx_day, double tau_c, const nav_report_sat_t *view,
                    int n_view, nmea_fix_t *out);

/* Helpers exposed for tests */
int32_t nav_report_round_e7(double deg);   /* degrees -> 1e-7 deg, round half away from zero */
int32_t nav_report_round_cm(double m);
void nav_report_speed_course(const double ecef_vel[3], double lat_rad, double lon_rad, uint32_t *speed_mmps,
                             uint32_t *course_mdeg);

#ifdef __cplusplus
}
#endif
#endif
