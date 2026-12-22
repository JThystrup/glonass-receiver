/* nav_report.c -- see nav_report.h. */
#include <math.h>
#include "nav_report.h"
#include "geoid.h"

#define PI_D 3.14159265358979323846

static int32_t round_half_away(double v)
{
    return (int32_t)(v >= 0.0 ? floor(v + 0.5) : -floor(-v + 0.5));
}

int32_t nav_report_round_e7(double deg)
{
    return round_half_away(deg * 1e7);
}

int32_t nav_report_round_cm(double m)
{
    return round_half_away(m * 100.0);
}

void nav_report_speed_course(const double v[3], double lat, double lon, uint32_t *speed_mmps, uint32_t *course_mdeg)
{
    double sl = sin(lat), cl = cos(lat), so = sin(lon), co = cos(lon);
    double e = -so * v[0] + co * v[1];
    double n = -sl * co * v[0] - sl * so * v[1] + cl * v[2];
    double sp = sqrt(e * e + n * n);
    double crs = atan2(e, n) * 180.0 / PI_D;
    if (crs < 0.0)
        crs += 360.0;
    *speed_mmps = (uint32_t)floor(sp * 1000.0 + 0.5);
    *course_mdeg = (uint32_t)floor(crs * 1000.0 + 0.5) % 360000u;
}

void nav_report_fix(const pvt_solution_t *sol, int32_t rx_day, double tau_c, const nav_report_sat_t *view,
                    int n_view, nmea_fix_t *out)
{
    int i, j;
    uint8_t *p = (uint8_t *)out;
    for (i = 0; i < (int)sizeof(*out); i++)
        p[i] = 0;
    out->valid = (uint8_t)(sol->status == PVT_OK && sol->solution_valid);
    out->quality = 1;
    out->fix_type = out->valid ? (sol->height_aided ? 2 : 3) : 1; /* 2: the height was held (pvt.h) */

    if (sol->solution_valid) {
        int32_t utc_day;
        double utc_sod;
        glo_glonass_to_utc(rx_day, sol->time_s, tau_c, &utc_day, &utc_sod);
        out->has_time = 1;
        out->utc_cs = (uint32_t)floor(utc_sod * 100.0 + 0.5) % 8640000u;
        if (utc_day != GLO_DAY_UNKNOWN) {
            int y, m, d;
            glo_day_to_ymd(utc_day, &y, &m, &d);
            out->has_date = 1;
            out->year = (uint16_t)y;
            out->month = (uint8_t)m;
            out->day = (uint8_t)d;
        }
    }
    if (out->valid) {
        double lat = sol->lat_deg * PI_D / 180.0, lon = sol->lon_deg * PI_D / 180.0;
        int32_t sep_cm;
        out->lat_e7 = nav_report_round_e7(sol->lat_deg);
        out->lon_e7 = nav_report_round_e7(sol->lon_deg);
        sep_cm = geoid_egm96_cm(out->lat_e7, out->lon_e7);
        out->geoid_sep_cm = sep_cm;
        out->alt_msl_cm = nav_report_round_cm(sol->height_m) - sep_cm;
        out->hdop_x100 = (uint16_t)(sol->hdop * 100.0 + 0.5 > 65535.0 ? 65535 : (uint32_t)(sol->hdop * 100.0 + 0.5));
        out->pdop_x100 = (uint16_t)(sol->pdop * 100.0 + 0.5 > 65535.0 ? 65535 : (uint32_t)(sol->pdop * 100.0 + 0.5));
        out->vdop_x100 = (uint16_t)(sol->vdop * 100.0 + 0.5 > 65535.0 ? 65535 : (uint32_t)(sol->vdop * 100.0 + 0.5));
        if (sol->has_velocity) {
            out->has_velocity = 1;
            nav_report_speed_course(sol->velocity_mps, lat, lon, &out->speed_mmps, &out->course_mdeg);
        }
        for (i = 0; i < sol->n_sats && out->n_used < NMEA_MAX_USED; i++)
            if (sol->sats[i].used)
                out->used_slots[out->n_used++] = sol->sats[i].slot;
    }
    /* GSV: every satellite the solver knows about (elevation/azimuth from the fit when available),
     * merged with the tracked-channel list for C/N0. */
    for (i = 0; i < sol->n_sats && out->n_view < NMEA_MAX_VIEW; i++) {
        const pvt_satinfo_t *si = &sol->sats[i];
        nmea_sat_t *v = &out->view[out->n_view++];
        v->slot = si->slot;
        v->cn0_dbhz = -1;
        if (out->valid && si->excluded != PVT_EXCL_NO_EPHEMERIS && si->excluded != PVT_EXCL_UNHEALTHY &&
            si->excluded != PVT_EXCL_EPH_AGE) { /* (no geometry for a satellite dropped before the fit) */
            double el = si->elevation_deg, az = si->azimuth_deg;
            v->el_deg = (int8_t)(el < 0.0 ? -1 : (el > 90.0 ? 90 : (int)floor(el + 0.5)));
            v->az_deg = (uint16_t)((int)floor(az + 0.5) % 360);
        } else {
            v->el_deg = -1;
            v->az_deg = 0;
        }
        for (j = 0; j < n_view; j++)
            if (view[j].slot == si->slot && view[j].tracked) {
                double c = view[j].cn0_dbhz;
                v->cn0_dbhz = (int8_t)(c < 0.0 ? 0 : (c > 99.0 ? 99 : (int)floor(c + 0.5)));
            }
    }
    for (j = 0; j < n_view && out->n_view < NMEA_MAX_VIEW; j++) {
        int known = 0;
        if (!view[j].tracked)
            continue;
        for (i = 0; i < out->n_view; i++)
            if (out->view[i].slot == view[j].slot)
                known = 1;
        if (!known) {
            nmea_sat_t *v = &out->view[out->n_view++];
            double c = view[j].cn0_dbhz;
            v->slot = view[j].slot;
            v->el_deg = -1;
            v->az_deg = 0;
            v->cn0_dbhz = (int8_t)(c < 0.0 ? 0 : (c > 99.0 ? 99 : (int)floor(c + 0.5)));
        }
    }
}
