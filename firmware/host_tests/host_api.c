/* host_api.c -- extra entry points for the host-test DLL (not part of the firmware).
 * Struct sizes let the Python ctypes mirrors (fwnav.py) assert their layout, and a few thin
 * wrappers avoid passing arrays of pointers from Python. */
#include <stddef.h>
#include "navmsg.h"
#include "ephemeris.h"
#include "pvt.h"
#include "nmea.h"
#include "nav_report.h"
#include "geoid.h"
#include "nav_kf.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif

API size_t fw_sizeof_nav_word(void) { return sizeof(nav_word_t); }
API size_t fw_sizeof_nav_string(void) { return sizeof(nav_string_t); }
API size_t fw_sizeof_nav_asm(void) { return sizeof(nav_asm_t); }
API size_t fw_sizeof_nav_decoder(void) { return sizeof(nav_decoder_t); }
API size_t fw_sizeof_nav_almanac(void) { return sizeof(nav_almanac_t); }
API size_t fw_sizeof_nav_eph_raw(void) { return sizeof(nav_eph_raw_t); }
API size_t fw_sizeof_nav_alm_raw(void) { return sizeof(nav_alm_raw_t); }
API size_t fw_sizeof_glo_eph(void) { return sizeof(glo_eph_t); }
API size_t fw_sizeof_glo_prop(void) { return sizeof(glo_prop_t); }
API size_t fw_sizeof_pvt_obs(void) { return sizeof(pvt_obs_t); }
API size_t fw_sizeof_pvt_config(void) { return sizeof(pvt_config_t); }
API size_t fw_sizeof_pvt_satinfo(void) { return sizeof(pvt_satinfo_t); }
API size_t fw_sizeof_pvt_solution(void) { return sizeof(pvt_solution_t); }
API size_t fw_sizeof_pvt_snapshot(void) { return sizeof(pvt_meas_snapshot_t); }
API size_t fw_sizeof_pvt_rx_clock(void) { return sizeof(pvt_rx_clock_t); }
API size_t fw_sizeof_pvt_time_split(void) { return sizeof(pvt_time_split_t); }
API size_t fw_sizeof_nmea_fix(void) { return sizeof(nmea_fix_t); }
API size_t fw_sizeof_nmea_sat(void) { return sizeof(nmea_sat_t); }
API size_t fw_sizeof_report_sat(void) { return sizeof(nav_report_sat_t); }

/* pvt_solve with a flat array of ephemerides (n_eph entries, any order; slots select). */
API int fw_pvt_solve_flat(const pvt_obs_t *obs, int n_obs, const glo_eph_t *ephs, int n_eph, double t_rx,
                          int32_t day, const pvt_config_t *cfg, pvt_solution_t *out)
{
    const glo_eph_t *by_slot[GLO_MAX_SLOT + 1];
    int i;
    for (i = 0; i <= GLO_MAX_SLOT; i++)
        by_slot[i] = 0;
    for (i = 0; i < n_eph; i++)
        if (ephs[i].slot >= 1 && ephs[i].slot <= GLO_MAX_SLOT)
            by_slot[ephs[i].slot] = &ephs[i];
    return pvt_solve(obs, n_obs, by_slot, t_rx, day, cfg, out);
}

/* pvt_solve_prop with flat arrays: props[i] belongs to ephs[i] (kept by the caller across fixes). */
API int fw_pvt_solve_prop_flat(const pvt_obs_t *obs, int n_obs, const glo_eph_t *ephs, glo_prop_t *props, int n_eph,
                               double t_rx, int32_t day, const pvt_config_t *cfg, pvt_solution_t *out)
{
    const glo_eph_t *by_slot[GLO_MAX_SLOT + 1];
    glo_prop_t *prop_slot[GLO_MAX_SLOT + 1];
    int i;
    for (i = 0; i <= GLO_MAX_SLOT; i++) {
        by_slot[i] = 0;
        prop_slot[i] = 0;
    }
    for (i = 0; i < n_eph; i++)
        if (ephs[i].slot >= 1 && ephs[i].slot <= GLO_MAX_SLOT) {
            by_slot[ephs[i].slot] = &ephs[i];
            prop_slot[ephs[i].slot] = &props[i];
        }
    return pvt_solve_prop(obs, n_obs, by_slot, prop_slot, t_rx, day, cfg, out);
}

API size_t fw_sizeof_pvt_hold(void) { return sizeof(pvt_hold_t); }
API size_t fw_sizeof_pvt_time(void) { return sizeof(pvt_time_t); }

/* pvt_solve_time (time-only solution at a held position) with a flat array of ephemerides. */
API int fw_pvt_solve_time_flat(const pvt_obs_t *obs, int n_obs, const glo_eph_t *ephs, int n_eph, double t_rx,
                               int32_t day, const pvt_hold_t *hold, const pvt_config_t *cfg, pvt_solution_t *out,
                               pvt_time_t *tt)
{
    const glo_eph_t *by_slot[GLO_MAX_SLOT + 1];
    int i;
    for (i = 0; i <= GLO_MAX_SLOT; i++)
        by_slot[i] = 0;
    for (i = 0; i < n_eph; i++)
        if (ephs[i].slot >= 1 && ephs[i].slot <= GLO_MAX_SLOT)
            by_slot[ephs[i].slot] = &ephs[i];
    return pvt_solve_time(obs, n_obs, by_slot, 0, t_rx, day, hold, cfg, out, tt);
}

/* ---- the navigation filter (nav_kf.h) and its linearisation (pvt_linearize) ---- */
API size_t fw_sizeof_pvt_lin_row(void) { return sizeof(pvt_lin_row_t); }
API size_t fw_sizeof_nav_kf_config(void) { return sizeof(nav_kf_config_t); }
API size_t fw_sizeof_nav_kf(void) { return sizeof(nav_kf_t); }
API size_t fw_sizeof_nav_kf_out(void) { return sizeof(nav_kf_out_t); }

static void by_slot_of(const glo_eph_t *ephs, int n_eph, const glo_eph_t *by_slot[GLO_MAX_SLOT + 1])
{
    int i;
    for (i = 0; i <= GLO_MAX_SLOT; i++)
        by_slot[i] = 0;
    for (i = 0; i < n_eph; i++)
        if (ephs[i].slot >= 1 && ephs[i].slot <= GLO_MAX_SLOT)
            by_slot[ephs[i].slot] = &ephs[i];
}

/* pvt_linearize with a flat array of ephemerides (glo_sat_state from tb, as glonass/pvt.py). */
API int fw_pvt_linearize_flat(const pvt_obs_t *obs, int n_obs, const glo_eph_t *ephs, int n_eph, double t_rx,
                              int32_t day, const pvt_config_t *cfg, const double x[4], pvt_lin_row_t *rows,
                              double geo[3])
{
    const glo_eph_t *by_slot[GLO_MAX_SLOT + 1];
    by_slot_of(ephs, n_eph, by_slot);
    return pvt_linearize(obs, n_obs, by_slot, 0, t_rx, day, cfg, x, rows, geo);
}

/* nav_kf_step with a flat array of ephemerides and the incremental propagators parallel to it (as the engine
 * passes them; props NULL: satellite states from tb); snapshot NULL for none. */
API int fw_nav_kf_step_flat(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, double dt,
                            const pvt_obs_t *obs, int n_obs, const glo_eph_t *ephs, glo_prop_t *props, int n_eph,
                            double t_rx, int32_t day, const pvt_solution_t *snapshot, int has_height,
                            double height_hold, nav_kf_out_t *out)
{
    const glo_eph_t *by_slot[GLO_MAX_SLOT + 1];
    glo_prop_t *prop_slot[GLO_MAX_SLOT + 1];
    int i;
    by_slot_of(ephs, n_eph, by_slot);
    for (i = 0; i <= GLO_MAX_SLOT; i++)
        prop_slot[i] = 0;
    for (i = 0; props && i < n_eph; i++)
        if (ephs[i].slot >= 1 && ephs[i].slot <= GLO_MAX_SLOT)
            prop_slot[ephs[i].slot] = &props[i];
    return nav_kf_step(kf, c, pc, dt, obs, n_obs, by_slot, props ? prop_slot : 0, t_rx, day, snapshot, has_height,
                       height_hold, out);
}
