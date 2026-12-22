/* nav_kf.h -- the navigation Kalman filter (the position engine on the carrier's STM32, GNSS_KF).
 * Port of glonass/nav_kf.py, whose module notes are the specification; tests/test_fw_nav_kf.py holds the two
 * together.  In short: x = [X, Y, Z, VX, VY, VZ, b, d] plus one first-order Gauss-Markov bias state per
 * satellite in use (up to NAV_KF_MAX_BIAS), static / walking / vehicle models, each satellite's pseudorange and
 * Doppler taken as one scalar update on pvt.c's satellite model (pvt_linearize), started and restarted from the
 * engine's accepted snapshot solutions.  Double precision; no heap; the caller owns every structure.
 */
#ifndef GLONASS_NAV_KF_H
#define GLONASS_NAV_KF_H

#include <stdint.h>

#include "pvt.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NAV_KF_MAX_BIAS 10
#define NAV_KF_N (8 + NAV_KF_MAX_BIAS)

enum { NAV_KF_STATIC = 1, NAV_KF_WALKING = 2, NAV_KF_VEHICLE = 3 };
enum { NAV_KF_NO_FIX = 0, NAV_KF_FIX = 1, NAV_KF_COAST = 6 }; /* GGA quality */
enum { NAV_KF_RESTART_NONE = 0, NAV_KF_RESTART_CLOCK = 1, NAV_KF_RESTART_REFUSED = 2, NAV_KF_RESTART_CHECK = 3 };

typedef struct {
    uint8_t model;              /* NAV_KF_STATIC .. NAV_KF_VEHICLE */
    uint8_t check_min_used;     /* 5 */
    uint8_t max_bias_states;    /* 10 (<= NAV_KF_MAX_BIAS) */
    uint16_t restart_reject_epochs; /* 10 */
    uint16_t check_epochs;      /* 5 */
    double pr_scale;            /* 0.4 */
    double sigma_rr_mps;        /* 0.5 */
    double q_pos_static;        /* 1e-3 m^2/s */
    double q_acc_walking[2];    /* 0.5, 0.05 m^2/s^3 (horizontal, vertical) */
    double q_acc_vehicle[2];    /* 5, 0.5 */
    double q_clk_bias;          /* 1e-2 m^2/s */
    double q_clk_drift;         /* 4e-2 m^2/s^3 */
    double gate;                /* 5 */
    double height_sigma_m;      /* 10 */
    double fix_sigma_m;         /* 50 */
    double coast_s;             /* 30 */
    double check_sigmas;        /* 5 */
    double max_bias_s;          /* 0.5 */
    double init_vel_sigma_mps[3]; /* 0, 2, 20 */
    double init_drift_sigma_mps;  /* 100 */
    double bias_sigma_m;        /* 30 (0: no bias states) */
    double bias_tau_s;          /* 1200 */
    double bias_keep_s;         /* 60 */
} nav_kf_config_t;

void nav_kf_config_default(nav_kf_config_t *c);

typedef struct {
    double x[NAV_KF_N];
    double P[NAV_KF_N][NAV_KF_N];
    double unseen[NAV_KF_MAX_BIAS];  /* seconds since the bias state's satellite had a pseudorange row */
    double since_update;             /* seconds since the last epoch that took a pseudorange */
    uint32_t restarts, refused;      /* totals (nav_kf_init clears them, nav_kf_stop does not) */
    uint16_t reject_run, check_run;
    uint8_t active;
    uint8_t n;                       /* states in use: 8 + bias states */
    uint8_t slots[NAV_KF_MAX_BIAS];  /* the slot of bias state 8 + i */
} nav_kf_t;

typedef struct {
    double ecef_m[3];
    double lat_deg, lon_deg, height_m;   /* WGS-84, ellipsoidal */
    double velocity_mps[3];
    double clock_bias_s, clock_drift;
    double sigma_h_m, sigma_v_m;         /* 1-sigma, horizontal (sqrt(E^2 + N^2)) and vertical */
    double hdop, pdop, vdop;             /* geometry of the pseudoranges taken (>= 4), else 0 */
    double innov_m[PVT_MAX_SATS];        /* pseudorange innovation per row, taken or not */
    double sat_el_deg[PVT_MAX_SATS];     /* every linearised satellite (GSV / GSA), above the mask or not */
    double sat_az_deg[PVT_MAX_SATS];
    uint8_t sat_slot[PVT_MAX_SATS];
    uint8_t innov_slot[PVT_MAX_SATS];
    uint8_t used_slots[PVT_MAX_SATS];
    uint8_t n_innov, n_used, n_sat;
    uint8_t quality;                     /* NAV_KF_NO_FIX / FIX / COAST */
    uint8_t started;
    uint8_t restarted;                   /* NAV_KF_RESTART_* (the filter stopped this epoch) */
    uint8_t height_row;                  /* the held height was taken */
    uint8_t n_pr, n_rr, n_refused;
    uint8_t valid;                       /* ecef_m .. sigma_v_m are filled (the filter is running) */
} nav_kf_out_t;

void nav_kf_init(nav_kf_t *kf);          /* stopped, counters cleared */
void nav_kf_stop(nav_kf_t *kf);
void nav_kf_start(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, const pvt_solution_t *sol);
/* The receiver clock was moved back by dbias_s seconds (pvt_rx_time_steer): b -= c dbias_s. */
void nav_kf_steer(nav_kf_t *kf, double dbias_s);
void nav_kf_predict(nav_kf_t *kf, const nav_kf_config_t *c, double dt);

/* One epoch, dt seconds after the previous one.  snapshot: the engine's accepted snapshot solution of this epoch,
 * NULL for none.  n_obs 0 (obs may be NULL): prediction only.  has_height: height_hold (ellipsoidal m) is the
 * engine's held height.  pc: the snapshot solver's configuration (mask, troposphere, weights, sigma_m).  Returns
 * out->quality. */
int nav_kf_step(nav_kf_t *kf, const nav_kf_config_t *c, const pvt_config_t *pc, double dt, const pvt_obs_t *obs,
                int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                const pvt_solution_t *snapshot, int has_height, double height_hold, nav_kf_out_t *out);

#ifdef __cplusplus
}
#endif
#endif
