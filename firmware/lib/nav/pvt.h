/* pvt.h -- single-point GLONASS position/velocity/time, double precision (slow path only).
 * Port of glonass/pvt.py, whose module notes are the specification; tests/test_fw_pvt.py
 * replays tests/data/pvt_vectors.json against this code.
 *
 * MEASUREMENT MODEL (what the tracking firmware hands to the solver)
 * -----------------------------------------------------------------
 * Receiver time.  The receiver clock is the sample counter of the 19.2 MSPS front end:
 *
 *     t_rx(n) = T_RX0 + n / FS_NOMINAL          (GLONASS seconds of day, wrapped to [0, 86400))
 *
 * T_RX0 is chosen once, when the first satellite has a decoded time (pvt_rx_time_init), as
 * t_sv_max(n) + PVT_NOMINAL_FLIGHT_S so that every pseudorange comes out near its true 65..90 ms
 * of light time; any constant or slowly drifting error of T_RX0 (TCXO drift, initial guess) is
 * the receiver clock bias b = c*dtr that the solver estimates, and the solved GLONASS time is
 * time_s = t_rx - dtr.  Re-anchor T_RX0 (pvt_rx_time_steer) only when |dtr| grows beyond ~1 ms;
 * it changes nothing in the fix, it just keeps the ephemeris-age screen and the light-time
 * iteration well conditioned.
 *
 * Transmit time of channel i at its latest epoch record (CORRELATOR_SPEC.md section 6): the
 * record's EPOCH_SAMPLE g_i is the first sample of the next code period, where the prompt replica
 * is at chip 0 with fractional phase CODE_FRAC / 2^32 chips (0 <= . < 1).  The replica's code
 * epoch (phase exactly 0) therefore happened CODE_FRAC / 2^32 chips before sample g_i, and the
 * satellite-time label of that code epoch is
 *
 *     T_epoch_i = string_start_i + 0.010 * (E_i - E0_i) ... in code-epoch units:
 *     T_epoch_i = (tk + 2 (m - 1)) mod 86400 + 1e-3 * ms_i
 *
 * where tk / m come from the decoded string whose first data symbol started at code epoch E0_i
 * (nav_asm_push gives its symbol index; a symbol is exactly 10 code epochs, ICD 5.1 3.3.2.2), and
 * ms_i = E_i - E0_i is the number of code epochs (1 ms each) counted since that symbol boundary.
 * Then
 *
 *     t_sv_i(g_i)   = T_epoch_i + (CODE_FRAC_i / 2^32) / 511000
 *     t_sv_i(n_meas)= t_sv_i(g_i) + (n_meas - g_i) * (CODE_FCW_i / 2^32) / 511000
 *
 * The second line extrapolates the replica to the common measurement sample n_meas (the same for
 * all channels) with the replica chip rate CODE_FCW / 2^32 chips per sample that was in effect
 * after g_i; over a gap of <= 1 ms (19200 samples) the extrapolation error is ~1e-12 s.  The
 * chip rate in *satellite* time is exactly 511 kchip/s -- Doppler only changes the chips per
 * receiver sample, which is what CODE_FCW carries.  Finally
 *
 *     P_i = c * wrap( t_rx(n_meas) - t_sv_i(n_meas) )      (pvt_obs_t.pseudorange_m)
 *
 * or, equivalently, hand the solver t_sv_i(n_meas) as transmit_time_s (pvt.py accepts either).
 * Precision: a "seconds of day" double resolves only 1.5e-11 s (4.4 mm of range), so the
 * pseudorange is formed from times split into whole seconds + fraction (pvt_time_split_t):
 * P = c * ((sec_rx - sec_sv) + (frac_rx - frac_sv)), which is exact to ~1e-16 s.  Only the
 * satellite-position epoch t_tx = t_rx - P/c then carries the 1.5e-11 s rounding (45 nm of orbit).
 * Doppler: the carrier NCO word is f_k - 1602 MHz + f_D (zero-IF design), so
 * doppler_hz = fcw_to_hz(CARR_FCW) - (f_k - 1602 MHz) (pvt_doppler_from_fcw).
 *
 * Satellite clock: t_sv = t_rx - P/c is the satellite clock reading at transmission exactly,
 * whatever the receiver clock error; t_tx = t_sv - clock_bias(t_sv) (one fixed-point step) and
 * the corrected pseudorange is P + c*dt_sv - IFB[k].
 */
#ifndef GLONASS_PVT_H
#define GLONASS_PVT_H

#include <stdint.h>
#include "nav_common.h"
#include "ephemeris.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PVT_MAX_SATS 16
#define PVT_NOMINAL_FLIGHT_S 0.068 /* nominal light time used to anchor the receiver clock */
#define PVT_FS_NOMINAL_HZ 19200000.0

/* Status codes (values shared with glonass/pvt.py) */
enum {
    PVT_OK = 0,
    PVT_TOO_FEW_SATELLITES = 1,
    PVT_SINGULAR_GEOMETRY = 2,
    PVT_NO_CONVERGENCE = 3,
    PVT_EPHEMERIS_AGE = 4,
    PVT_RESIDUALS = 5,
    PVT_IMPLAUSIBLE_SOLUTION = 6,
    PVT_BAD_INPUT = 7
};

enum { PVT_WEIGHT_ELEVATION = 0, PVT_WEIGHT_ELEVATION_CN0 = 1, PVT_WEIGHT_EQUAL = 2 };
enum { PVT_ELL_WGS84 = 0, PVT_ELL_PZ90 = 1 };

typedef struct {
    uint8_t slot;          /* 1..24 */
    uint8_t has_k;
    int8_t k;              /* FDMA channel -7..6 */
    uint8_t has_pseudorange, has_transmit_time, has_cn0, has_doppler;
    double pseudorange_m;  /* c * (receiver clock at reception - satellite clock at transmission) */
    double transmit_time_s;/* satellite clock at transmission, GLONASS seconds of day */
    double cn0_dbhz;
    double doppler_hz;     /* received minus nominal carrier frequency, + when approaching */
} pvt_obs_t;

typedef struct {
    double elevation_mask_deg; /* 10 */
    uint8_t troposphere;       /* 1 */
    uint8_t weighting;         /* PVT_WEIGHT_* */
    double sigma_m;            /* 5 */
    uint8_t has_ifb;
    double ifb_m[GLO_N_CHANNELS]; /* inter-frequency bias per k, index k + 7, subtracted from P */
    double max_eph_age_s;      /* 1800 */
    uint8_t use_unhealthy;     /* 0 */
    double max_residual_m;     /* 100 */
    double max_pdop;           /* 50 */
    double height_min_m, height_max_m; /* -1000, 100000 */
    uint8_t has_x0;
    double x0[3];              /* initial ECEF; Earth centre when absent (warm start: last fix) */
    uint8_t max_iter;          /* 10 per phase */
    double coarse_tol_m;       /* 1.0 */
    double tol_m;              /* 1e-4 */
    double step_s;             /* RK4 step, 60 */
    uint8_t ellipsoid;         /* PVT_ELL_* */
    uint8_t skip_coarse;       /* 0 (reference behaviour): coarse phase then fine phase, always.
                                  1 and has_x0: start the fine phase directly at x0.  For a 1 Hz
                                  loop seeded with the last fix this is 2-3 iterations instead of
                                  the 5 that "coarse from x0 + fine" costs (the coarse phase moves
                                  x off the fix by the troposphere/weighting change and the fine
                                  phase has to walk it back).  Firmware extension; not in pvt.py. */
    uint8_t reuse_last_eval;   /* 0 (reference): after convergence, one more evaluation at the final x
                                  for the residuals / DOPs / satellite info.  1: reuse the last
                                  iteration's evaluation (made at x - dx, |dx| < tol_m) and only
                                  recompute the geodetic position -- one evaluation fewer per fix
                                  (measured on hardware: ~0.3 s of a 1.2-1.3 s warm fix with the code
                                  in flash).
                                  Firmware extension; not in pvt.py. */
    uint8_t has_height_aid;    /* 0.  1: height aiding ("2D" solution, glonass/pvt.py height_aid_m): the
                                  ellipsoidal height is held at height_aid_m by one more row (sigma
                                  height_aid_sigma_m), so 3 satellites suffice and a one-sided sky
                                  (VDOP in the tens) does not fail the PDOP check */
    double height_aid_m;
    double height_aid_sigma_m; /* 10 */
    /* integrity (glonass/pvt.py step 9/10 notes; 0 = the chi-square tests off, max_residual_m stays) */
    double raim_scale;         /* 3.3: chi-square test limit = raim_scale * chi2_{1-1e-4}(dof) on the weighted
                                  SSE (position, incl. the height row) and on the range-rate SSE */
    double sigma_rr_mps;       /* 0.5: range-rate sigma at zenith for the velocity test (/ sin el) */
    double raim_ambiguity_m;   /* 50: two exclusions that both restore consistency but move the position
                                  further apart than this cannot be told apart -> no exclusion */
    double raim_ambiguity_mps; /* 2: the same for the velocity */
    double height_aid_vsigma_mps; /* 1: with height aiding the vertical velocity is held at 0 by one more
                                     velocity row of this sigma (0 = not) */
} pvt_config_t;

void pvt_config_default(pvt_config_t *c);

typedef struct {
    uint8_t slot;
    uint8_t has_k;
    int8_t k;
    uint8_t used;           /* above the mask at the final evaluation */
    uint8_t excluded;       /* PVT_EXCL_* (0 = not excluded before the fit) */
    double elevation_deg, azimuth_deg;
    double residual_m;      /* post-fit */
    double sagnac_m;
    double tropo_m;
    double sat_clock_s;
    double eph_age_s;
    double transmit_time_s; /* GLONASS time of transmission, seconds of day */
    double sat_pos_m[3];    /* rotated into the ECEF frame at reception */
    double weight;
    uint8_t has_range_rate_residual;
    double range_rate_residual_mps;
} pvt_satinfo_t;

enum { PVT_EXCL_NONE = 0, PVT_EXCL_NO_EPHEMERIS = 1, PVT_EXCL_UNHEALTHY = 2, PVT_EXCL_BELOW_MASK = 3,
       PVT_EXCL_EPH_AGE = 4,   /* ephemeris older than max_eph_age_s: dropped, the others solve */
       PVT_EXCL_RESIDUAL = 5   /* left out by the single-fault residual exclusion */ };

/* Fault detection and exclusion (glonass/pvt.py steps 9-10).  Detection, with redundancy (used
 * satellites + the height row > 4): any |residual| > max_residual_m, or the weighted SSE above the
 * chi-square limit (pvt_raim_limit); then the same on the range rates when the velocity is solved
 * with > 4 satellites (a carrier-side fault -- a satellite clock running off, a false or CW-captured
 * carrier lock -- shows there long before the pseudorange grows).  One redundancy: detection only
 * (RESIDUALS).  Two or more (PVT_FDE_MIN_USED rows): one exclusion per epoch, of the satellite whose
 * removal best restores consistency (largest w v^2 / (1 - h), h its leverage -- not the largest raw
 * residual: a high-leverage satellite's own residual stays small), accepted only when that restores
 * the test and no other satellite whose exclusion also restores it moves the solution further than
 * raim_ambiguity_m/_mps away (the fault-matrix geometry wtzr6: slots 8 and 19 explain a 2 km
 * ephemeris error on either equally well -- a coin flip, so no fix).  The re-solved set must then
 * pass every check, else the first RESIDUALS error stands. */
#define PVT_FDE_MIN_USED 6

/* The chi-square test limit for dof degrees of freedom: raim_scale * chi2 quantile at 1 - 1e-4.
 * raim_scale 3.3 comes from the live sky (1420 height-aided 4-satellite fixes, one redundancy:
 * weighted SSE up to 38 with the 5 m / sin(el) model -- ionosphere, multipath, inter-frequency biases)
 * under the dof 1 limit 50 with 30 % margin. */
double pvt_raim_limit(const pvt_config_t *cfg, int dof);

typedef struct {
    uint8_t status;          /* PVT_* ; fields below are valid for OK, and for SINGULAR_GEOMETRY /
                                RESIDUALS / IMPLAUSIBLE_SOLUTION the fitted (rejected) solution */
    uint8_t solution_valid;  /* 1 when ecef.. are filled */
    double ecef_m[3];
    double clock_bias_s;     /* receiver clock - GLONASS time */
    double lat_deg, lon_deg, height_m; /* geodetic on the configured ellipsoid, ellipsoidal h */
    double time_s;           /* GLONASS time of reception, seconds of day, [0, 86400) */
    double gdop, pdop, hdop, vdop, tdop;
    uint8_t iterations;
    uint8_t n_used;
    uint8_t has_sigma0;
    double sigma0_m;
    uint8_t has_velocity;
    double velocity_mps[3];
    double clock_drift;      /* s/s */
    uint8_t n_sats;          /* entries in sats[] (= observations with an ephemeris) */
    pvt_satinfo_t sats[PVT_MAX_SATS];
    uint8_t error_slot;      /* slot named by an EPHEMERIS_AGE / RESIDUALS / BAD_INPUT error (EPHEMERIS_AGE:
                                the first stale one, when dropping the stale ones leaves < 4) */
    double error_value;      /* age (s) or residual (m) that tripped the check */
    uint8_t height_aided;    /* the height was held (cfg has_height_aid): a "2D" fix */
} pvt_solution_t;

/* Solve one epoch.  eph_by_slot[1..24]: pointer per slot (NULL = no ephemeris; index 0 unused).
 * day: GLO_DAY_UNKNOWN or the MT day of receiver_time_s (enables the absolute-time age check).
 * Returns the status (also in out->status). */
int pvt_solve(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
              double receiver_time_s, int32_t day, const pvt_config_t *cfg, pvt_solution_t *out);

/* Same solver, but satellite states come from the incremental propagators (ephemeris.h): for a
 * slot with prop_by_slot[slot] != NULL, glo_sat_state_incremental integrates from the state kept
 * since the previous fix (one RK4 step per satellite at 1 Hz) instead of glo_sat_state's ~10-30
 * steps from tb; a NULL entry (or prop_by_slot == NULL) falls back to glo_sat_state.  Gaps larger
 * than PVT_PROP_MAX_GAP_S re-integrate from tb.  Orbit difference vs glo_sat_state: < 1 mm
 * (tests/test_fw_pvt.py).  This is the 1 Hz steady-state path; pvt_solve is the
 * reference-identical cold path. */
#define PVT_PROP_MAX_GAP_S 120.0
int pvt_solve_prop(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                   glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                   const pvt_config_t *cfg, pvt_solution_t *out);

/* ---------------------------------------------------------------- linearisation for a navigation filter
 * Port of glonass/pvt.py linearize (nav_kf.c's measurement model): steps 1-3 and the fine evaluation (elevation
 * mask, troposphere, weights) at the receiver state x = [X, Y, Z, b] (m), plus step 10's range-rate row, one row
 * per prepared satellite in observation order.  cfg->has_height_aid is ignored.  Returns the number of rows (<=
 * PVT_MAX_SATS) or -1 (PVT_BAD_INPUT); geo = (lat rad, lon rad, h m) at x.  Built with PVT_LINEARIZE (default 1;
 * the FPGA firmware, which has no filter, builds with 0 and keeps its block RAM). */
#ifndef PVT_LINEARIZE
#define PVT_LINEARIZE 1
#endif
typedef struct {
    uint8_t slot;
    uint8_t has_k;
    int8_t k;
    uint8_t used;          /* above the elevation mask */
    uint8_t has_rr;        /* a Doppler and k: rr_g / rr_y are valid */
    uint8_t has_cn0;
    double elevation_rad, azimuth_rad;
    double los[3];         /* unit vector receiver -> satellite (reception frame), ECEF */
    double residual_m;     /* Pc - rho - b - T at x: the pseudorange innovation */
    double weight;         /* 1 / sigma^2 of the weighting model (0 when not used) */
    double cn0_dbhz;
    double rr_g, rr_y;     /* range-rate model: rr_y = -rr_g los . v_r + c ddtr */
} pvt_lin_row_t;

int pvt_linearize(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                  glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                  const pvt_config_t *cfg, const double x[4], pvt_lin_row_t *rows, double geo[3]);
/* DOPs of `rows` unweighted geometry rows [-e, 1] (pvt.py's definition): dop = {gdop, pdop, hdop, vdop, tdop},
 * ENU at (lat, lon) rad.  0, or -1 when the geometry is singular (dop untouched). */
int pvt_geometry_dops(const double G[][4], int rows, double lat_rad, double lon_rad, double dop[5]);

/* ---------------------------------------------------------------- time-only solution at a held position
 * The receiver clock bias from >= 1 satellite when the position is known (a surveyed or entered antenna
 * position, 1-sigma sigma_m along any line).  Port of glonass/pvt.py solve_time, whose docstring is the
 * specification (tests/test_fw_time_solve.py holds the two together).  In short: steps 1-3 and the light-time
 * / Sagnac / elevation-mask / troposphere evaluation are the PVT's, done once at the held position; the clock
 * bias b is the least-squares estimate with the position offset dx as three more parameters under the prior
 * dx ~ N(0, sigma^2 I) -- the held position's error is correlated across the lines of sight, not an
 * independent per-satellite term; weights (sigma_m / sin el)^2 + noise^2 (noise PVT_TIME_NOISE_M at 45
 * dB-Hz, x 10^((45 - C/N0)/20)); stated sigma from (2 sigma_m / sin el)^2 + noise^2, x max(1, SSE/dof).
 * dof = n_used - 1: one satellite has nothing to cross-check.  dof >= 1: the chi-square / max_residual_m test
 * (the prior term in the SSE), and the same on the range rates; dof >= 2: every single exclusion tried, the
 * best passing one taken unless another passing one moves the bias by > raim_ambiguity_m (m) or the drift by
 * > raim_ambiguity_mps (RESIDUALS).  Clock drift from the range rates with the receiver static.
 * cfg->has_height_aid must be 0 (BAD_INPUT).  out: status (PVT_OK, TOO_FEW_SATELLITES, EPHEMERIS_AGE,
 * RESIDUALS, BAD_INPUT, SINGULAR_GEOMETRY), solution_valid, ecef_m / lat / lon / height = the held position,
 * clock_bias_s, time_s, n_used, sigma0 (dof >= 1), clock_drift (tt->has_drift; has_velocity stays 0),
 * sats[] (used = in the solution, PVT_EXCL_RESIDUAL for the one left out), error_slot / error_value. */
#define PVT_TIME_NOISE_M 0.8            /* code noise of a 1 s block-fitted pseudorange at 45 dB-Hz (m) */
#define PVT_TIME_NOISE_CN0_DEFAULT 40.0 /* C/N0 assumed when an observation has none */
#define PVT_TIME_POS_SIGMA_MIN_M 0.01   /* a smaller held-position sigma is taken as this */
#define PVT_TIME_MAX_SATS 10            /* observations taken (the first ones; the receiver tracks <= 10): its
                                           arrays are on the stack of the firmware's deepest call chain */

typedef struct {
    double pos_m[3];  /* ECEF */
    double sigma_m;   /* 1-sigma along any line */
} pvt_hold_t;

typedef struct {
    double sigma_s;       /* stated 1-sigma of time_s / clock_bias_s */
    double sigma_pos_s;   /* the part of sigma_s the held position causes (the same error every epoch: a clock
                             filter must not average it down -- timing.h's correlated floor) */
    double sse;           /* weighted SSE, the position prior included (chi-square, dof) */
    double sse_limit;     /* pvt_raim_limit(dof), 0 when dof = 0 */
    double sigma_drift;   /* 1-sigma of clock_drift (s/s) when has_drift */
    double sse_rr;        /* range-rate SSE (chi-square units) when has_drift */
    double dx_m[3];       /* the position offset the data and the prior suggest (not applied) */
    double min_el_deg;    /* lowest elevation in the solution */
    uint8_t dof;          /* n_used - 1 */
    uint8_t has_drift;
    uint8_t excluded_slot; /* left out by the consistency check, 0 = none */
} pvt_time_t;

int pvt_solve_time(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const eph_by_slot[GLO_MAX_SLOT + 1],
                   glo_prop_t *const prop_by_slot[GLO_MAX_SLOT + 1], double receiver_time_s, int32_t day,
                   const pvt_hold_t *hold, const pvt_config_t *cfg, pvt_solution_t *out, pvt_time_t *tt);

/* ---------------------------------------------------------------- geodesy helpers */
void pvt_ecef_to_geodetic(const double xyz[3], int ellipsoid, double *lat_rad, double *lon_rad, double *h_m);
void pvt_geodetic_to_ecef(double lat_rad, double lon_rad, double h_m, int ellipsoid, double xyz[3]);
double pvt_tropo_saastamoinen(double lat_rad, double h_m, double el_rad); /* humidity 0.7 */

/* ---------------------------------------------------------------- measurement formation */
typedef struct {
    uint32_t epoch_sample;  /* EPOCH_SAMPLE g of the record used (low 32 bits of the sample count) */
    uint32_t code_frac;     /* CODE_FRAC at g: replica chip-0 phase, chips * 2^32 */
    uint32_t code_fcw;      /* CODE_FCW in effect after g, chips per sample * 2^32 */
    uint32_t ms_count;      /* code epochs since the first data symbol of the timed string */
    uint32_t string_start_s;/* satellite time of that symbol: nav_string_start_time(tk, m) */
    uint8_t slot;
    int8_t k;
    uint8_t has_doppler;
    int32_t carr_fcw;       /* CARR_FCW (signed cycles/sample * 2^32) */
    double cn0_dbhz;
} pvt_meas_snapshot_t;

/* t_sv(n_meas) per the formulas above, GLONASS seconds of day. n_meas is the common measurement
 * sample (low 32 bits; the gap n_meas - g is taken modulo 2^32 and must be < 2^31). */
double pvt_transmit_time_s(const pvt_meas_snapshot_t *m, uint32_t n_meas);
/* Doppler (Hz) from the carrier NCO word for channel k. */
double pvt_doppler_from_fcw(int32_t carr_fcw, int k, double fs_hz);
/* Fill an observation from a snapshot (k, C/N0 and Doppler included).  With a receiver clock the
 * observation is a full-precision pseudorange; with clk == NULL it is a transmit time. */
struct pvt_rx_clock_s;
void pvt_obs_from_snapshot(const pvt_meas_snapshot_t *m, uint32_t n_meas, double fs_hz,
                           const struct pvt_rx_clock_s *clk, pvt_obs_t *o);

/* A GLONASS time of day split into whole seconds [0, 86400) and a fraction in [0, 1). */
typedef struct {
    uint32_t sec;
    double frac;
} pvt_time_split_t;

void pvt_time_split_normalize(pvt_time_split_t *t);   /* carry frac into sec, wrap sec mod 86400 */
double pvt_time_split_to_s(const pvt_time_split_t *t);
/* t_sv(n_meas) with full precision (same formula as pvt_transmit_time_s). */
void pvt_transmit_time_split(const pvt_meas_snapshot_t *m, uint32_t n_meas, pvt_time_split_t *out);
/* c * wrap(t_rx - t_sv) from split times, metres. */
double pvt_pseudorange_m(const pvt_time_split_t *t_rx, const pvt_time_split_t *t_sv);

/* Receiver clock model t_rx(n) = t0 + (n - n0) / fs, t0 kept split for precision. */
typedef struct pvt_rx_clock_s {
    uint8_t valid;
    uint32_t n0;
    pvt_time_split_t t0; /* receiver time at sample n0 */
    double fs_hz;
} pvt_rx_clock_t;

/* Anchor: receiver time at n_meas = max transmit time among the snapshots + nominal flight time. */
void pvt_rx_time_init(pvt_rx_clock_t *c, const double *transmit_times_s, int n, uint32_t n_meas, double fs_hz);
double pvt_rx_time_s(const pvt_rx_clock_t *c, uint32_t n);         /* wrapped into [0, 86400) */
void pvt_rx_time_split(const pvt_rx_clock_t *c, uint32_t n, pvt_time_split_t *out);
void pvt_rx_time_steer(pvt_rx_clock_t *c, double clock_bias_s);   /* t0 -= bias (after a fix) */
/* Move the anchor to sample n on the same time line.  The clock works on 32-bit sample indices, and
 * n - n0 is taken as int32: past 2^31 samples (111.8 s at 19.2 MHz) it wraps and the clock jumps back
 * 223.696 s, so a user calls this at least that often (fix.c: every epoch). */
void pvt_rx_time_rebase(pvt_rx_clock_t *c, uint32_t n);

#ifdef __cplusplus
}
#endif
#endif
