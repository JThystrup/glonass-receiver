/* engine.h -- the position engine: everything of a 1 Hz epoch after the measurements are formed.
 *
 * The receiver firmware (firmware/gnss) tracks, decodes the strings, anchors the channels and forms one
 * transmit time per usable channel at the epoch sample (fix.c form_measurements).  The engine takes it from
 * there: the receiver clock, the epoch's time and date, the PVT and time-only solutions (height aiding, the
 * plausibility gate, the held position and its survey-in), the NMEA record and the position sentences.  It
 * runs on the carrier's STM32 (the primary image, ENGINE=mcu: docs/MCU_LINK.md) or inside the FPGA firmware
 * (ENGINE=local, the fallback images).  Its own state is here; what it needs of the platform at the moment
 * it needs it comes through the engine_hook_* functions below, which the platform implements.
 *
 * One epoch is three calls, because the clock filter (timing.h, it drives the PPS) stays with the FPGA:
 *   engine_epoch_solve   the solutions; returns the clock filter's measurement for this epoch (*req)
 *   (the platform)       timing_measure / timing_measure_src with *req, then the filter's UTC label
 *   engine_epoch_finish  the filter's verdict and label in; the epoch record finished, the summary out
 * and engine_emit_epoch writes the position sentences when the platform's epoch output is due.
 */
#ifndef GLONASS_ENGINE_H
#define GLONASS_ENGINE_H

#include <stdint.h>

#include "ephemeris.h"
#include "nav_report.h"
#include "nmea.h"
#include "pvt.h"

/* ---- held position and time-only epochs (gnss_cfg.h GNSS_HOLD_* / TO_* / SURVEY_*;
 * docs/guides/held-position.md) --------------------------------------------------------------------------
 * THE HELD POSITION is the antenna position the receiver may take as known: a survey-in of its own fixes, or
 * one written over the protocol (registers POS_* 0x64-0x68, proto.h).  It survives a stream restart
 * (engine_reset), not a restart of the processor the engine runs on; the STM32 keeps a register position
 * in its flash and puts it back (firmware/stm32/src/settings.h).
 *   survey-in   every fix the engine accepts (after RAIM and the plausibility gate), 3D or height-aided, with its
 *               1-sigma sf = PDOP x 2 sigma_m x max(1, sigma0) (the 3D value, taken along any line: the error
 *               of a one-sided sky lies along one direction).  The fixes of one window (GNSS_SURVEY_WIN_S of
 *               uptime) are averaged into ONE sample whose sigma is their mean sf -- not divided by sqrt(n): the
 *               errors are correlated over the window.  Windows are merged with weights 1/sigma^2; a window
 *               more than 5 sigma (window and survey combined) away is refused, two refused in a row restart the
 *               survey from the newer one.  Survey sigma = max(1/sqrt(sum w) x the Birge ratio (window scatter,
 *               3+ windows), the mean window sigma / sqrt(GNSS_SURVEY_NEFF_MAX), GNSS_SURVEY_SIGMA_MIN_CM).
 *               Used after GNSS_SURVEY_MIN_WIN windows.
 *   register    POS_LAT_E7 / POS_LON_E7 / POS_HGT_CM stage it (WGS-84, ellipsoidal height), POS_SIGMA_CM commits
 *               it with that 1-sigma (cm, along any line); it replaces a survey and stops it.
 *   checks      every accepted fix against the held position: GNSS_HOLD_BAD_FIXES in a row farther than 5 x
 *               sqrt(sf^2 + sigma^2) refuse a register position (HOLD_F_BAD, until written again) or restart the
 *               survey.  Used for timing only while its sigma <= GNSS_HOLD_SIGMA_MAX_CM (and the TIME_ONLY bit
 *               of TIME_SRC_CFG).  Clear: POS_STATE write 0.
 * TIME-ONLY EPOCHS.  With a usable held position, an epoch without an accepted PVT solution -- or, with the
 * PREFER bit, with only a weak one (height-aided, or fewer than 5 satellites: its position error leaks into the
 * time; seen live: ~1 us between fix windows against a stated 16-18 ns) -- takes its time from
 * pvt_solve_time at the held position.  Rules, in order (a refusal falls back to the PVT solution if there is
 * one): the solver's own test (dof >= 1); |bias| <= ENGINE_MAX_BIAS_S; one satellite: elevation >=
 * GNSS_TO_SINGLE_MIN_EL_DEG and at most GNSS_TO_SINGLE_MAX_S since the last cross-check (an accepted PVT
 * solution or an accepted >= 2-satellite time solution; from boot the first single-satellite one starts the
 * clock).  Then the clock filter with class TM_MEAS_CHECKED (>= 2) or TM_MEAS_SINGLE (timing.h: the clock
 * filter's 5 sigma / 500 ns gate, and single-satellite refusals never restart a valid filter).  The epoch's NMEA
 * record when there is no PVT fix and the filter took the time: GGA quality 7 (manual input) at the held
 * position, RMC status A / mode M, GSA fix type 1 with the satellites used, no DOPs, no velocity (nmea.h). */
enum { HOLD_NONE = 0, HOLD_SURVEY = 1, HOLD_REGISTER = 2 };
#define HOLD_F_REF (1u << 0)  /* survey: ecef_cm is only the open window's reference (no window merged yet) */
#define HOLD_F_BAD (1u << 1)  /* register position refused: GNSS_HOLD_BAD_FIXES accepted fixes disagreed */
#define HOLD_SIGMA_NONE 0xFFFFFFFFu
/* register TIME_SRC_CFG (0x69) */
#define TS_CFG_TIME_ONLY (1u << 0) /* use a usable held position for timing */
#define TS_CFG_SURVEY (1u << 1)    /* survey-in from the fixes while no register position is set */
#define TS_CFG_PREFER (1u << 2)    /* also when the PVT solution is weak (height-aided, < 5 satellites) */
#define TS_CFG_DEFAULT 0x7u
/* time source of the last epoch (register TIME_SRC, $PGLNS,T) */
enum { TS_NONE = 0, TS_FIX = 1, TS_FIX_AIDED = 2, TS_HOLD = 3, TS_HOLD_SINGLE = 4 };
#define HOLD_STAGE_NONE INT32_MIN
typedef struct {
	int32_t ecef_cm[3];     /* the held position, ECEF cm (with HOLD_F_REF: the open window's reference) */
	uint32_t sigma_cm;      /* its 1-sigma along any line, cm (HOLD_SIGMA_NONE: none) */
	float w_sum, chi2;      /* survey: sum of the merged windows' weights (1/m^2), their weighted scatter */
	float win_sum[3];       /* open window: sum of (fix - ecef) (m) */
	float win_s;            /* open window: sum of the per-fix sigmas (m) */
	int32_t stage[3];       /* POS_LAT_E7, POS_LON_E7, POS_HGT_CM as written (HOLD_STAGE_NONE: not yet) */
	uint32_t xcheck_s;      /* uptime (s) of the last cross-check, or of the start of single-satellite timing */
	uint16_t win_slot;      /* the open window's slot (uptime / GNSS_SURVEY_WIN_S) */
	uint16_t win_n;         /* accepted fixes in it */
	uint16_t to_fed;        /* time-only solutions given to the clock filter (saturating) */
	uint16_t to_refused;    /* time-only solutions refused by the rules above (saturating) */
	uint8_t src;            /* HOLD_* */
	uint8_t flags;          /* HOLD_F_* */
	uint8_t n_win;          /* survey windows merged (saturating) */
	uint8_t bad_fix;        /* consecutive accepted fixes that disagreed */
	uint8_t bad_win;        /* consecutive survey windows refused */
	uint8_t have_xcheck;
	uint8_t ts, ts_n;       /* the last epoch's time source (TS_*) and satellites of its time-only solution */
	uint8_t cfg;            /* TS_CFG_* */
} hold_t;

/* Height aiding ("2D" fix, pvt.h has_height_aid) when only 3 satellites are usable or the 3D geometry
 * fails (all satellites on one side of the sky: VDOP in the tens).  The held height is the last 3D
 * fix's (VDOP < ENGINE_H3D_MAX_VDOP), else the configured value: ellipsoidal height in cm, register 0x59
 * (proto.h), ENGINE_ALT_HOLD_NONE = no height aiding before a 3D fix.  Survives engine_reset. */
#define ENGINE_ALT_HOLD_NONE INT32_MIN

/* ---- one epoch ------------------------------------------------------------------------------------------ */
typedef struct {
	uint64_t n64;              /* the epoch sample */
	uint8_t n_obs;
	uint8_t obs_ch[PVT_MAX_SATS]; /* the channel (engine_hook_eph / _prop) of each observation */
} engine_epoch_t;

/* Where the observations (n_obs, filled by the platform) and the solution live; NULL with no tracking state
 * (then n_obs is 0). */
typedef struct {
	pvt_obs_t *obs;
	pvt_solution_t *sol;
} engine_ws_t;

/* The clock filter's measurement of the epoch (timing.h timing_measure / timing_measure_src arguments). */
enum { ENGINE_REQ_NONE = 0, ENGINE_REQ_FIX = 1, ENGINE_REQ_SRC = 2 };
typedef struct {
	uint8_t kind;              /* ENGINE_REQ_* */
	uint8_t has_drift;
	uint8_t cls;               /* ENGINE_REQ_SRC: TM_MEAS_CHECKED / TM_MEAS_SINGLE */
	int32_t day;               /* GLONASS day of glo_sod, GLO_DAY_UNKNOWN */
	double glo_sod, tau_c, sigma_t, drift, sigma_d;
	double sigma_corr;         /* ENGINE_REQ_SRC */
	/* the engine's own, handed back unchanged to engine_epoch_finish */
	uint32_t now_s;            /* ENGINE_REQ_SRC: the uptime second of the time-only solution (its cross-check) */
	uint8_t pvt_fix;           /* the epoch has an accepted PVT solution */
	uint8_t aided;             /* ... height-aided */
} engine_req_t;

/* The clock filter's answer: its verdict on *req and its UTC label of the epoch (timing.h timing_label). */
typedef struct {
	uint8_t accepted;
	uint8_t has_label;         /* the filter is valid: the epoch takes its time (and date) from it */
	uint8_t has_date;
	uint8_t month, day;
	uint16_t year;
	uint32_t utc_cs;           /* UTC, centiseconds of day */
} engine_verdict_t;

/* The epoch as the platform needs it (registers, LED, re-search rules, the coarse receiver time). */
typedef struct {
	uint32_t fixes, fixes_2d, rejects;
	uint32_t t_pvt, t_report;  /* engine_hook_ticks: the PVT solver, nav_report_fix */
	int32_t lat_e7, lon_e7, alt_msl_cm, geoid_cm; /* valid: the fix */
	uint16_t pdop_x100;
	uint8_t valid;             /* a position fix (a time-only epoch is not one) */
	uint8_t fix_type;          /* GSA: 1 none, 2 2D, 3 3D */
	uint8_t last_status;       /* PVT_* of the last solve (255: not enough measurements) */
	uint8_t last_n_used, last_iter; /* (last_n_used: the filter's satellites when the epoch's record is its own) */
	uint8_t ts, ts_n;          /* TS_*, satellites of the time-only solution */
} engine_out_t;

void engine_reset(void);       /* new stream: clock, day, warm start and fix counts forgotten (not the held position) */
int engine_solvable(int n_obs);
void engine_epoch_solve(const engine_epoch_t *in, const engine_ws_t *ws, engine_req_t *req);
void engine_epoch_finish(const engine_req_t *req, const engine_ws_t *ws, const engine_verdict_t *v, engine_out_t *out);
double engine_rx_time(uint32_t n); /* the receiver clock at sample n after the first fix, else -1 */
/* The epoch's position sentences (ZDA when engine_hook_zda_ok, GGA, RMC, GSA, GSV, VTG as NMEA_CFG says). */
void engine_emit_epoch(void);

/* ---- the navigation filter (gnss_cfg.h GNSS_KF: the STM32 engine; firmware/lib/nav/nav_kf.h) -------------
 * After the snapshot solver, every epoch goes through the filter: it starts from an accepted snapshot fix and then
 * takes each satellite's pseudorange and Doppler, also with only 1-2 satellites.  While it has a fix (quality 1)
 * or coasts without satellites (quality 6, estimated), the epoch's NMEA record is its position, and FIXES /
 * FIXES_2D count its fixes (2D: fewer than 4 pseudoranges taken).  The snapshot solutions keep feeding the clock
 * filter (timing) and the survey-in: they are independent from epoch to epoch, the filter's are not.  Register
 * NAV_MODEL (0x75): 0 the snapshot solver only (no filter), 1 static (default), 2 walking, 3 vehicle;
 * a change restarts the filter.  KF_STATUS (0x76): engine_kf_status. */
#define ENGINE_NAV_MODEL_DEFAULT 1u
void engine_set_nav_model(uint32_t m); /* 0..3; anything else is ignored; without GNSS_KF nothing happens */
uint32_t engine_nav_model(void);       /* 0 without GNSS_KF */
/* sigma_h in dm (bits 0..15, 0xFFFF: none or more) | restarts (bits 16..23, saturating) | the last epoch's quality
 * (bits 24..27: 0, 1, 6) | NAV_MODEL (bits 28..31); 0 without GNSS_KF */
uint32_t engine_kf_status(void);

/* configuration and the held-position registers (proto.h) */
void engine_set_alt_hold(int32_t cm);
int32_t engine_alt_hold(void);
void engine_hold_stage(int i, int32_t v);   /* 0 lat e7, 1 lon e7, 2 height cm */
void engine_hold_commit(uint32_t sigma_cm); /* POS_SIGMA_CM: the staged position with this 1-sigma (0: ignored) */
void engine_hold_clear(void);               /* forget the held position (a survey starts again) */
void engine_hold_set_cfg(uint32_t v);       /* TIME_SRC_CFG */
int32_t engine_hold_reg(int i);             /* the held position: 0 lat e7, 1 lon e7, 2 height cm (INT32_MIN: none) */
uint32_t engine_hold_sigma_reg(void);       /* POS_SIGMA_CM */
uint32_t engine_hold_state_reg(void);       /* POS_STATE */
uint32_t engine_hold_cfg(void);             /* TIME_SRC_CFG */
uint32_t engine_time_only_count(void);      /* TIME_ONLY_COUNT */
uint32_t engine_time_src_reg(void);         /* TIME_SRC */
int engine_time_src_have_xcheck(uint32_t *xcheck_s); /* TIME_SRC's cross-check second (the receiver's uptime) */
int engine_hold_usable(void);
uint32_t engine_dbg_skipped(void);          /* debug lines not written (no room) */
/* the plausibility gate's state, for the host harness's fault checks (firmware/gnss/host/invariants.py) */
enum { ENGINE_DIAG_REJECT_RUN = 0, ENGINE_DIAG_HAVE_REF = 1, ENGINE_DIAG_CLK_VALID = 2, ENGINE_DIAG_CLK_N0 = 3 };
uint32_t engine_diag(int which);
pvt_rx_clock_t *engine_diag_clock(void); /* the receiver clock itself (the host harness's clock faults) */

/* ---- the platform's side (firmware/gnss/fix.c for the FPGA firmware) ------------------------------------- */
uint32_t engine_hook_ms(void);              /* uptime, ms */
uint32_t engine_hook_ticks(void);           /* a free-running tick counter (profile only) */
void engine_hook_cost(uint32_t us);         /* the CPU time a solver call stands for (host harness model) */
uint32_t engine_hook_nmea_cfg(void);        /* NMEA_CFG_* (nmea_text.h) */
uint32_t engine_hook_tx_free(void);         /* bytes the output can take now (a debug line yields) */
uint32_t engine_hook_dbg_reserve(void);     /* bytes the epoch output after the solver's debug lines needs */
void engine_hook_emit(const char *s, uint32_t n); /* one whole sentence */
int engine_hook_view(nav_report_sat_t *view);     /* the tracked channels with a slot (GSV), <= GNSS_MAX_CH */
const glo_eph_t *engine_hook_eph(uint8_t ch);     /* the ephemeris of channel ch */
glo_prop_t *engine_hook_prop(uint8_t ch);         /* its incremental propagator */
int engine_hook_zda_ok(void);              /* 0: the PPS runs and its last edge did not mark this epoch's second */

#endif
