/* engine.c -- see engine.h. */
#include "engine.h"

#include <math.h>

#include "gnss_cfg.h"
#include "nmea_text.h"
#if GNSS_KF
#include "nav_kf.h"
#endif

#define ENGINE_COST_FIRST_US 900000u  /* cold pvt_solve (an estimate, the code in a quad SPI flash: for the host model) */
#define ENGINE_COST_WARM_US 290000u   /* pvt_solve_prop at 1 Hz, likewise */
#define ENGINE_COST_TIME_US 120000u   /* pvt_solve_time: one evaluation + the linear part (estimate, ~0.4 warm fix) */
#define ENGINE_H3D_MAX_VDOP 6.0       /* a 3D fix's height is kept for height aiding only below this VDOP */
#define ENGINE_GEO_RETRY_EPOCHS 30u   /* after a 3D geometry failure, height-aided only for this many epochs
                                         (a failed cold 3D solve costs ~1.3 s from flash) */
#define ENGINE_3D_MAX_PDOP 8.0        /* with a held height available, a 3D fix above this PDOP gives way to the
                                         height-aided one (a one-sided sky: PDOP 18 for 4 satellites = ~90 m vs
                                         ~15 m with the height held) */
#define ENGINE_AID_OFF_EPOCHS 60u     /* after the held height failed where the 3D fix passed: 3D only this long */
/* Plausibility gate.  With 3 satellites and a held height there is no redundancy, so a wrong measurement
 * still "solves".  Seen live: channels anchored to a receiver clock off by 223.696 s (one 32-bit wrap of the
 * sample index; the clock is rebased every epoch) gave fixes 500-7000 km away with clock biases of -13.7 s / -210 s. */
#define ENGINE_MAX_BIAS_S 0.5         /* the receiver clock is steered to < 1 ms: a larger bias is an error */
#define ENGINE_MAX_JUMP_M 2000.0      /* + ENGINE_MAX_SPEED_MPS * the time since the last accepted fix */
#define ENGINE_MAX_SPEED_MPS 100.0
#define ENGINE_REF_MAX_AGE_S 3600.0   /* an older last fix does not gate */
#define ENGINE_MAX_REJECT_RUN 60u     /* this many refusals in a row: forget the last fix (it may be the wrong one) */
/* the clock filter's measurement classes (timing.h TM_MEAS_CHECKED / TM_MEAS_SINGLE) */
#define ENGINE_MEAS_CHECKED 1
#define ENGINE_MEAS_SINGLE 2

/* (fields grouped by size: no padding -- block RAM is short on the 48 KiB harness SoCs) */
typedef struct {
	uint64_t ref_sample;     /* the plausibility gate's reference epoch (have_ref, below) */
	double x0[3];
	pvt_rx_clock_t clk;
	double last_time_s;
	uint32_t fixes;          /* epochs with a valid fix (3D, or height-aided 2D) */
	uint32_t fixes_2d;       /* of those, height-aided */
	int32_t rx_day;
	uint32_t t_pvt, t_report; /* engine_hook_ticks of the PVT solver and nav_report_fix (the $PGLNS,P line) */
	uint32_t rejects;        /* solutions refused by the gate (total) */
	float h3d_m;             /* ellipsoidal height of the last 3D fix with a usable VDOP (have_h3d) */
	uint8_t last_status;     /* PVT_* of the last solve (255: not enough measurements) */
	uint8_t last_n_used;
	uint8_t have_x0;
	uint8_t have_day;
	uint8_t last_iter;
	uint8_t have_h3d;
	uint8_t geo_wait;        /* epochs before the next 3D attempt after a geometry failure */
	uint8_t aid_off;         /* epochs without height aiding (the held height failed where 3D passed) */
	/* last accepted fix, for the plausibility gate: a solution that jumps further from it than a vehicle could
	 * move, or needs a clock bias over ENGINE_MAX_BIAS_S, is not reported.  Its position is x0 (every accepted
	 * fix writes both; a refusal clears only have_x0) */
	uint8_t have_ref;
	uint8_t reject_run;      /* consecutive refusals */
} eng_state_t;

/* An accepted PVT solution as a clock-filter measurement (timing.h): the GLONASS time of the epoch with its
 * 1-sigma TDOP x 2 sigma_m x max(1, sigma0) / c, and the clock drift with TDOP x 1 m/s x max(1, sigma0) / c
 * (sigma_rr 0.5 m/s doubled for the elevation mix).  sigma0 is the solution's unit-weight a-posteriori sigma
 * (1 when the solution has no redundancy).  Taken before a time-only solution reuses the solution. */
typedef struct {
	double time_s, sigma_t, drift, sigma_d, tau_c;
	uint8_t ok, has_drift, aided, n_used;
} pvt_meas_t;

static eng_state_t es;
static nmea_fix_t es_nmea;     /* the record of the last epoch */
static int32_t es_alt_hold_cm = ENGINE_ALT_HOLD_NONE;
static hold_t es_hold = {{0, 0, 0}, HOLD_SIGMA_NONE, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f,
                         {HOLD_STAGE_NONE, HOLD_STAGE_NONE, HOLD_STAGE_NONE}, 0u, 0u, 0u, 0u, 0u, HOLD_NONE, 0u, 0u, 0u, 0u,
                         0u, TS_NONE, 0u, TS_CFG_DEFAULT};
static uint32_t es_dbg_skipped;
#if GNSS_KF
/* the navigation filter (engine.h): its state, the epoch's output, and the receiver-clock steers it must follow (a
 * steer made before the filter's step of an epoch waits for it: that step's pseudoranges are in the clock frame the
 * epoch started with) */
static struct {
	nav_kf_t kf;
	nav_kf_config_t cfg;
	nav_kf_out_t out;
	pvt_solution_t sol;      /* the filter's epoch as a solution, for nav_report_fix */
	uint64_t n64;            /* its last epoch */
	double steer;            /* this epoch's steers before its step (s) */
	uint32_t fixes, fixes_2d; /* the filter's fixes in this stream (engine_reset starts them again) */
	uint8_t init, have_n64, stepped, reanchor, reported, model;
	uint8_t record;          /* this epoch's NMEA record is the filter's own (kf_report), not the snapshot's */
} ek;

static void ek_init(void)
{
	if (ek.init)
		return;
	ek.init = 1;
	nav_kf_init(&ek.kf);
	nav_kf_config_default(&ek.cfg);
	ek.model = (uint8_t)ENGINE_NAV_MODEL_DEFAULT;
}
#endif

/* The receiver clock steered by bias_s (pvt_rx_time_steer), or to be re-anchored on the transmit times: the filter
 * follows a steer and restarts after a re-anchor. */
static void clock_steer(double bias_s)
{
	pvt_rx_time_steer(&es.clk, bias_s);
#if GNSS_KF
	if (ek.stepped)
		nav_kf_steer(&ek.kf, bias_s);
	else
		ek.steer += bias_s;
#endif
}

static void clock_reanchor(void)
{
	es.clk.valid = 0;
#if GNSS_KF
	ek.reanchor = 1;
#endif
}

void engine_reset(void)
{
	uint8_t *p = (uint8_t *)&es;
	uint32_t i;
	for (i = 0; i < sizeof(es); i++)
		p[i] = 0;
	es.last_status = 255;
#if GNSS_KF
	ek_init();
	nav_kf_stop(&ek.kf); /* (a new stream: a new receiver clock) */
	ek.have_n64 = 0;
	/* FIXES / FIXES_2D count the stream's fixes, with the filter as without (es.fixes above).  Without this the
	 * filter's counts would run on through a stream restart: FIXES would keep its old value, and the receiver would
	 * take the first epoch of the new stream for its first fix (TTFF_MS). */
	ek.fixes = ek.fixes_2d = 0;
	p = (uint8_t *)&ek.out; /* (the old stream's last epoch: KF_STATUS reads "none" until the filter runs again) */
	for (i = 0; i < sizeof(ek.out); i++)
		p[i] = 0;
	ek.record = 0;
#endif
}

static int8_t cn0_i8(int32_t cdb)
{
	if (cdb == INT32_MIN || cdb < 0)
		return cdb == INT32_MIN ? -1 : 0;
	return (int8_t)(cdb > 9900 ? 99 : (cdb + 50) / 100);
}

/* ---- the solver's debug sentences (NMEA_CFG_DEBUG; firmware/gnss/nmea_out.h documents them) -------------- */

/* Write a solver debug line only if `reserve` bytes stay free after it (its exact length: the line is formatted
 * first), so a debug line yields to the epoch's sentences, never the other way round. */
static int finish_dbg(sbuf_t *s, uint32_t reserve)
{
	nt_seal(s);
	if (engine_hook_tx_free() < reserve + (uint32_t)s->n) {
		es_dbg_skipped++;
		return 0;
	}
	engine_hook_emit(s->b, (uint32_t)s->n);
	return 1;
}

/* one $PGLNS,O line per observation, each only while `reserve` bytes stay free */
static void dbg_obs(const pvt_obs_t *obs, int n_obs, uint32_t reserve)
{
	sbuf_t s;
	int i;
	for (i = 0; i < n_obs; i++) {
		s.n = 0;
		nt_s(&s, "$PGLNS,O,");
		nt_u(&s, engine_hook_ms());
		nt_c(&s, ',');
		nt_u(&s, obs[i].slot);
		nt_c(&s, ',');
		nt_k(&s, obs[i].k);
		nt_c(&s, ',');
		nt_ns_split(&s, obs[i].transmit_time_s);
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(obs[i].cn0_dbhz * 10.0));
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(obs[i].doppler_hz * 10.0));
		if (!finish_dbg(&s, reserve))
			return;
	}
}

/* $PGLNS,Q (and R, O) of one PVT attempt; obs == NULL: an earlier attempt of the same epoch, its Q line only */
static void dbg_solve(const pvt_solution_t *sol, double t_rx, int n_obs, const pvt_obs_t *obs)
{
	const uint32_t reserve = engine_hook_dbg_reserve(); /* the epoch output follows */
	sbuf_t s;
	int i;
	if (!(engine_hook_nmea_cfg() & NMEA_CFG_DEBUG))
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,Q,");
	nt_u(&s, engine_hook_ms());
	nt_c(&s, ',');
	nt_u(&s, sol->status);
	nt_c(&s, ',');
	nt_u(&s, sol->iterations);
	nt_c(&s, ',');
	nt_u(&s, sol->n_used);
	nt_c(&s, ',');
	nt_u(&s, (uint32_t)n_obs);
	nt_c(&s, ',');
	nt_u(&s, sol->error_slot);
	nt_c(&s, ',');
	nt_i(&s, nt_clamp_i32(sol->error_value * 1000.0));
	nt_c(&s, ',');
	nt_ns_split(&s, t_rx);
	nt_c(&s, ',');
	nt_i(&s, nt_clamp_i32(sol->pdop * 10.0));
	nt_c(&s, ',');
	nt_u(&s, sol->height_aided);
	if (!finish_dbg(&s, reserve) || !obs)
		return;
	if (sol->solution_valid) {
		s.n = 0;
		nt_s(&s, "$PGLNS,R,");
		nt_u(&s, engine_hook_ms());
		for (i = 0; i < 3; i++) {
			nt_c(&s, ',');
			nt_i(&s, nt_clamp_i32(sol->ecef_m[i]));
		}
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(sol->lat_deg * 1e7));
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(sol->lon_deg * 1e7));
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(sol->height_m));
		nt_c(&s, ',');
		nt_i(&s, nt_clamp_i32(sol->clock_bias_s * 1e6));
		if (!finish_dbg(&s, reserve))
			return;
	}
	dbg_obs(obs, n_obs, reserve);
}

/* $PGLNS,U of one time-only attempt, then (obs != NULL: the PVT did not run and log them) the O lines */
static void dbg_time(const pvt_solution_t *sol, const pvt_time_t *tt, double t_rx, int n_obs, const pvt_obs_t *obs,
                     int ok)
{
	const uint32_t reserve = engine_hook_dbg_reserve();
	sbuf_t s;
	if (!(engine_hook_nmea_cfg() & NMEA_CFG_DEBUG))
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,U,");
	nt_u(&s, engine_hook_ms());
	nt_c(&s, ',');
	nt_u(&s, sol->status);
	nt_c(&s, ',');
	nt_u(&s, ok ? 1u : 0u);
	nt_c(&s, ',');
	nt_u(&s, sol->n_used);
	nt_c(&s, ',');
	nt_u(&s, (uint32_t)n_obs);
	nt_c(&s, ',');
	nt_u(&s, sol->status == PVT_RESIDUALS ? sol->error_slot : tt->excluded_slot);
	nt_c(&s, ',');
	nt_i(&s, nt_clamp_i32(sol->clock_bias_s * 1e9));
	nt_c(&s, ',');
	nt_i(&s, nt_clamp_i32(tt->sigma_s * 1e9));
	nt_c(&s, ',');
	nt_ns_split(&s, t_rx);
	if (finish_dbg(&s, reserve) && obs)
		dbg_obs(obs, n_obs, reserve);
}

uint32_t engine_dbg_skipped(void)
{
	return es_dbg_skipped;
}

uint32_t engine_diag(int which)
{
	switch (which) {
	case ENGINE_DIAG_REJECT_RUN: return es.reject_run;
	case ENGINE_DIAG_HAVE_REF: return es.have_ref;
	case ENGINE_DIAG_CLK_VALID: return es.clk.valid;
	case ENGINE_DIAG_CLK_N0: return es.clk.n0;
	default: return 0u;
	}
}

/* ---- the NMEA record ---------------------------------------------------------------------------------- */

/* A "no fix" record without a solver run (no pvt_solution_t needed: the acquisition phase has none). */
static void report_nofix(const nav_report_sat_t *view, int n_view, nmea_fix_t *out)
{
	uint8_t *p = (uint8_t *)out;
	uint32_t i;
	int j;
	for (i = 0; i < sizeof(*out); i++)
		p[i] = 0;
	out->quality = 1;
	out->fix_type = 1;
	for (j = 0; j < n_view && out->n_view < NMEA_MAX_VIEW; j++) {
		nmea_sat_t *v = &out->view[out->n_view++];
		v->slot = view[j].slot;
		v->el_deg = -1;
		v->az_deg = 0;
		v->cn0_dbhz = view[j].tracked ? cn0_i8((int32_t)(view[j].cn0_dbhz * 100.0)) : -1;
	}
}

/* The NMEA record of an epoch, solved or not.  noinline both: the tracked-channel view is then not on
 * the stack during the solver's call chain, the firmware's deepest (fix_step > engine_epoch_solve > solve >
 * pvt_solve_prop > evaluate > libm, firmware/gnss/host/gnss_map.py: a 48 KiB harness SoC
 * has little headroom left). */
static __attribute__((noinline)) void report_epoch(const pvt_solution_t *sol, double tau_c)
{
	nav_report_sat_t view[GNSS_MAX_CH];
	int n_view = engine_hook_view(view);
	nav_report_fix(sol, es.have_day ? es.rx_day : GLO_DAY_UNKNOWN, tau_c, view, n_view, &es_nmea);
}

static __attribute__((noinline)) void report_nofix_epoch(void)
{
	nav_report_sat_t view[GNSS_MAX_CH];
	report_nofix(view, engine_hook_view(view), &es_nmea);
}

/* Height for height aiding: the last good 3D fix's, else the configured one. */
static int hold_height(double *h)
{
	if (es.have_h3d) {
		*h = es.h3d_m;
		return 1;
	}
	if (es_alt_hold_cm != ENGINE_ALT_HOLD_NONE) {
		*h = es_alt_hold_cm / 100.0;
		return 1;
	}
	return 0;
}

int engine_solvable(int n_obs)
{
	double h;
	return n_obs >= 4 || (n_obs == 3 && hold_height(&h));
}

/* One solver run: warm from the last fix when there is one, else the cold reference path. */
static void run_pvt(const pvt_obs_t *obs, int n_obs, const glo_eph_t *const *eph_by_slot,
                    glo_prop_t *const *prop_by_slot, double t_rx, int32_t day, pvt_config_t *cfg, pvt_solution_t *sol)
{
	if (!GNSS_RAIM)
		cfg->raim_scale = 0.0; /* (host regression tests only: gnss_cfg.h) */
	if (es.have_x0) {
		cfg->has_x0 = 1;
		cfg->x0[0] = es.x0[0];
		cfg->x0[1] = es.x0[1];
		cfg->x0[2] = es.x0[2];
		cfg->skip_coarse = 1;
		/* warm fix cost, measured on hardware with the code in flash (1.25 s wall per pvt_solve_prop = 3
		 * iterations + the final evaluation, 43 % of it interrupts): converge to 1 cm instead of
		 * 0.1 mm (2 iterations from a 1 s old fix) and reuse the converged evaluation -- 2 evaluations
		 * instead of 4; the position changes by < 1 cm */
		cfg->tol_m = GNSS_PVT_WARM_TOL_M;
		cfg->reuse_last_eval = 1;
		pvt_solve_prop(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, cfg, sol);
	} else {
		pvt_solve(obs, n_obs, eph_by_slot, t_rx, day, cfg, sol);
	}
}

/* ---- the held position (engine.h) ------------------------------------------------------------------------ */

static void hold_window_clear(void)
{
	es_hold.win_sum[0] = es_hold.win_sum[1] = es_hold.win_sum[2] = 0.0f;
	es_hold.win_s = 0.0f;
	es_hold.win_n = 0;
}

static void hold_set(const double ecef[3], uint8_t src, uint8_t flags, uint32_t sigma_cm)
{
	int i;
	for (i = 0; i < 3; i++)
		es_hold.ecef_cm[i] = (int32_t)floor(ecef[i] * 100.0 + 0.5);
	es_hold.src = src;
	es_hold.flags = flags;
	es_hold.sigma_cm = sigma_cm;
	es_hold.w_sum = es_hold.chi2 = 0.0f;
	es_hold.n_win = 0;
	es_hold.bad_fix = es_hold.bad_win = 0;
	hold_window_clear();
}

static void hold_pos(double p[3])
{
	int i;
	for (i = 0; i < 3; i++)
		p[i] = es_hold.ecef_cm[i] / 100.0;
}

int engine_hold_usable(void)
{
	const hold_t *H = &es_hold;
	return (H->cfg & TS_CFG_TIME_ONLY) && H->src != HOLD_NONE && !(H->flags & (HOLD_F_REF | HOLD_F_BAD)) &&
	       H->sigma_cm <= GNSS_HOLD_SIGMA_MAX_CM && (H->src == HOLD_REGISTER || H->n_win >= GNSS_SURVEY_MIN_WIN);
}

void engine_hold_stage(int i, int32_t v)
{
	if (i >= 0 && i < 3)
		es_hold.stage[i] = v;
}

void engine_hold_commit(uint32_t sigma_cm)
{
	const int32_t *s = es_hold.stage;
	double p[3];
	if (sigma_cm == 0u || sigma_cm == HOLD_SIGMA_NONE || s[0] < -900000000 || s[0] > 900000000 ||
	    s[1] < -1800000000 || s[1] > 1800000000 || s[2] < -100000 || s[2] > 1000000000)
		return; /* (HOLD_STAGE_NONE is out of every range) */
	pvt_geodetic_to_ecef(s[0] * (3.14159265358979323846 / 1.8e9), s[1] * (3.14159265358979323846 / 1.8e9),
	                     s[2] / 100.0, PVT_ELL_WGS84, p);
	hold_set(p, HOLD_REGISTER, 0u, sigma_cm);
}

void engine_hold_clear(void)
{
	double z[3] = {0.0, 0.0, 0.0};
	hold_set(z, HOLD_NONE, 0u, HOLD_SIGMA_NONE);
}

void engine_hold_set_cfg(uint32_t v)
{
	es_hold.cfg = (uint8_t)(v & TS_CFG_DEFAULT);
}

int32_t engine_hold_reg(int i)
{
	double p[3], lat, lon, h, v;
	if (es_hold.src == HOLD_NONE || (es_hold.flags & HOLD_F_REF))
		return INT32_MIN;
	hold_pos(p);
	pvt_ecef_to_geodetic(p, PVT_ELL_WGS84, &lat, &lon, &h);
	v = i == 0 ? lat * (1.8e9 / 3.14159265358979323846) : i == 1 ? lon * (1.8e9 / 3.14159265358979323846) : h * 100.0;
	return (int32_t)floor(v + 0.5);
}

uint32_t engine_hold_sigma_reg(void)
{
	return es_hold.src != HOLD_NONE && !(es_hold.flags & HOLD_F_REF) ? es_hold.sigma_cm : HOLD_SIGMA_NONE;
}

uint32_t engine_hold_state_reg(void)
{
	const hold_t *H = &es_hold;
	return (uint32_t)H->src | (engine_hold_usable() ? 1u << 2 : 0u) | (H->flags & HOLD_F_BAD ? 1u << 3 : 0u) |
	       (H->flags & HOLD_F_REF ? 1u << 4 : 0u) | (H->cfg & TS_CFG_SURVEY ? 1u << 5 : 0u) | (uint32_t)H->n_win << 8 |
	       (uint32_t)H->win_n << 16;
}

uint32_t engine_hold_cfg(void)
{
	return es_hold.cfg;
}

uint32_t engine_time_only_count(void)
{
	return (uint32_t)es_hold.to_fed | (uint32_t)es_hold.to_refused << 16;
}

uint32_t engine_time_src_reg(void)
{
	uint32_t since = 0xFFFFFFu;
	if (es_hold.have_xcheck) {
		since = engine_hook_ms() / 1000u - es_hold.xcheck_s;
		if (since > 0xFFFFFEu)
			since = 0xFFFFFEu;
	}
	return (uint32_t)es_hold.ts | (uint32_t)(es_hold.ts_n > 15u ? 15u : es_hold.ts_n) << 4 | since << 8;
}

int engine_time_src_have_xcheck(uint32_t *xcheck_s)
{
	*xcheck_s = es_hold.xcheck_s;
	return es_hold.have_xcheck;
}

void engine_set_alt_hold(int32_t cm)
{
	es_alt_hold_cm = cm;
}

int32_t engine_alt_hold(void)
{
	return es_alt_hold_cm;
}

/* The open survey window into the survey (engine.h): one sample with the window's mean per-fix sigma. */
static void survey_commit(void)
{
	hold_t *H = &es_hold;
	double m[3], d2 = 0.0, sw, ss, w, wn, s, r;
	int i;
	if (H->win_n < GNSS_SURVEY_WIN_MIN_FIXES) {
		hold_window_clear();
		return;
	}
	for (i = 0; i < 3; i++) {
		m[i] = H->win_sum[i] / (double)H->win_n;
		d2 += m[i] * m[i];
	}
	sw = H->win_s / (double)H->win_n;
	if (sw < GNSS_SURVEY_SIGMA_MIN_CM / 100.0)
		sw = GNSS_SURVEY_SIGMA_MIN_CM / 100.0;
	w = 1.0 / (sw * sw);
	if (!(H->flags & HOLD_F_REF)) {
		ss = H->sigma_cm / 100.0;
		if (d2 > 25.0 * (sw * sw + ss * ss) && ++H->bad_win < 2u) {
			hold_window_clear(); /* refused (the next one decides: two in a row restart from the newer) */
			return;
		}
	}
	if ((H->flags & HOLD_F_REF) || H->bad_win >= 2u) { /* the first window, or a restart from this one */
		for (i = 0; i < 3; i++)
			H->ecef_cm[i] += (int32_t)floor(m[i] * 100.0 + 0.5);
		H->flags &= (uint8_t)~HOLD_F_REF;
		H->w_sum = (float)w;
		H->chi2 = 0.0f;
		H->n_win = 1;
		H->bad_win = 0;
	} else {
		wn = H->w_sum + w;
		for (i = 0; i < 3; i++)
			H->ecef_cm[i] += (int32_t)floor(m[i] * (w / wn) * 100.0 + 0.5);
		H->chi2 += (float)(w * H->w_sum / wn * d2);
		H->w_sum = (float)wn;
		if (H->n_win < 255u)
			H->n_win++;
		H->bad_win = 0;
	}
	/* 1/sqrt(sum w), x the Birge ratio from 3 windows; never below the mean window sigma / sqrt(NEFF_MAX) */
	s = 1.0 / sqrt((double)H->w_sum);
	if (H->n_win >= 3u) {
		r = H->chi2 / (double)(H->n_win - 1u);
		if (r > 1.0)
			s *= sqrt(r);
	}
	r = sqrt((double)H->n_win / (double)H->w_sum) / sqrt(GNSS_SURVEY_NEFF_MAX);
	if (s < r)
		s = r;
	if (s < GNSS_SURVEY_SIGMA_MIN_CM / 100.0)
		s = GNSS_SURVEY_SIGMA_MIN_CM / 100.0;
	H->sigma_cm = s * 100.0 >= 4.0e9 ? HOLD_SIGMA_NONE - 1u : (uint32_t)(s * 100.0 + 0.5);
	hold_window_clear();
}

/* An accepted fix: the consistency check against the held position, the survey (engine.h). */
static __attribute__((noinline)) void hold_fix(const pvt_solution_t *sol, double sigma_m)
{
	hold_t *H = &es_hold;
	const double s0 = sol->has_sigma0 && sol->sigma0_m > 1.0 ? sol->sigma0_m : 1.0;
	const double sf = sol->pdop * 2.0 * sigma_m * s0; /* the fix's 1-sigma, 3D: along any line */
	const uint16_t slot = (uint16_t)(engine_hook_ms() / 1000u / GNSS_SURVEY_WIN_S);
	double p[3], d[3], d2 = 0.0, sh;
	int i;
	if (H->src == HOLD_NONE) {
		if (!(H->cfg & TS_CFG_SURVEY))
			return;
		hold_set(sol->ecef_m, HOLD_SURVEY, HOLD_F_REF, HOLD_SIGMA_NONE);
		H->win_slot = slot;
	}
	if (H->src == HOLD_SURVEY && slot != H->win_slot) {
		survey_commit();
		H->win_slot = slot;
	}
	hold_pos(p);
	for (i = 0; i < 3; i++) {
		d[i] = sol->ecef_m[i] - p[i];
		d2 += d[i] * d[i];
	}
	if (!(H->flags & HOLD_F_REF)) {
		sh = H->sigma_cm / 100.0;
		if (d2 > 25.0 * (sf * sf + sh * sh)) {
			if (++H->bad_fix >= GNSS_HOLD_BAD_FIXES) {
				if (H->src == HOLD_REGISTER) {
					H->flags |= HOLD_F_BAD; /* refused until written again */
					H->bad_fix = 0;
				} else {
					hold_set(sol->ecef_m, HOLD_SURVEY, HOLD_F_REF, HOLD_SIGMA_NONE); /* the survey was wrong */
					H->win_slot = slot;
				}
			}
			return; /* (a disagreeing fix does not enter the survey) */
		}
		H->bad_fix = 0;
	}
	if (H->src != HOLD_SURVEY)
		return;
	for (i = 0; i < 3; i++)
		H->win_sum[i] += (float)d[i];
	H->win_s += (float)sf;
	if (H->win_n < 65535u)
		H->win_n++;
}

/* ---- the epoch's time and date ---------------------------------------------------------------------------- */

/* The receiver clock (anchored on the transmit times if it is not yet), the epoch's receiver time t_rx, the day
 * of t_rx (*day, GLO_DAY_UNKNOWN) and tau_c.  The date (N_T / N_4) is the day most of the satellites' strings
 * give -- two at least and more than all the others: a burst that a string 5 survives as "Hamming-corrected"
 * with a wrong N_4 put the NMEA date 8 years off (found by fault injection).  tau_c is < 1 us in practice: a
 * value over 1 ms is a bad decode. */
static double epoch_time(uint32_t n, const pvt_obs_t *obs, int n_obs, const glo_eph_t *const *eph_by_slot,
                         int32_t *dayp, double *tau_cp)
{
	int32_t day = GLO_DAY_UNKNOWN;
	double t_rx, tau_c = 0.0, tb = 0.0;
	int i, votes = 0, known = 0;
	for (i = 1; i <= GLO_MAX_SLOT; i++) {
		const glo_eph_t *e = eph_by_slot[i];
		int j, v = 0;
		if (!e)
			continue;
		if (e->day != GLO_DAY_UNKNOWN) {
			known++;
			for (j = 1; j <= GLO_MAX_SLOT; j++)
				v += eph_by_slot[j] && eph_by_slot[j]->day == e->day;
			if (v > votes) {
				votes = v;
				day = e->day;
				tb = e->tb_s;
			}
		}
		if (e->has_tau_c && e->tau_c < 1e-3 && e->tau_c > -1e-3)
			tau_c = e->tau_c;
	}
	if (votes < 2 || 2 * votes <= known)
		day = GLO_DAY_UNKNOWN; /* no majority: no date */
	if (!es.clk.valid) {
		double tsv[GNSS_MAX_CH];
		for (i = 0; i < n_obs; i++)
			tsv[i] = obs[i].transmit_time_s;
		pvt_rx_time_init(&es.clk, tsv, n_obs, n, GNSS_FS_D);
	}
	t_rx = pvt_rx_time_s(&es.clk, n);
	/* `day` is tb's (N_T / N_4); the solver needs the day of t_rx (pvt.h: its ephemeris age check):
	 * one more once t_rx has wrapped past the midnight after tb (tb late yesterday), one less while t_rx
	 * is still before the midnight just ahead of tb.  Found by fault injection: with tb's day every
	 * satellite was refused at GLONASS midnight (EPHEMERIS_AGE -86400 s) until a new day's ephemeris. */
	if (day != GLO_DAY_UNKNOWN) {
		if (t_rx < tb - 43200.0)
			day++;
		else if (t_rx > tb + 43200.0)
			day--;
	}
	*dayp = day;
	*tau_cp = tau_c;
	return t_rx;
}

/* receiver day (nav_report.h rule; `day` is already the day of this epoch) from an accepted solution */
static void note_day(int32_t day, double time_s)
{
	if (!es.have_day && day != GLO_DAY_UNKNOWN) {
		es.rx_day = day;
		es.have_day = 1;
	} else if (es.have_day && time_s < es.last_time_s - 43200.0) {
		es.rx_day++;
	}
	es.last_time_s = time_s;
}

/* ---- the PVT ---------------------------------------------------------------------------------------------- */

static void pvt_meas(const pvt_solution_t *sol, double tau_c, double sigma_m, pvt_meas_t *m)
{
	double s0 = sol->has_sigma0 && sol->sigma0_m > 1.0 ? sol->sigma0_m : 1.0;
	double tdop = sol->tdop > 0.5 ? sol->tdop : 0.5;
	m->time_s = sol->time_s;
	m->sigma_t = tdop * 2.0 * sigma_m * s0 / SPEED_OF_LIGHT;
	m->has_drift = sol->has_velocity;
	m->drift = sol->clock_drift;
	m->sigma_d = tdop * 1.0 * s0 / SPEED_OF_LIGHT;
	m->tau_c = tau_c;
	m->aided = sol->height_aided;
	m->n_used = sol->n_used;
}

/* One PVT epoch.  Returns 1 with *m filled when the solution was accepted (status OK after the gate). */
static int solve(uint32_t n, uint64_t n64, const pvt_obs_t *obs, int n_obs, pvt_solution_t *sol,
                 const glo_eph_t *const *eph_by_slot, glo_prop_t *const *prop_by_slot, pvt_meas_t *m)
{
	pvt_config_t cfg;
	int32_t day;
	double t_rx, tau_c;
	int i, first = !es.fixes, aid;
	double h_hold = 0.0;
	uint32_t t0;
	t_rx = epoch_time(n, obs, n_obs, eph_by_slot, &day, &tau_c);
	aid = hold_height(&h_hold) && !es.aid_off;
	if (es.aid_off)
		es.aid_off--;
	t0 = engine_hook_ticks();
	pvt_config_default(&cfg);
	if (n_obs >= 4 && !(aid && es.geo_wait)) {
		run_pvt(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, &cfg, sol);
		if (aid && (sol->status == PVT_SINGULAR_GEOMETRY || sol->status == PVT_TOO_FEW_SATELLITES ||
		            sol->status == PVT_EPHEMERIS_AGE || sol->status == PVT_RESIDUALS ||
		            (sol->status == PVT_OK && sol->pdop > ENGINE_3D_MAX_PDOP))) {
			/* one-sided sky (PDOP over the solver's limit, or a 3D fix too weak to beat a held height)
			 * or one below the mask: hold the height instead, and leave the 3D attempt out for a while.
			 * Also after a RESIDUALS refusal: the held height is one more redundancy, and the satellite the
			 * 3D geometry could not single out often can be with it (fault matrix wtzr6: a 2 km ephemeris
			 * error on slot 8 or 19, equally consistent without the height, is excluded with it).  And when
			 * a stale ephemeris left three: the solver says EPHEMERIS_AGE, not TOO_FEW_SATELLITES (pvt.c
			 * too_few), and without this retry such an epoch has no fix although the three and the height
			 * solve: four tracked would give nothing where three alone give an aided fix */
			int ok3d = sol->status == PVT_OK;
			dbg_solve(sol, t_rx, n_obs, 0); /* (an earlier attempt: its Q line) */
			es.geo_wait = ENGINE_GEO_RETRY_EPOCHS;
			pvt_config_default(&cfg);
			cfg.has_height_aid = 1;
			cfg.height_aid_m = h_hold;
			run_pvt(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, &cfg, sol);
			if (sol->status != PVT_OK && ok3d) {
				/* the held height disagrees with the satellites: back to the 3D fix, no aiding for a while */
				dbg_solve(sol, t_rx, n_obs, 0);
				es.geo_wait = 0;
				es.aid_off = ENGINE_AID_OFF_EPOCHS;
				pvt_config_default(&cfg);
				run_pvt(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, &cfg, sol);
			}
		}
	} else {
		if (es.geo_wait)
			es.geo_wait--;
		cfg.has_height_aid = 1; /* engine_epoch_solve only gets here with a held height (solvable) */
		cfg.height_aid_m = h_hold;
		run_pvt(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, &cfg, sol);
		if (sol->status != PVT_OK && n_obs >= 4)
			es.geo_wait = 0; /* try the 3D solution next epoch */
	}
	engine_hook_cost(first ? ENGINE_COST_FIRST_US : ENGINE_COST_WARM_US);
	es.t_pvt = engine_hook_ticks() - t0;
	if (sol->status == PVT_OK && GNSS_FIX_GATE) {
		int bad_bias = sol->clock_bias_s > ENGINE_MAX_BIAS_S || sol->clock_bias_s < -ENGINE_MAX_BIAS_S, jump = 0;
		if (es.have_ref) {
			uint64_t dn = n64 - es.ref_sample; /* no u64 -> double in this libgcc: two halves */
			double dt = ((double)(uint32_t)(dn >> 32) * 4294967296.0 + (double)(uint32_t)dn) / GNSS_FS_D;
			double d2 = 0.0, lim;
			for (i = 0; i < 3; i++) /* x0: the last accepted fix (written with have_ref, below) */
				d2 += (sol->ecef_m[i] - es.x0[i]) * (sol->ecef_m[i] - es.x0[i]);
			lim = ENGINE_MAX_JUMP_M + ENGINE_MAX_SPEED_MPS * dt;
			jump = dt < ENGINE_REF_MAX_AGE_S && d2 > lim * lim;
		}
		if (bad_bias || jump) {
			sol->status = PVT_IMPLAUSIBLE_SOLUTION;
			es.rejects++;
			es.have_x0 = 0; /* no warm start from it */
			if (bad_bias)
				clock_reanchor(); /* re-anchor the receiver clock on the transmit times */
			if (++es.reject_run >= ENGINE_MAX_REJECT_RUN) {
				es.have_ref = 0;
				es.reject_run = 0;
			}
		} else {
			es.reject_run = 0;
			es.have_ref = 1; /* the reference position is x0, which the PVT_OK branch below sets */
			es.ref_sample = n64;
		}
	}
	es.last_iter = sol->iterations;
	es.last_status = sol->status;
	es.last_n_used = sol->n_used;
	dbg_solve(sol, t_rx, n_obs, obs);
	m->ok = sol->status == PVT_OK;
	if (m->ok) {
		note_day(day, sol->time_s);
		es.x0[0] = sol->ecef_m[0];
		es.x0[1] = sol->ecef_m[1];
		es.x0[2] = sol->ecef_m[2];
		es.have_x0 = 1;
		es.fixes++;
		if (sol->height_aided) {
			es.fixes_2d++;
		} else if (sol->vdop < ENGINE_H3D_MAX_VDOP) {
			es.have_h3d = 1;
			es.h3d_m = (float)sol->height_m;
		}
		if (sol->clock_bias_s > GNSS_CLOCK_STEER_S || sol->clock_bias_s < -GNSS_CLOCK_STEER_S)
			clock_steer(sol->clock_bias_s);
		pvt_meas(sol, tau_c, cfg.sigma_m, m);
		hold_fix(sol, cfg.sigma_m);
	} else if (!es.fixes) {
		clock_reanchor(); /* never confirmed: re-anchor at the next attempt */
	}
	t0 = engine_hook_ticks();
	report_epoch(sol, tau_c);
	es.t_report = engine_hook_ticks() - t0;
	return m->ok;
}

/* ---- time-only epochs (engine.h) ---------------------------------------------------------------------- */

static void count_refused(void)
{
	if (es_hold.to_refused < 65535u)
		es_hold.to_refused++;
}

/* The NMEA record of a time-only epoch without a PVT fix: the held position as a manual-input position (GGA
 * quality 7, nmea.h) when the clock filter took the time, else "no fix" with the satellite list. */
static __attribute__((noinline)) void report_time_epoch(const pvt_solution_t *sol, double tau_c, int accepted)
{
	nav_report_sat_t view[GNSS_MAX_CH];
#if GNSS_KF
	if (ek.reported)
		return; /* the filter's position is the epoch's record (the time-only solution still times it) */
#endif
	nav_report_fix(sol, es.have_day ? es.rx_day : GLO_DAY_UNKNOWN, tau_c, view, engine_hook_view(view), &es_nmea);
	es_nmea.fix_type = 1; /* no GNSS position fix */
	es_nmea.hdop_x100 = es_nmea.pdop_x100 = es_nmea.vdop_x100 = 0;
	es_nmea.has_velocity = 0;
	if (accepted)
		es_nmea.quality = NMEA_QUALITY_MANUAL;
	else
		es_nmea.valid = 0;
}

/* A time-only solution at the held position (engine.h TIME-ONLY EPOCHS).  Returns 1 with *req filled when it
 * goes to the clock filter (accepted or refused by its gate: either way this epoch's time measurement), 0 when a
 * rule refused it (the caller may fall back to the PVT solution).  pvt_fix: the epoch has a PVT fix (its NMEA
 * record stays). */
static __attribute__((noinline)) int time_only(uint32_t n, const pvt_obs_t *obs, int n_obs, pvt_solution_t *sol,
                                               const glo_eph_t *const *eph_by_slot, glo_prop_t *const *prop_by_slot,
                                               int pvt_fix, engine_req_t *req)
{
	pvt_config_t cfg;
	pvt_hold_t h;
	pvt_time_t tt;
	int32_t day;
	double t_rx, tau_c;
	uint32_t now_s = engine_hook_ms() / 1000u;
	int cls, ok;
	t_rx = epoch_time(n, obs, n_obs, eph_by_slot, &day, &tau_c);
	hold_pos(h.pos_m);
	h.sigma_m = es_hold.sigma_cm / 100.0;
	pvt_config_default(&cfg);
	if (!GNSS_RAIM)
		cfg.raim_scale = 0.0;
	(void)pvt_solve_time(obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day, &h, &cfg, sol, &tt);
	engine_hook_cost(ENGINE_COST_TIME_US);
	cls = sol->n_used >= 2 ? ENGINE_MEAS_CHECKED : ENGINE_MEAS_SINGLE;
	ok = sol->status == PVT_OK;
	if (ok && (sol->clock_bias_s > ENGINE_MAX_BIAS_S || sol->clock_bias_s < -ENGINE_MAX_BIAS_S)) {
		ok = 0;
		clock_reanchor(); /* re-anchor the receiver clock on the transmit times */
	}
	if (ok && cls == ENGINE_MEAS_SINGLE) {
		if (tt.min_el_deg < GNSS_TO_SINGLE_MIN_EL_DEG) {
			ok = 0;
		} else {
			if (!es_hold.have_xcheck) { /* from boot: the first single-satellite solution starts the clock */
				es_hold.have_xcheck = 1;
				es_hold.xcheck_s = now_s;
			}
			ok = now_s - es_hold.xcheck_s <= GNSS_TO_SINGLE_MAX_S;
		}
	}
	dbg_time(sol, &tt, t_rx, n_obs, engine_solvable(n_obs) ? 0 : obs, ok); /* (O lines: the PVT's, if it ran) */
	if (!ok) {
		count_refused();
		if (!pvt_fix)
			report_time_epoch(sol, tau_c, 0);
		return 0;
	}
	note_day(day, sol->time_s);
	if (sol->clock_bias_s > GNSS_CLOCK_STEER_S || sol->clock_bias_s < -GNSS_CLOCK_STEER_S)
		clock_steer(sol->clock_bias_s);
	req->kind = ENGINE_REQ_SRC;
	req->glo_sod = sol->time_s;
	req->day = es.have_day ? es.rx_day : GLO_DAY_UNKNOWN;
	req->tau_c = tau_c;
	req->sigma_t = tt.sigma_s;
	req->has_drift = tt.has_drift;
	req->drift = sol->clock_drift;
	req->sigma_d = tt.sigma_drift;
	req->sigma_corr = tt.sigma_pos_s;
	req->cls = (uint8_t)cls;
	req->now_s = now_s;
	return 1;
}

/* The epoch's clock-filter measurement: the time-only solution at a usable held position when there is no PVT
 * fix, or only a weak one with TS_CFG_PREFER; else (or when the time-only rules refused it) the PVT solution. */
static void time_epoch(uint32_t n, const engine_ws_t *ws, int n_obs, const glo_eph_t *const *eph_by_slot,
                       glo_prop_t *const *prop_by_slot, const pvt_meas_t *m, engine_req_t *req)
{
	const int weak = m->ok && (m->aided || m->n_used < 5);
	es_hold.ts = TS_NONE;
	es_hold.ts_n = 0;
	if (ws->obs && n_obs >= 1 && engine_hold_usable() && (!m->ok || (weak && (es_hold.cfg & TS_CFG_PREFER))) &&
	    time_only(n, ws->obs, n_obs, ws->sol, eph_by_slot, prop_by_slot, m->ok, req))
		return;
	if (m->ok) {
		req->kind = ENGINE_REQ_FIX;
		req->glo_sod = m->time_s;
		req->day = es.have_day ? es.rx_day : GLO_DAY_UNKNOWN;
		req->tau_c = m->tau_c;
		req->sigma_t = m->sigma_t;
		req->has_drift = m->has_drift;
		req->drift = m->drift;
		req->sigma_d = m->sigma_d;
		req->sigma_corr = 0.0;
		req->cls = 0;
	}
}

/* ---- the navigation filter (engine.h, GNSS_KF) ---------------------------------------------------------- */

#if GNSS_KF
static uint32_t sigma_dm(double m)
{
	return m * 10.0 + 0.5 < 65535.0 ? (uint32_t)(m * 10.0 + 0.5) : 65535u;
}

/* $PGLNS,K (NMEA_CFG_DEBUG; firmware/gnss/nmea_out.h documents it): the filter's epoch */
static void dbg_kf(void)
{
	const nav_kf_out_t *o = &ek.out;
	sbuf_t s;
	if (!(engine_hook_nmea_cfg() & NMEA_CFG_DEBUG))
		return;
	s.n = 0;
	nt_s(&s, "$PGLNS,K,");
	nt_u(&s, engine_hook_ms());
	nt_c(&s, ',');
	nt_u(&s, ek.model);
	nt_c(&s, ',');
	nt_u(&s, o->quality);
	nt_c(&s, ',');
	nt_u(&s, o->n_pr);
	nt_c(&s, ',');
	nt_u(&s, o->n_rr);
	nt_c(&s, ',');
	nt_u(&s, o->n_refused);
	nt_c(&s, ',');
	nt_u(&s, o->valid ? sigma_dm(o->sigma_h_m) : 65535u);
	nt_c(&s, ',');
	nt_u(&s, o->valid ? sigma_dm(o->sigma_v_m) : 65535u);
	nt_c(&s, ',');
	nt_u(&s, (uint32_t)ek.kf.n - 8u);
	nt_c(&s, ',');
	nt_u(&s, ek.kf.restarts);
	nt_c(&s, ',');
	nt_u(&s, o->restarted);
	nt_c(&s, ',');
	nt_u(&s, o->height_row);
	(void)finish_dbg(&s, engine_hook_dbg_reserve());
}

/* The epoch's NMEA record from the filter.  HDOP / PDOP / VDOP: the geometry of the pseudoranges it took when there
 * were 4 or more, else its 1-sigma / sigma_m (the snapshot model's 5 m), so DOP x 5 m stays the accuracy estimate. */
static __attribute__((noinline)) void kf_report(double t_rx, double tau_c, double sigma_m)
{
	nav_report_sat_t view[GNSS_MAX_CH];
	pvt_solution_t *s = &ek.sol;
	const nav_kf_out_t *o = &ek.out;
	uint8_t *p = (uint8_t *)s;
	uint32_t i;
	int j, k;
	for (i = 0; i < sizeof(*s); i++)
		p[i] = 0;
	s->status = PVT_OK;
	s->solution_valid = 1;
	for (j = 0; j < 3; j++) {
		s->ecef_m[j] = o->ecef_m[j];
		s->velocity_mps[j] = o->velocity_mps[j];
	}
	s->clock_bias_s = o->clock_bias_s;
	s->clock_drift = o->clock_drift;
	s->has_velocity = 1;
	s->lat_deg = o->lat_deg;
	s->lon_deg = o->lon_deg;
	s->height_m = o->height_m;
	s->time_s = fmod(t_rx - o->clock_bias_s, GLO_SECONDS_PER_DAY);
	if (s->time_s < 0.0)
		s->time_s += GLO_SECONDS_PER_DAY;
	if (o->pdop > 0.0) {
		s->hdop = o->hdop;
		s->pdop = o->pdop;
		s->vdop = o->vdop;
	} else {
		s->hdop = o->sigma_h_m / sigma_m;
		s->vdop = o->sigma_v_m / sigma_m;
		s->pdop = sqrt(o->sigma_h_m * o->sigma_h_m + o->sigma_v_m * o->sigma_v_m) / sigma_m;
	}
	s->n_used = o->n_used;
	s->height_aided = (uint8_t)(o->n_pr < 4u);
	s->n_sats = o->n_sat;
	for (j = 0; j < s->n_sats; j++) {
		pvt_satinfo_t *si = &s->sats[j];
		si->slot = o->sat_slot[j];
		si->elevation_deg = o->sat_el_deg[j];
		si->azimuth_deg = o->sat_az_deg[j];
		for (k = 0; k < o->n_used; k++)
			if (o->used_slots[k] == si->slot)
				si->used = 1;
	}
	nav_report_fix(s, es.have_day ? es.rx_day : GLO_DAY_UNKNOWN, tau_c, view, engine_hook_view(view), &es_nmea);
	es_nmea.quality = o->quality; /* 1, or NMEA_QUALITY_ESTIMATED (6) while it coasts */
	ek.reported = 1;
	ek.record = 1;
}

/* The filter's epoch, after the snapshot solver (engine.h): t_rx / day / tau_c are the epoch's receiver time as it
 * started (have_t: the receiver clock was valid then), snap_ok: ws->sol is an accepted snapshot fix. */
static __attribute__((noinline)) void kf_epoch(uint64_t n64, const engine_ws_t *ws, int n_obs,
                                               const glo_eph_t *const *eph_by_slot, glo_prop_t *const *prop_by_slot,
                                               int have_t, double t_rx, int32_t day, double tau_c, int snap_ok)
{
	pvt_config_t pc;
	double dt = 1.0, h = 0.0;
	int has_h;
	ek_init();
	if (ek.have_n64) {
		uint64_t dn = n64 - ek.n64; /* no u64 -> double in this libgcc: two halves */
		dt = ((double)(uint32_t)(dn >> 32) * 4294967296.0 + (double)(uint32_t)dn) / GNSS_FS_D;
	}
	ek.n64 = n64;
	ek.have_n64 = 1;
	ek.stepped = 1; /* (steers from here on go straight to the filter) */
	if (ek.model == 0u)
		return;
	pvt_config_default(&pc);
	has_h = hold_height(&h);
	if (!have_t || !ws->obs)
		n_obs = 0;
	(void)nav_kf_step(&ek.kf, &ek.cfg, &pc, dt, ws->obs, n_obs, eph_by_slot, prop_by_slot, t_rx, day,
	                  snap_ok ? ws->sol : 0, has_h, h, &ek.out);
	if (ek.steer != 0.0) {
		nav_kf_steer(&ek.kf, ek.steer);
		ek.steer = 0.0;
	}
	if (ek.out.quality == NAV_KF_FIX) {
		ek.fixes++;
		if (ek.out.n_pr < 4u)
			ek.fixes_2d++;
	}
	dbg_kf();
	if (ek.out.quality != NAV_KF_NO_FIX && !ek.out.started && have_t)
		kf_report(t_rx, tau_c, pc.sigma_m);
	else if (ek.out.quality != NAV_KF_NO_FIX)
		ek.reported = 1; /* (the epoch it starts on: the snapshot's record stands, the same fix) */
}
#endif

void engine_set_nav_model(uint32_t m)
{
#if GNSS_KF
	ek_init();
	if (m > 3u || m == ek.model)
		return;
	ek.model = (uint8_t)m;
	nav_kf_stop(&ek.kf); /* (its state belongs to the old model) */
	ek.cfg.model = (uint8_t)(m ? m : ENGINE_NAV_MODEL_DEFAULT);
#else
	(void)m;
#endif
}

uint32_t engine_nav_model(void)
{
#if GNSS_KF
	ek_init();
	return ek.model;
#else
	return 0u;
#endif
}

uint32_t engine_kf_status(void)
{
#if GNSS_KF
	ek_init();
	return (ek.model && ek.out.valid ? sigma_dm(ek.out.sigma_h_m) : 65535u) |
	       (ek.kf.restarts > 255u ? 255u : ek.kf.restarts) << 16 | (uint32_t)(ek.model ? ek.out.quality : 0u) << 24 |
	       (uint32_t)ek.model << 28;
#else
	return 0u;
#endif
}

/* ---- the epoch ---------------------------------------------------------------------------------------------- */

void engine_epoch_solve(const engine_epoch_t *in, const engine_ws_t *ws, engine_req_t *req)
{
	uint32_t n = (uint32_t)in->n64;
	const glo_eph_t *eph_by_slot[GLO_MAX_SLOT + 1];
	glo_prop_t *prop_by_slot[GLO_MAX_SLOT + 1];
	pvt_meas_t m = {0}; /* (read only when m.ok: zeroed for the compiler) */
	int i, n_obs = in->n_obs;
#if GNSS_KF
	double kf_t_rx = 0.0, kf_tau_c = 0.0;
	int32_t kf_day = GLO_DAY_UNKNOWN;
	int kf_have_t = 0;
	ek_init();
	ek.stepped = ek.reanchor = ek.reported = ek.record = 0;
	ek.steer = 0.0;
#endif
	{ /* every field defined, also those a NONE request leaves out (they travel to the receiver) */
		static const engine_req_t none;
		*req = none;
	}
	if (es.clk.valid && GNSS_CLOCK_REBASE)
		pvt_rx_time_rebase(&es.clk, n); /* keep n - n0 far from the 32-bit wrap (pvt.h) */
	for (i = 0; i <= GLO_MAX_SLOT; i++) {
		eph_by_slot[i] = 0;
		prop_by_slot[i] = 0;
	}
	for (i = 0; i < n_obs; i++) {
		eph_by_slot[ws->obs[i].slot] = engine_hook_eph(in->obs_ch[i]);
		prop_by_slot[ws->obs[i].slot] = engine_hook_prop(in->obs_ch[i]);
	}
	es.t_pvt = es.t_report = 0;
	es.last_iter = 0;
	m.ok = 0;
#if GNSS_KF
	if (es.clk.valid && n_obs > 0 && ek.model) { /* the epoch's receiver time as the filter needs it (no side effect) */
		kf_t_rx = epoch_time(n, ws->obs, n_obs, eph_by_slot, &kf_day, &kf_tau_c);
		kf_have_t = 1;
	}
#endif
	if (engine_solvable(n_obs)) {
		(void)solve(n, in->n64, ws->obs, n_obs, ws->sol, eph_by_slot, prop_by_slot, &m);
	} else {
		es.last_status = 255;
		report_nofix_epoch();
	}
#if GNSS_KF
	/* the filter, before a time-only solution reuses ws->sol */
	kf_epoch(in->n64, ws, n_obs, eph_by_slot, prop_by_slot, kf_have_t, kf_t_rx, kf_day, kf_tau_c, m.ok);
#endif
	time_epoch(n, ws, n_obs, eph_by_slot, prop_by_slot, &m, req); /* the clock filter's measurement (engine.h) */
	req->pvt_fix = m.ok;
	req->aided = m.ok ? m.aided : 0u;
#if GNSS_KF
	if (ek.reanchor) { /* the next epoch's receiver time starts from a new anchor */
		nav_kf_stop(&ek.kf);
		ek.kf.restarts++;
	}
#endif
}

void engine_epoch_finish(const engine_req_t *req, const engine_ws_t *ws, const engine_verdict_t *v, engine_out_t *out)
{
	if (req->kind == ENGINE_REQ_SRC) {
		if (es_hold.to_fed < 65535u)
			es_hold.to_fed++;
		if (v->accepted && req->cls == ENGINE_MEAS_CHECKED) {
			es_hold.have_xcheck = 1;
			es_hold.xcheck_s = req->now_s;
		}
		es_hold.ts = req->cls == ENGINE_MEAS_SINGLE ? TS_HOLD_SINGLE : TS_HOLD;
		es_hold.ts_n = ws->sol->n_used;
		if (!req->pvt_fix)
			report_time_epoch(ws->sol, req->tau_c, v->accepted);
	} else if (req->kind == ENGINE_REQ_FIX) {
		if (v->accepted) {
			es_hold.have_xcheck = 1;
			es_hold.xcheck_s = engine_hook_ms() / 1000u;
		}
		es_hold.ts = req->aided ? TS_FIX_AIDED : TS_FIX;
	}
	if (v->has_label) { /* the clock filter's UTC time while it is valid (holdover epochs too) */
		es_nmea.has_time = 1;
		es_nmea.utc_cs = v->utc_cs;
		if (v->has_date) {
			es_nmea.has_date = 1;
			es_nmea.year = v->year;
			es_nmea.month = v->month;
			es_nmea.day = v->day;
		}
	}
	/* (time-only: no position fix; the filter coasting: not a fix either) */
	out->valid = es_nmea.valid && es_nmea.quality != NMEA_QUALITY_MANUAL && es_nmea.quality != NMEA_QUALITY_ESTIMATED;
	out->fix_type = es_nmea.fix_type;
	out->lat_e7 = es_nmea.lat_e7;
	out->lon_e7 = es_nmea.lon_e7;
	out->alt_msl_cm = es_nmea.alt_msl_cm;
	out->geoid_cm = es_nmea.geoid_sep_cm;
	out->pdop_x100 = es_nmea.pdop_x100;
	out->fixes = es.fixes;
	out->fixes_2d = es.fixes_2d;
#if GNSS_KF
	if (ek.model) {
		out->fixes = ek.fixes;
		out->fixes_2d = ek.fixes_2d;
	}
#endif
	out->rejects = es.rejects;
	out->t_pvt = es.t_pvt;
	out->t_report = es.t_report;
	out->last_status = es.last_status;
	out->last_n_used = es.last_n_used;
#if GNSS_KF
	/* the satellites of the epoch's fix: the filter's when the record is its own.  The snapshot solver's count is
	 * that of its last solve, which with 1 or 2 satellites was many epochs ago (it would show in $PGLNS,S "used" and
	 * on the status display). */
	if (ek.model && ek.record)
		out->last_n_used = ek.out.n_used;
#endif
	out->last_iter = es.last_iter;
	out->ts = es_hold.ts;
	out->ts_n = es_hold.ts_n;
}

pvt_rx_clock_t *engine_diag_clock(void)
{
	return &es.clk;
}

double engine_rx_time(uint32_t n)
{
	if (!es.clk.valid || !es.fixes)
		return -1.0;
	return pvt_rx_time_s(&es.clk, n);
}

/* ---- the position sentences --------------------------------------------------------------------------- */

static void emit(char *buf, int n, int gn)
{
	if (n <= 0)
		return;
	if (gn)
		nmea_retalk(buf, n, 'G', 'N');
	engine_hook_emit(buf, (uint32_t)n);
}

void engine_emit_epoch(void)
{
	const nmea_fix_t *f = &es_nmea;
	const uint32_t cfg = engine_hook_nmea_cfg();
	char buf[NMEA_MAX_SENTENCE];
	int gn = (cfg & NMEA_CFG_TALKER_GN) != 0, i, n;
	/* ZDA only when the last PPS edge before it marked this epoch's second (timing.h): gpsd pairs an edge
	 * with the time it read last */
	if ((cfg & NMEA_CFG_ZDA) && f->has_time && engine_hook_zda_ok())
		emit(buf, nmea_zda(f, buf, sizeof buf), gn);
	if (cfg & NMEA_CFG_GGA)
		emit(buf, nmea_gga(f, buf, sizeof buf), gn);
	if (cfg & NMEA_CFG_RMC)
		emit(buf, nmea_rmc(f, buf, sizeof buf), gn);
	if (cfg & NMEA_CFG_GSA)
		emit(buf, nmea_gsa(f, buf, sizeof buf), gn);
	if (cfg & NMEA_CFG_GSV) {
		n = nmea_gsv_count(f);
		for (i = 0; i < n; i++)
			emit(buf, nmea_gsv(f, i, buf, sizeof buf), (cfg & NMEA_CFG_GSV_GN) != 0);
	}
	if (cfg & NMEA_CFG_VTG)
		emit(buf, nmea_vtg(f, buf, sizeof buf), gn);
}
