/* timing.c -- see timing.h.  Main loop only; soft-float work happens once per epoch / per edge, a main-loop
 * pass without news costs a status read and a few integer compares. */
#include "timing.h"

#include <math.h>

#include "corr.h"
#include "ephemeris.h"
#include "fix.h"
#include "gnss.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "rx.h"

timing_t tm;
timing_cfg_t tm_cfg = {TM_CFG_DEFAULT, 0, GNSS_PPS_LIMIT_NS, 0u, 0u, 0u};

#define FS GNSS_FS_D
#define FS2 (GNSS_FS_D * GNSS_FS_D)
/* TCXO, two-state clock model (Brown & Hwang, compensated crystal: h0 = 2e-19, h_-2 = 2e-20) */
#define TM_SF 1.0e-19  /* s: white frequency noise, h0 / 2 */
#define TM_SG 3.95e-19 /* 1/s: random-walk frequency noise, 2 pi^2 h_-2 */
#define TM_GATE2 25.0                       /* (5 sigma)^2 */
#define TM_GATE_FLOOR (500e-9 * GNSS_FS_D)  /* samples: a time innovation below 500 ns always passes */
#define TM_DGATE_FLOOR (2e-9 * GNSS_FS_D)   /* samples/s: a drift innovation below 2 ppb always passes */
#define TM_SIGMA_T_MIN 20e-9
#define TM_SIGMA_D_MIN 1e-10
#define TM_PRIOR_X1 (5e-6 * GNSS_FS_D)      /* a-priori TCXO error (5 ppm) before a drift measurement */
#define TM_MAX_GAP_S 172800                 /* a longer gap between measurements: start again */
#define M48 0xFFFFFFFFFFFFull
#define MARGIN ((int64_t)GNSS_PPS_ARM_MARGIN_SAMPLES)

/* ---- the filter -------------------------------------------------------------------------------- */

/* Re-reference the state dk >= 0 seconds later: x0 += dk (fs + x1) (integer part into ref_n),
 * P = F P F' + Q(dk), F = [[1, dk], [0, 1]]. */
static void predict(int32_t dk)
{
	double d = (double)dk, adv = tm.x0 + d * (FS + tm.x1);
	int64_t w = (int64_t)floor(adv + 0.5);
	int32_t s = (int32_t)tm.ref_s + dk;
	tm.ref_n += (uint64_t)w;
	tm.x0 = adv - (double)w;
	tm.p00 += d * (2.0 * tm.p01 + d * tm.p11) + FS2 * (TM_SF * d + TM_SG * d * d * d / 3.0);
	tm.p01 += d * tm.p11 + FS2 * TM_SG * d * d / 2.0;
	tm.p11 += FS2 * TM_SG * d;
	while (s >= 86400) {
		s -= 86400;
		if (tm.ref_day != GLO_DAY_UNKNOWN)
			tm.ref_day++;
	}
	tm.ref_s = (uint32_t)s;
}

/* Time measurement: sample n is UTC second ref_s + frac (variance r, samples^2).  H = [1, frac]. */
static int update_time(uint64_t n, double frac, double r)
{
	double nu = (double)(int64_t)(n - tm.ref_n) - (tm.x0 + frac * (FS + tm.x1));
	double h0 = tm.p00 + frac * tm.p01, h1 = tm.p01 + frac * tm.p11, s = h0 + frac * h1 + r, k0, k1;
	if (nu * nu > TM_GATE2 * s && fabs(nu) > TM_GATE_FLOOR)
		return 0;
	k0 = h0 / s;
	k1 = h1 / s;
	tm.x0 += k0 * nu;
	tm.x1 += k1 * nu;
	tm.p00 -= k0 * h0;
	tm.p01 -= k0 * h1;
	tm.p11 -= k1 * h1;
	return 1;
}

/* Drift measurement z = fs x drift (samples/s, variance r).  H = [0, 1]. */
static int update_drift(double z, double r)
{
	double nu = z - tm.x1, h0 = tm.p01, h1 = tm.p11, s = h1 + r, k0, k1;
	if (nu * nu > TM_GATE2 * s && fabs(nu) > TM_DGATE_FLOOR)
		return 0;
	k0 = h0 / s;
	k1 = h1 / s;
	tm.x0 += k0 * nu;
	tm.x1 += k1 * nu;
	tm.p00 -= k0 * h0;
	tm.p01 -= k0 * h1;
	tm.p11 -= k1 * h1;
	return 1;
}

/* Start from one measurement: x1 from the drift (else 0, 5 ppm a priori), x0 from the time.  N(ref_s) =
 * n - frac (fs + x1) carries the drift's uncertainty: P = [[r + frac^2 p11, -frac p11], [., p11]]. */
static void init_filter(uint64_t n, int32_t day, uint32_t s, double frac, double r, int has_drift, double z, double rd)
{
	double a;
	int64_t w;
	tm.ref_day = day;
	tm.ref_s = s;
	tm.x1 = has_drift ? z : 0.0;
	tm.p11 = has_drift ? rd : TM_PRIOR_X1 * TM_PRIOR_X1;
	a = frac * (FS + tm.x1);
	w = (int64_t)floor(a + 0.5);
	tm.ref_n = n - (uint64_t)w;
	tm.x0 = (double)w - a;
	tm.p00 = r + frac * frac * tm.p11;
	tm.p01 = -frac * tm.p11;
	tm.n_acc = 1;
	tm.rej_run = 0;
	tm.state = TM_INIT;
	tm.retarget = 1;
}

/* Seconds from the reference second to second s of UTC day `day`: by the dates when both are known,
 * else the nearer day.  > TM_MAX_GAP_S when the dates are too far apart. */
static int32_t secs_from_ref(int32_t day, uint32_t s)
{
	int32_t d = (int32_t)s - (int32_t)tm.ref_s;
	if (day != GLO_DAY_UNKNOWN && tm.ref_day != GLO_DAY_UNKNOWN) {
		int32_t dd = day - tm.ref_day;
		if (dd > 2 || dd < -2)
			return TM_MAX_GAP_S + 1;
		return d + dd * 86400;
	}
	if (d >= 43200)
		d -= 86400;
	else if (d < -43200)
		d += 86400;
	return d;
}

int timing_measure(uint64_t n, double glo_sod, int32_t glo_day, double tau_c, double sigma_t_s, int has_drift,
                   double drift, double sigma_d)
{
	return timing_measure_src(n, glo_sod, glo_day, tau_c, sigma_t_s, has_drift, drift, sigma_d, 0.0, TM_MEAS_FIX);
}

int timing_measure_src(uint64_t n, double glo_sod, int32_t glo_day, double tau_c, double sigma_t_s, int has_drift,
                       double drift, double sigma_d, double sigma_corr_s, int cls)
{
	int32_t day, dk;
	double sod, frac, r, rd = 0.0, z = 0.0;
	uint32_t s;
	if (tm.fault)
		return 0;
	glo_glonass_to_utc(glo_day, glo_sod, tau_c, &day, &sod);
	s = (uint32_t)floor(sod);
	if (s > 86399u)
		s = 86399u;
	frac = sod - (double)s;
	if (sigma_t_s < TM_SIGMA_T_MIN)
		sigma_t_s = TM_SIGMA_T_MIN;
	r = sigma_t_s * FS;
	r *= r;
	if (has_drift) {
		if (sigma_d < TM_SIGMA_D_MIN)
			sigma_d = TM_SIGMA_D_MIN;
		rd = sigma_d * FS;
		rd *= rd;
		z = drift * FS;
	}
	if (tm.state == TM_NONE) {
		init_filter(n, day, s, frac, r, has_drift, z, rd);
		return 1;
	}
	if (tm.ref_day == GLO_DAY_UNKNOWN && day != GLO_DAY_UNKNOWN) {
		/* the date became known: the reference's day is the measurement's, less the midnights between */
		int32_t d = secs_from_ref(GLO_DAY_UNKNOWN, s), t = (int32_t)tm.ref_s + d;
		tm.ref_day = day - (t >= 86400 ? 1 : 0) + (t < 0 ? 1 : 0);
	}
	dk = secs_from_ref(day, s);
	if (dk < 0 || dk > TM_MAX_GAP_S) { /* time went backwards, or a very long gap: start again */
		init_filter(n, day, s, frac, r, has_drift, z, rd);
		return 1;
	}
	predict(dk);
	if (!update_time(n, frac, r)) {
		tm_cfg.rejects++;
		/* still initialising: the newer solution is as likely right -- start from it (valid then needs
		 * GNSS_TIME_INIT_N consistent ones in a row); valid: refused, and after GNSS_TIME_REJECT_RUN in a
		 * row the filter (not the solutions) was wrong -- unless the refused one is a single satellite's
		 * (TM_MEAS_SINGLE): nothing has checked it, so a run of them may as well be that satellite (or the
		 * held position) gone wrong; it counts for the output (off after 2) but never restarts a valid filter */
		if (tm.state == TM_INIT)
			init_filter(n, day, s, frac, r, has_drift, z, rd);
		else if (++tm.rej_run >= GNSS_TIME_REJECT_RUN && cls != TM_MEAS_SINGLE)
			init_filter(n, day, s, frac, r, has_drift, z, rd);
		if (tm.rej_run > 250u)
			tm.rej_run = 250u;
		return 0;
	}
	tm.rej_run = 0;
	if (has_drift)
		(void)update_drift(z, rd);
	if (sigma_corr_s > 0.0) { /* the correlated floor (timing.h): this part of the error does not average down */
		double f = sigma_corr_s * FS;
		if (tm.p00 < f * f)
			tm.p00 = (float)(f * f);
	}
	if (tm.n_acc < 255u)
		tm.n_acc++;
	if (tm.state == TM_INIT && tm.n_acc >= GNSS_TIME_INIT_N)
		tm.state = TM_VALID;
	tm.retarget = 1;
	return 1;
}

void timing_stream_fault(void) { tm.fault = 1; }

/* ---- predictions -------------------------------------------------------------------------------- */

/* seconds from UTC second ref_s to sample n */
static double secs_of(uint64_t n) { return ((double)(int64_t)(n - tm.ref_n) - tm.x0) / (FS + tm.x1); }

/* variance (samples^2) of the predicted sample of the instant k seconds after ref_s */
static double var_at(double k)
{
	double v = tm.p00 + k * (2.0 * tm.p01 + k * tm.p11);
	if (k > 0.0)
		v += FS2 * (TM_SF * k + TM_SG * k * k * k / 3.0);
	return v;
}

static uint32_t ns_of_var(double v)
{
	double ns = sqrt(v > 0.0 ? v : 0.0) * (1e9 / FS);
	return ns >= 4.0e9 ? 0xFFFFFFFEu : (uint32_t)(ns + 0.5);
}

/* the filter is usable at sample n: valid, and the predicted 1-sigma there (*ns) <= GNSS_TIME_VALID_MAX_NS */
static int good_at(uint64_t n, uint32_t *ns)
{
	if (tm.state != TM_VALID || tm.fault)
		return 0;
	*ns = ns_of_var(var_at(secs_of(n)));
	return *ns <= GNSS_TIME_VALID_MAX_NS;
}

int timing_valid(void) { return tm.state == TM_VALID && !tm.fault; }

static uint32_t holdover_s(void)
{
	uint64_t e = fix.last_epoch_sample;
	if (tm.state == TM_NONE || e < tm.ref_n)
		return 0;
	/* + the refused measurements in a row: each re-referenced the filter to its own second before the gate
	 * refused it (timing_measure_src), so without them a refusing epoch would read as measured (state V) */
	e = (e - tm.ref_n) / GNSS_FIX_PERIOD_SAMPLES + tm.rej_run;
	return e > 0xFFFFFFu ? 0xFFFFFFu : (uint32_t)e;
}

static uint32_t state_code(void)
{
	uint32_t ns;
	if (tm.fault)
		return TM_FAULT;
	if (tm.state != TM_VALID)
		return tm.state;
	if (!good_at(fix.last_epoch_sample, &ns))
		return TM_EXPIRED;
	return holdover_s() ? TM_HOLD : TM_VALID;
}

/* ---- PPS scheduler -------------------------------------------------------------------------------- */

/* a 48-bit core value -> the 64-bit sample index nearest to `near` */
static uint64_t ext48(uint64_t raw, uint64_t near)
{
	uint64_t v = (near & ~M48) | (raw & M48);
	if (v > near + (1ull << 47) && v >= (1ull << 48))
		v -= 1ull << 48;
	else if (v + (1ull << 47) < near)
		v += 1ull << 48;
	return v;
}

static void output(int on)
{
	uint32_t inv = (tm_cfg.cfg & TM_CFG_INVERT) ? HAL_PPS_INVERT : 0u;
	if ((uint8_t)on == tm.out_on)
		return;
	hal_pps_ctrl(on ? (HAL_PPS_OUTPUT_EN | inv) : inv);
	tm.out_on = (uint8_t)on;
}

/* The first edge at or after sample `from`: its target, the period (samples per UTC second) and the
 * predicted 1-sigma there (tm.unc_ns). */
static uint64_t next_edge(uint64_t from, uint32_t *period)
{
	double R = FS + tm.x1, off = (double)tm_cfg.offset_ns * 1e-9 * R;
	double k = ceil(((double)(int64_t)(from - tm.ref_n) - tm.x0 - off) / R);
	uint64_t e = tm.ref_n + (uint64_t)(int64_t)floor(tm.x0 + k * R + off + 0.5);
	if ((int64_t)(e - from) < 0) {
		k += 1.0;
		e = tm.ref_n + (uint64_t)(int64_t)floor(tm.x0 + k * R + off + 0.5);
	}
	*period = (uint32_t)floor(R + 0.5);
	tm.unc_ns = ns_of_var(var_at(k));
	return e;
}

void timing_poll(uint64_t now, int streaming)
{
	uint32_t st, fired, per;
	uint64_t last48, e;
	if (!hal_pps_present())
		return;
	hal_pps_status(&st, &last48);
	fired = st >> HAL_PPS_FIRED_SHIFT;
	if (fired != tm.fired) {
		if (tm.out_on)
			tm_cfg.edges += (fired - tm.fired) & 0xFFFFFFu;
		tm.fired = fired;
		if (tm.has_target && streaming && tm.period)
			tm.core_target = ext48(last48, now) + tm.period; /* the core re-armed itself */
		tm.retarget = 1;
	}
	if ((st & HAL_PPS_LATE) && !tm.late_seen) {
		tm.late_seen = 1;
		tm_cfg.lates++;
		tm.retarget = 1;
	}
	if (streaming && !tm.fault && (hal_stream_faults() != gnss_stream_faults_base() || corr_sample_drop_pending()))
		tm.fault = 1; /* g no longer equals the core's count: every edge would be shifted -- off for good */
	if (!streaming || tm.fault || tm.state != TM_VALID || !(st & HAL_PPS_RUNNING)) {
		output(0);
		return;
	}
	if (tm.retarget || !(st & HAL_PPS_ARMED) || !tm.has_target) {
		/* an armed edge this close is left alone (a new arm would replace it, or arrive too late); the
		 * pass after its edge arms the next one */
		if ((st & HAL_PPS_ARMED) && tm.has_target && (int64_t)(tm.core_target - now) > 0 &&
		    (int64_t)(tm.core_target - now) <= MARGIN)
			goto enable;
		e = next_edge(now + (uint64_t)MARGIN, &per);
		if (tm.unc_ns > GNSS_TIME_VALID_MAX_NS) { /* expired in holdover */
			output(0);
			return;
		}
		if (!(st & HAL_PPS_ARMED) || !tm.has_target || e != tm.core_target || per != tm.period) {
			hal_pps_arm(e, GNSS_PPS_WIDTH_SAMPLES, per);
			tm.core_target = e;
			tm.period = per;
			tm.has_target = 1;
			tm.late_seen = 0;
			st |= HAL_PPS_ARMED;
		}
		tm.retarget = 0;
	}
enable:
	/* off also after two time-gate refusals in a row: the solutions or the filter are off -- no edge until
	 * that is clear (an accepted solution, or the restart after GNSS_TIME_REJECT_RUN) */
	if (!(tm_cfg.cfg & TM_CFG_ENABLE) || tm.unc_ns > tm_cfg.limit_ns || tm.rej_run >= 2u) {
		output(0);
	} else if (!tm.out_on && (st & HAL_PPS_ARMED)) {
		/* on only between pulses (a pin rising mid-pulse is an edge at the wrong time): the last pulse
		 * over and the next edge at least MARGIN away */
		int64_t since = (int64_t)(now - ext48(last48, now));
		if ((int64_t)(tm.core_target - now) >= MARGIN &&
		    (since < 0 || since >= (int64_t)GNSS_PPS_WIDTH_SAMPLES + MARGIN))
			output(1);
	}
}

/* ---- the fix grid and the NMEA labels ------------------------------------------------------------ */

void timing_align(uint64_t now)
{
	uint64_t nxt = rx.fix_next, last = nxt - GNSS_FIX_PERIOD_SAMPLES, want;
	double R = FS + tm.x1, k;
	uint32_t ns;
	if (!hal_pps_present() || (tm_cfg.cfg & (TM_CFG_ENABLE | TM_CFG_ALIGN)) != (TM_CFG_ENABLE | TM_CFG_ALIGN) ||
	    !good_at(nxt, &ns))
		return;
	/* the second whose aligned instant falls in [last + 0.95 s, last + 1.95 s): the open block keeps at least
	 * GNSS_FIT_MIN_DUMPS (a shorter one would cost that epoch its measurements); the first move makes one
	 * block of up to 1.95 s, every later one moves the instant by the drift (~8 samples) */
	k = ceil(((double)(int64_t)(last + GNSS_FIX_PERIOD_SAMPLES - GNSS_FIX_PERIOD_SAMPLES / 20u - tm.ref_n) - tm.x0 -
	          GNSS_EPOCH_ALIGN_SAMPLES) / R);
	want = tm.ref_n + (uint64_t)(int64_t)floor(tm.x0 + k * R + 0.5) + GNSS_EPOCH_ALIGN_SAMPLES;
	if (want == nxt || (int64_t)(want - now) < MARGIN || (int64_t)(nxt - now) < MARGIN)
		return; /* aligned, or too close to move safely (the next epoch tries again) */
	rx_move_fix_next(want);
}

int timing_label_get(uint64_t n, timing_label_t *l)
{
	int32_t day = tm.ref_day;
	int64_t cs;
	uint32_t ns;
	l->has_date = 0;
	if (!good_at(n, &ns))
		return 0;
	if (!hal_pps_present() || !tm.has_target)
		tm.unc_ns = ns; /* (once an edge is armed: the uncertainty at the pending edge, timing_poll) */
	cs = (int64_t)floor(((double)tm.ref_s + secs_of(n)) * 100.0 + 0.5);
	while (cs >= 8640000) {
		cs -= 8640000;
		if (day != GLO_DAY_UNKNOWN)
			day++;
	}
	while (cs < 0) {
		cs += 8640000;
		if (day != GLO_DAY_UNKNOWN)
			day--;
	}
	l->utc_cs = (uint32_t)cs;
	if (day != GLO_DAY_UNKNOWN) {
		int y, m, d;
		glo_day_to_ymd(day, &y, &m, &d);
		l->has_date = 1;
		l->year = (uint16_t)y;
		l->month = (uint8_t)m;
		l->day = (uint8_t)d;
	}
	return 1;
}

int timing_zda_ok(uint64_t n)
{
	uint32_t st;
	uint64_t last48, last;
	int64_t d;
	if (!tm.out_on || !timing_valid())
		return 1;
	hal_pps_status(&st, &last48);
	last = ext48(last48, n);
	d = (int64_t)(n - last);
	if (d > 2 * (int64_t)GNSS_FIX_PERIOD_SAMPLES || d < -2 * (int64_t)GNSS_FIX_PERIOD_SAMPLES)
		return 1; /* no edge in the last 2 s: nothing for a client to pair the time with */
	/* the edge's second (the offset taken out) against the epoch's */
	return (int64_t)floor(secs_of(last) - (double)tm_cfg.offset_ns * 1e-9 + 0.5) == (int64_t)floor(secs_of(n));
}

/* ---- registers, $PGLNS,T --------------------------------------------------------------------------- */

uint32_t timing_state_reg(void)
{
	uint32_t v = state_code();
	if (hal_pps_present()) {
		uint32_t st;
		uint64_t last;
		hal_pps_status(&st, &last);
		v |= 1u << 4;
		if (st & HAL_PPS_ARMED)
			v |= 1u << 6;
		if (st & HAL_PPS_RUNNING)
			v |= 1u << 7;
	}
	if (tm.out_on)
		v |= 1u << 5;
	return v | holdover_s() << 8;
}

uint32_t timing_unc_reg(void) { return tm.state == TM_VALID && !tm.fault ? tm.unc_ns : 0xFFFFFFFFu; }

void timing_set_cfg(uint32_t v)
{
	tm_cfg.cfg = v & TM_CFG_MASK;
	if (tm.out_on) { /* off now; timing_poll switches it on again between pulses, with the new INVERT */
		hal_pps_ctrl(tm_cfg.cfg & TM_CFG_INVERT ? HAL_PPS_INVERT : 0u);
		tm.out_on = 0;
	}
	tm.retarget = 1;
}

void timing_set_offset(int32_t ns)
{
	tm_cfg.offset_ns = ns > GNSS_PPS_OFFSET_MAX_NS ? GNSS_PPS_OFFSET_MAX_NS
	                   : ns < -GNSS_PPS_OFFSET_MAX_NS ? -GNSS_PPS_OFFSET_MAX_NS : ns;
	tm.retarget = 1;
}

void timing_set_limit(uint32_t ns)
{
	tm_cfg.limit_ns = ns;
	tm.retarget = 1;
}

void timing_report(timing_report_t *r)
{
	static const char S[] = "NIVHFE";
	uint32_t code = state_code();
	r->state = S[code];
	r->has_clock = tm.state != TM_NONE;
	r->unc_ns = tm.unc_ns > 99999999u ? 99999999u : tm.unc_ns;
	r->bias_ns = 0;
	r->drift_ppt = 0;
	if (r->has_clock) {
		/* where UTC second ref_s falls in the counter's nominal second (n = k fs): the sample clock's bias
		 * against UTC(SU) modulo 1 s -- positive: the counter's second comes first */
		double ph = (double)(uint32_t)(tm.ref_n % GNSS_FIX_PERIOD_SAMPLES) + tm.x0, ppt = tm.x1 / FS * 1e12;
		if (ph > FS / 2.0)
			ph -= FS;
		r->bias_ns = (int32_t)floor(ph * (1e9 / FS) + 0.5);
		r->drift_ppt = ppt > 9999999.0 ? 9999999 : ppt < -9999999.0 ? -9999999 : (int32_t)floor(ppt + 0.5);
	}
	r->holdover_s = holdover_s();
	if (r->holdover_s > 99999u)
		r->holdover_s = 99999u;
	if (!hal_pps_present())
		r->pps = '-';
	else if (tm.out_on)
		r->pps = 'O';
	else if (!(tm_cfg.cfg & TM_CFG_ENABLE))
		r->pps = 'D';
	else if (code == TM_VALID || code == TM_HOLD)
		r->pps = 'A';
	else
		r->pps = 'X';
}

void timing_reset(void)
{
	uint8_t *p = (uint8_t *)&tm;
	uint32_t i;
	for (i = 0; i < sizeof tm; i++)
		p[i] = 0;
	tm.ref_day = GLO_DAY_UNKNOWN;
	tm.unc_ns = 0xFFFFFFFFu;
	if (hal_pps_present()) {
		uint32_t st;
		uint64_t last;
		hal_pps_ctrl(tm_cfg.cfg & TM_CFG_INVERT ? HAL_PPS_INVERT : 0u); /* output off: the old schedule may
		                                                                  still fire, with the pin low */
		hal_pps_status(&st, &last);
		tm.fired = st >> HAL_PPS_FIRED_SHIFT;
	}
}
