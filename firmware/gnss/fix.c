/* fix.c -- see fix.h. */
#include "fix.h"
#include "nmea_out.h"

#include "gnss.h"
#include "gnss_cfg.h"
#include "hal.h"
#include "nav_report.h"
#include "rx.h"
#include "timing.h"
#include "uart.h"
#if GNSS_ENGINE
#include "engine_msg.h"
#endif

fix_state_t fix;

#define FIX_MAX_FIT_RMS_M 30.0 /* a block whose straight-line residual exceeds this is not a measurement */

_Static_assert(TM_MEAS_CHECKED == 1 && TM_MEAS_SINGLE == 2, "engine.c ENGINE_MEAS_CHECKED / _SINGLE");

#if GNSS_ENGINE
/* ---- the engine channel (GNSS_ENGINE 1 / 2: the position engine on the STM32, engine_msg.h) ---------------- */
_Static_assert(ENGINE_MAX_OBS >= GNSS_MAX_CH, "engine_msg.h ENGINE_MAX_OBS");
#define FIX_ENG_TIMEOUT_MS 1500u /* no REQ / OUT this long after the EPOCH / VERDICT: the engine is not there */
#ifndef FIX_ENG_TXQ
#define FIX_ENG_TXQ 2048u       /* messages wait here for the link's 128-byte engine FIFO (eng_sync's burst: ~1.8 KB) */
#endif
_Static_assert(FIX_ENG_TXQ >= EM_EPOCH_MAX + EM_VERDICT_LEN + 2 * EM_OVERHEAD, "an EPOCH and its VERDICT fit");
_Static_assert(GNSS_MAX_CH <= 32, "fe.eph_pending: a bit per channel");
#define FIX_ENG_SYNC_ROOM 128u  /* eng_sync's RESET and its nine CFGs at most (115 bytes framed) go out in one piece */
/* fe.wrote: the settings written since this start (the engine's copy of one of these does not replace it) */
enum { FE_W_NMEA = 1, FE_W_ALT_HOLD = 2, FE_W_HOLD_CFG = 4, FE_W_NAV_MODEL = 8 };
/* our HELLO: this receiver takes the settings of an engine that ran on while it restarted (engine_msg.h); in
 * shadow mode its own engine is the reference, and the STM32's gets this side's settings as they are */
#if GNSS_ENGINE == 1
#define FIX_ENG_HELLO_ROLE EM_ROLE_RECEIVER_BOOT
#else
#define FIX_ENG_HELLO_ROLE EM_ROLE_RECEIVER
#endif

static struct {
	uint8_t txq[FIX_ENG_TXQ];
	uint32_t tx_head, tx_tail;
	em_parser_t ps;
	em_out_t mirror;          /* the engine's last OUT (its registers between epochs) */
	engine_req_t req;
	uint8_t got_req, got_out;
	uint8_t alive;            /* the engine answers: its HELLO, or (GNSS_ENGINE 1) its answer to an epoch, was the
	                             last thing heard of it; cleared when an epoch goes unanswered */
	uint8_t hello_sent;       /* our own HELLO has gone (once per start, as soon as the channel is there) */
	uint8_t sync_pending;     /* the engine said HELLO: eng_sync as soon as the queue has FIX_ENG_SYNC_ROOM */
	uint8_t wrote;            /* FE_W_* */
	uint8_t st;               /* GNSS_ENGINE 1: 0 idle, 1 EPOCH sent (waiting for REQ), 2 VERDICT sent (for OUT) */
	uint64_t n64;             /* the epoch in flight */
	uint32_t t_ms;            /* when its last message went out */
	int32_t alt_hold;         /* the registers the engine owns, as last written (re-sent after its HELLO) */
	int32_t stage[3];
	uint32_t sigma, hold_cfg;
	uint32_t nav_model;       /* NAV_MODEL as last written (re-sent after the engine's HELLO) */
	uint32_t kf_status;       /* KF_STATUS from the engine's last EM_E_KF */
	uint8_t have_pos;
	uint32_t eph_pending;     /* channels whose EPH is still to go: sent as the queue has room, before the next EPOCH */
	uint8_t link_wait;        /* GNSS_ENGINE 1: an epoch waits for the queue (since t_ms) */
	uint32_t tx_dropped, rx_msgs, lost_epochs;
	uint32_t mismatch_req, mismatch_out, compared; /* GNSS_ENGINE 2 */
	engine_req_t local_req;   /* GNSS_ENGINE 2: the local engine's, to compare with the STM32's */
	engine_out_t local_out;
	uint8_t defaults;         /* fe_defaults has run */
} fe; /* (zeroed: no 3 KB copy in .data; the non-zero starting values come from fe_defaults) */

/* what the registers read before the engine's first OUT, once from boot (they survive a stream restart) */
static void fe_defaults(void)
{
	int i;
	if (fe.defaults)
		return;
	fe.defaults = 1;
	for (i = 0; i < 3; i++) {
		fe.mirror.hold_reg[i] = INT32_MIN;
		fe.stage[i] = HOLD_STAGE_NONE;
	}
	fe.mirror.hold_sigma = HOLD_SIGMA_NONE;
	fe.alt_hold = ENGINE_ALT_HOLD_NONE;
	fe.hold_cfg = TS_CFG_DEFAULT;
	fe.nav_model = ENGINE_NAV_MODEL_DEFAULT;
}

static const uint8_t no_payload[1];

static void eng_send(uint8_t type, const uint8_t *payload, uint32_t n)
{
	uint8_t frame[EM_MAX_PAYLOAD + EM_OVERHEAD];
	uint32_t len = em_frame(type, payload, n, frame), i;
	if (!hal_eng_present())
		return; /* (no engine channel: the host model before its engine is attached) */
	if (len == 0 || FIX_ENG_TXQ - (fe.tx_head - fe.tx_tail) < len) {
		fe.tx_dropped++;
		return;
	}
	for (i = 0; i < len; i++)
		fe.txq[(fe.tx_head + i) % FIX_ENG_TXQ] = frame[i];
	fe.tx_head += len;
}

static uint32_t eng_room(void)
{
	return FIX_ENG_TXQ - (fe.tx_head - fe.tx_tail);
}

static void eng_cfg(uint8_t id, uint32_t v)
{
	uint8_t p[8];
	eng_send(EM_CFG, p, em_put_cfg(p, id, v));
}

/* channel c's ephemeris (or none) for the engine: 0 when the queue has no room for it yet */
static int eng_eph(uint32_t c)
{
	uint8_t p[EM_EPH_LEN];
	const gch_t *g = rx.t ? &rx.t->ch[c] : 0;
	uint32_t n = em_put_eph(p, (uint8_t)c, g && g->have_eph ? &g->eph : 0);
	if (eng_room() < n + EM_OVERHEAD)
		return 0;
	eng_send(EM_EPH, p, n);
	return 1;
}

/* the ephemerides still to go, as far as the queue has room (they come in bursts: every channel decodes its
 * frame at the same GLONASS string boundary); 1 when none is left -- an EPOCH goes only then, so the engine never
 * pairs a measurement with a satellite's ephemeris that has changed or gone */
static int eng_eph_flush(void)
{
	uint32_t c;
	for (c = 0; fe.eph_pending && c < GNSS_MAX_CH; c++)
		if (fe.eph_pending >> c & 1u) {
			if (!eng_eph(c))
				return 0;
			fe.eph_pending &= ~(1u << c);
		}
	return fe.eph_pending == 0;
}

/* the register writes the STM32's engine owns: kept here (eng_sync sends them again after its restart) and sent */
static void keep_alt_hold(int32_t cm)
{
	fe.alt_hold = cm;
	fe.wrote |= FE_W_ALT_HOLD;
	eng_cfg(EM_CFG_ALT_HOLD, (uint32_t)cm);
}
static void keep_stage(int i, int32_t v)
{
	if (i >= 0 && i < 3)
		fe.stage[i] = v;
	eng_cfg((uint8_t)(EM_CFG_POS_LAT + i), (uint32_t)v);
}
static void keep_commit(uint32_t sigma_cm)
{
	fe.sigma = sigma_cm;
	fe.have_pos = 1;
	eng_cfg(EM_CFG_POS_SIGMA, sigma_cm);
}
static void keep_clear(void)
{
	fe.have_pos = 0;
	eng_cfg(EM_CFG_POS_STATE, 0);
}
static void keep_cfg(uint32_t v)
{
	fe.hold_cfg = v & TS_CFG_DEFAULT;
	fe.wrote |= FE_W_HOLD_CFG;
	eng_cfg(EM_CFG_TIME_SRC_CFG, v);
}
static void keep_nav_model(uint32_t v)
{
	if (v > 3u)
		return;
	fe.nav_model = v;
	fe.wrote |= FE_W_NAV_MODEL;
	eng_cfg(EM_CFG_NAV_MODEL, v);
}

#if GNSS_ENGINE == 1
/* A setting the engine holds, sent ahead of the HELLO that answers ours: it ran on while this receiver restarted
 * (engine_msg.h).  It becomes the register's value, as if it had been written here -- unless the register has been
 * written since this start: that write is newer, and eng_sync sends it after the engine's HELLO. */
static void eng_adopt(uint8_t id, uint32_t v)
{
	switch (id) {
	case EM_CFG_NMEA:
		if (!(fe.wrote & FE_W_NMEA))
			nmea_cfg = v;
		break;
	case EM_CFG_ALT_HOLD:
		if (!(fe.wrote & FE_W_ALT_HOLD))
			fe.alt_hold = (int32_t)v;
		break;
	case EM_CFG_TIME_SRC_CFG:
		if (!(fe.wrote & FE_W_HOLD_CFG))
			fe.hold_cfg = v & TS_CFG_DEFAULT;
		break;
	case EM_CFG_NAV_MODEL:
		if (!(fe.wrote & FE_W_NAV_MODEL) && v <= 3u)
			fe.nav_model = v;
		break;
	default:
		break;
	}
}
#endif

/* the engine (re)started, or answered our HELLO: everything it keeps, again (a held position it has, it keeps;
 * one written here goes again; after its own restart it surveys again itself) */
static void eng_sync(void)
{
	uint32_t c;
	eng_send(EM_RESET, no_payload, 0);
	eng_cfg(EM_CFG_MODE, GNSS_ENGINE);
	eng_cfg(EM_CFG_NMEA, nmea_cfg);
	eng_cfg(EM_CFG_ALT_HOLD, (uint32_t)fe.alt_hold);
	eng_cfg(EM_CFG_TIME_SRC_CFG, fe.hold_cfg);
	eng_cfg(EM_CFG_NAV_MODEL, fe.nav_model);
	if (fe.have_pos) {
		eng_cfg(EM_CFG_POS_LAT, (uint32_t)fe.stage[0]);
		eng_cfg(EM_CFG_POS_LON, (uint32_t)fe.stage[1]);
		eng_cfg(EM_CFG_POS_HGT, (uint32_t)fe.stage[2]);
		eng_cfg(EM_CFG_POS_SIGMA, fe.sigma);
	}
	if (rx.t)
		for (c = 0; c < rx.n_hw; c++)
			fe.eph_pending |= 1u << c;
	eng_eph_flush();
}

#if GNSS_ENGINE == 2
static int same_d(double a, double b) /* bit for bit (no memcmp in the SoC's libc) */
{
	union {
		double d;
		uint64_t u;
	} x, y;
	x.d = a;
	y.d = b;
	return x.u == y.u;
}
#endif

static void eng_drain(void)
{
	while (fe.tx_tail != fe.tx_head && hal_eng_putc(fe.txq[fe.tx_tail % FIX_ENG_TXQ]))
		fe.tx_tail++;
}

/* the link both ways: queued messages into the FIFO (pending ephemerides as room appears), the engine's out of it */
static void eng_poll(void)
{
	int b, budget = 2048;
	if (!fe.hello_sent && hal_eng_present() && eng_room() >= EM_OVERHEAD + 2u) {
		/* this receiver has just started: an engine that ran on meanwhile answers (engine_msg.h).  Without
		 * it, after a restart of the FPGA's CPU alone, fe.alive stayed 0 and the registers read their boot
		 * values while the engine went on with the old settings. */
		uint8_t p[4];
		fe.hello_sent = 1;
		eng_send(EM_HELLO, p, em_put_hello(p, FIX_ENG_HELLO_ROLE));
	}
	eng_drain();
	if (fe.eph_pending) {
		eng_eph_flush();
		eng_drain();
	}
	while (budget-- > 0 && (b = hal_eng_getc()) >= 0) {
		uint8_t ver, role;
		if (!em_feed(&fe.ps, (uint8_t)b))
			continue;
		fe.rx_msgs++;
		switch (fe.ps.type) {
		case EM_E_HELLO:
			if (em_get_hello(fe.ps.buf, fe.ps.len, &ver, &role) == 0 && role == EM_ROLE_ENGINE) {
				fe.alive = 1;
				fe.sync_pending = 1; /* (below, once the queue has the room: two HELLOs can come close together) */
			}
			break;
#if GNSS_ENGINE == 1
		case EM_E_CFG: {
			uint8_t id;
			uint32_t v;
			if (em_get_cfg(fe.ps.buf, fe.ps.len, &id, &v) == 0)
				eng_adopt(id, v);
			break;
		}
#endif
		case EM_REQ:
			fe.got_req = em_get_req(fe.ps.buf, fe.ps.len, &fe.req) == 0;
#if GNSS_ENGINE == 1
			if (fe.got_req)
				fe.alive = 1; /* (it answers again after an epoch it missed) */
#endif
#if GNSS_ENGINE == 2
			if (fe.got_req) {
				const engine_req_t *a = &fe.local_req, *q = &fe.req;
				fe.mismatch_req += !(a->kind == q->kind &&
				                     (a->kind == ENGINE_REQ_NONE || /* (no measurement: nothing else to compare) */
				                      (a->has_drift == q->has_drift && a->cls == q->cls && a->day == q->day &&
				                       same_d(a->glo_sod, q->glo_sod) && same_d(a->tau_c, q->tau_c) &&
				                       same_d(a->sigma_t, q->sigma_t) && same_d(a->drift, q->drift) &&
				                       same_d(a->sigma_d, q->sigma_d) && same_d(a->sigma_corr, q->sigma_corr))));
				fe.got_req = 0;
			}
#endif
			break;
		case EM_OUT:
			fe.got_out = em_get_out(fe.ps.buf, fe.ps.len, &fe.mirror) == 0;
#if GNSS_ENGINE == 2
			if (fe.got_out) {
				const engine_out_t *a = &fe.local_out, *o = &fe.mirror.out;
				fe.mismatch_out += !(a->valid == o->valid && a->fix_type == o->fix_type && a->lat_e7 == o->lat_e7 &&
				                     a->lon_e7 == o->lon_e7 && a->alt_msl_cm == o->alt_msl_cm &&
				                     a->geoid_cm == o->geoid_cm && a->pdop_x100 == o->pdop_x100 &&
				                     a->fixes == o->fixes && a->fixes_2d == o->fixes_2d && a->rejects == o->rejects &&
				                     a->last_status == o->last_status && a->last_n_used == o->last_n_used &&
				                     a->last_iter == o->last_iter && a->ts == o->ts && a->ts_n == o->ts_n);
				fe.compared++;
				fe.got_out = 0;
			}
#endif
			break;
		case EM_E_KF: {
			uint32_t model;
			(void)em_get_kf(fe.ps.buf, fe.ps.len, &model, &fe.kf_status);
			break;
		}
		default:
			break;
		}
	}
	if (fe.sync_pending && eng_room() >= FIX_ENG_SYNC_ROOM) {
		fe.sync_pending = 0;
		eng_sync();
		eng_drain();
	}
}

void fix_eph_changed(uint32_t c)
{
	if (c < GNSS_MAX_CH)
		fe.eph_pending |= 1u << c;
	eng_eph_flush();
}

void fix_nmea_cfg_changed(void)
{
	fe.wrote |= FE_W_NMEA;
	eng_cfg(EM_CFG_NMEA, nmea_cfg);
}

uint32_t fix_engine_reg(int which)
{
	switch (which) {
	case 0: return (uint32_t)fe.alive | (uint32_t)fe.st << 1;
	case 1: return fe.rx_msgs;
	case 2: return fe.tx_dropped;
	case 3: return fe.lost_epochs;
	case 4: return fe.compared;
	case 5: return fe.mismatch_req | fe.mismatch_out << 16;
	default: return 0;
	}
}
#else
void fix_eph_changed(uint32_t c) { (void)c; }
void fix_nmea_cfg_changed(void) {}
uint32_t fix_engine_reg(int which) { (void)which; return 0; }
#endif

void fix_reset(void)
{
	uint8_t *p = (uint8_t *)&fix;
	uint32_t i;
	for (i = 0; i < sizeof(fix); i++)
		p[i] = 0;
	fix.last_status = 255;
#if GNSS_ENGINE != 1
	engine_reset();
#endif
#if GNSS_ENGINE
	fe_defaults();
	eng_send(EM_RESET, no_payload, 0);
	fe.st = 0;
	fe.link_wait = 0;
	fe.got_req = fe.got_out = 0;
	fe.mirror.clk.valid = 0;
#endif
	timing_reset(); /* a new stream: the sample counter starts again from 0 */
}

double fix_coarse_rx_time(uint32_t n)
{
#if GNSS_ENGINE == 1
	if (!fe.mirror.clk.valid || !fix.fixes)
		return -1.0;
	return pvt_rx_time_s(&fe.mirror.clk, n);
#else
	return engine_rx_time(n);
#endif
}

/* Tracked-channel list for GSV / nav_report_fix (channels whose slot is known). */
static int build_view(nav_report_sat_t *view)
{
	int n = 0;
	uint32_t c;
	if (!rx.t)
		return 0;
	for (c = 0; c < rx.n_hw; c++) {
		const gch_t *g = &rx.t->ch[c];
		int32_t cdb = rx.t->trk.ch[c].cn0_cdb;
		if (g->state != CH_ACTIVE || !g->slot)
			continue;
		view[n].slot = g->slot;
		view[n].tracked = (uint8_t)(rx.t->trk.ch[c].state == TRK_TRACKING);
		view[n].cn0_dbhz = cdb == INT32_MIN ? 0.0 : cdb / 100.0;
		n++;
	}
	return n;
}

/* Every tracked channel has closed its block at boundary n (or the wait is over). */
static int blocks_ready(uint32_t n, uint64_t now, uint64_t n64)
{
	uint32_t c;
	if (now >= n64 + GNSS_FIX_WAIT_SAMPLES)
		return 1;
	for (c = 0; c < rx.n_hw; c++) {
		const gch_t *g = &rx.t->ch[c];
		if (!((rx.active >> c) & 1u) || rx.t->trk.ch[c].state != TRK_TRACKING)
			continue;
		if (!g->done_valid || (int32_t)(g->done_boundary - n) < 0)
			return 0;
	}
	return 1;
}

/* The epoch's observations into rx.t->obs, their channels into obs_ch. */
static int form_measurements(uint32_t n, uint8_t *obs_ch)
{
	rx_track_t *T = rx.t;
	int8_t at[GLO_MAX_SLOT + 1]; /* the observation of each slot, -1: none yet */
	uint32_t c;
	int n_obs = 0;
	for (c = 0; c <= GLO_MAX_SLOT; c++)
		at[c] = -1;
	for (c = 0; c < rx.n_hw; c++) {
		gch_t *g = &T->ch[c];
		meas_fit_t f;
		meas_result_t mr;
		int64_t dsum;
		uint32_t dn, s;
		int32_t cn0;
		uint8_t ok;
		int ka, i;
		pvt_obs_t *o;
		if (g->state != CH_ACTIVE || !g->have_eph || !g->anchored || !g->slot || g->slot > GLO_MAX_SLOT)
			continue;
		/* The zero-IF I/Q image of a satellite on +k shows up on -k with the same code and data, so it
		 * decodes the real satellite's slot (mirrored Doppler).  A channel on the mirror of that slot's
		 * almanac frequency number is the image, not a measurement of it.  Only the mirror: an almanac H_n
		 * that is merely different (zero-filled -- every harness scenario --, or wrong) would drop a healthy
		 * satellite from every fix for good (found by fault injection). */
		if (rx_alm_k(g->slot, &ka) && ka != 0 && g->k == -ka)
			continue;
		s = hal_irq_save(); /* the ISR may close the next block meanwhile: copy under the mask */
		ok = (uint8_t)(g->done_valid && g->done_ok && g->done_boundary == n);
		f = g->done_fit;
		dsum = g->done_dop_sum;
		dn = g->done_dop_n;
		cn0 = g->done_cn0_cdb;
		hal_irq_restore(s);
		if (!ok)
			continue;
		if (meas_fit_solve(&f, n, g->anchor_j, g->anchor_t, GNSS_FS_D, &mr) != 0 || mr.rms_m > FIX_MAX_FIT_RMS_M)
			continue;
		if (at[g->slot] >= 0) {
			/* two channels decode one slot and its almanac k is not known yet: keep the stronger one
			 * (the image is the weaker) */
			i = at[g->slot];
			if (cn0 == INT32_MIN || cn0 / 100.0 <= T->obs[i].cn0_dbhz)
				continue;
		} else {
			i = n_obs++;
			at[g->slot] = (int8_t)i;
		}
		o = &T->obs[i];
		o->slot = g->slot;
		o->has_k = 1;
		o->k = g->k;
		o->has_pseudorange = 0;
		o->has_transmit_time = 1;
		o->transmit_time_s = mr.t_sv_s;
		o->has_cn0 = cn0 != INT32_MIN;
		o->cn0_dbhz = cn0 == INT32_MIN ? 0.0 : cn0 / 100.0;
		o->has_doppler = dn > 0;
		o->doppler_hz = dn ? ((double)dsum / (double)dn) * (GNSS_FS_D / 4294967296.0) : 0.0;
		obs_ch[i] = (uint8_t)c;
	}
	return n_obs;
}

/* the clock filter's part of the epoch: the measurement the engine handed out, then its UTC label */
static void clock_filter(uint64_t n64, const engine_req_t *q, engine_verdict_t *v)
{
	timing_label_t l;
	v->accepted = 0;
	if (q->kind == ENGINE_REQ_FIX)
		v->accepted = (uint8_t)timing_measure(n64, q->glo_sod, q->day, q->tau_c, q->sigma_t, q->has_drift, q->drift,
		                                      q->sigma_d);
	else if (q->kind == ENGINE_REQ_SRC)
		v->accepted = (uint8_t)timing_measure_src(n64, q->glo_sod, q->day, q->tau_c, q->sigma_t, q->has_drift,
		                                          q->drift, q->sigma_d, q->sigma_corr, q->cls);
	v->has_label = (uint8_t)timing_label_get(n64, &l); /* holdover epochs too */
	v->has_date = l.has_date;
	v->year = l.year;
	v->month = l.month;
	v->day = l.day;
	v->utc_cs = l.utc_cs;
}

/* the engine's summary of the epoch into fix */
static void take_out(uint64_t n64, const engine_out_t *out)
{
	fix.valid = out->valid;
	fix.fix_type = out->fix_type;
	if (fix.valid) {
		fix.lat_e7 = out->lat_e7;
		fix.lon_e7 = out->lon_e7;
		fix.alt_msl_cm = out->alt_msl_cm;
		fix.geoid_cm = out->geoid_cm;
		fix.pdop_x100 = out->pdop_x100;
	}
	if (!fix.first_fix_sample && out->fixes)
		fix.first_fix_sample = n64;
	fix.fixes = out->fixes;
	fix.fixes_2d = out->fixes_2d;
	fix.rejects = out->rejects;
	fix.t_pvt = out->t_pvt;
	fix.t_report = out->t_report;
	fix.last_status = out->last_status;
	fix.last_n_used = out->last_n_used;
	fix.last_iter = out->last_iter;
	fix.ts = out->ts;
	fix.ts_n = out->ts_n;
}

static void epoch_done(uint64_t n64, uint64_t now)
{
	fix.last_epoch_sample = n64;
	fix.epochs++;
	/* next boundary; skip the ones a long stall made us miss */
	do
		rx.fix_next += GNSS_FIX_PERIOD_SAMPLES;
	while (rx.fix_next + GNSS_FIX_PERIOD_SAMPLES <= now);
}

#if GNSS_ENGINE != 1
/* ---- the engine here (GNSS_ENGINE 0, and 2 alongside the STM32's) ------------------------------------------- */

/* The clock filter's part of the epoch, the engine's epoch record finished, and its summary into fix (noinline:
 * its frame is off the solver's call chain, the deepest). */
static __attribute__((noinline)) void fix_finish(uint64_t n64, const engine_req_t *q, const engine_ws_t *ws,
                                                 engine_verdict_t *v)
{
	engine_out_t out;
	clock_filter(n64, q, v);
	engine_epoch_finish(q, ws, v, &out);
	take_out(n64, &out);
#if GNSS_ENGINE == 2
	fe.local_out = out;
#endif
}

#if GNSS_ENGINE == 2
/* the same epoch for the STM32's engine: its REQ and OUT are compared with ours when they come (eng_poll) */
static __attribute__((noinline)) void shadow_send(const engine_epoch_t *in, const engine_req_t *q,
                                                  const engine_verdict_t *v)
{
	static em_epoch_t e;
	em_verdict_t ev;
	uint8_t p[EM_MAX_PAYLOAD];
	int i;
	if (!fe.alive || fe.sync_pending || !eng_eph_flush() ||
	    eng_room() < EM_EPOCH_MAX + EM_VERDICT_LEN + 2 * EM_OVERHEAD)
		return; /* (the link behind: this epoch is not compared) */
	e.n64 = in->n64;
	e.ms = gnss.ms;
	e.dbg_reserve = nmea_out_epoch_tx_bound();
	e.n_obs = in->n_obs;
	for (i = 0; i < in->n_obs; i++) {
		e.obs[i] = rx.t->obs[i];
		e.obs_ch[i] = in->obs_ch[i];
	}
	e.n_view = (uint8_t)build_view(e.view);
	eng_send(EM_EPOCH, p, em_put_epoch(p, &e));
	ev.v = *v;
	ev.zda_ok = (uint8_t)timing_zda_ok(in->n64);
	eng_send(EM_VERDICT, p, em_put_verdict(p, &ev));
	fe.local_req = *q;
}
#endif

int fix_step(uint64_t now)
{
	uint64_t n64 = rx.fix_next;
	uint32_t n = (uint32_t)n64;
	engine_epoch_t in;
	engine_ws_t ws;
	engine_req_t req;
	engine_verdict_t v;
	int n_obs = 0;
#if GNSS_ENGINE == 2
	eng_poll();
#endif
	if (now < n64)
		return 0;
	if (rx.t && !blocks_ready(n, now, n64))
		return 0;
	fix.t_meas = hal_ticks();
	if (rx.t)
		n_obs = form_measurements(n, in.obs_ch);
	fix.t_meas = hal_ticks() - fix.t_meas;
	fix.last_n_obs = (uint8_t)n_obs;
	in.n64 = n64;
	in.n_obs = (uint8_t)n_obs;
	ws.obs = rx.t ? rx.t->obs : 0;
	ws.sol = rx.t ? &rx.t->sol : 0;
	engine_epoch_solve(&in, &ws, &req);
	fix_finish(n64, &req, &ws, &v);
#if GNSS_ENGINE == 2
	shadow_send(&in, &req, &v);
#endif
	epoch_done(n64, now);
	return 1;
}
#else
/* ---- the engine on the STM32 (GNSS_ENGINE 1): the epoch as messages, the main loop running meanwhile ------- */

static void send_epoch(uint64_t n64, int n_obs, const uint8_t *obs_ch)
{
	static em_epoch_t e;
	uint8_t p[EM_MAX_PAYLOAD];
	int i;
	e.n64 = n64;
	e.ms = gnss.ms;
	e.dbg_reserve = nmea_out_epoch_tx_bound();
	e.n_obs = (uint8_t)n_obs;
	for (i = 0; i < n_obs; i++) {
		e.obs[i] = rx.t->obs[i];
		e.obs_ch[i] = obs_ch[i];
	}
	e.n_view = (uint8_t)build_view(e.view);
	eng_send(EM_EPOCH, p, em_put_epoch(p, &e));
}

/* no answer from the engine: the epoch ends without a fix (the clock filter holds over).  The engine's receiver clock
 * is no longer rebased by its OUT: it is not a coarse time any more (fix_coarse_rx_time) -- its signed 32-bit sample
 * difference wraps after 111.8 s, which the local engine avoids by rebasing every epoch.  The next OUT brings it
 * back. */
static void engine_lost(uint64_t now)
{
	fe.lost_epochs++;
	fe.alive = 0;
	fe.mirror.clk.valid = 0;
	fe.st = 0;
	fix.valid = 0;
	fix.fix_type = 1;
	fix.last_status = 254;
	fix.ts = TS_NONE;
	fix.ts_n = 0;
	epoch_done(fe.n64, now);
}

int fix_step(uint64_t now)
{
	eng_poll();
	if (fe.st == 0) {
		uint64_t n64 = rx.fix_next;
		uint32_t n = (uint32_t)n64;
		uint8_t obs_ch[GNSS_MAX_CH];
		int n_obs = 0;
		if (now < n64)
			return 0;
		if (rx.t && !blocks_ready(n, now, n64))
			return 0;
		/* the link behind (or the engine's settings still to go after its HELLO): wait for it */
		if (fe.sync_pending || !eng_eph_flush() || eng_room() < EM_EPOCH_MAX + EM_OVERHEAD) {
			if (!fe.link_wait) {
				fe.link_wait = 1;
				fe.t_ms = gnss.ms;
			} else if (gnss.ms - fe.t_ms > FIX_ENG_TIMEOUT_MS) {
				fe.link_wait = 0;
				fe.n64 = n64;
				engine_lost(now);
				return 1;
			}
			return 0;
		}
		fe.link_wait = 0;
		fix.t_meas = hal_ticks();
		if (rx.t)
			n_obs = form_measurements(n, obs_ch);
		fix.t_meas = hal_ticks() - fix.t_meas;
		fix.last_n_obs = (uint8_t)n_obs;
		fe.n64 = n64;
		fe.got_req = fe.got_out = 0;
		send_epoch(n64, n_obs, obs_ch);
		eng_poll();
		fe.st = 1;
		fe.t_ms = gnss.ms;
		return 0;
	}
	if (fe.st == 1) {
		em_verdict_t ev;
		uint8_t p[EM_MAX_PAYLOAD];
		if (!fe.got_req) {
			if (gnss.ms - fe.t_ms > FIX_ENG_TIMEOUT_MS) {
				engine_lost(now);
				return 1;
			}
			return 0;
		}
		fe.got_req = 0;
		clock_filter(fe.n64, &fe.req, &ev.v);
		ev.zda_ok = (uint8_t)timing_zda_ok(fe.n64);
		eng_send(EM_VERDICT, p, em_put_verdict(p, &ev));
		eng_poll();
		fe.st = 2;
		fe.t_ms = gnss.ms;
		return 0;
	}
	if (!fe.got_out) {
		if (gnss.ms - fe.t_ms > FIX_ENG_TIMEOUT_MS) {
			engine_lost(now);
			return 1;
		}
		return 0;
	}
	fe.got_out = 0;
	take_out(fe.n64, &fe.mirror.out);
	/* the profile times: the STM32 measures them with its own clock and sends microseconds (engine_msg.h); fix
	 * keeps hal ticks, as a local engine's are */
	fix.t_pvt = fe.mirror.out.t_pvt * (HAL_TICK_HZ / 1000000u);
	fix.t_report = fe.mirror.out.t_report * (HAL_TICK_HZ / 1000000u);
	fe.st = 0;
	epoch_done(fe.n64, now);
	return 1;
}
#endif

#if GNSS_ENGINE != 1
/* ---- the registers' way to the engine (here; GNSS_ENGINE 2 also tells the STM32's) -------------------------- */

#if GNSS_ENGINE == 2
#define SHADOW(call) call
#else
#define SHADOW(call) ((void)0)
#endif
int32_t fix_alt_hold(void) { return engine_alt_hold(); }
void fix_set_alt_hold(int32_t cm) { engine_set_alt_hold(cm); SHADOW(keep_alt_hold(cm)); }
void fix_hold_stage(int i, int32_t v) { engine_hold_stage(i, v); SHADOW(keep_stage(i, v)); }
void fix_hold_commit(uint32_t sigma_cm) { engine_hold_commit(sigma_cm); SHADOW(keep_commit(sigma_cm)); }
void fix_hold_clear(void) { engine_hold_clear(); SHADOW(keep_clear()); }
void fix_hold_set_cfg(uint32_t v) { engine_hold_set_cfg(v); SHADOW(keep_cfg(v)); }
int32_t fix_hold_reg(int i) { return engine_hold_reg(i); }
uint32_t fix_hold_sigma_reg(void) { return engine_hold_sigma_reg(); }
uint32_t fix_hold_state_reg(void) { return engine_hold_state_reg(); }
uint32_t fix_hold_cfg(void) { return engine_hold_cfg(); }
uint32_t fix_time_only_count(void) { return engine_time_only_count(); }
uint32_t fix_time_src_reg(void) { return engine_time_src_reg(); }
uint32_t fix_nav_model(void) { return engine_nav_model(); }
void fix_set_nav_model(uint32_t v) { engine_set_nav_model(v); SHADOW(keep_nav_model(v)); }
uint32_t fix_kf_status(void) { return engine_kf_status(); }

/* ---- the engine's platform hooks (engine.h) --------------------------------------------------------------- */

uint32_t engine_hook_ms(void) { return gnss.ms; }
uint32_t engine_hook_ticks(void) { return hal_ticks(); }
void engine_hook_cost(uint32_t us) { hal_cost_hint(us); }
uint32_t engine_hook_nmea_cfg(void) { return nmea_cfg; }
uint32_t engine_hook_tx_free(void) { return uart_tx_free(); }
uint32_t engine_hook_dbg_reserve(void) { return nmea_out_epoch_tx_bound(); }
void engine_hook_emit(const char *s, uint32_t n) { (void)uart_tx_msg(s, n); }
int engine_hook_view(nav_report_sat_t *view) { return build_view(view); }
const glo_eph_t *engine_hook_eph(uint8_t ch) { return &rx.t->ch[ch].eph; }
glo_prop_t *engine_hook_prop(uint8_t ch) { return &rx.t->ch[ch].prop; }
int engine_hook_zda_ok(void) { return timing_zda_ok(fix.last_epoch_sample); }
#else
/* ---- the registers: written to the STM32's engine, read from its last OUT ----------------------------------- */

int32_t fix_alt_hold(void) { return fe.alt_hold; }
void fix_set_alt_hold(int32_t cm) { keep_alt_hold(cm); }
void fix_hold_stage(int i, int32_t v) { keep_stage(i, v); }
void fix_hold_commit(uint32_t sigma_cm) { keep_commit(sigma_cm); }
void fix_hold_clear(void) { keep_clear(); }
void fix_hold_set_cfg(uint32_t v) { keep_cfg(v); }
int32_t fix_hold_reg(int i) { return i >= 0 && i < 3 ? fe.mirror.hold_reg[i] : INT32_MIN; }
uint32_t fix_hold_sigma_reg(void) { return fe.mirror.hold_sigma; }
uint32_t fix_hold_state_reg(void) { return fe.mirror.hold_state; }
uint32_t fix_hold_cfg(void) { return fe.hold_cfg; }
uint32_t fix_time_only_count(void) { return fe.mirror.time_only_count; }
uint32_t fix_nav_model(void) { return fe.nav_model; }
void fix_set_nav_model(uint32_t v) { keep_nav_model(v); }
uint32_t fix_kf_status(void) { return fe.kf_status; }
uint32_t fix_time_src_reg(void) /* as engine_time_src_reg, on the receiver's uptime */
{
	uint32_t since = 0xFFFFFFu;
	if (fe.mirror.have_xcheck) {
		since = gnss.ms / 1000u - fe.mirror.xcheck_s;
		if (since > 0xFFFFFEu)
			since = 0xFFFFFEu;
	}
	return (uint32_t)fix.ts | (uint32_t)(fix.ts_n > 15u ? 15u : fix.ts_n) << 4 | since << 8;
}
#endif
