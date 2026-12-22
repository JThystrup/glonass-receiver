/* engine_port.c -- see engine_port.h. */
#include "engine_port.h"

#include <string.h>

#include "engine.h"
#include "engine_msg.h"
#include "nmea_text.h"
#include "settings.h"

#define EP_TXQ 2048u   /* engine -> receiver (an OUT is 118 bytes framed, a REQ 62) */
#define EP_NMEAQ 2048u /* the position sentences of an epoch (~600 bytes) and the solver's debug lines */
#ifndef ENGINE_SETTINGS_SETTLE_MS
#define ENGINE_SETTINGS_SETTLE_MS 30000u /* the settings stand this long unchanged before they go to the flash */
#endif
#define EP_SETTINGS_CHECK_MS 1000u /* how often engine_port_poll looks (the held position's registers cost trig) */

static struct {
	em_parser_t ps;
	em_epoch_t cur;            /* the epoch being solved: its uptime, view and observations */
	engine_epoch_t in;
	engine_ws_t ws;
	engine_req_t req;
	pvt_obs_t obs[ENGINE_MAX_OBS];
	pvt_solution_t sol;
	glo_eph_t eph[ENGINE_PORT_CHANNELS];
	glo_prop_t prop[ENGINE_PORT_CHANNELS];
	uint8_t txq[EP_TXQ];
	uint32_t tx_head, tx_tail;
	uint8_t nmq[EP_NMEAQ];
	uint32_t nm_head, nm_tail;
	uint32_t nmea_cfg;
	uint8_t zda_ok;
	uint8_t have_epoch;        /* an EPOCH solved, its VERDICT not in yet */
	uint8_t have_cfg;          /* we hold settings for a receiver: it has sent them since we started (CFG), or they
	                              came from the flash */
	uint32_t nav_model;        /* NAV_MODEL as the receiver wrote it (shadow mode runs the snapshot solver only) */
	uint32_t c[EP_NCOUNTERS];
	engine_port_view_t view;
	/* the kept settings (settings.h): what engine_port_poll last saw, since when; and the held position as it came
	 * from the flash, with the registers it reads as since (ECEF cm and back can move them a unit: still the same) */
	settings_t seen;
	uint32_t seen_ms, check_ms;
	uint8_t seen_ok, kept_pos;
	int32_t kept[3], kept_reg[3];
} ep;

static void view_update(const engine_out_t *out, const engine_verdict_t *v)
{
	engine_port_view_t *w = &ep.view;
	int i;
	w->rx_ms = ep.cur.ms;
	w->lat_e7 = out->lat_e7;
	w->lon_e7 = out->lon_e7;
	w->alt_msl_cm = out->alt_msl_cm;
	w->fixes = out->fixes;
	w->kf_status = engine_kf_status();
	w->pdop_x100 = out->pdop_x100;
	w->valid = out->valid;
	w->fix_type = out->fix_type;
	w->n_used = out->last_n_used;
	w->ts = out->ts;
	w->ts_n = out->ts_n;
	w->has_utc = v->has_label;
	w->utc_cs = v->utc_cs;
	w->has_date = v->has_label && v->has_date;
	w->year = v->year;
	w->month = v->month;
	w->day = v->day;
	w->n_view = ep.cur.n_view;
	w->n_tracked = 0;
	w->cn0_max = 0;
	for (i = 0; i < ep.cur.n_view; i++) {
		double c = ep.cur.view[i].cn0_dbhz;
		if (!ep.cur.view[i].tracked)
			continue;
		w->n_tracked++;
		if (c > w->cn0_max)
			w->cn0_max = (uint8_t)(c > 99.0 ? 99.0 : c);
	}
	w->seq++;
}

const engine_port_view_t *engine_port_view(void)
{
	return &ep.view;
}

static void put_msg(uint8_t type, const uint8_t *payload, uint32_t n)
{
	uint8_t frame[EM_MAX_PAYLOAD + EM_OVERHEAD];
	uint32_t len = em_frame(type, payload, n, frame), i;
	if (len == 0 || EP_TXQ - (ep.tx_head - ep.tx_tail) < len) {
		ep.c[EP_TX_DROPPED]++;
		return;
	}
	for (i = 0; i < len; i++)
		ep.txq[(ep.tx_head + i) % EP_TXQ] = frame[i];
	ep.tx_head += len;
}

/* the settings the flash kept, into the engine (engine_port_init) */
static void settings_apply(const settings_t *s)
{
	int i;
	ep.nmea_cfg = s->nmea_cfg;
	engine_set_alt_hold(s->alt_hold);
	engine_hold_set_cfg(s->hold_cfg);
	ep.nav_model = s->nav_model;
	engine_set_nav_model(s->nav_model);
	if (s->pos_sigma != HOLD_SIGMA_NONE) {
		for (i = 0; i < 3; i++)
			engine_hold_stage(i, s->pos[i]);
		engine_hold_commit(s->pos_sigma);
		ep.kept_pos = (engine_hold_state_reg() & 3u) == HOLD_REGISTER;
		for (i = 0; i < 3; i++) {
			ep.kept[i] = s->pos[i];
			ep.kept_reg[i] = engine_hold_reg(i);
		}
	}
}

/* the settings as they stand: a held position only if it was written (a surveyed one is learned again) and not
 * refused (POS_STATE bit 3) */
static void settings_now(settings_t *s)
{
	uint32_t hs = engine_hold_state_reg();
	int32_t reg[3];
	int i;
	s->nmea_cfg = ep.nmea_cfg;
	s->alt_hold = engine_alt_hold();
	s->hold_cfg = engine_hold_cfg();
	s->nav_model = ep.nav_model;
	s->pos_sigma = HOLD_SIGMA_NONE;
	for (i = 0; i < 3; i++)
		s->pos[i] = HOLD_STAGE_NONE;
	if ((hs & 3u) != HOLD_REGISTER || (hs & 1u << 3))
		return;
	for (i = 0; i < 3; i++)
		reg[i] = engine_hold_reg(i);
	s->pos_sigma = engine_hold_sigma_reg();
	for (i = 0; i < 3; i++)
		s->pos[i] = ep.kept_pos && memcmp(reg, ep.kept_reg, sizeof reg) == 0 ? ep.kept[i] : reg[i];
}

void engine_port_init(void)
{
	settings_t kept;
	memset(&ep, 0, sizeof ep);
	em_parser_init(&ep.ps);
	ep.ws.obs = ep.obs;
	ep.ws.sol = &ep.sol;
	ep.nmea_cfg = NMEA_CFG_ALL; /* (the receiver sends its NMEA_CFG after our HELLO) */
	ep.c[EP_MODE] = 1;
	ep.nav_model = ENGINE_NAV_MODEL_DEFAULT;
	engine_reset();
	if (settings_load(&kept)) {
		/* what was written before the power went: the engine solves with it, and a starting receiver gets it */
		settings_apply(&kept);
		ep.have_cfg = 1;
	}
	{
		uint8_t p[4];
		put_msg(EM_E_HELLO, p, em_put_hello(p, EM_ROLE_ENGINE)); /* the receiver answers with everything we keep */
	}
}

static void on_cfg(uint8_t id, uint32_t v)
{
	ep.have_cfg = 1;
	switch (id) {
	case EM_CFG_MODE:
		ep.c[EP_MODE] = v;
		engine_set_nav_model(v == 2u ? 0u : ep.nav_model); /* shadow: a check of the snapshot path */
		break;
	case EM_CFG_NAV_MODEL:
		ep.nav_model = v;
		engine_set_nav_model(ep.c[EP_MODE] == 2u ? 0u : v);
		break;
	case EM_CFG_NMEA: ep.nmea_cfg = v; break;
	case EM_CFG_ALT_HOLD: engine_set_alt_hold((int32_t)v); break;
	case EM_CFG_POS_LAT: engine_hold_stage(0, (int32_t)v); break;
	case EM_CFG_POS_LON: engine_hold_stage(1, (int32_t)v); break;
	case EM_CFG_POS_HGT: engine_hold_stage(2, (int32_t)v); break;
	case EM_CFG_POS_SIGMA: engine_hold_commit(v); break;
	case EM_CFG_POS_STATE:
		if (v == 0u)
			engine_hold_clear();
		break;
	case EM_CFG_TIME_SRC_CFG: engine_hold_set_cfg(v); break;
	default: ep.c[EP_BAD_MSG]++; break;
	}
}

static void on_epoch(void)
{
	uint8_t p[EM_MAX_PAYLOAD];
	uint32_t t0;
	int i;
	ep.in.n64 = ep.cur.n64;
	ep.in.n_obs = ep.cur.n_obs;
	for (i = 0; i < ep.cur.n_obs; i++) {
		if (ep.cur.obs_ch[i] >= ENGINE_PORT_CHANNELS) {
			ep.c[EP_BAD_MSG]++;
			return;
		}
		ep.obs[i] = ep.cur.obs[i];
		ep.in.obs_ch[i] = ep.cur.obs_ch[i];
	}
	t0 = engine_port_cycles();
	engine_epoch_solve(&ep.in, &ep.ws, &ep.req);
	t0 = engine_port_cycles() - t0;
	if (t0 > ep.c[EP_SOLVE_CYC_MAX])
		ep.c[EP_SOLVE_CYC_MAX] = t0;
	put_msg(EM_REQ, p, em_put_req(p, &ep.req));
	ep.have_epoch = 1;
}

/* a time measured with engine_port_cycles, in microseconds */
static uint32_t cycles_us(uint32_t cycles)
{
	uint32_t hz = engine_port_cycle_hz();
	return hz ? (uint32_t)((uint64_t)cycles * 1000000u / hz) : 0u;
}

static void on_verdict(const em_verdict_t *v)
{
	uint8_t p[EM_MAX_PAYLOAD];
	em_out_t o;
	int i;
	if (!ep.have_epoch) {
		ep.c[EP_BAD_MSG]++;
		return;
	}
	ep.have_epoch = 0;
	ep.zda_ok = v->zda_ok;
	engine_epoch_finish(&ep.req, &ep.ws, &v->v, &o.out);
	o.out.t_pvt = cycles_us(o.out.t_pvt); /* (engine_hook_ticks: our cycles; OUT carries microseconds, engine_msg.h) */
	o.out.t_report = cycles_us(o.out.t_report);
	view_update(&o.out, &v->v);
	o.clk = *engine_diag_clock();
	o.alt_hold = engine_alt_hold();
	for (i = 0; i < 3; i++)
		o.hold_reg[i] = engine_hold_reg(i);
	o.hold_sigma = engine_hold_sigma_reg();
	o.hold_state = engine_hold_state_reg();
	o.hold_cfg = engine_hold_cfg();
	o.time_only_count = engine_time_only_count();
	o.have_xcheck = (uint8_t)engine_time_src_have_xcheck(&o.xcheck_s);
	o.dbg_skipped = engine_dbg_skipped();
	put_msg(EM_OUT, p, em_put_out(p, &o));
	put_msg(EM_E_KF, p, em_put_kf(p, engine_nav_model(), engine_kf_status()));
	ep.c[EP_EPOCHS]++;
	engine_emit_epoch();
}

void engine_port_feed(const uint8_t *data, uint32_t n)
{
	uint32_t k;
	for (k = 0; k < n; k++) {
		const uint8_t *b = ep.ps.buf;
		uint32_t len;
		if (!em_feed(&ep.ps, data[k]))
			continue;
		len = ep.ps.len;
		ep.c[EP_MSGS_IN]++;
		switch (ep.ps.type) {
		case EM_HELLO: {
			uint8_t ver, role, p[8];
			if (em_get_hello(b, len, &ver, &role) != 0) {
				ep.c[EP_BAD_MSG]++;
				break;
			}
			if (role == EM_ROLE_RECEIVER_BOOT && ep.have_cfg) {
				/* the receiver has just started and we ran on: the settings we hold, for its registers (it sends
				 * them back, with everything else we keep, after our HELLO: engine_msg.h) */
				put_msg(EM_E_CFG, p, em_put_cfg(p, EM_CFG_NMEA, ep.nmea_cfg));
				put_msg(EM_E_CFG, p, em_put_cfg(p, EM_CFG_ALT_HOLD, (uint32_t)engine_alt_hold()));
				put_msg(EM_E_CFG, p, em_put_cfg(p, EM_CFG_TIME_SRC_CFG, engine_hold_cfg()));
				put_msg(EM_E_CFG, p, em_put_cfg(p, EM_CFG_NAV_MODEL, ep.nav_model));
			}
			put_msg(EM_E_HELLO, p, em_put_hello(p, EM_ROLE_ENGINE));
			break;
		}
		case EM_RESET:
			engine_reset();
			ep.have_epoch = 0;
			break;
		case EM_CFG: {
			uint8_t id;
			uint32_t v;
			if (em_get_cfg(b, len, &id, &v) == 0)
				on_cfg(id, v);
			else
				ep.c[EP_BAD_MSG]++;
			break;
		}
		case EM_EPH: {
			uint8_t ch, valid;
			glo_eph_t e;
			if (em_get_eph(b, len, &ch, &valid, &e) != 0 || ch >= ENGINE_PORT_CHANNELS) {
				ep.c[EP_BAD_MSG]++;
				break;
			}
			ep.eph[ch] = e; /* (valid 0: zeroed, as the receiver's wiped channel) */
			glo_prop_reset(&ep.prop[ch]);
			break;
		}
		case EM_EPOCH:
			if (em_get_epoch(b, len, &ep.cur) == 0)
				on_epoch();
			else
				ep.c[EP_BAD_MSG]++;
			break;
		case EM_VERDICT: {
			em_verdict_t v;
			if (em_get_verdict(b, len, &v) == 0)
				on_verdict(&v);
			else
				ep.c[EP_BAD_MSG]++;
			break;
		}
		default:
			ep.c[EP_BAD_MSG]++;
			break;
		}
	}
	ep.c[EP_BAD_CRC] = ep.ps.bad_crc + ep.ps.too_long;
}

uint32_t engine_port_take_used(void)
{
	return ep.tx_head - ep.tx_tail;
}

uint32_t engine_port_take(uint8_t *out, uint32_t cap)
{
	uint32_t n = 0;
	while (ep.tx_tail != ep.tx_head && n < cap)
		out[n++] = ep.txq[ep.tx_tail++ % EP_TXQ];
	return n;
}

uint32_t engine_port_nmea_used(void)
{
	return ep.nm_head - ep.nm_tail;
}

uint32_t engine_port_nmea_read(uint8_t *out, uint32_t cap)
{
	uint32_t n = 0;
	while (ep.nm_tail != ep.nm_head && n < cap)
		out[n++] = ep.nmq[ep.nm_tail++ % EP_NMEAQ];
	return n;
}

void engine_port_nmea_drop(void)
{
	ep.nm_tail = ep.nm_head;
}

uint32_t engine_port_counter(int which)
{
	return which >= 0 && which < EP_NCOUNTERS ? ep.c[which] : 0u;
}

void engine_port_poll(uint32_t now_ms)
{
	settings_t s;
	settings_poll();
	if (!ep.have_cfg || now_ms - ep.check_ms < EP_SETTINGS_CHECK_MS)
		return; /* (nothing from a receiver or the flash yet: the boot values are not worth a record) */
	ep.check_ms = now_ms;
	settings_now(&s);
	if (!ep.seen_ok || memcmp(&s, &ep.seen, sizeof s) != 0) {
		/* changed: it must stand first (a restart passes through the receiver's boot values for a moment, while the
		 * two sides trade settings: engine_msg.h) */
		ep.seen = s;
		ep.seen_ok = 1;
		ep.seen_ms = now_ms;
		return;
	}
	if (now_ms - ep.seen_ms >= ENGINE_SETTINGS_SETTLE_MS)
		settings_save(&s); /* (nothing to do when the flash holds them already) */
}

/* ---- the engine's platform hooks (engine.h) --------------------------------------------------------------- */

uint32_t engine_hook_ms(void) { return ep.cur.ms; }
uint32_t engine_hook_ticks(void) { return engine_port_cycles(); }
void engine_hook_cost(uint32_t us) { (void)us; }
uint32_t engine_hook_nmea_cfg(void) { return ep.nmea_cfg; }
uint32_t engine_hook_tx_free(void) { return EP_NMEAQ - (ep.nm_head - ep.nm_tail); }
uint32_t engine_hook_dbg_reserve(void) { return ep.cur.dbg_reserve; }
int engine_hook_view(nav_report_sat_t *view)
{
	int i;
	for (i = 0; i < ep.cur.n_view; i++)
		view[i] = ep.cur.view[i];
	return ep.cur.n_view;
}
const glo_eph_t *engine_hook_eph(uint8_t ch) { return &ep.eph[ch]; }
glo_prop_t *engine_hook_prop(uint8_t ch) { return &ep.prop[ch]; }
int engine_hook_zda_ok(void) { return ep.zda_ok; }

void engine_hook_emit(const char *s, uint32_t n)
{
	uint32_t i;
	if (ep.c[EP_MODE] != 1u || EP_NMEAQ - (ep.nm_head - ep.nm_tail) < n) { /* shadow: the receiver writes its own */
		ep.c[EP_NMEA_DROPPED]++;
		return;
	}
	for (i = 0; i < n; i++)
		ep.nmq[(ep.nm_head + i) % EP_NMEAQ] = (uint8_t)s[i];
	ep.nm_head += n;
}
