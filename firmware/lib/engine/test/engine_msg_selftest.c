/* engine_msg_selftest -- every engine message round-trips through em_put / em_frame / em_feed / em_get with its
 * doubles bit for bit, among garbage bytes and a corrupted frame (tests/test_engine_msg.py builds and runs it). */
#include <stdio.h>
#include <string.h>

#include "engine_msg.h"

static uint32_t rng = 12345u;
static uint32_t rnd(void)
{
	rng = rng * 1664525u + 1013904223u;
	return rng;
}
static double rnd_d(void) /* any bit pattern but NaN (a NaN's bits survive too; equality checks below would not) */
{
	uint64_t v;
	double d;
	do {
		v = (uint64_t)rnd() << 32 | rnd();
		memcpy(&d, &v, sizeof d);
	} while (d != d);
	return d;
}

static int fails;
#define CHECK(c)                                                                \
	do {                                                                        \
		if (!(c)) {                                                             \
			printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c);                  \
			fails++;                                                            \
		}                                                                       \
	} while (0)

static int same_d(double a, double b) { return memcmp(&a, &b, sizeof a) == 0; }

/* frame a payload, feed it byte by byte after some garbage; returns the parsed length (or -1) */
static int through_wire(uint8_t type, const uint8_t *pl, uint32_t n, em_parser_t *ps, uint8_t *out_type)
{
	uint8_t frame[EM_MAX_PAYLOAD + EM_OVERHEAD];
	uint32_t len = em_frame(type, pl, n, frame), i, k;
	for (k = 0; k < 7; k++) { /* garbage first, a stray A5 among it (but no A5 5A: that is a frame start) */
		uint8_t g = (uint8_t)rnd();
		if (g == 0xA5 || g == 0x5A)
			g = 0;
		(void)em_feed(ps, k == 3 ? 0xA5 : g);
	}
	for (i = 0; i < len; i++)
		if (em_feed(ps, frame[i])) {
			*out_type = ps->type;
			return i == len - 1 ? ps->len : -1;
		}
	return -1;
}

int main(void)
{
	em_parser_t ps;
	uint8_t pl[EM_MAX_PAYLOAD], t;
	uint32_t n;
	int it, i, m;
	em_parser_init(&ps);
	for (it = 0; it < 200; it++) {
		/* EPOCH, full */
		em_epoch_t e, g;
		memset(&e, 0, sizeof e);
		e.n64 = (uint64_t)rnd() << 32 | rnd();
		e.ms = rnd();
		e.dbg_reserve = rnd();
		e.n_obs = (uint8_t)(rnd() % (ENGINE_MAX_OBS + 1));
		e.n_view = (uint8_t)(rnd() % (ENGINE_MAX_OBS + 1));
		for (i = 0; i < e.n_obs; i++) {
			pvt_obs_t *o = &e.obs[i];
			e.obs_ch[i] = (uint8_t)rnd();
			o->slot = (uint8_t)(1 + rnd() % 24);
			o->k = (int8_t)((int)(rnd() % 14) - 7);
			o->has_k = (uint8_t)(rnd() & 1);
			o->has_pseudorange = (uint8_t)(rnd() & 1);
			o->has_transmit_time = (uint8_t)(rnd() & 1);
			o->has_cn0 = (uint8_t)(rnd() & 1);
			o->has_doppler = (uint8_t)(rnd() & 1);
			o->pseudorange_m = rnd_d();
			o->transmit_time_s = rnd_d();
			o->cn0_dbhz = rnd_d();
			o->doppler_hz = rnd_d();
		}
		for (i = 0; i < e.n_view; i++) {
			e.view[i].slot = (uint8_t)rnd();
			e.view[i].tracked = (uint8_t)(rnd() & 1);
			e.view[i].cn0_dbhz = rnd_d();
		}
		n = em_put_epoch(pl, &e);
		CHECK(n == 18u + 36u * e.n_obs + 10u * e.n_view && n <= EM_EPOCH_MAX && EM_EPOCH_MAX <= EM_MAX_PAYLOAD);
		m = through_wire(EM_EPOCH, pl, n, &ps, &t);
		CHECK(m == (int)n && t == EM_EPOCH);
		CHECK(em_get_epoch(ps.buf, (uint32_t)m, &g) == 0);
		CHECK(g.n64 == e.n64 && g.ms == e.ms && g.dbg_reserve == e.dbg_reserve && g.n_obs == e.n_obs &&
		      g.n_view == e.n_view);
		for (i = 0; i < e.n_obs; i++) {
			const pvt_obs_t *a = &e.obs[i], *b = &g.obs[i];
			CHECK(g.obs_ch[i] == e.obs_ch[i] && a->slot == b->slot && a->k == b->k && a->has_k == b->has_k &&
			      a->has_pseudorange == b->has_pseudorange && a->has_transmit_time == b->has_transmit_time &&
			      a->has_cn0 == b->has_cn0 && a->has_doppler == b->has_doppler);
			CHECK(same_d(a->pseudorange_m, b->pseudorange_m) && same_d(a->transmit_time_s, b->transmit_time_s) &&
			      same_d(a->cn0_dbhz, b->cn0_dbhz) && same_d(a->doppler_hz, b->doppler_hz));
		}
		for (i = 0; i < e.n_view; i++)
			CHECK(g.view[i].slot == e.view[i].slot && g.view[i].tracked == e.view[i].tracked &&
			      same_d(g.view[i].cn0_dbhz, e.view[i].cn0_dbhz));
		/* EPH */
		{
			glo_eph_t a, b;
			uint8_t ch, valid;
			memset(&a, 0, sizeof a);
			a.valid = 1; a.slot = (uint8_t)rnd(); a.health = (uint8_t)rnd(); a.ln = (uint8_t)rnd();
			a.age_days = (uint8_t)rnd(); a.p = (uint8_t)rnd(); a.p1 = (uint8_t)rnd(); a.p2 = (uint8_t)rnd();
			a.p3 = (uint8_t)rnd(); a.p4 = (uint8_t)rnd(); a.ft = (uint8_t)rnd(); a.m_type = (uint8_t)rnd();
			a.has_freq = (uint8_t)rnd(); a.freq_num = (int8_t)rnd(); a.has_tk = (uint8_t)rnd();
			a.has_tau_c = (uint8_t)rnd(); a.n4 = (uint8_t)rnd(); a.nt = (uint16_t)rnd(); a.day = (int32_t)rnd();
			a.tb_s = rnd_d();
			for (i = 0; i < 3; i++) {
				a.pos[i] = rnd_d();
				a.vel[i] = rnd_d();
				a.acc[i] = rnd_d();
			}
			a.tau_n = rnd_d(); a.gamma_n = rnd_d(); a.delta_tau_n = rnd_d(); a.tk_s = rnd_d(); a.tau_c = rnd_d();
			a.tau_gps = rnd_d();
			n = em_put_eph(pl, 7, &a);
			CHECK(n == EM_EPH_LEN);
			m = through_wire(EM_EPH, pl, n, &ps, &t);
			CHECK(m == (int)n && t == EM_EPH && em_get_eph(ps.buf, (uint32_t)m, &ch, &valid, &b) == 0 && ch == 7 && valid);
			/* every byte the same, padding aside: re-encode */
			{
				uint8_t pl2[EM_MAX_PAYLOAD];
				CHECK(em_put_eph(pl2, 7, &b) == n && memcmp(pl, pl2, n) == 0);
			}
			n = em_put_eph(pl, 3, 0);
			CHECK(n == 2 && em_get_eph(pl, n, &ch, &valid, &b) == 0 && ch == 3 && !valid);
		}
		/* REQ, VERDICT, OUT, CFG, HELLO: re-encoding equality after the wire */
		{
			engine_req_t q, q2;
			em_verdict_t v, v2;
			em_out_t o, o2;
			uint8_t pl2[EM_MAX_PAYLOAD], id, ver, role;
			uint32_t val;
			memset(&q, 0, sizeof q);
			q.kind = (uint8_t)(rnd() % 3); q.has_drift = (uint8_t)(rnd() & 1); q.cls = (uint8_t)rnd();
			q.day = (int32_t)rnd(); q.glo_sod = rnd_d(); q.tau_c = rnd_d(); q.sigma_t = rnd_d(); q.drift = rnd_d();
			q.sigma_d = rnd_d(); q.sigma_corr = rnd_d();
			n = em_put_req(pl, &q);
			m = through_wire(EM_REQ, pl, n, &ps, &t);
			CHECK(m == (int)n && t == EM_REQ && em_get_req(ps.buf, (uint32_t)m, &q2) == 0);
			CHECK(em_put_req(pl2, &q2) == n && memcmp(pl, pl2, n) == 0);
			memset(&v, 0, sizeof v);
			v.v.accepted = (uint8_t)(rnd() & 1); v.v.has_label = (uint8_t)(rnd() & 1); v.v.has_date = (uint8_t)(rnd() & 1);
			v.v.month = (uint8_t)rnd(); v.v.day = (uint8_t)rnd(); v.v.year = (uint16_t)rnd(); v.v.utc_cs = rnd();
			v.zda_ok = (uint8_t)(rnd() & 1);
			n = em_put_verdict(pl, &v);
			CHECK(n == EM_VERDICT_LEN);
			m = through_wire(EM_VERDICT, pl, n, &ps, &t);
			CHECK(m == (int)n && t == EM_VERDICT && em_get_verdict(ps.buf, (uint32_t)m, &v2) == 0);
			CHECK(em_put_verdict(pl2, &v2) == n && memcmp(pl, pl2, n) == 0);
			memset(&o, 0, sizeof o);
			o.out.fixes = rnd(); o.out.fixes_2d = rnd(); o.out.rejects = rnd(); o.out.t_pvt = rnd(); o.out.t_report = rnd();
			o.out.lat_e7 = (int32_t)rnd(); o.out.lon_e7 = (int32_t)rnd(); o.out.alt_msl_cm = (int32_t)rnd();
			o.out.geoid_cm = (int32_t)rnd(); o.out.pdop_x100 = (uint16_t)rnd(); o.out.valid = (uint8_t)rnd();
			o.out.fix_type = (uint8_t)rnd(); o.out.last_status = (uint8_t)rnd(); o.out.last_n_used = (uint8_t)rnd();
			o.out.last_iter = (uint8_t)rnd(); o.out.ts = (uint8_t)rnd(); o.out.ts_n = (uint8_t)rnd();
			o.clk.valid = (uint8_t)rnd(); o.clk.n0 = rnd(); o.clk.t0.sec = rnd(); o.clk.t0.frac = rnd_d();
			o.clk.fs_hz = rnd_d(); o.alt_hold = (int32_t)rnd();
			for (i = 0; i < 3; i++)
				o.hold_reg[i] = (int32_t)rnd();
			o.hold_sigma = rnd(); o.hold_state = rnd(); o.hold_cfg = rnd(); o.time_only_count = rnd(); o.xcheck_s = rnd();
			o.dbg_skipped = rnd(); o.have_xcheck = (uint8_t)rnd();
			n = em_put_out(pl, &o);
			m = through_wire(EM_OUT, pl, n, &ps, &t);
			CHECK(m == (int)n && t == EM_OUT && em_get_out(ps.buf, (uint32_t)m, &o2) == 0);
			CHECK(em_put_out(pl2, &o2) == n && memcmp(pl, pl2, n) == 0);
			n = em_put_cfg(pl, EM_CFG_ALT_HOLD, 0x80000000u);
			m = through_wire(EM_CFG, pl, n, &ps, &t);
			CHECK(m == (int)n && em_get_cfg(ps.buf, (uint32_t)m, &id, &val) == 0 && id == EM_CFG_ALT_HOLD &&
			      val == 0x80000000u);
			n = em_put_hello(pl, EM_ROLE_ENGINE);
			m = through_wire(EM_E_HELLO, pl, n, &ps, &t);
			CHECK(m == (int)n && t == EM_E_HELLO && em_get_hello(ps.buf, (uint32_t)m, &ver, &role) == 0 &&
			      ver == EM_VERSION && role == EM_ROLE_ENGINE);
			{
				uint32_t model = rnd(), st = rnd(), model2, st2;
				n = em_put_kf(pl, model, st);
				CHECK(n == EM_KF_LEN);
				m = through_wire(EM_E_KF, pl, n, &ps, &t);
				CHECK(m == (int)n && t == EM_E_KF && em_get_kf(ps.buf, (uint32_t)m, &model2, &st2) == 0 &&
				      model2 == model && st2 == st);
				CHECK(em_get_kf(ps.buf, (uint32_t)m - 1u, &model2, &st2) != 0); /* a short one is refused */
			}
		}
	}
	/* a corrupted frame is refused and the next one gets through; a wrong length is refused by em_get */
	{
		uint8_t frame[64];
		uint32_t len = em_frame(EM_CFG, pl, em_put_cfg(pl, 1, 2), frame), i, before = ps.bad_crc;
		frame[6] ^= 0x10;
		for (i = 0; i < len; i++)
			CHECK(!em_feed(&ps, frame[i]));
		CHECK(ps.bad_crc == before + 1);
		frame[6] ^= 0x10;
		for (i = 0; i < len; i++)
			m = em_feed(&ps, frame[i]);
		CHECK(m == 1);
		{
			uint8_t id;
			uint32_t val;
			CHECK(em_get_cfg(pl, 4, &id, &val) == -1 && em_get_cfg(pl, 6, &id, &val) == -1);
		}
	}
	printf(fails ? "engine_msg_selftest: %d FAIL\n" : "engine_msg_selftest: PASS\n", fails);
	return fails != 0;
}
