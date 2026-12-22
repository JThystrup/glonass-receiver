/* engine_msg.c -- see engine_msg.h. */
#include "engine_msg.h"

#include <string.h>

/* ---- little-endian packing ------------------------------------------------------------------------------ */
typedef struct {
	uint8_t *p;
	uint32_t n;
} wr_t;

typedef struct {
	const uint8_t *p;
	uint32_t n, at;
	int bad;
} rd_t;

static void w8(wr_t *w, uint32_t v) { w->p[w->n++] = (uint8_t)v; }
static void w16(wr_t *w, uint32_t v) { w8(w, v); w8(w, v >> 8); }
static void w32(wr_t *w, uint32_t v) { w16(w, v); w16(w, v >> 16); }
static void w64(wr_t *w, uint64_t v) { w32(w, (uint32_t)v); w32(w, (uint32_t)(v >> 32)); }
static void wd(wr_t *w, double d)
{
	uint64_t v;
	memcpy(&v, &d, sizeof v);
	w64(w, v);
}

static uint32_t r8(rd_t *r)
{
	if (r->at >= r->n) {
		r->bad = 1;
		return 0;
	}
	return r->p[r->at++];
}
static uint32_t r16(rd_t *r) { uint32_t v = r8(r); return v | r8(r) << 8; }
static uint32_t r32(rd_t *r) { uint32_t v = r16(r); return v | r16(r) << 16; }
static uint64_t r64(rd_t *r) { uint64_t v = r32(r); return v | (uint64_t)r32(r) << 32; }
static double rd(rd_t *r)
{
	uint64_t v = r64(r);
	double d;
	memcpy(&d, &v, sizeof d);
	return d;
}
static int rd_end(const rd_t *r) { return r->bad || r->at != r->n ? -1 : 0; }

/* ---- framing -------------------------------------------------------------------------------------------- */
uint16_t em_crc16(const uint8_t *p, uint32_t n, uint16_t crc) /* CRC-16/CCITT-FALSE (poly 0x1021) */
{
	uint32_t i;
	int k;
	for (i = 0; i < n; i++) {
		crc ^= (uint16_t)(p[i] << 8);
		for (k = 0; k < 8; k++)
			crc = (uint16_t)(crc & 0x8000u ? ((uint32_t)crc << 1) ^ 0x1021u : (uint32_t)crc << 1);
	}
	return crc;
}

uint32_t em_frame(uint8_t type, const uint8_t *payload, uint32_t n, uint8_t *out)
{
	uint16_t crc;
	if (n > EM_MAX_PAYLOAD)
		return 0;
	out[0] = 0xA5;
	out[1] = 0x5A;
	out[2] = type;
	out[3] = (uint8_t)n;
	out[4] = (uint8_t)(n >> 8);
	memcpy(out + 5, payload, n);
	crc = em_crc16(out + 2, 3u + n, 0xFFFFu);
	out[5 + n] = (uint8_t)crc;
	out[6 + n] = (uint8_t)(crc >> 8);
	return n + EM_OVERHEAD;
}

void em_parser_init(em_parser_t *p)
{
	memset(p, 0, sizeof *p);
}

/* states: 0 sync A5, 1 sync 5A, 2 type, 3 length lo, 4 length hi, 5 payload + CRC */
int em_feed(em_parser_t *p, uint8_t b)
{
	switch (p->st) {
	case 0:
		p->st = b == 0xA5 ? 1 : 0;
		return 0;
	case 1:
		p->st = b == 0x5A ? 2 : b == 0xA5 ? 1 : 0;
		return 0;
	case 2:
		p->type = b;
		p->st = 3;
		return 0;
	case 3:
		p->len = b;
		p->st = 4;
		return 0;
	case 4:
		p->len = (uint16_t)(p->len | b << 8);
		if (p->len > EM_MAX_PAYLOAD) {
			p->too_long++;
			p->st = 0;
			return 0;
		}
		p->got = 0;
		p->st = 5;
		return 0;
	default: {
		uint8_t hdr[3];
		uint16_t crc;
		p->buf[p->got++] = b;
		if (p->got < p->len + 2u)
			return 0;
		p->st = 0;
		hdr[0] = p->type;
		hdr[1] = (uint8_t)p->len;
		hdr[2] = (uint8_t)(p->len >> 8);
		crc = em_crc16(p->buf, p->len, em_crc16(hdr, 3, 0xFFFFu));
		if ((uint16_t)(p->buf[p->len] | p->buf[p->len + 1u] << 8) != crc) {
			p->bad_crc++;
			return 0;
		}
		return 1;
	}
	}
}

/* ---- payloads -------------------------------------------------------------------------------------------- */
uint32_t em_put_hello(uint8_t *p, uint8_t role)
{
	wr_t w = {p, 0};
	w8(&w, EM_VERSION);
	w8(&w, role);
	return w.n;
}

int em_get_hello(const uint8_t *p, uint32_t n, uint8_t *version, uint8_t *role)
{
	rd_t r = {p, n, 0, 0};
	*version = (uint8_t)r8(&r);
	*role = (uint8_t)r8(&r);
	return rd_end(&r);
}

uint32_t em_put_cfg(uint8_t *p, uint8_t id, uint32_t value)
{
	wr_t w = {p, 0};
	w8(&w, id);
	w32(&w, value);
	return w.n;
}

int em_get_cfg(const uint8_t *p, uint32_t n, uint8_t *id, uint32_t *value)
{
	rd_t r = {p, n, 0, 0};
	*id = (uint8_t)r8(&r);
	*value = r32(&r);
	return rd_end(&r);
}

uint32_t em_put_eph(uint8_t *p, uint8_t ch, const glo_eph_t *e)
{
	wr_t w = {p, 0};
	int i;
	w8(&w, ch);
	w8(&w, e != 0);
	if (!e)
		return w.n;
	w8(&w, e->valid); w8(&w, e->slot); w8(&w, e->health); w8(&w, e->ln); w8(&w, e->age_days);
	w8(&w, e->p); w8(&w, e->p1); w8(&w, e->p2); w8(&w, e->p3); w8(&w, e->p4); w8(&w, e->ft); w8(&w, e->m_type);
	w8(&w, e->has_freq); w8(&w, (uint8_t)e->freq_num); w8(&w, e->has_tk); w8(&w, e->has_tau_c); w8(&w, e->n4);
	w16(&w, e->nt);
	w32(&w, (uint32_t)e->day);
	wd(&w, e->tb_s);
	for (i = 0; i < 3; i++)
		wd(&w, e->pos[i]);
	for (i = 0; i < 3; i++)
		wd(&w, e->vel[i]);
	for (i = 0; i < 3; i++)
		wd(&w, e->acc[i]);
	wd(&w, e->tau_n); wd(&w, e->gamma_n); wd(&w, e->delta_tau_n); wd(&w, e->tk_s); wd(&w, e->tau_c); wd(&w, e->tau_gps);
	return w.n;
}

int em_get_eph(const uint8_t *p, uint32_t n, uint8_t *ch, uint8_t *valid, glo_eph_t *e)
{
	rd_t r = {p, n, 0, 0};
	int i;
	*ch = (uint8_t)r8(&r);
	*valid = (uint8_t)r8(&r);
	memset(e, 0, sizeof *e);
	if (!*valid)
		return rd_end(&r);
	e->valid = (uint8_t)r8(&r); e->slot = (uint8_t)r8(&r); e->health = (uint8_t)r8(&r); e->ln = (uint8_t)r8(&r);
	e->age_days = (uint8_t)r8(&r); e->p = (uint8_t)r8(&r); e->p1 = (uint8_t)r8(&r); e->p2 = (uint8_t)r8(&r);
	e->p3 = (uint8_t)r8(&r); e->p4 = (uint8_t)r8(&r); e->ft = (uint8_t)r8(&r); e->m_type = (uint8_t)r8(&r);
	e->has_freq = (uint8_t)r8(&r); e->freq_num = (int8_t)r8(&r); e->has_tk = (uint8_t)r8(&r);
	e->has_tau_c = (uint8_t)r8(&r); e->n4 = (uint8_t)r8(&r);
	e->nt = (uint16_t)r16(&r);
	e->day = (int32_t)r32(&r);
	e->tb_s = rd(&r);
	for (i = 0; i < 3; i++)
		e->pos[i] = rd(&r);
	for (i = 0; i < 3; i++)
		e->vel[i] = rd(&r);
	for (i = 0; i < 3; i++)
		e->acc[i] = rd(&r);
	e->tau_n = rd(&r); e->gamma_n = rd(&r); e->delta_tau_n = rd(&r); e->tk_s = rd(&r); e->tau_c = rd(&r);
	e->tau_gps = rd(&r);
	return rd_end(&r);
}

uint32_t em_put_epoch(uint8_t *p, const em_epoch_t *e)
{
	wr_t w = {p, 0};
	int i;
	w64(&w, e->n64);
	w32(&w, e->ms);
	w32(&w, e->dbg_reserve);
	w8(&w, e->n_obs);
	w8(&w, e->n_view);
	for (i = 0; i < e->n_obs; i++) {
		const pvt_obs_t *o = &e->obs[i];
		w8(&w, e->obs_ch[i]);
		w8(&w, o->slot);
		w8(&w, (uint8_t)o->k);
		w8(&w, (uint32_t)(o->has_k ? 1u : 0u) | (o->has_pseudorange ? 2u : 0u) | (o->has_transmit_time ? 4u : 0u) |
		           (o->has_cn0 ? 8u : 0u) | (o->has_doppler ? 16u : 0u));
		wd(&w, o->pseudorange_m);
		wd(&w, o->transmit_time_s);
		wd(&w, o->cn0_dbhz);
		wd(&w, o->doppler_hz);
	}
	for (i = 0; i < e->n_view; i++) {
		w8(&w, e->view[i].slot);
		w8(&w, e->view[i].tracked);
		wd(&w, e->view[i].cn0_dbhz);
	}
	return w.n;
}

int em_get_epoch(const uint8_t *p, uint32_t n, em_epoch_t *e)
{
	rd_t r = {p, n, 0, 0};
	int i;
	e->n64 = r64(&r);
	e->ms = r32(&r);
	e->dbg_reserve = r32(&r);
	e->n_obs = (uint8_t)r8(&r);
	e->n_view = (uint8_t)r8(&r);
	if (e->n_obs > ENGINE_MAX_OBS || e->n_view > ENGINE_MAX_OBS)
		return -1;
	for (i = 0; i < e->n_obs; i++) {
		pvt_obs_t *o = &e->obs[i];
		uint32_t f;
		e->obs_ch[i] = (uint8_t)r8(&r);
		o->slot = (uint8_t)r8(&r);
		o->k = (int8_t)r8(&r);
		f = r8(&r);
		o->has_k = (uint8_t)(f & 1u);
		o->has_pseudorange = (uint8_t)(f >> 1 & 1u);
		o->has_transmit_time = (uint8_t)(f >> 2 & 1u);
		o->has_cn0 = (uint8_t)(f >> 3 & 1u);
		o->has_doppler = (uint8_t)(f >> 4 & 1u);
		o->pseudorange_m = rd(&r);
		o->transmit_time_s = rd(&r);
		o->cn0_dbhz = rd(&r);
		o->doppler_hz = rd(&r);
		if (o->slot < 1 || o->slot > GLO_MAX_SLOT)
			return -1;
	}
	for (i = 0; i < e->n_view; i++) {
		e->view[i].slot = (uint8_t)r8(&r);
		e->view[i].tracked = (uint8_t)r8(&r);
		e->view[i].cn0_dbhz = rd(&r);
	}
	return rd_end(&r);
}

uint32_t em_put_req(uint8_t *p, const engine_req_t *q)
{
	wr_t w = {p, 0};
	w8(&w, q->kind);
	w8(&w, q->has_drift);
	w8(&w, q->cls);
	w32(&w, (uint32_t)q->day);
	wd(&w, q->glo_sod);
	wd(&w, q->tau_c);
	wd(&w, q->sigma_t);
	wd(&w, q->drift);
	wd(&w, q->sigma_d);
	wd(&w, q->sigma_corr);
	return w.n;
}

int em_get_req(const uint8_t *p, uint32_t n, engine_req_t *q)
{
	rd_t r = {p, n, 0, 0};
	memset(q, 0, sizeof *q);
	q->kind = (uint8_t)r8(&r);
	q->has_drift = (uint8_t)r8(&r);
	q->cls = (uint8_t)r8(&r);
	q->day = (int32_t)r32(&r);
	q->glo_sod = rd(&r);
	q->tau_c = rd(&r);
	q->sigma_t = rd(&r);
	q->drift = rd(&r);
	q->sigma_d = rd(&r);
	q->sigma_corr = rd(&r);
	return rd_end(&r);
}

uint32_t em_put_verdict(uint8_t *p, const em_verdict_t *v)
{
	wr_t w = {p, 0};
	w8(&w, v->v.accepted);
	w8(&w, v->v.has_label);
	w8(&w, v->v.has_date);
	w8(&w, v->v.month);
	w8(&w, v->v.day);
	w16(&w, v->v.year);
	w32(&w, v->v.utc_cs);
	w8(&w, v->zda_ok);
	return w.n;
}

int em_get_verdict(const uint8_t *p, uint32_t n, em_verdict_t *v)
{
	rd_t r = {p, n, 0, 0};
	v->v.accepted = (uint8_t)r8(&r);
	v->v.has_label = (uint8_t)r8(&r);
	v->v.has_date = (uint8_t)r8(&r);
	v->v.month = (uint8_t)r8(&r);
	v->v.day = (uint8_t)r8(&r);
	v->v.year = (uint16_t)r16(&r);
	v->v.utc_cs = r32(&r);
	v->zda_ok = (uint8_t)r8(&r);
	return rd_end(&r);
}

uint32_t em_put_out(uint8_t *p, const em_out_t *o)
{
	wr_t w = {p, 0};
	const engine_out_t *e = &o->out;
	int i;
	w32(&w, e->fixes); w32(&w, e->fixes_2d); w32(&w, e->rejects); w32(&w, e->t_pvt); w32(&w, e->t_report);
	w32(&w, (uint32_t)e->lat_e7); w32(&w, (uint32_t)e->lon_e7); w32(&w, (uint32_t)e->alt_msl_cm);
	w32(&w, (uint32_t)e->geoid_cm);
	w16(&w, e->pdop_x100);
	w8(&w, e->valid); w8(&w, e->fix_type); w8(&w, e->last_status); w8(&w, e->last_n_used); w8(&w, e->last_iter);
	w8(&w, e->ts); w8(&w, e->ts_n);
	w8(&w, o->clk.valid);
	w32(&w, o->clk.n0);
	w32(&w, o->clk.t0.sec);
	wd(&w, o->clk.t0.frac);
	wd(&w, o->clk.fs_hz);
	w32(&w, (uint32_t)o->alt_hold);
	for (i = 0; i < 3; i++)
		w32(&w, (uint32_t)o->hold_reg[i]);
	w32(&w, o->hold_sigma); w32(&w, o->hold_state); w32(&w, o->hold_cfg); w32(&w, o->time_only_count);
	w32(&w, o->xcheck_s);
	w32(&w, o->dbg_skipped);
	w8(&w, o->have_xcheck);
	return w.n;
}

int em_get_out(const uint8_t *p, uint32_t n, em_out_t *o)
{
	rd_t r = {p, n, 0, 0};
	engine_out_t *e = &o->out;
	int i;
	memset(o, 0, sizeof *o);
	e->fixes = r32(&r); e->fixes_2d = r32(&r); e->rejects = r32(&r); e->t_pvt = r32(&r); e->t_report = r32(&r);
	e->lat_e7 = (int32_t)r32(&r); e->lon_e7 = (int32_t)r32(&r); e->alt_msl_cm = (int32_t)r32(&r);
	e->geoid_cm = (int32_t)r32(&r);
	e->pdop_x100 = (uint16_t)r16(&r);
	e->valid = (uint8_t)r8(&r); e->fix_type = (uint8_t)r8(&r); e->last_status = (uint8_t)r8(&r);
	e->last_n_used = (uint8_t)r8(&r); e->last_iter = (uint8_t)r8(&r); e->ts = (uint8_t)r8(&r);
	e->ts_n = (uint8_t)r8(&r);
	o->clk.valid = (uint8_t)r8(&r);
	o->clk.n0 = r32(&r);
	o->clk.t0.sec = r32(&r);
	o->clk.t0.frac = rd(&r);
	o->clk.fs_hz = rd(&r);
	o->alt_hold = (int32_t)r32(&r);
	for (i = 0; i < 3; i++)
		o->hold_reg[i] = (int32_t)r32(&r);
	o->hold_sigma = r32(&r); o->hold_state = r32(&r); o->hold_cfg = r32(&r); o->time_only_count = r32(&r);
	o->xcheck_s = r32(&r);
	o->dbg_skipped = r32(&r);
	o->have_xcheck = (uint8_t)r8(&r);
	return rd_end(&r);
}

uint32_t em_put_kf(uint8_t *p, uint32_t nav_model, uint32_t kf_status)
{
	wr_t w = {p, 0};
	w32(&w, nav_model);
	w32(&w, kf_status);
	return w.n;
}

int em_get_kf(const uint8_t *p, uint32_t n, uint32_t *nav_model, uint32_t *kf_status)
{
	rd_t r = {p, n, 0, 0};
	*nav_model = r32(&r);
	*kf_status = r32(&r);
	return rd_end(&r);
}
