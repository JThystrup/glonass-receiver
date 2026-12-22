/* track_host.c -- host (PC) harness around firmware/lib/track for tests/test_fw_track.py.
 *
 * Built as a DLL with the mingw gcc (see build.py); pytest drives it through ctypes.  Everything
 * here is host-only glue: opaque handles, a trk_hal_t implementation made of queues (records in,
 * commits / loads / symbols / strings / state changes out), and thin exports of the integer
 * primitives so they can be unit-tested against numpy.  The tracking module itself is compiled
 * unmodified from ../lib/track.
 */
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "../lib/track/track.h"
#include "../lib/track/trk_math.h"

#define QN 64 /* records / commits queued per channel between service calls */
#define SYMQ 512
#define STRQ 32
#define STQ 64

typedef struct {
	uint32_t w[QN][TRK_RECORD_WORDS];
	int head, tail;
} recq_t;

typedef struct {
	trk_manager_t mgr;
	trk_hal_t hal;
	trk_config_t cfg;
	uint32_t fs, f_center;
	recq_t recq[TRK_MAX_CHANNELS];
	struct {
		uint32_t carr[QN], code[QN];
		int head, tail;
	} commits[TRK_MAX_CHANNELS];
	trk_load_t last_load[TRK_MAX_CHANNELS];
	int load_count[TRK_MAX_CHANNELS];
	int disable_count[TRK_MAX_CHANNELS];
	struct {
		trk_symbol_t s[SYMQ];
		int head, tail;
	} syms[TRK_MAX_CHANNELS];
	struct {
		trk_string_t s[STRQ];
		int head, tail;
	} strs[TRK_MAX_CHANNELS];
	struct {
		trk_mark_t m[STRQ];
		int head, tail;
	} marks[TRK_MAX_CHANNELS];
	struct {
		uint8_t from[STQ], to[STQ];
		int head, tail;
	} states[TRK_MAX_CHANNELS];
} th_t;

/* ------------------------------------------------------------------------------- host HAL */

static int hal_read_record(void *ctx, uint8_t ch, trk_record_t *rec)
{
	th_t *h = (th_t *)ctx;
	recq_t *q = &h->recq[ch];
	if (q->head == q->tail)
		return 0;
	if (!trk_record_from_words(q->w[q->head], rec))
		return 0;
	q->head = (q->head + 1) % QN;
	return 1;
}

static void hal_load(void *ctx, uint8_t ch, const trk_load_t *ld)
{
	th_t *h = (th_t *)ctx;
	h->last_load[ch] = *ld;
	h->load_count[ch]++;
}

static void hal_commit(void *ctx, uint8_t ch, uint32_t carr, uint32_t code)
{
	th_t *h = (th_t *)ctx;
	int t = h->commits[ch].tail;
	h->commits[ch].carr[t] = carr;
	h->commits[ch].code[t] = code;
	h->commits[ch].tail = (t + 1) % QN;
}

static void hal_disable(void *ctx, uint8_t ch)
{
	((th_t *)ctx)->disable_count[ch]++;
}

static void hal_on_symbol(void *ctx, uint8_t ch, const trk_symbol_t *s)
{
	th_t *h = (th_t *)ctx;
	int t = h->syms[ch].tail, n = (t + 1) % SYMQ;
	if (n == h->syms[ch].head)
		return; /* full: drop */
	h->syms[ch].s[t] = *s;
	h->syms[ch].tail = n;
}

static void hal_on_string(void *ctx, uint8_t ch, const trk_string_t *s)
{
	th_t *h = (th_t *)ctx;
	int t = h->strs[ch].tail, n = (t + 1) % STRQ;
	if (n == h->strs[ch].head)
		return;
	h->strs[ch].s[t] = *s;
	h->strs[ch].tail = n;
}

static void hal_on_mark(void *ctx, uint8_t ch, const trk_mark_t *mk)
{
	th_t *h = (th_t *)ctx;
	int t = h->marks[ch].tail, n = (t + 1) % STRQ;
	if (n == h->marks[ch].head)
		return;
	h->marks[ch].m[t] = *mk;
	h->marks[ch].tail = n;
}

static void hal_on_state(void *ctx, uint8_t ch, uint8_t from, uint8_t to)
{
	th_t *h = (th_t *)ctx;
	int t = h->states[ch].tail, n = (t + 1) % STQ;
	if (n == h->states[ch].head)
		return;
	h->states[ch].from[t] = from;
	h->states[ch].to[t] = to;
	h->states[ch].tail = n;
}

/* ------------------------------------------------------------------------------- exports */

void *th_create(uint32_t fs_hz, uint32_t f_center_hz)
{
	th_t *h = (th_t *)calloc(1, sizeof(th_t));
	if (!h)
		return 0;
	h->fs = fs_hz;
	h->f_center = f_center_hz;
	trk_config_default(&h->cfg);
	h->hal.ctx = h;
	h->hal.read_record = hal_read_record;
	h->hal.load = hal_load;
	h->hal.commit = hal_commit;
	h->hal.disable = hal_disable;
	h->hal.on_symbol = hal_on_symbol;
	h->hal.on_mark = hal_on_mark;
	h->hal.on_string = hal_on_string;
	h->hal.on_state = hal_on_state;
	return h;
}

void th_destroy(void *hp)
{
	free(hp);
}

/* Configuration by name (before th_init). Returns 0 for an unknown name. */
int th_set_cfg(void *hp, const char *name, double v)
{
	th_t *h = (th_t *)hp;
	trk_config_t *c = &h->cfg;
	if (!strcmp(name, "pll_bw_hz")) c->pll_bw_hz = (float)v;
	else if (!strcmp(name, "pll_bw_pullin_hz")) c->pll_bw_pullin_hz = (float)v;
	else if (!strcmp(name, "fll_bw_hz")) c->fll_bw_hz = (float)v;
	else if (!strcmp(name, "dll_bw_hz")) c->dll_bw_hz = (float)v;
	else if (!strcmp(name, "dll_bw_pullin_hz")) c->dll_bw_pullin_hz = (float)v;
	else if (!strcmp(name, "el_spacing_chips")) c->el_spacing_q16 = (uint32_t)(v * 65536.0 + 0.5);
	else if (!strcmp(name, "pullin_min_ms")) c->pullin_min_ms = (uint16_t)v;
	else if (!strcmp(name, "pld_lock")) c->pld_lock_q15 = (int32_t)(v * 32768.0 + 0.5);
	else if (!strcmp(name, "pld_unlock")) c->pld_unlock_q15 = (int32_t)(v * 32768.0 + 0.5);
	else if (!strcmp(name, "unlock_ms")) c->unlock_ms = (uint8_t)v;
	else if (!strcmp(name, "cn0_window_ms")) c->cn0_window_ms = (uint8_t)v;
	else if (!strcmp(name, "false_lock_check_ms")) c->false_lock_check_ms = (uint16_t)v;
	else if (!strcmp(name, "false_lock_step_hz")) c->false_lock_step_mhz = (uint16_t)v;
	else if (!strcmp(name, "probe_dumps")) c->probe_dumps = (uint8_t)v;
	else if (!strcmp(name, "pullin_timeout_ms")) c->pullin_timeout_ms = (uint16_t)v;
	else if (!strcmp(name, "code_lock")) c->code_lock_q15 = (int32_t)(v * 32768.0 + (v >= 0 ? 0.5 : -0.5));
	else if (!strcmp(name, "code_lock_min_cn0_dbhz")) c->code_lock_min_cdb = (int32_t)(v * 100.0 + 0.5);
	else if (!strcmp(name, "code_lock_blocks")) c->code_lock_blocks = (uint8_t)v;
	else if (!strcmp(name, "sync_min_transitions")) c->nav.sync_min_transitions = (uint8_t)v;
	else if (!strcmp(name, "sync_ratio")) c->nav.sync_ratio = (uint8_t)v;
	else if (!strcmp(name, "tm_threshold")) c->nav.tm_threshold = (uint8_t)v;
	else return 0;
	return 1;
}

int th_init(void *hp)
{
	th_t *h = (th_t *)hp;
	unsigned c;
	for (c = 0; c < TRK_MAX_CHANNELS; c++) {
		h->recq[c].head = h->recq[c].tail = 0;
		h->commits[c].head = h->commits[c].tail = 0;
		h->syms[c].head = h->syms[c].tail = 0;
		h->strs[c].head = h->strs[c].tail = 0;
		h->marks[c].head = h->marks[c].tail = 0;
		h->states[c].head = h->states[c].tail = 0;
		h->load_count[c] = h->disable_count[c] = 0;
	}
	return trk_manager_init(&h->mgr, &h->cfg, h->fs, h->f_center, &h->hal);
}

int th_start(void *hp, int ch, int k, int32_t doppler_mhz, uint32_t phase_lo, uint32_t phase_hi,
             uint32_t ref_sample, uint32_t start_sample, uint32_t carr_phase)
{
	th_t *h = (th_t *)hp;
	trk_init_t init;
	init.k = (int8_t)k;
	init.doppler_mhz = doppler_mhz;
	init.code_phase_q32 = ((uint64_t)phase_hi << 32) | phase_lo;
	init.ref_sample = ref_sample;
	init.start_sample = start_sample;
	init.carr_phase = carr_phase;
	return trk_channel_start(&h->mgr, (uint8_t)ch, &init);
}

void th_stop(void *hp, int ch)
{
	trk_channel_stop(&((th_t *)hp)->mgr, (uint8_t)ch);
}

int th_get_load(void *hp, int ch, uint32_t out[8])
{
	th_t *h = (th_t *)hp;
	const trk_load_t *l = &h->last_load[ch];
	out[0] = l->carr_phase;
	out[1] = l->carr_fcw;
	out[2] = l->code_chip;
	out[3] = l->code_frac;
	out[4] = l->code_fcw;
	out[5] = l->half_spacing;
	out[6] = l->dump_epochs;
	out[7] = l->start_sample;
	return h->load_count[ch];
}

int th_disable_count(void *hp, int ch)
{
	return ((th_t *)hp)->disable_count[ch];
}

/* HAL path: queue a 16-word record; th_service() lets the manager pull it. */
int th_push_record(void *hp, int ch, const uint32_t *w)
{
	th_t *h = (th_t *)hp;
	recq_t *q = &h->recq[ch];
	int n = (q->tail + 1) % QN;
	if (n == q->head)
		return 0;
	memcpy(q->w[q->tail], w, sizeof(q->w[0]));
	q->tail = n;
	return 1;
}

int th_service(void *hp)
{
	return trk_manager_service(&((th_t *)hp)->mgr);
}

/* Direct path: process one record on one channel without the HAL (the commit words are then
 * read from the channel state). Returns the seqlock check result. */
int th_process(void *hp, int ch, const uint32_t *w)
{
	th_t *h = (th_t *)hp;
	trk_record_t rec;
	if (!trk_record_from_words(w, &rec))
		return 0;
	trk_channel_process(&h->mgr, (uint8_t)ch, &rec);
	return 1;
}

int th_pop_commit(void *hp, int ch, uint32_t out[2])
{
	th_t *h = (th_t *)hp;
	int hd = h->commits[ch].head;
	if (hd == h->commits[ch].tail)
		return 0;
	out[0] = h->commits[ch].carr[hd];
	out[1] = h->commits[ch].code[hd];
	h->commits[ch].head = (hd + 1) % QN;
	return 1;
}

uint32_t th_lost_mask(void *hp)
{
	return trk_manager_lost_mask(&((th_t *)hp)->mgr);
}

/* The last block's code-lock metric g = code_d / code_n in Q15, clamped to [-1, 1] (the firmware keeps
 * the two numbers its decision used, not the ratio). */
static int32_t code_q15(const trk_channel_t *c)
{
	int64_t g;
	if (!c->code_n)
		return 0;
	g = (int64_t)c->code_d * 32768 / (int64_t)c->code_n;
	return (int32_t)(g > 32768 ? 32768 : g < -32768 ? -32768 : g);
}

/* Channel state snapshot (order documented for the Python side in test_fw_track.py). */
#define TH_STATE_WORDS 29
int th_get_state(void *hp, int ch, int32_t *out)
{
	const trk_channel_t *c = &((th_t *)hp)->mgr.ch[ch];
	out[0] = c->state;
	out[1] = c->locked;
	out[2] = c->pullin;
	out[3] = c->doppler_fcw;
	out[4] = c->pld_q15;
	out[5] = c->cn0_cdb;
	out[6] = c->ep_q29;
	out[7] = c->dphi_q29;
	out[8] = c->de_q29;
	out[9] = (int32_t)c->n_dumps;
	out[10] = c->false_locks;
	out[11] = c->nav.boundary;
	out[12] = (int32_t)c->nav.sym_count;
	out[13] = (int32_t)c->carr_fcw_cmd;
	out[14] = (int32_t)c->code_fcw_cmd;
	out[15] = (int32_t)c->epoch_sample;
	out[16] = (int32_t)c->code_frac;
	out[17] = 0; /* carr_fcw_eff, code_fcw_eff, n_samples: not kept per epoch (the */
	out[18] = 0; /* record has them; the tests read them from the correlator model) */
	out[19] = 0;
	out[20] = c->lost_reason;
	out[21] = c->nav.marks;
	out[22] = c->f_if_fcw;
	out[23] = (int32_t)c->aid_q32;
	out[24] = c->seq_gaps;
	out[25] = c->nav.lost_symbols;
	out[26] = c->last_seq;
	out[27] = code_q15(c);
	out[28] = c->code_bad;
	return TH_STATE_WORDS;
}

int th_pop_symbol(void *hp, int ch, int32_t out[5])
{
	th_t *h = (th_t *)hp;
	int hd = h->syms[ch].head;
	const trk_symbol_t *s;
	if (hd == h->syms[ch].tail)
		return 0;
	s = &h->syms[ch].s[hd];
	out[0] = s->i;
	out[1] = s->q;
	out[2] = (int32_t)s->start_sample;
	out[3] = (int32_t)s->end_sample;
	out[4] = (int32_t)s->index;
	h->syms[ch].head = (hd + 1) % SYMQ;
	return 1;
}

int th_pop_string(void *hp, int ch, uint32_t out[12])
{
	th_t *h = (th_t *)hp;
	int hd = h->strs[ch].head;
	const trk_string_t *s;
	if (hd == h->strs[ch].tail)
		return 0;
	s = &h->strs[ch].s[hd];
	out[0] = s->bits[0];
	out[1] = s->bits[1];
	out[2] = s->bits[2];
	out[3] = s->valid[0];
	out[4] = s->valid[1];
	out[5] = s->valid[2];
	out[6] = s->tm_end_sample;
	out[7] = s->tm_symbol;
	out[8] = s->follows_mark;
	out[9] = s->n_bits;
	out[10] = s->manchester_errors;
	out[11] = (uint32_t)(int32_t)s->polarity;
	h->strs[ch].head = (hd + 1) % STRQ;
	return 1;
}

int th_pop_mark(void *hp, int ch, int32_t out[4])
{
	th_t *h = (th_t *)hp;
	int hd = h->marks[ch].head;
	const trk_mark_t *mk;
	if (hd == h->marks[ch].tail)
		return 0;
	mk = &h->marks[ch].m[hd];
	out[0] = (int32_t)mk->end_sample;
	out[1] = (int32_t)mk->symbol;
	out[2] = mk->polarity;
	out[3] = mk->correlation;
	h->marks[ch].head = (hd + 1) % STRQ;
	return 1;
}

int th_pop_state_change(void *hp, int ch, int32_t out[2])
{
	th_t *h = (th_t *)hp;
	int hd = h->states[ch].head;
	if (hd == h->states[ch].tail)
		return 0;
	out[0] = h->states[ch].from[hd];
	out[1] = h->states[ch].to[hd];
	h->states[ch].head = (hd + 1) % STQ;
	return 1;
}

/* Nav decoder alone (bypasses the loops), for the synthetic-prompt test. */
void th_nav_push(void *hp, int ch, uint32_t idx, int32_t pi, int32_t pq, int locked,
                 uint32_t start, uint32_t end)
{
	th_t *h = (th_t *)hp;
	trk_nav_push(&h->mgr.ch[ch].nav, &h->mgr.cfg.nav, idx, pi, pq, locked, start, end, &h->mgr.nav_sink,
	             (uint8_t)ch);
}

void th_nav_reset(void *hp, int ch)
{
	trk_nav_reset(&((th_t *)hp)->mgr.ch[ch].nav);
}

int th_sizeof(int which)
{
	switch (which) {
	case 0: return (int)sizeof(trk_manager_t);
	case 1: return (int)sizeof(trk_channel_t);
	case 2: return (int)sizeof(trk_nav_t);
	case 3: return (int)sizeof(trk_record_t);
	case 4: return TRK_MAX_CHANNELS;
	case 5: return (int)sizeof(trk_config_t) + (int)sizeof(trk_gains_t) * 2;
	default: return -1;
	}
}

/* One C/N0 block alone: feed n records with prompts (pi[], pq[]) and early / late arms (ei/eq/li/lq,
 * NULL = the constant 1000 + 0j) through the per-epoch path of channel `ch` (cn0_window_ms must equal
 * n).  out (may be NULL) = {cn0_cdb, code_q15, code_bad, state, locked}; returns cn0_cdb. */
int32_t th_block(void *hp, int ch, int n, const int32_t *pi, const int32_t *pq, const int32_t *ei,
                 const int32_t *eq, const int32_t *li, const int32_t *lq, int32_t *out)
{
	th_t *h = (th_t *)hp;
	trk_record_t rec;
	int k;
	trk_channel_t *c = &h->mgr.ch[ch];
	uint32_t words[TRK_RECORD_WORDS];
	if (c->state == TRK_IDLE) {
		trk_init_t init = {0};
		trk_channel_start(&h->mgr, (uint8_t)ch, &init);
	}
	c->m2_acc = 0;
	c->m4_acc = 0;
	c->el_acc = 0;
	c->cn0_n = 0;
	for (k = 0; k < n; k++) {
		unsigned w;
		for (w = 0; w < TRK_RECORD_WORDS; w++)
			words[w] = 0;
		words[0] = ((uint32_t)(c->last_seq + 1) << 16) | (1u << 8) | (c->have_seq ? 0u : 1u);
		words[3] = (uint32_t)pi[k];
		words[4] = (uint32_t)pq[k];
		words[1] = ei ? (uint32_t)ei[k] : 1000u;
		words[2] = eq ? (uint32_t)eq[k] : 0u;
		words[5] = li ? (uint32_t)li[k] : 1000u;
		words[6] = lq ? (uint32_t)lq[k] : 0u;
		words[7] = (uint32_t)(c->n_dumps + 1) * 19200u;
		words[10] = 19200;
		words[15] = (uint32_t)(c->last_seq + 1) & 0xFFFFu;
		trk_record_from_words(words, &rec);
		trk_channel_process(&h->mgr, (uint8_t)ch, &rec);
	}
	if (out) {
		out[0] = c->cn0_cdb;
		out[1] = code_q15(c);
		out[2] = c->code_bad;
		out[3] = c->state;
		out[4] = c->locked;
	}
	return c->cn0_cdb;
}

/* C/N0 block estimator alone (early / late constant): the centi-dB result. */
int32_t th_cn0_block(void *hp, int ch, int n, const int32_t *pi, const int32_t *pq)
{
	return th_block(hp, ch, n, pi, pq, 0, 0, 0, 0, 0);
}

/* ---- primitives ---- */
int32_t th_atan_q29(int32_t y, int32_t x) { return trk_atan_q29(y, x); }
int32_t th_atan_q29_64(int64_t y, int64_t x) { return trk_atan_q29_64(y, x); }
uint32_t th_isqrt64(uint64_t v) { return trk_isqrt64(v); }
int32_t th_log2_q16(uint64_t v) { return trk_log2_q16(v); }
int32_t th_ratio_q15(int64_t n, int64_t d) { return trk_ratio_q15(n, d); }
int th_bitlen64(uint64_t v) { return trk_bitlen64(v); }
int32_t th_fcw_from_hz(int32_t f, uint32_t fs) { return trk_fcw_from_hz(f, fs); }
int32_t th_fcw_from_mhz(int32_t f, uint32_t fs) { return trk_fcw_from_mhz(f, fs); }
int32_t th_fcw_to_mhz(int32_t fcw, uint32_t fs) { return trk_fcw_to_mhz(fcw, fs); }
int64_t th_code_nominal_q8(uint32_t fs) { return trk_code_nominal_q8(fs); }
uint32_t th_code_aid_q32(uint32_t fk) { return trk_code_aid_q32(fk); }
uint32_t th_code_fcw_for(int64_t nom, uint32_t aid, int32_t dopp, int64_t corr)
{
	return trk_code_fcw_for(nom, aid, dopp, corr);
}
uint64_t th_code_phase_advance(uint64_t ph, uint32_t n, uint32_t fcw)
{
	return trk_code_phase_advance(ph, n, fcw);
}
void th_gains(float pll, float fll, float dll, float t, uint32_t fs, int32_t out[4])
{
	trk_gains_t g;
	trk_gains_from_bw(&g, pll, fll, dll, t, fs);
	out[0] = g.k_int;
	out[1] = g.k_fll;
	out[2] = g.k_prop;
	out[3] = g.k_dll;
}
