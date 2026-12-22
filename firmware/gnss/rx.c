/* rx.c -- see rx.h. */
#include "rx.h"

#include <stddef.h>

#include "acqmgr.h"
#include "corr.h"
#include "fix.h"
#include "hal.h"
#include "gnss.h"
#include "nmea_out.h"

rx_t rx;

#if GNSS_NAV_CACHE
/* Channel g stops for good (LOST and not restarted, a re-search, a stream restart): its ephemeris into the
 * cache slot of its k (gnss_cfg.h GNSS_NAV_CACHE). */
static void nav_save(const gch_t *g)
{
	rx_nav_entry_t *e;
	if (!rx.keep || !g->have_eph || !g->dec.eph.valid || g->k < -7 || g->k > 6)
		return;
	e = &rx.keep->nav[g->k + 7];
	e->k = g->k;
	e->used = 1;
	e->ms = gnss.ms;
	e->eph = g->dec.eph;
}

/* A channel was just started on a new satellite (start_channel wiped it): the cached ephemeris of its k,
 * if younger than GNSS_NAV_CACHE_MS -- converted exactly as rx_process_strings does for a new string set. */
static void nav_restore(gch_t *g)
{
	const rx_nav_entry_t *e;
	if (!rx.keep || g->k < -7 || g->k > 6)
		return;
	e = &rx.keep->nav[g->k + 7];
	if (!e->used || e->k != g->k || !e->eph.valid || gnss.ms - e->ms > GNSS_NAV_CACHE_MS)
		return;
	g->dec.eph = e->eph;
	glo_eph_from_raw(&g->dec.eph, g->k, &g->eph);
	g->have_eph = g->eph.valid;
	g->slot = g->eph.slot;
	glo_prop_reset(&g->prop);
	fix_eph_changed((uint32_t)(g - rx.t->ch));
	rx.nav_restored++;
}
#else
#define nav_save(g) ((void)0)
#define nav_restore(g) ((void)0)
#endif

#if GNSS_REHANDOFF || GNSS_NAV_CACHE
void rx_keep_init(rx_keep_t *keep)
{
	rx.keep = keep;
#if GNSS_REHANDOFF
	rx.coarse_t = -1.0;
#endif
}
#endif

/* ---- decoded-string queue: ISR (producer) -> main loop (consumer), single producer/consumer ---- */
typedef struct {
	uint8_t ch, gen;
	uint32_t first;  /* stream index of the first data symbol */
	uint32_t j_a;    /* dump whose EPOCH_SAMPLE is that symbol's first sample */
	uint32_t bits[3];
} strq_entry_t;

static strq_entry_t strq[GNSS_STRQ_LEN];
static volatile uint8_t strq_head, strq_tail;

static void rx_on_string(void *ctx, uint8_t c, const trk_string_t *s);

static const trk_hal_t rx_hal = {
	0, corr_read_record, corr_load, corr_commit, corr_disable, rx_on_symbol, 0, rx_on_string, 0,
};

/* ================================================================================================
 * interrupt context
 * ============================================================================================== */

static GNSS_ISR_TEXT void close_block(gch_t *g, const trk_channel_t *t, uint32_t epoch_sample)
{
	/* field by field, not a struct assignment: gcc lowers that to a memcpy call, which lives in the
	 * flash (.text) -- the interrupt path must not leave block RAM */
	g->done_fit.have_ref = g->fit.have_ref;
	g->done_fit.j0 = g->fit.j0;
	g->done_fit.n0 = g->fit.n0;
	g->done_fit.j_last = g->fit.j_last;
	g->done_fit.n_last = g->fit.n_last;
	g->done_fit.y_last = g->fit.y_last;
	g->done_fit.n = g->fit.n;
	g->done_fit.sx = g->fit.sx;
	g->done_fit.sxx = g->fit.sxx;
	g->done_fit.sy = g->fit.sy;
	g->done_fit.sxy = g->fit.sxy;
	g->done_fit.syy = g->fit.syy;
	g->done_dop_sum = g->dop_sum;
	g->done_dop_n = g->dop_n;
	g->done_boundary = g->boundary;
	g->done_ok = (uint8_t)(g->blk_ok && g->fit.n >= GNSS_FIT_MIN_DUMPS);
	g->done_cn0_cdb = t->cn0_cdb;
	g->done_valid = 1;
	meas_fit_reset(&g->fit);
	g->dop_sum = 0;
	g->dop_n = 0;
	g->blk_ok = 1;
	do
		g->boundary += GNSS_FIX_PERIOD_SAMPLES;
	while ((int32_t)(epoch_sample - g->boundary) > 0);
}

/* A channel gave up (rare): disable it, let the channel manager restart or reassign it. */
static GNSS_ISR_TEXT void rx_lost(uint8_t c)
{
	corr_disable(0, c);
	rx.active &= ~(1u << c);
	corr_set_irq_mask(rx.active);
	rx.lost |= 1u << c;
}

/* Rare per-record events, out of line so they do not sit in the per-record I-cache footprint. */
static GNSS_ISR_TEXT void rx_gap(uint32_t d) { rx.seq_gaps += d - 1u; }
static GNSS_ISR_TEXT void rx_torn(void) { corr_stats.torn_reads++; }
static GNSS_ISR_TEXT void rx_commit_skip(void) { corr_stats.commit_skips++; }

static void rx_chan(uint32_t c, uint32_t bank);

/* The correlator service: every pending record of every channel.  Called from the 1 kHz tick
 * (GNSS_CORR_COALESCE, the default) or from the per-record correlator interrupt. */
GNSS_REC_TEXT void rx_isr_service(void)
{
	unsigned pass;
	if (!rx.t)
		return;
	for (pass = 0; pass < 3; pass++) {
		uint32_t pend = hal_corr_rd(CORR_A_PENDING), bank, c;
		if (!pend)
			break;
		/* clear first: a record completing from here on sets its bit again (read next pass or next
		 * service); bits of stopped channels are dropped here too */
		hal_corr_wr(CORR_A_PENDING, pend);
		pend &= rx.active;
		bank = hal_corr_rd(CORR_A_BANK);
		for (c = 0; pend; c++, pend >>= 1, bank >>= 1)
			if (pend & 1u)
				rx_chan(c, bank & 1u);
	}
}

/* The new record(s) of channel c, newest in mailbox bank `bank`: dump index, the tracking loops, the
 * NCO commit, the measurement hand-off to the tick.  Same semantics as corr_read_record +
 * trk_record_from_words + corr_commit (corr.c, firmware/lib/track).  With the tracking hot path this
 * is everything a record executes: the two together must stay within the 4 KiB direct-mapped I-cache
 * (linker.ld asserts it).
 * In the tick a channel may have TWO new records (its code period drifts against the tick by its
 * Doppler: a few times per hour); the older one is still intact in the other bank (a bank is
 * rewritten only two records later, corr_top.v), so both are processed in order and only the newer
 * one's NCO words are committed -- no record is lost, the loop sees one commit late. */
static GNSS_REC_TEXT void rx_chan(uint32_t c, uint32_t bank)
{
	rx_track_t *T = rx.t;
	gch_t *g = &T->ch[c];
	trk_channel_t *t = &T->trk.ch[c];
	trk_record_t rec;
	uint32_t k = 1;
	if (g->have_seq && (uint16_t)((hal_corr_mbox(c, bank)[0] >> 16) - g->last_seq) == 2u) {
		k = 2;
		bank ^= 1u; /* the older one first */
		rx.doubles++;
	}
	for (; k; k--, bank ^= 1u) {
		const volatile uint32_t *mb = hal_corr_mbox(c, bank);
		uint32_t w0 = mb[0];
		uint8_t ok = 1, h, nh;
		rec.seq = (uint16_t)(w0 >> 16);
		rec.n_epochs = (uint8_t)((w0 >> 8) & 0xFu);
		rec.flags = (uint8_t)w0;
		rec.ei = (int32_t)mb[1];
		rec.eq = (int32_t)mb[2];
		rec.pi = (int32_t)mb[3];
		rec.pq = (int32_t)mb[4];
		rec.li = (int32_t)mb[5];
		rec.lq = (int32_t)mb[6];
		rec.epoch_sample = mb[7];
		rec.code_frac = mb[8];
		rec.carr_phase = mb[9];
		rec.n_samples = mb[10];
		rec.carr_fcw = mb[11];
		rec.code_fcw = mb[12];
		if ((mb[15] & 0xFFFFu) != rec.seq) { /* seqlock: the bank is being rewritten */
			rx_torn();
			continue;
		}
		if (g->have_seq) {
			uint16_t d = (uint16_t)(rec.seq - g->last_seq);
			if (d == 0 || d > 0x8000u) /* read already, or older than the last one */
				continue;
			g->j += d;
			if (d != 1) {
				ok = 0;
				rx_gap(d);
			}
		} else {
			g->have_seq = 1;
			g->j = 0;
			ok = 0;
		}
		g->last_seq = rec.seq;
		g->last_epoch = rec.epoch_sample;
		trk_channel_process(&T->trk, (uint8_t)c, &rec); /* nav callbacks see g->j of this record */
		if (t->state == TRK_LOST) {
			rx_lost((uint8_t)c);
			return;
		}
		if (k == 1u) { /* commit the newest; never write SH words while the last set is still fetched */
			if (hal_corr_rd(CORR_A_CM_PENDING) & (1u << c)) {
				rx_commit_skip();
			} else {
				hal_corr_wr(CORR_A_CFG(c, CORR_W_SH_CARR_FCW), t->carr_fcw_cmd);
				hal_corr_wr(CORR_A_CFG(c, CORR_W_SH_CODE_FCW), t->code_fcw_cmd);
				hal_corr_wr(CORR_A_CFG(c, CORR_W_CH_CTRL), CORR_CH_COMMIT);
			}
		}
		if (t->state != TRK_TRACKING)
			ok = 0;
		h = g->mq_head;
		nh = (uint8_t)((h + 1u) & (GNSS_MQ_LEN - 1u));
		if (nh == g->mq_tail) {
			g->mq_overflow = 1; /* the tick fell behind: this block is not a measurement */
			continue;
		}
		g->mq[h].j = g->j;
		g->mq[h].epoch = rec.epoch_sample;
		g->mq[h].frac = rec.code_frac;
		g->mq[h].dop = t->doppler_fcw;
		g->mq[h].ok = ok;
		g->mq_head = nh;
	}
}

GNSS_ISR_TEXT void rx_tick_measure(void)
{
	rx_track_t *T = rx.t;
	uint32_t c;
	if (!T)
		return;
	for (c = 0; c < rx.n_hw; c++) {
		gch_t *g = &T->ch[c];
		uint8_t tail = g->mq_tail;
		while (tail != g->mq_head) {
			uint32_t ep = g->mq[tail].epoch;
			if ((int32_t)(ep - g->boundary) > 0)
				close_block(g, &T->trk.ch[c], ep);
			if (!g->mq[tail].ok || g->mq_overflow) {
				g->blk_ok = 0;
				g->mq_overflow = 0;
			}
			meas_fit_push(&g->fit, g->mq[tail].j, ep, g->mq[tail].frac);
			g->dop_sum += g->mq[tail].dop;
			g->dop_n++;
			tail = (uint8_t)((tail + 1u) & (GNSS_MQ_LEN - 1u));
		}
		g->mq_tail = tail;
	}
}

GNSS_ISR_TEXT void rx_on_symbol(void *ctx, uint8_t c, const trk_symbol_t *s)
{
	gch_t *g = &rx.t->ch[c];
	(void)ctx;
	if (!g->have_sym || s->index <= g->sym_idx) {
		if (g->have_sym) {
			/* the symbol count restarted (trk_nav_skip re-sync after a >= 2 s record gap): tk.sym and
			 * the anchor belong to the old count -- mixing the counts puts this channel's time off by
			 * n x 10 ms until the next string 1 (OPEN_SOURCE_REVIEW A).  Forget them, and drop the
			 * strings still queued from the old count (gen; rx_process_strings re-checks it before
			 * it commits tk / the anchor). */
			g->tk.have = 0;
			g->tk.have_cand = 0;
			g->anchored = 0;
			g->anchor_abs = 0;
			g->gen++;
		}
		g->sym_first = s->index; /* first symbol since (re)sync */
	}
	g->sym_idx = s->index;
	g->sym_j = g->j;
	g->have_sym = 1;
}

static GNSS_ISR_TEXT void rx_on_string(void *ctx, uint8_t c, const trk_string_t *s)
{
	gch_t *g = &rx.t->ch[c];
	uint32_t first;
	uint8_t h = strq_head, nh;
	strq_entry_t *e;
	(void)ctx;
	if (s->n_bits != TRK_STRING_BITS || !g->have_sym) {
		g->n_partial++;
		return;
	}
	if (s->follows_mark) {
		first = s->tm_symbol + 1u;
	} else {
		if (s->tm_symbol < TRK_STRING_SYMBOLS - 1u) {
			g->n_partial++;
			return;
		}
		first = s->tm_symbol - (TRK_STRING_SYMBOLS - 1u);
	}
	if ((int32_t)(first - g->sym_first) < 0) { /* starts before the symbols we observed */
		g->n_partial++;
		return;
	}
	nh = (uint8_t)((h + 1u) % GNSS_STRQ_LEN);
	if (nh == strq_tail) {
		rx.strq_drops++;
		return;
	}
	e = &strq[h];
	e->ch = c;
	e->gen = g->gen;
	e->first = first;
	/* symbol s ends with dump sym_j + 10 (s - sym_idx); the dump before its first one is 10 earlier */
	e->j_a = g->sym_j - 10u * (g->sym_idx - first) - 10u;
	e->bits[0] = s->bits[0];
	e->bits[1] = s->bits[1];
	e->bits[2] = s->bits[2];
	strq_head = nh;
}

/* ================================================================================================
 * main loop
 * ============================================================================================== */

void rx_begin(rx_track_t *t, uint32_t n_hw, uint64_t now)
{
	trk_config_t cfg;
	uint8_t *p = (uint8_t *)t;
	uint32_t i;
	for (i = 0; i < sizeof(*t); i++)
		p[i] = 0;
	trk_config_default(&cfg);
	if (!GNSS_CODE_LOCK)
		cfg.code_lock_blocks = 0; /* (host regression tests only: gnss_cfg.h) */
	trk_manager_init(&t->trk, &cfg, GNSS_FS_HZ, GNSS_F_CENTER_HZ, &rx_hal);
	rx.n_hw = n_hw < GNSS_MAX_CH ? n_hw : GNSS_MAX_CH;
	rx.active = 0;
	rx.lost = 0;
	strq_head = strq_tail = 0;
	/* the next fix instant on the current grid (n = k fs, or aligned to the UTC second by timing_align) */
	while (rx.fix_next <= now)
		rx.fix_next += GNSS_FIX_PERIOD_SAMPLES;
	rx.tracking_since_ms = 0;
	rx.t = t;
}

/* Move the next fix instant (and with it every channel's open block, which closes there) to `next`
 * (timing_align: the caller checks that neither instant is close to now). */
void rx_move_fix_next(uint64_t next)
{
	uint32_t s = hal_irq_save(), d = (uint32_t)(next - rx.fix_next), c;
	if (rx.t)
		for (c = 0; c < rx.n_hw; c++)
			rx.t->ch[c].boundary += d;
	rx.fix_next = next;
	hal_irq_restore(s);
}

void rx_end(void)
{
	uint32_t c, s = hal_irq_save();
	corr_set_irq_mask(0);
	if (rx.t)
		for (c = 0; c < rx.n_hw; c++)
			if (rx.active & (1u << c)) {
				corr_disable(0, (uint8_t)c);
				nav_save(&rx.t->ch[c]);
			}
	rx.active = 0;
	rx.t = 0;
	hal_irq_restore(s);
}

/* (Re)start correlator channel c from `in` (phase at in->ref_sample).  The start sample is taken HERE,
 * from the counter read with interrupts masked right before the LOAD strobe, plus the load margin --
 * never from a "now" the caller read earlier: the LOAD words are propagated to start_sample, and a
 * channel whose start_sample has already passed starts at the first sample the correlator sees with
 * phases meant for start_sample (corr_top.v, wrap-safe g >= start compare).  Measured with
 * the counter read before the last ~120 ms acquisition step instead: every channel started 121-135 ms
 * late = 50-235 chips off, and none pulled in (scripts/handoff_truth.py).
 * If the counter read right after the strobe is ALREADY past start_sample (the LOAD took longer than
 * the margin), the channel is disabled and loaded once more with GNSS_LOAD_RETRY_MARGIN_SAMPLES; every
 * late LOAD counts in rx.late_loads, reported as health bit GH_LATE_LOAD. */
static void start_channel(uint8_t c, const trk_init_t *in, int keep_nav)
{
	rx_track_t *T = rx.t;
	gch_t *g = &T->ch[c];
	trk_init_t fresh = *in;
	const trk_init_t *init = &fresh;
	uint32_t s = hal_irq_save(), now_after;
	uint8_t gen = (uint8_t)(g->gen + 1u);
	if (!keep_nav || g->k != init->k) {
		/* a new satellite: forget everything about the old one */
		uint8_t *p = (uint8_t *)g;
		uint32_t i;
		for (i = 0; i < sizeof(*g); i++)
			p[i] = 0;
		nav_decoder_init(&g->dec, 0);
		glo_prop_reset(&g->prop);
		fix_eph_changed(c);
	}
	g->gen = gen;
	g->k = init->k;
	g->have_seq = 0;
	g->have_sym = 0;
	g->tk.have = 0;      /* symbol indices restart with the new lock */
	g->tk.have_cand = 0;
	g->anchored = 0;     /* dump indices restart too */
	g->blk_ok = 0;
	g->done_valid = 0;
	g->mq_head = g->mq_tail = 0;
	g->mq_overflow = 0;
	meas_fit_reset(&g->fit);
	g->dop_sum = 0;
	g->dop_n = 0;
	g->state = CH_ACTIVE;
	g->was_tracking = 0;
	g->dbg_on = 1;
	g->dbg_next = 0;
	g->dbg_last = 0xFFFFu;
#if GNSS_REHANDOFF
	T->dop[c].ref_n = 0; /* the Doppler-rate estimate starts again with the new lock */
	T->dop[c].rate_mhz_s = 0;
#endif
	hal_corr_wr(CORR_A_PENDING, 1u << c);
#if GNSS_HANDOFF_FRESH_START
	fresh.start_sample = corr_sample_lo() + GNSS_LOAD_MARGIN_SAMPLES;
#endif
	hal_cost_hint(GNSS_LOAD_COST_US); /* host time model: trk_channel_start's target cost */
	trk_channel_start(&T->trk, c, init);
	now_after = corr_sample_lo(); /* right after the LOAD strobe: start_sample must still be ahead */
	if ((int32_t)(now_after - init->start_sample) >= 0) {
		rx.late_loads++;
#if GNSS_HANDOFF_FRESH_START
		corr_disable(0, c);
		hal_corr_wr(CORR_A_PENDING, 1u << c);
		fresh.start_sample = corr_sample_lo() + GNSS_LOAD_RETRY_MARGIN_SAMPLES;
		hal_cost_hint(GNSS_LOAD_COST_US);
		trk_channel_start(&T->trk, c, init);
		now_after = corr_sample_lo();
		if ((int32_t)(now_after - init->start_sample) >= 0)
			rx.late_loads++;
#endif
	}
	g->start_sample = init->start_sample;
	g->seen_j = g->j;
	g->seen_n = init->start_sample;
	/* first boundary: the next fix instant after the start */
	g->boundary = (uint32_t)rx.fix_next;
	while ((int32_t)(init->start_sample - g->boundary) >= 0)
		g->boundary += GNSS_FIX_PERIOD_SAMPLES;
	rx.active |= 1u << c;
	rx.lost &= ~(1u << c);
	corr_set_irq_mask(rx.active);
	hal_irq_restore(s);
	if (nmea_cfg & NMEA_CFG_DEBUG) {
		trk_load_t ld;
		trk_load_words(&T->trk, init, &ld);
		nmea_out_dbg_handoff(c, init->k, &ld, now_after, init->ref_sample);
	}
}

void rx_dbg_records(void)
{
	rx_track_t *T = rx.t;
	uint32_t c, bank;
	if (!T || !(nmea_cfg & NMEA_CFG_DEBUG))
		return;
	bank = hal_corr_rd(CORR_A_BANK);
	for (c = 0; c < rx.n_hw; c++) {
		gch_t *g = &T->ch[c];
		const volatile uint32_t *mb;
		uint16_t seq;
		if (!g->dbg_on || !((rx.active >> c) & 1u))
			continue;
		mb = hal_corr_mbox(c, (bank >> c) & 1u);
		seq = (uint16_t)(mb[0] >> 16);
		if (seq == g->dbg_last || seq < g->dbg_next || seq > 0x8000u)
			continue;
		if (seq >= GNSS_DBG_REC_MS) {
			g->dbg_on = 0;
			continue;
		}
		nmea_out_dbg_rec((uint8_t)c, mb, rx_state_letter((uint8_t)c));
		g->dbg_last = seq;
		g->dbg_next = (uint16_t)(seq < 2u ? seq + 1u : seq < 10u ? 10u : seq < 50u ? 50u : seq < 100u ? 100u
		                                                                  : seq + GNSS_DBG_REC_EVERY);
	}
}

int rx_start_from_acq(uint8_t c, uint64_t now)
{
	acq_result_t r;
	trk_init_t init;
	if (!acqmgr_take_candidate(&r, now))
		return 0;
	init.k = r.k;
	init.doppler_mhz = r.doppler_fine_hz * 1000;
	init.code_phase_q32 = (uint64_t)r.code_phase_fine_q16 << 16;
	init.ref_sample = (uint32_t)r.ref_sample;
	init.start_sample = (uint32_t)now + GNSS_LOAD_MARGIN_SAMPLES; /* start_channel re-reads the counter */
	init.carr_phase = 0;
	start_channel(c, &init, 0);
	rx.t->ch[c].restarts = 0;
	nav_restore(&rx.t->ch[c]);
	return 1;
}

#if GNSS_REHANDOFF
#define RX_RATE_BASE_SAMPLES (16u * GNSS_FS_HZ) /* Doppler-rate baseline: 1 Hz of loop jitter -> 0.06 Hz/s */

/* The Doppler-rate estimate of channel c (TRACKING only; restarts at every loss of lock). */
static void rate_update(uint32_t c, uint32_t n)
{
	rx_track_t *T = rx.t;
	int32_t d;
	uint32_t dn;
	if (T->trk.ch[c].state != TRK_TRACKING) {
		T->dop[c].ref_n = 0;
		return;
	}
	d = trk_channel_doppler_mhz(&T->trk, (uint8_t)c);
	if (!T->dop[c].ref_n) {
		T->dop[c].ref_n = n | 1u;
		T->dop[c].ref_mhz = d;
		return;
	}
	dn = n - T->dop[c].ref_n;
	if (dn < RX_RATE_BASE_SAMPLES)
		return;
	T->dop[c].rate_mhz_s = (int32_t)(((int64_t)(d - T->dop[c].ref_mhz) * (int64_t)GNSS_FS_HZ) / (int64_t)dn);
	T->dop[c].ref_n = n | 1u;
	T->dop[c].ref_mhz = d;
}

uint32_t rx_save_hints(uint64_t now)
{
	rx_track_t *T = rx.t;
	uint32_t c, mask = 0, n = 0, s;
	(void)now;
	if (!rx.keep)
		return 0;
	for (c = 0; c < GNSS_TRACK_MAX; c++)
		rx.keep->hint[c].valid = 0;
	if (!T)
		return 0;
	s = hal_irq_save(); /* epoch / code phase / Doppler of one record together (the ISR writes them) */
	for (c = 0; c < rx.n_hw && n < GNSS_TRACK_MAX; c++) {
		const gch_t *g = &T->ch[c];
		const trk_channel_t *t = &T->trk.ch[c];
		rx_hint_t *h;
		if (!((rx.active >> c) & 1u) || t->state != TRK_TRACKING || g->k < -7 || g->k > 6 ||
		    ((mask >> (g->k + 7)) & 1u))
			continue;
		h = &rx.keep->hint[n++];
		h->k = g->k;
		h->valid = 1;
		h->dop_mhz = trk_channel_doppler_mhz(&T->trk, (uint8_t)c);
		h->rate_mhz_s = T->dop[c].rate_mhz_s;
		h->epoch = t->epoch_sample;
		h->code_frac = t->code_frac;
		mask |= 1u << (g->k + 7);
	}
	hal_irq_restore(s);
	return mask;
}

void rx_coarse_save(uint64_t now)
{
	rx.coarse_t = rx_coarse_time((uint32_t)now); /* -1 when no channel is absolutely anchored */
	rx.coarse_n = (uint32_t)now;
	rx.coarse_ms = gnss.ms;
}

/* A stream restart: the saved satellite time and channel states refer to the old sample counter. */
void rx_coarse_clear(void)
{
	uint32_t i;
	rx.coarse_t = -1.0;
	if (rx.keep)
		for (i = 0; i < GNSS_TRACK_MAX; i++)
			rx.keep->hint[i].valid = 0;
}

int rx_rehandoff(uint64_t now)
{
	rx_track_t *T = rx.t;
	uint32_t i, c = 0, n1 = (uint32_t)now;
	int n = 0;
	if (!T || !rx.keep)
		return 0;
	for (i = 0; i < GNSS_TRACK_MAX; i++) {
		rx_hint_t *h = &rx.keep->hint[i];
		trk_init_t init;
		uint32_t dn, fcw;
		int64_t dd;
		if (!h->valid)
			continue;
		h->valid = 0;
		dn = n1 - h->epoch;
		if (dn > GNSS_REHANDOFF_MAX_MS * GNSS_SAMPLES_PER_MS)
			continue; /* too old for the extrapolation (or a stream restart since): searched for next time */
		while (c < rx.n_hw && ((rx.active >> c) & 1u))
			c++;
		if (c >= rx.n_hw || rx_n_active() >= GNSS_TRACK_MAX)
			break;
		/* Doppler now, and its mean over the gap for the code phase (carrier-aided code: the code drifts
		 * with the integral of the Doppler, exact for a linear Doppler) */
		dd = (int64_t)h->rate_mhz_s * (int64_t)dn / (int64_t)GNSS_FS_HZ;
		fcw = trk_code_fcw_for(T->trk.code_nominal_q8, trk_code_aid_q32(trk_channel_hz(h->k)),
		                       trk_fcw_from_mhz(h->dop_mhz + (int32_t)(dd / 2), GNSS_FS_HZ), 0);
		init.k = h->k;
		init.doppler_mhz = h->dop_mhz + (int32_t)dd;
		init.code_phase_q32 = trk_code_phase_advance(h->code_frac, dn, fcw);
		init.ref_sample = n1;
		init.start_sample = n1 + GNSS_LOAD_MARGIN_SAMPLES; /* start_channel re-reads the counter */
		init.carr_phase = 0;
		start_channel((uint8_t)c, &init, 0);
		T->ch[c].restarts = 0;
		nav_restore(&T->ch[c]);
		rx.rehandoffs++;
		n++;
	}
	return n;
}
#endif

#if GNSS_BG_SEARCH
uint32_t rx_active_k_mask(void)
{
	uint32_t c, m = 0;
	if (!rx.t)
		return 0;
	for (c = 0; c < rx.n_hw; c++) {
		int k = rx.t->ch[c].k;
		if (((rx.active >> c) & 1u) && k >= -7 && k <= 6)
			m |= 1u << (k + 7);
	}
	return m;
}

int rx_is_image(int k, int32_t fd_hz, uint32_t code_q16, uint64_t ref)
{
	rx_track_t *T = rx.t;
	uint32_t c;
	if (!T)
		return 0;
	for (c = 0; c < rx.n_hw; c++) {
		const trk_channel_t *t = &T->trk.ch[c];
		uint32_t s, epoch, frac, fcw;
		int32_t dop, dd;
		uint64_t ph, want, diff;
		if (!((rx.active >> c) & 1u) || T->ch[c].k != -k || t->state != TRK_TRACKING)
			continue;
		s = hal_irq_save();
		dop = trk_channel_doppler_mhz(&T->trk, (uint8_t)c);
		epoch = t->epoch_sample;
		frac = t->code_frac;
		hal_irq_restore(s);
		if (fd_hz * 1000 + dop > GNSS_BG_IMAGE_HZ * 1000 || fd_hz * 1000 + dop < -GNSS_BG_IMAGE_HZ * 1000)
			continue;
		/* the real satellite's code phase at `ref` (the image carries the same code at the same time) */
		fcw = trk_code_fcw_for(T->trk.code_nominal_q8, trk_code_aid_q32(trk_channel_hz(-k)),
		                       trk_fcw_from_mhz(dop, GNSS_FS_HZ), 0);
		dd = (int32_t)((uint32_t)ref - epoch);
		if (dd >= 0)
			ph = trk_code_phase_advance(frac, (uint32_t)dd, fcw);
		else
			ph = (frac + TRK_CODE_PERIOD_Q32 - trk_code_phase_advance(0, (uint32_t)-dd, fcw)) % TRK_CODE_PERIOD_Q32;
		want = ((uint64_t)code_q16 << 16) % TRK_CODE_PERIOD_Q32;
		diff = (ph + TRK_CODE_PERIOD_Q32 - want) % TRK_CODE_PERIOD_Q32;
		if (diff < (2ull << 32) || diff > TRK_CODE_PERIOD_Q32 - (2ull << 32))
			return 1;
	}
	return 0;
}
#endif

int rx_manage(uint64_t now)
{
	rx_track_t *T = rx.t;
	uint32_t lost, c;
	int n = 0;
	if (!T)
		return 0;
	{
		uint32_t s = hal_irq_save(); /* the ISR sets bits in rx.lost */
		lost = rx.lost;
		rx.lost = 0;
		/* silent channels -- the dump index j has not moved for GNSS_SILENT_MS of samples (since the
		 * start, or since it last moved) -- are given up as if they had gone LOST; one that never
		 * delivered a record hands its candidate back, so the same satellite is loaded again while its
		 * acquisition result is fresh (a lost LOAD).  j, not a record's EPOCH_SAMPLE: one corrupted word
		 * must not make a working channel look silent. */
		for (c = 0; c < rx.n_hw; c++) {
			gch_t *g = &T->ch[c];
			if (!((rx.active >> c) & 1u))
				continue;
			if (g->j != g->seen_j) {
				g->seen_j = g->j;
				g->seen_n = (uint32_t)now;
				continue;
			}
			if ((int32_t)((uint32_t)now - g->seen_n) <= (int32_t)(GNSS_SILENT_MS * GNSS_SAMPLES_PER_MS))
				continue;
			rx_lost((uint8_t)c);
			lost |= rx.lost;
			rx.lost = 0;
			if (!g->have_seq)
				acqmgr_return_candidate(g->k);
		}
		hal_irq_restore(s);
	}
	for (c = 0; c < rx.n_hw; c++) {
		gch_t *g = &T->ch[c];
		/* GNSS_TRACK_MAX: no start while that many channels are active -- rx.active only loses bits
		 * behind our back (rx_lost in the ISR), so this never undercounts */
		int room = rx_n_active() < GNSS_TRACK_MAX;
		if ((rx.active >> c) & 1u && T->trk.ch[c].state == TRK_TRACKING)
			g->was_tracking = 1; /* (a lock lasts >= the 3 s pull-in timeout before LOST: seen here) */
#if GNSS_REHANDOFF
		if ((rx.active >> c) & 1u)
			rate_update(c, (uint32_t)now);
#endif
		if (lost & (1u << c)) {
			trk_channel_t *t = &T->trk.ch[c];
			g->state = CH_IDLE;
			if (t->lost_reason == TRK_LOST_CODE)
				rx.code_losses++;
			if (g->restarts < GNSS_MAX_RESTARTS && g->was_tracking && t->n_dumps > 0 &&
			    t->lost_reason != TRK_LOST_CODE) {
				/* restart once from the last loop state: the replica was at chip 0 + code_frac at
				 * the last record's EPOCH_SAMPLE.  Only a channel that reached TRACKING since its
				 * start: a failed pull-in's loop state is as wrong as its hand-off (measured:
				 * such restarts carried the same 50-220 chip error).  Not after the
				 * code-lock test gave it up: that loop state is the interferer's (an in-band CW's
				 * line), restarting there would lock onto it again -- re-acquire instead. */
				trk_init_t init;
				uint8_t r = g->restarts;
				init.k = g->k;
				init.doppler_mhz = trk_channel_doppler_mhz(&T->trk, (uint8_t)c);
				init.code_phase_q32 = t->code_frac;
				init.ref_sample = t->epoch_sample;
				init.start_sample = (uint32_t)now + GNSS_LOAD_MARGIN_SAMPLES;
				init.carr_phase = 0;
				if (room) {
					start_channel((uint8_t)c, &init, 1);
					g->restarts = (uint8_t)(r + 1u);
				} else {
					trk_channel_stop(&T->trk, (uint8_t)c);
					nav_save(g);
				}
			} else {
				trk_channel_stop(&T->trk, (uint8_t)c);
				nav_save(g);
				if (room)
					rx_start_from_acq((uint8_t)c, now);
			}
		} else if (g->state == CH_IDLE && room) {
			rx_start_from_acq((uint8_t)c, now);
		}
		if (g->state == CH_ACTIVE)
			n++;
	}
	return n;
}

/* Coarse satellite time at sample n from an absolutely anchored channel other than `skip`. */
static double coarse_time_from(uint32_t n, const gch_t *skip)
{
	rx_track_t *T = rx.t;
	uint32_t c;
	if (!T)
		return -1.0;
	for (c = 0; c < rx.n_hw; c++) {
		const gch_t *h = &T->ch[c];
		if (h != skip && h->state == CH_ACTIVE && h->anchored && h->anchor_abs) {
			/* satellite time of h at dump j is anchor_t + (j - anchor_j) ms; sample n is
			 * (last_epoch - n) / 19200 dumps before h's last record (Doppler error < 1e-5) */
			double dj = (double)(int32_t)(h->j - h->anchor_j) -
			            (double)(int32_t)(h->last_epoch - n) / (double)GNSS_SAMPLES_PER_MS;
			double t = h->anchor_t + dj * 1e-3;
			while (t < 0.0)
				t += 86400.0;
			while (t >= 86400.0)
				t -= 86400.0;
			return t;
		}
	}
	return -1.0;
}

double rx_coarse_time(uint32_t n)
{
	return coarse_time_from(n, 0);
}


/* Satellite time at sample n from the other channels, else from the receiver clock minus the nominal
 * flight time (after the first fix); -1 when neither exists. */
static double coarse_for(uint32_t n, const gch_t *self)
{
	double t = coarse_time_from(n, self);
	if (t < 0.0) {
		t = fix_coarse_rx_time(n);
		if (t >= 0.0)
			t -= 0.07; /* nominal flight time */
	}
#if GNSS_REHANDOFF
	/* after a re-search before any fix: the satellite time saved when it started (rx_coarse_save), carried
	 * on with the sample counter -- 100 s x a few ppm, far inside the +-1 s a string anchor needs */
	if (t < 0.0 && rx.coarse_t >= 0.0 && gnss.ms - rx.coarse_ms < GNSS_REHANDOFF_MAX_MS) {
		t = rx.coarse_t + (double)(int32_t)(n - rx.coarse_n) / GNSS_FS_D;
		while (t < 0.0)
			t += 86400.0;
		while (t >= 86400.0)
			t -= 86400.0;
	}
#endif
	return t;
}

/* tk0 at symbol sym0 and tk1 at sym1 on one time line (10 ms symbols, whole seconds apart)? */
static int tk_agrees(uint32_t tk0, uint32_t sym0, uint32_t tk1, uint32_t sym1)
{
	uint32_t ds = sym1 - sym0;
	return ds % 100u == 0 && (tk0 + ds / 100u) % 86400u == tk1;
}

int rx_tk_update(rx_tk_t *t, uint32_t tk_s, uint32_t sym, int clean, int veto)
{
	if ((t->have && tk_agrees(t->tk_s, t->sym, tk_s, sym)) ||          /* same time line: re-base */
	    (t->have_cand && tk_agrees(t->cand_s, t->cand_sym, tk_s, sym)) || /* two decodes agree */
	    (!t->have && clean && !veto)) {                                  /* first sight, clean */
		t->tk_s = tk_s;
		t->sym = sym;
		t->have = 1;
		t->have_cand = 0;
		return 1;
	}
	t->cand_s = tk_s; /* a corrected, vetoed or contradicting decode waits for confirmation */
	t->cand_sym = sym;
	t->have_cand = 1;
	return 0;
}

/* almanac H_n + 1 per slot as heard on the air, 0 = unknown (kept across tracking sessions) */
static uint8_t alm_hn1[GLO_MAX_SLOT + 1];

void rx_alm_note(const nav_decoder_t *d, const nav_string_t *ns)
{
	int m = ns->m, slot, hn;
	const nav_string_t *a = &d->pending_alm;
	if (!ns->valid || ns->hamming == NAV_HAM_CORRECTED || m < 7 || m > 15 || !(m & 1) || d->frame < 1 ||
	    (d->frame == 5 && m >= 14) || d->last_m != m - 1 || !d->have_pending_alm || a->m != m - 1 ||
	    a->hamming == NAV_HAM_CORRECTED)
		return;
	slot = a->f[NAV_ALMA_SLOT];
	hn = ns->f[NAV_ALMB_HN];
	if (slot != nav_almanac_slot_for(d->frame, m - 1) || slot < 1 || slot > GLO_MAX_SLOT ||
	    (hn > GLO_K_MAX && hn < GLO_K_MIN + 32))
		return;
	alm_hn1[slot] = (uint8_t)(hn + 1);
}

int rx_alm_k(uint8_t slot, int *k)
{
	if (slot < 1 || slot > GLO_MAX_SLOT || !alm_hn1[slot])
		return 0;
	*k = nav_h_to_channel(alm_hn1[slot] - 1);
	return 1;
}

/* Field offsets for the host tests (tests/test_fw_rx_robust.py); unreferenced on the target, so
 * --gc-sections drops it. */
const uint32_t rx_host_layout[] = {
	sizeof(rx_track_t), offsetof(rx_track_t, ch), sizeof(gch_t), offsetof(gch_t, tk),
	offsetof(gch_t, anchored), offsetof(gch_t, anchor_abs), offsetof(gch_t, gen), offsetof(gch_t, have_sym),
	offsetof(gch_t, sym_idx), offsetof(gch_t, sym_first),
};

int rx_process_strings(void)
{
	rx_track_t *T = rx.t;
	int n = 0;
	if (!T)
		return 0;
	while (strq_tail != strq_head) {
		const strq_entry_t *e = &strq[strq_tail];
		gch_t *g = &T->ch[e->ch];
		uint8_t tx[GLO_STRING_BITS];
		nav_string_t ns;
		unsigned b;
		int is_new;
		double t_a = -1.0;
		int abs_anchor = 0;
		uint32_t n_a, s;
		rx_tk_t tk;
		if (e->gen != g->gen || g->state != CH_ACTIVE)
			goto next;
		for (b = 0; b < GLO_STRING_BITS; b++)
			tx[b] = (uint8_t)((e->bits[b >> 5] >> (b & 31u)) & 1u);
		nav_decode_tx_bits(tx, 0, &ns);
		if (!ns.valid) {
			g->n_erased++;
			nav_decoder_push(&g->dec, &ns); /* breaks frame continuity, as it should */
			goto next;
		}
		rx_alm_note(&g->dec, &ns);
		is_new = nav_decoder_push(&g->dec, &ns);
		g->n_strings++;
#if !GNSS_HARNESS
		gnss.last_string_ms = gnss.ms;
#endif
		/* approximate sample of the string start, for the coarse resolvers */
		n_a = g->last_epoch - (g->j - e->j_a) * GNSS_SAMPLES_PER_MS;
		tk = g->tk; /* worked on a copy; committed with the anchor below */
		if (ns.m == 1) {
			int veto = 0;
			if (!tk.have) { /* first sight: the other channels / the receiver clock must agree */
				double c = coarse_for(n_a, g);
				if (c >= 0.0) {
					double d = (double)ns.tk_s - c;
					if (d > 43200.0)
						d -= 86400.0;
					if (d < -43200.0)
						d += 86400.0;
					veto = d > 1.0 || d < -1.0;
				}
			}
			rx_tk_update(&tk, ns.tk_s, e->first, ns.hamming != NAV_HAM_CORRECTED, veto);
		}
		if (is_new) {
			glo_eph_from_raw(&g->dec.eph, g->k, &g->eph);
			g->have_eph = g->eph.valid;
			g->slot = g->eph.slot;
			glo_prop_reset(&g->prop);
			fix_eph_changed(e->ch);
		}
		/* anchor on the latest string (glonass/scenario.py spec step 2) */
		if (tk.have) {
			t_a = meas_anchor_from_tk(tk.tk_s, tk.sym, e->first);
			abs_anchor = 1;
		} else {
			double coarse = coarse_for(n_a, g);
			if (coarse >= 0.0 && ns.m >= 1 && ns.m <= 15)
				t_a = meas_anchor_from_coarse(ns.m, coarse);
		}
		s = hal_irq_save();
		if (e->gen == g->gen) { /* no symbol re-sync (rx_on_symbol) since this string was queued */
			g->tk = tk;
			if (t_a >= 0.0) {
				g->anchor_j = e->j_a;
				g->anchor_t = t_a;
				g->anchor_abs = (uint8_t)abs_anchor;
				g->anchored = 1;
			}
		}
		hal_irq_restore(s);
	next:
		strq_tail = (uint8_t)((strq_tail + 1u) % GNSS_STRQ_LEN);
		n++;
	}
	return n;
}

uint32_t rx_n_active(void)
{
	uint32_t c, n = 0;
	for (c = 0; c < GNSS_MAX_CH; c++)
		n += (rx.active >> c) & 1u;
	return n;
}

uint32_t rx_n_tracking(void)
{
	uint32_t c, n = 0;
	if (!rx.t)
		return 0;
	for (c = 0; c < rx.n_hw; c++)
		if ((rx.active >> c) & 1u && rx.t->trk.ch[c].state == TRK_TRACKING)
			n++;
	return n;
}

char rx_state_letter(uint8_t c)
{
	static const char L[] = "IHPXTL"; /* IDLE HANDOFF PULLIN PROBE(X) TRACKING LOST */
	uint8_t s;
	if (!rx.t || c >= rx.n_hw)
		return '-';
	s = rx.t->trk.ch[c].state;
	if (!((rx.active >> c) & 1u) && s != TRK_LOST)
		return 'I';
	return s < 6 ? L[s] : '?';
}

int32_t rx_cn0_cdb(uint8_t c)
{
	if (!rx.t || c >= rx.n_hw)
		return INT32_MIN;
	return rx.t->trk.ch[c].cn0_cdb;
}
