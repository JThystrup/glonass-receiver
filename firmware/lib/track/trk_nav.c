/* trk_nav.c -- see trk_nav.h. */
#include "trk_nav.h"

#include "trk_math.h"

static void zero(void *p, unsigned n)
{
	unsigned char *b = (unsigned char *)p;
	while (n--)
		*b++ = 0;
}

void trk_nav_reset(trk_nav_t *nav)
{
	zero(nav, sizeof(*nav));
	nav->boundary = -1;
}

/* Manchester pair -> bit; returns the bit and sets *err when the two symbols have equal signs. */
static inline __attribute__((always_inline)) uint32_t pair_bit(int32_t s0, int32_t s1, int pol, int *err)
{
	if (pol < 0) {
		s0 = -s0;
		s1 = -s1;
	}
	*err = ((s0 >= 0) == (s1 >= 0));
	return (s0 - s1) < 0 ? 1u : 0u;
}

static inline __attribute__((always_inline)) void set_bit(uint32_t *w, unsigned b, uint32_t v)
{
	if (v)
		w[b >> 5] |= UINT32_C(1) << (b & 31);
}

static TRK_COLD void emit_string(trk_nav_t *nav, const trk_nav_sink_t *sink, uint8_t ch,
                                 const uint32_t *bits, const uint32_t *valid, uint8_t n_bits,
                                 uint8_t manch, uint8_t follows, uint32_t tm_symbol)
{
	trk_string_t s;
	unsigned k;
	for (k = 0; k < 3; k++) {
		s.bits[k] = bits[k];
		s.valid[k] = valid[k];
	}
	s.tm_end_sample = nav->tm_end_sample;
	s.tm_symbol = tm_symbol;
	s.follows_mark = follows;
	s.n_bits = n_bits;
	s.manchester_errors = manch;
	s.polarity = nav->polarity;
	if (sink && sink->on_string)
		sink->on_string(sink->ctx, ch, &s);
}

#if TRK_SYM_HISTORY > 0
/* Symbol `back` positions before the newest one at ring position `head` (0 = newest). */
static inline int32_t hist_at(const trk_nav_t *nav, unsigned head, unsigned back)
{
	unsigned pos = head + TRK_SYM_HISTORY - 1 - back;
	if (pos >= TRK_SYM_HISTORY)
		pos -= TRK_SYM_HISTORY;
	return nav->sym_hist[pos];
}

/* Up to `max_bits` more bits of the string that preceded the last mark: symbol `back` =
 * 199 .. 30 before the mark's last symbol, oldest first (so the ring may be overwritten from the
 * oldest end while the decode is in progress).  Emits the string when the 85th bit is done. */
static TRK_COLD void decode_chunk(trk_nav_t *nav, const trk_nav_sink_t *sink, uint8_t ch,
                                  unsigned max_bits)
{
	unsigned b = nav->pend_b, stop = b + max_bits;
	if (stop > TRK_STRING_BITS)
		stop = TRK_STRING_BITS;
	for (; b < stop; b++) {
		unsigned back0 = TRK_STRING_SYMBOLS - 1 - 2 * b; /* symbol 2b of the string */
		unsigned back1 = back0 - 1;
		if (back0 >= nav->pend_hist_n)
			continue;
		int32_t v0 = hist_at(nav, nav->pend_head, back0), v1 = hist_at(nav, nav->pend_head, back1);
		if (v0 == TRK_SYM_INVALID || v1 == TRK_SYM_INVALID)
			continue; /* a lost symbol: the bit stays unobserved */
		int err;
		uint32_t bit = pair_bit(v0, v1, nav->polarity, &err);
		set_bit(nav->pend_bits, b, bit);
		set_bit(nav->pend_valid, b, 1);
		nav->pend_manch = (uint8_t)(nav->pend_manch + (err ? 1 : 0));
		nav->pend_n++;
	}
	nav->pend_b = (uint8_t)b;
	if (b == TRK_STRING_BITS) {
		nav->pend_active = 0;
		if (nav->pend_n)
			emit_string(nav, sink, ch, nav->pend_bits, nav->pend_valid, nav->pend_n, nav->pend_manch,
			            0, nav->pend_tm_symbol);
	}
}
#endif

/* A time mark ended with the newest symbol (cold: once per 2 s). */
static TRK_COLD void mark_found(trk_nav_t *nav, const trk_nav_sink_t *sink, uint8_t ch, int corr,
                                uint32_t end)
{
	uint32_t tm_symbol = nav->sym_count - 1;
	int consecutive = nav->have_mark && nav->sym_count - nav->last_tm_sym == TRK_STRING_SYMBOLS;
	nav->polarity = corr > 0 ? 1 : -1;
	nav->tm_end_sample = end;
	nav->have_mark = 1;
	nav->last_tm_sym = nav->sym_count;
	if (nav->marks < 255)
		nav->marks++;
	if (sink && sink->on_mark) {
		trk_mark_t mk;
		mk.end_sample = end;
		mk.symbol = tm_symbol;
		mk.polarity = nav->polarity;
		mk.correlation = (int8_t)corr;
		sink->on_mark(sink->ctx, ch, &mk);
	}
#if TRK_SYM_HISTORY > 0
	/* the preceding string, unless it was already emitted as the previous mark's follow-on
	 * string (marks exactly one string apart); decoded over the next dumps */
	if (nav->pend_active) /* a previous decode still pending (marks < 10 ms apart: impossible
	                         with the hold-off, but finish it rather than lose it) */
		decode_chunk(nav, sink, ch, TRK_STRING_BITS);
	if (!consecutive && nav->hist_n > TRK_TM_SYMBOLS) {
		nav->pend_active = 1;
		nav->pend_b = 0;
		nav->pend_n = 0;
		nav->pend_manch = 0;
		nav->pend_head = nav->hist_head;
		nav->pend_hist_n = nav->hist_n;
		nav->pend_tm_symbol = tm_symbol;
		nav->pend_bits[0] = nav->pend_bits[1] = nav->pend_bits[2] = 0;
		nav->pend_valid[0] = nav->pend_valid[1] = nav->pend_valid[2] = 0;
	}
#else
	(void)consecutive;
#endif
	nav->collecting = 1;
	nav->have_s0 = 0;
	nav->pair_n = 0;
	nav->manch = 0;
	nav->bits[0] = nav->bits[1] = nav->bits[2] = 0;
	nav->valid[0] = nav->valid[1] = nav->valid[2] = 0;
}

/* The 85th pair of the string after a mark is complete (cold: once per 2 s). */
static TRK_COLD void string_complete(trk_nav_t *nav, const trk_nav_sink_t *sink, uint8_t ch)
{
	uint8_t n = (uint8_t)(trk_popcount32(nav->valid[0]) + trk_popcount32(nav->valid[1]) +
	                      trk_popcount32(nav->valid[2]));
	emit_string(nav, sink, ch, nav->bits, nav->valid, n, nav->manch, 1, nav->last_tm_sym - 1);
	nav->collecting = 0;
}

/* One 10 ms symbol, real (valid) or a placeholder for a symbol lost to a record gap.  Cold: it
 * runs on one epoch in ten, so it is kept out of the every-epoch working set. */
static TRK_COLD void nav_symbol(trk_nav_t *nav, const trk_nav_cfg_t *cfg, int32_t i, int32_t q,
                                uint32_t start, uint32_t end, int valid, const trk_nav_sink_t *sink,
                                uint8_t ch)
{
	nav->sym_count++;
	nav->tm_shift = (nav->tm_shift << 1) | ((valid && i < 0) ? 1u : 0u);
	if (!valid && nav->lost_symbols < 65535)
		nav->lost_symbols++;
#if TRK_SYM_HISTORY > 0
	{
		int32_t v = TRK_SYM_INVALID;
		if (valid) {
			v = i >> 8; /* |i| <= 10 * 21 * 32768 = 6.9e6 -> |v| <= 26880 < 2^15 */
			if (v > 32767)
				v = 32767;
			if (v < -32767)
				v = -32767; /* -32768 is the placeholder */
		}
		nav->sym_hist[nav->hist_head] = (int16_t)v;
		nav->hist_head++;
		if (nav->hist_head == TRK_SYM_HISTORY)
			nav->hist_head = 0;
		if (nav->hist_n < TRK_SYM_HISTORY)
			nav->hist_n++;
	}
#endif
	if (valid && sink && sink->on_symbol) {
		trk_symbol_t s;
		s.i = i;
		s.q = q;
		s.start_sample = start;
		s.end_sample = end;
		s.index = nav->sym_count - 1;
		sink->on_symbol(sink->ctx, ch, &s);
	}

	/* string following the last mark: pair up the data symbols as they arrive */
	if (nav->collecting) {
		if (!nav->have_s0) {
			nav->s0 = i;
			nav->s0_valid = (uint8_t)valid;
			nav->have_s0 = 1;
		} else {
			if (valid && nav->s0_valid) {
				int err;
				uint32_t bit = pair_bit(nav->s0, i, nav->polarity, &err);
				set_bit(nav->bits, nav->pair_n, bit);
				set_bit(nav->valid, nav->pair_n, 1);
				nav->manch = (uint8_t)(nav->manch + (err ? 1 : 0));
			}
			nav->have_s0 = 0;
			nav->pair_n++;
			if (nav->pair_n == TRK_STRING_BITS)
				string_complete(nav, sink, ch);
		}
	}

	/* time mark (never declared on a placeholder: its end sample is unknown) */
	if (valid && nav->sym_count >= TRK_TM_SYMBOLS &&
	    (!nav->have_mark || nav->sym_count - nav->last_tm_sym >= TRK_TM_HOLDOFF)) {
		uint32_t mism = trk_popcount32((nav->tm_shift ^ TRK_TM_WORD) & UINT32_C(0x3FFFFFFF));
		int corr = TRK_TM_SYMBOLS - 2 * (int)mism;
		int acorr = corr < 0 ? -corr : corr;
		if (acorr >= (int)cfg->tm_threshold)
			mark_found(nav, sink, ch, corr, end);
	}
}

/* Symbol synchronisation (cold: only until the boundary is found, a few hundred ms per start). */
static TRK_COLD void nav_sync(trk_nav_t *nav, const trk_nav_cfg_t *cfg, uint32_t idx, int32_t pi,
                              int locked, uint8_t phase)
{
	{
		if (nav->prev_valid && locked && nav->prev_locked && nav->prev_idx == idx - 1 &&
		    ((pi >= 0) != (nav->prev_i >= 0)) && nav->hist_total < 65535) {
			nav->hist[phase]++;
			nav->hist_total++;
		}
		nav->prev_valid = 1;
		nav->prev_locked = (uint8_t)(locked != 0);
		nav->prev_idx = idx;
		nav->prev_i = pi;
		if (nav->hist_total >= cfg->sync_min_transitions) {
			unsigned k, best = 0, second = 0, best_k = 0;
			for (k = 0; k < TRK_DUMPS_PER_SYMBOL; k++) {
				unsigned h = nav->hist[k];
				if (h >= best) { /* >=: ties resolve to the highest index, like the reference */
					second = best;
					best = h;
					best_k = k;
				} else if (h > second) {
					second = h;
				}
			}
			if (best >= (unsigned)cfg->sync_ratio * (second > 1 ? second : 1))
				nav->boundary = (int8_t)best_k;
		}
	}
}

TRK_HOT void trk_nav_push(trk_nav_t *nav, const trk_nav_cfg_t *cfg, uint32_t idx, int32_t pi,
                          int32_t pq, int locked, uint32_t start_sample, uint32_t end_sample,
                          const trk_nav_sink_t *sink, uint8_t ch)
{
	uint8_t phase = nav->phase; /* == idx % 10 while records are consecutive (trk_nav_skip
	                               keeps it so across gaps) */
	nav->phase = (uint8_t)(phase + 1 == TRK_DUMPS_PER_SYMBOL ? 0 : phase + 1);
#if TRK_SYM_HISTORY > 0
	if (nav->pend_active)
		decode_chunk(nav, sink, ch, TRK_DECODE_CHUNK);
#endif
	if (nav->boundary < 0) {
		nav_sync(nav, cfg, idx, pi, locked, phase);
		return;
	}
	if (phase == (uint8_t)nav->boundary) {
		nav->acc_i = 0;
		nav->acc_q = 0;
		nav->acc_n = 0;
		nav->acc_start = start_sample;
		nav->acc_active = 1;
		nav->acc_valid = 1;
	}
	if (!nav->acc_active)
		return; /* still inside the symbol in which sync was declared */
	nav->acc_i += pi; /* 10 x 24-bit accumulators fit int32 (|sum| <= 6.9e6 < 2^23) */
	nav->acc_q += pq;
	nav->acc_n++;
	if (nav->acc_n == TRK_DUMPS_PER_SYMBOL) {
		nav->acc_active = 0;
		nav_symbol(nav, cfg, nav->acc_i, nav->acc_q, nav->acc_start, end_sample, nav->acc_valid, sink,
		           ch);
	}
}

TRK_COLD void trk_nav_skip(trk_nav_t *nav, const trk_nav_cfg_t *cfg, uint32_t n_lost,
                           const trk_nav_sink_t *sink, uint8_t ch)
{
	uint32_t j;
	if (n_lost >= TRK_NAV_RESYNC_GAP) { /* a whole string or more is gone: start over */
		trk_nav_reset(nav);
		return;
	}
#if TRK_SYM_HISTORY > 0
	if (nav->pend_active) /* finish the pending decode before the ring moves */
		decode_chunk(nav, sink, ch, TRK_STRING_BITS);
#endif
	for (j = 0; j < n_lost; j++) {
		uint8_t phase = nav->phase;
		nav->phase = (uint8_t)(phase + 1 == TRK_DUMPS_PER_SYMBOL ? 0 : phase + 1);
		if (nav->boundary < 0)
			continue; /* the sync histogram only counts consecutive dumps: nothing to do */
		if (phase == (uint8_t)nav->boundary) {
			nav->acc_n = 0;
			nav->acc_active = 1;
		}
		if (!nav->acc_active)
			continue;
		nav->acc_valid = 0; /* this symbol is missing at least one dump */
		nav->acc_n++;
		if (nav->acc_n == TRK_DUMPS_PER_SYMBOL) {
			nav->acc_active = 0;
			nav_symbol(nav, cfg, 0, 0, 0, 0, 0, sink, ch); /* placeholder */
		}
	}
	/* a symbol still in progress with acc_valid == 0 completes as a placeholder in trk_nav_push */
}
