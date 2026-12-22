/* trk_nav.h -- symbol synchronisation, 10 ms symbols, time marks and Manchester bits.
 *
 * Streaming mirror of glonass.track.NavDecoder:
 *  * before sync: histogram of prompt-sign changes by dump index mod 10, counted only between two
 *    consecutive dumps that were both phase-locked; the boundary is declared when >= sync_min
 *    transitions were seen and the best bin holds >= sync_ratio x the second best.
 *  * after sync: coherent 10-dump sums (I and Q) aligned to the boundary are emitted as symbols
 *    with the global sample index of their first and last-plus-one sample.
 *  * every symbol shifts its sign into a 30-bit register that is compared with the time mark
 *    (ICD GLONASS 5.1 section 3.3.2.2 "Navigation message generation", PDF p. 18: 30 symbols
 *    111110001101110101000010010110 of 10 ms, meander off, in the last 0.3 s of each 2 s string;
 *    string structure section 4.3.3, PDF p. 29).  |30 - 2 * mismatches| >= tm_threshold declares
 *    a mark; its sign is the Costas polarity and its end is the string boundary.  A mark is
 *    accepted at most once per 100 symbols.  The reference does a batch sliding correlation with
 *    non-maximum suppression; the streaming detector is equivalent because the mark's partial
 *    autocorrelations at shifts 1..9 leave >= 9 mismatches (|corr| <= 12 < 26), so no window
 *    adjacent to the true mark can cross the threshold.
 *  * bits: the 170 data symbols after a mark are paired into 85 Manchester bits as they arrive
 *    (bit = 1 if s0 - s1 < 0 with s = I * polarity; equal signs count as a Manchester error); the
 *    170 symbols before a mark are decoded from a small history ring when no earlier mark already
 *    produced that string.  The reference decodes both strings for every mark the same way.
 *    That decode (85 pairs) does not run in the mark's epoch: it is spread over the following
 *    dumps, TRK_DECODE_CHUNK bits per dump, and the string is emitted when complete (<= 9 ms
 *    later; the history ring gains no new symbol in that time).
 *  * dump indexing is by the correlator's record sequence, not by records seen: when the caller
 *    reports missed records (trk_nav_skip), the running dump phase advances, the partial symbol
 *    is discarded, and every symbol lost entirely or in part enters the symbol stream as an
 *    invalid placeholder (sign 0, no on_symbol callback, no bit), so later symbol edges, marks
 *    and bit pairing stay aligned to the transmitted string instead of drifting by 10 ms per
 *    lost dump.  A gap of a full string (2000 dumps) or more resets the decoder to resync.
 */
#ifndef TRK_NAV_H
#define TRK_NAV_H

#include <stdint.h>

#define TRK_DUMPS_PER_SYMBOL 10
#define TRK_TM_SYMBOLS 30
#define TRK_TM_WORD UINT32_C(0x3E375096) /* bit (29 - i) = TIME_MARK_BITS[i]; bit 0 = last symbol */
#define TRK_STRING_SYMBOLS 200
#define TRK_STRING_DATA_SYMBOLS 170
#define TRK_STRING_BITS 85
#define TRK_TM_HOLDOFF 100  /* symbols between accepted marks */
#define TRK_DECODE_CHUNK 10 /* bits of the preceding string decoded per dump after a mark */
#define TRK_NAV_RESYNC_GAP (TRK_STRING_SYMBOLS * TRK_DUMPS_PER_SYMBOL)

#ifndef TRK_SYM_HISTORY
#define TRK_SYM_HISTORY 200 /* symbol history kept for the string that precedes a mark; 0 disables */
#endif
#define TRK_SYM_INVALID INT16_MIN /* history value of a lost (placeholder) symbol */

typedef struct {
	int32_t i, q;          /* coherent 10 ms sums of the prompt arms */
	uint32_t start_sample; /* first sample of the symbol (global index, low 32 bits) */
	uint32_t end_sample;   /* first sample after the symbol (= the code epoch) */
	uint32_t index;        /* running symbol count for this channel, from sync */
} trk_symbol_t;

typedef struct {
	uint32_t bits[3];       /* bit b at bits[b >> 5] >> (b & 31); ICD bit order as transmitted */
	uint32_t valid[3];      /* same layout: 1 = the pair was observed */
	uint32_t tm_end_sample; /* the time mark that framed this string */
	uint32_t tm_symbol;     /* symbol index of the mark's last symbol */
	uint8_t follows_mark;   /* 1: string starts at this mark; 0: ends just before it */
	uint8_t n_bits;         /* number of valid bits */
	uint8_t manchester_errors;
	int8_t polarity; /* +1: prompt I positive for bit 0 */
} trk_string_t;

typedef struct {
	uint32_t end_sample; /* the string boundary: first sample after the mark's last symbol */
	uint32_t symbol;     /* symbol index of the mark's last symbol */
	int8_t polarity;     /* +1: prompt I positive for bit 0 */
	int8_t correlation;  /* +-30 at best */
} trk_mark_t;

/* Callbacks shared by all channels (built once by the manager); the channel index travels as an
 * argument so nothing is constructed per epoch. */
typedef struct {
	void *ctx;
	void (*on_symbol)(void *ctx, uint8_t ch, const trk_symbol_t *s); /* may be NULL */
	void (*on_mark)(void *ctx, uint8_t ch, const trk_mark_t *m);     /* may be NULL */
	void (*on_string)(void *ctx, uint8_t ch, const trk_string_t *s); /* may be NULL */
} trk_nav_sink_t;

typedef struct {
	uint8_t sync_min_transitions; /* 12 */
	uint8_t sync_ratio;           /* 3 */
	uint8_t tm_threshold;         /* 26 of 30 */
} trk_nav_cfg_t;

/* Field order = D-cache order: the per-dump fields first, the per-symbol ones next, the 400 B
 * symbol history last. */
typedef struct {
	/* per dump */
	uint8_t phase; /* dump index mod 10 of the next dump (running counter: no '%') */
	int8_t boundary; /* -1 until found */
	uint8_t acc_n, acc_active, acc_valid;
	uint8_t pend_active; /* a preceding-string decode is in progress (TRK_DECODE_CHUNK bits/dump) */
	int32_t acc_i, acc_q;
	uint32_t acc_start;
	/* symbol sync (until the boundary is found) */
	uint16_t hist[TRK_DUMPS_PER_SYMBOL];
	uint16_t hist_total;
	uint8_t prev_valid, prev_locked;
	uint32_t prev_idx;
	int32_t prev_i;
	/* symbols / marks */
	uint32_t sym_count;
	uint32_t tm_shift;
	uint32_t last_tm_sym; /* sym_count value right after the last accepted mark */
	uint32_t tm_end_sample;
	uint8_t have_mark;
	int8_t polarity;
	uint8_t marks; /* accepted marks (saturating) */
	uint16_t lost_symbols; /* placeholders inserted for missed records (saturating) */
	/* string being collected after a mark */
	uint8_t collecting, pair_n, have_s0, s0_valid, manch;
	int32_t s0;
	uint32_t bits[3], valid[3];
#if TRK_SYM_HISTORY > 0
	/* deferred decode of the string preceding a mark */
	uint8_t pend_b, pend_n, pend_manch;
	uint16_t pend_head, pend_hist_n; /* ring position and fill at the mark */
	uint32_t pend_tm_symbol;
	uint32_t pend_bits[3], pend_valid[3];
	/* history for that string (saturated I >> 8), written once per symbol */
	uint16_t hist_head, hist_n;
	int16_t sym_hist[TRK_SYM_HISTORY];
#endif
} trk_nav_t;

void trk_nav_reset(trk_nav_t *nav);
/* One 1 ms dump: index, prompt arms, whether the carrier loop reports phase lock, and the dump's
 * first sample and end (first sample of the next period). */
void trk_nav_push(trk_nav_t *nav, const trk_nav_cfg_t *cfg, uint32_t idx, int32_t pi, int32_t pq,
                  int locked, uint32_t start_sample, uint32_t end_sample, const trk_nav_sink_t *sink,
                  uint8_t ch);
/* `n_lost` consecutive dumps were produced by the correlator but never seen (mailbox overrun).
 * Call before pushing the first record after the gap. */
void trk_nav_skip(trk_nav_t *nav, const trk_nav_cfg_t *cfg, uint32_t n_lost, const trk_nav_sink_t *sink,
                  uint8_t ch);

#endif
