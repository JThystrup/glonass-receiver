/* track.c -- see track.h.  Mirrors glonass/track.py::ChannelTracker.step() line by line.
 *
 * Layout: everything the common epoch runs is TRK_HOT (trk_channel_process, pld_push inlined,
 * trk_record_from_words, trk_manager_service); everything that runs on a few epochs per second
 * is TRK_COLD and never inlined (cn0_block, false_lock, probe_*, seq_gap, set_state, give_up),
 * so the hot working set stays small and contiguous. */
#include "track.h"

#include "trk_math.h"

#define A2_X1000 1414 /* Kaplan Table 5.6, 2nd-order loop a2 = 1.414 */
#define CN0_A2_SHIFT 14 /* |P|^2 is accumulated as (|P|^2 + 2^13) >> 14 for the 4th moment */

/* ---------------------------------------------------------------------------- configuration */

void trk_config_default(trk_config_t *cfg)
{
	cfg->pll_bw_hz = 15.0f;
	cfg->pll_bw_pullin_hz = 25.0f;
	cfg->fll_bw_hz = 10.0f;
	cfg->dll_bw_hz = 1.0f;
	cfg->dll_bw_pullin_hz = 5.0f;
	cfg->el_spacing_q16 = 32768; /* 0.5 chip */
	cfg->pullin_min_ms = 100;
	cfg->pld_lock_q15 = 19661;  /* 0.6 */
	cfg->pld_unlock_q15 = 9830; /* 0.3 */
	cfg->unlock_ms = 50;
	cfg->cn0_window_ms = 100;
	cfg->false_lock_check_ms = 200;
	cfg->false_lock_step_mhz = 500;
	cfg->probe_dumps = 20;
	cfg->pullin_timeout_ms = 3000;
	cfg->code_lock_q15 = 4915;      /* 0.15: midway between a CW (0) and a replica 0.1 chip off (0.29) */
	cfg->code_lock_min_cdb = 3500;  /* 35 dB-Hz */
	cfg->code_lock_blocks = 2;      /* 200 ms */
	cfg->nav.sync_min_transitions = 12;
	cfg->nav.sync_ratio = 3;
	cfg->nav.tm_threshold = 26;
}

static int32_t q16_sat(float v)
{
	float s = v * 65536.0f;
	if (s > 2147483520.0f)
		return INT32_MAX;
	if (s < -2147483520.0f)
		return INT32_MIN;
	return (int32_t)(s + (s >= 0.0f ? 0.5f : -0.5f));
}

void trk_gains_from_bw(trk_gains_t *g, float pll_bw_hz, float fll_bw_hz, float dll_bw_hz,
                       float t_s, uint32_t fs_hz)
{
	const float two_pi = 6.2831853f;
	float lsb_per_hz = 4294967296.0f / (float)fs_hz; /* carrier/code LSB per Hz */
	float w0p = pll_bw_hz / 0.53f;
	float w0f = fll_bw_hz / 0.25f;
	g->k_int = q16_sat(t_s * w0p * w0p / two_pi * lsb_per_hz);
	g->k_fll = q16_sat(w0f / two_pi * lsb_per_hz);
	g->k_prop = q16_sat((float)A2_X1000 * 0.001f * w0p / two_pi * lsb_per_hz);
	g->k_dll = q16_sat(dll_bw_hz / 0.25f * lsb_per_hz);
}

static void zero(void *p, unsigned n)
{
	unsigned char *b = (unsigned char *)p;
	while (n--)
		*b++ = 0;
}

int trk_manager_init(trk_manager_t *m, const trk_config_t *cfg, uint32_t fs_hz,
                     uint32_t f_center_hz, const trk_hal_t *hal)
{
	unsigned c;
	if (cfg->cn0_window_ms == 0 || cfg->cn0_window_ms > 128 || cfg->el_spacing_q16 == 0 ||
	    cfg->el_spacing_q16 >= (2u << 16) || cfg->probe_dumps == 0)
		return -1;
	m->cfg = *cfg;
	m->fs_hz = fs_hz;
	m->f_center_hz = f_center_hz;
	m->hal = hal;
	trk_gains_from_bw(&m->g_pullin, cfg->pll_bw_pullin_hz, cfg->fll_bw_hz, cfg->dll_bw_pullin_hz,
	                  0.001f, fs_hz);
	trk_gains_from_bw(&m->g_track, cfg->pll_bw_hz, 0.0f, cfg->dll_bw_hz, 0.001f, fs_hz);
	m->half_spacing = trk_half_spacing_word(cfg->el_spacing_q16);
	m->dll_scale_q29 = TRK_ONE_Q29 - (int32_t)(m->half_spacing >> 3); /* (1 - hs/2^32) * 2^29 */
	m->step_fcw = trk_fcw_from_hz((int32_t)cfg->false_lock_step_mhz, fs_hz);
	m->code_nominal_q8 = trk_code_nominal_q8(fs_hz);
	m->nav_sink.ctx = hal ? hal->ctx : 0;
	m->nav_sink.on_symbol = hal ? hal->on_symbol : 0;
	m->nav_sink.on_mark = hal ? hal->on_mark : 0;
	m->nav_sink.on_string = hal ? hal->on_string : 0;
	m->active = 0;
	for (c = 0; c < TRK_MAX_CHANNELS; c++) {
		zero(&m->ch[c], sizeof(m->ch[c]));
		m->ch[c].idx = (uint8_t)c;
		m->ch[c].cn0_cdb = INT32_MIN;
	}
	return 0;
}

/* ---------------------------------------------------------------------------- channel setup */

static TRK_COLD void set_state(trk_manager_t *m, trk_channel_t *ch, uint8_t st)
{
	uint8_t from = ch->state;
	if (from == st)
		return;
	ch->state = st;
	if (st == TRK_IDLE || st == TRK_LOST)
		m->active &= ~(UINT32_C(1) << ch->idx);
	else
		m->active |= UINT32_C(1) << ch->idx;
	if (st == TRK_PULLIN)
		ch->pullin_dumps = 0;
	if (m->hal && m->hal->on_state)
		m->hal->on_state(m->hal->ctx, ch->idx, from, st);
}

void trk_load_words(const trk_manager_t *m, const trk_init_t *init, trk_load_t *ld)
{
	uint32_t f_k = trk_channel_hz(init->k);
	int32_t f_if = trk_fcw_from_hz((int32_t)f_k - (int32_t)m->f_center_hz, m->fs_hz);
	int32_t f0 = f_if + trk_fcw_from_mhz(init->doppler_mhz, m->fs_hz);
	uint32_t aid = trk_code_aid_q32(f_k);
	uint32_t code_fcw = trk_code_fcw_for(m->code_nominal_q8, aid, f0 - f_if, 0);
	uint64_t phase = trk_code_phase_advance(init->code_phase_q32,
	                                        init->start_sample - init->ref_sample, code_fcw);
	ld->carr_phase = init->carr_phase;
	ld->carr_fcw = (uint32_t)f0;
	trk_code_phase_split(phase, &ld->code_chip, &ld->code_frac);
	ld->code_fcw = code_fcw;
	ld->half_spacing = m->half_spacing;
	ld->dump_epochs = 1;
	ld->start_sample = init->start_sample;
}

int trk_channel_start(trk_manager_t *m, uint8_t c, const trk_init_t *init)
{
	trk_channel_t *ch;
	trk_load_t ld;
	if (c >= TRK_MAX_CHANNELS || init->k < -7 || init->k > 6)
		return -1;
	ch = &m->ch[c];
	trk_load_words(m, init, &ld);
	{
		uint8_t st = ch->state;
		zero(ch, sizeof(*ch));
		ch->state = st;
	}
	ch->idx = c;
	ch->k = init->k;
	ch->f_if_fcw = trk_fcw_from_hz((int32_t)trk_channel_hz(init->k) - (int32_t)m->f_center_hz,
	                               m->fs_hz);
	ch->aid_q32 = trk_code_aid_q32(trk_channel_hz(init->k));
	ch->vel_q16 = (int64_t)(int32_t)ld.carr_fcw << 16;
	ch->w_q16 = ch->vel_q16;
	ch->doppler_fcw = (int32_t)ld.carr_fcw - ch->f_if_fcw;
	ch->carr_fcw_cmd = ld.carr_fcw;
	ch->code_fcw_cmd = ld.code_fcw;
	ch->pullin = 1;
	ch->cn0_cdb = INT32_MIN;
	trk_nav_reset(&ch->nav);
	if (m->hal && m->hal->load)
		m->hal->load(m->hal->ctx, c, &ld);
	set_state(m, ch, TRK_HANDOFF);
	return 0;
}

void trk_channel_stop(trk_manager_t *m, uint8_t c)
{
	if (c >= TRK_MAX_CHANNELS)
		return;
	if (m->hal && m->hal->disable)
		m->hal->disable(m->hal->ctx, c);
	set_state(m, &m->ch[c], TRK_IDLE);
}

/* ---------------------------------------------------------------------------- record parsing */

TRK_HOT int trk_record_from_words(const uint32_t w[TRK_RECORD_WORDS], trk_record_t *rec)
{
	if ((w[0] >> 16) != (w[15] & 0xFFFFu))
		return 0;
	rec->seq = (uint16_t)(w[0] >> 16);
	rec->n_epochs = (uint8_t)((w[0] >> 8) & 0xF);
	rec->flags = (uint8_t)(w[0] & 0xFF);
	rec->ei = (int32_t)w[1];
	rec->eq = (int32_t)w[2];
	rec->pi = (int32_t)w[3];
	rec->pq = (int32_t)w[4];
	rec->li = (int32_t)w[5];
	rec->lq = (int32_t)w[6];
	rec->epoch_sample = w[7];
	rec->code_frac = w[8];
	rec->carr_phase = w[9];
	rec->n_samples = w[10];
	rec->carr_fcw = w[11];
	rec->code_fcw = w[12];
	return 1;
}

/* ---------------------------------------------------------------------------- estimators */

/* Push a prompt into the 20-dump phase-lock ring; keeps sum(I^2 - Q^2) and sum(I^2 + Q^2). */
static inline void pld_push(trk_channel_t *ch, int32_t pi, int32_t pq)
{
	int64_t d_diff = (int64_t)pi * pi - (int64_t)pq * pq; /* 32 x 32 -> 64: mul + mulh each */
	int64_t d_sum = (int64_t)pi * pi + (int64_t)pq * pq;
	if (ch->ring_n == TRK_PLD_WINDOW) {
		int32_t oi = ch->ring_i[ch->ring_head], oq = ch->ring_q[ch->ring_head];
		d_diff -= (int64_t)oi * oi - (int64_t)oq * oq;
		d_sum -= (int64_t)oi * oi + (int64_t)oq * oq;
	} else {
		ch->ring_n++;
	}
	ch->ring_i[ch->ring_head] = pi;
	ch->ring_q[ch->ring_head] = pq;
	ch->ring_head++; /* no '%': a division costs 33 cycles on VexRiscv */
	if (ch->ring_head == TRK_PLD_WINDOW)
		ch->ring_head = 0;
	ch->s_diff += d_diff; /* one 64-bit update per sum */
	ch->s_sum += d_sum;
	ch->pld_q15 = trk_ratio_q15(ch->s_diff, ch->s_sum);
}

/* FLL discriminator: phase advance atan(cross/dot) between consecutive prompts.  Both prompts
 * are scaled by one shift to < 2^14 so cross/dot (< 2^29) stay in 32 bits; the angle is
 * unchanged up to the 2^-14 quantisation (6e-5 rad).  Out of line: it runs during pull-in only
 * (FLL assist off in TRACKING), so it is not part of the steady-state working set. */
static TRK_COLD int32_t fll_dphi(int32_t ppi, int32_t ppq, int32_t pi, int32_t pq)
{
	int sh = trk_shift_to_bits(trk_abs32(ppi) | trk_abs32(ppq) | trk_abs32(pi) | trk_abs32(pq), 14);
	int32_t a = ppi >> sh, b = ppq >> sh, x = pi >> sh, y = pq >> sh;
	int32_t cross = a * y - x * b, dot = a * x + b * y;
	return dot != 0 ? trk_atan_q29(cross, dot) : 0;
}

/* sum|P_k - P_k-1|^2 > sum|P_k + P_k-1|^2 over the ring: the replica slips pi per dump.
 * A yes/no on two sums that differ by a factor ~20 either way, so the prompts are first scaled
 * to 12 bits and everything stays in 32-bit arithmetic: |d| <= 2^13, d^2 <= 2^26,
 * di^2 + dq^2 <= 2^27, 19 terms < 2^32.  The shift comes from s_sum = sum|P|^2 over the same
 * ring (>= max |P|^2), so no extra pass over the ring is needed.  Runs once per 200 ms. */
static TRK_COLD int false_lock(const trk_channel_t *ch)
{
	uint32_t minus = 0, plus = 0;
	unsigned n = ch->ring_n, k, pos;
	int sh;
	if (n < 2)
		return 0;
	sh = ((trk_bitlen64((uint64_t)ch->s_sum) + 1) >> 1) - 12; /* sqrt(s_sum) >> sh < 2^12 */
	if (sh < 0)
		sh = 0;
	pos = ch->ring_head + TRK_PLD_WINDOW - n; /* oldest */
	if (pos >= TRK_PLD_WINDOW)
		pos -= TRK_PLD_WINDOW;
	int32_t pi = ch->ring_i[pos] >> sh, pq = ch->ring_q[pos] >> sh;
	for (k = 1; k < n; k++) {
		if (++pos == TRK_PLD_WINDOW)
			pos = 0;
		int32_t ci = ch->ring_i[pos] >> sh, cq = ch->ring_q[pos] >> sh;
		int32_t di = ci - pi, dq = cq - pq, si = ci + pi, sq = cq + pq; /* |.| <= 2^13 */
		minus += (uint32_t)(di * di + dq * dq);
		plus += (uint32_t)(si * si + sq * sq);
		pi = ci;
		pq = cq;
	}
	return minus > plus;
}

/* M2M4 (Pauluzzi & Beaulieu 2000) on one block of n <= 128 dumps: Ps = sqrt(2 M2^2 - M4),
 * Pn = M2 - Ps, C/N0 = Ps / (Pn T), T = 1 ms.  The ratio Ps/Pn is scale free, so it is formed
 * from the block SUMS S2 = sum|P|^2 and S4 = sum|P|^4 (n Ps = sqrt(2 S2^2 - n S4),
 * n Pn = S2 - n Ps): no 64-bit division anywhere.
 *
 * Scaling and the int64 bound.  S4 is accumulated from (|P|^2 >> 14, rounded)^2, i.e. in units
 * of 2^28.  S2 is shifted right by s so that s2s = S2 >> s < 2^27, and S4 is brought to the same
 * 2^(2s) units (s4c).  Then 2 s2s^2 < 2^55, and because every term satisfies |P_k|^4 <=
 * (sum_j |P_j|^2)^2 = S2^2 (so S4 <= S2^2 without any assumption on the block's statistics),
 * n s4c <= 128 * S2^2 / 2^(2s) * (1 + 2^-7)^2 < 2^7 * 2^54 * 1.02 < 2^62 -- the (1 + 2^-7)^2
 * allows for the rounding of |P|^2 to 2^14 units (at most n * 2^13 <= 2^20 added to S2 >= 2^27
 * whenever s > 0).  d = 2 s2s^2 - n s4c therefore never wraps, for any block: a single
 * saturated burst |P|^2 = 2 (21 * 32768)^2 among 99 weak dumps gives d < 0 -> -inf, as in the
 * reference.  (The looser s2s < 2^30 is not enough: it needs n S4 <= 2 S2^2, which holds only
 * when M4 <= 2 M2^2 -- the very condition under test -- and d wraps on blocks that break it.)
 * Precision: s2s >= 2^26 when s > 0, so the shift costs < 2^-26 relative; the rounding of
 * |P|^2 to 2^14 units puts < 2^13/|P|^2 relative error on S4 (0.05 dB at 30 dB-Hz).  On a block
 * with no signal d is a near-cancellation of two ~S2^2 terms, so its value (and the sign that
 * separates "-inf" from a low finite estimate) carries no information there.
 *
 * The same block closes the code-lock test (track.h): g = (S2 - SEL) / (n Ps), SEL = 2^9 el_acc
 * (el_acc = sum (|E|^2 + |L|^2) / 2^10), in the 2^s units: dd = s2s - SEL / 2^s, and g < thr
 * <=> 2^15 dd < thr nps -- no division: SEL < 2^41 and nps < 2^28, so neither product nears
 * 2^63.  code_d / code_n keep dd (saturated) and nps for the host tests and diagnostics.  Decided
 * at C/N0 >= code_lock_min_cdb only; code_lock_blocks failing blocks in a row while TRACKING give
 * the channel up (TRK_LOST_CODE).  (Kept small: this runs from block RAM, and the 48 KiB SoCs
 * had ~280 B of it left.) */
static TRK_COLD void code_fail(trk_manager_t *m, trk_channel_t *ch);

static TRK_COLD void cn0_block(trk_manager_t *m, trk_channel_t *ch, unsigned n)
{
	int64_t s2 = ch->m2_acc; /* sum |P|^2, exact (< 2^47) */
	int64_t s4 = ch->m4_acc; /* sum (|P|^2 / 2^14)^2 = S4 / 2^28 (< 2^59) */
	int64_t sel = (int64_t)ch->el_acc << 9; /* SEL = sum (|E|^2 + |L|^2) / 2 */
	int bad = 0;
	int s = trk_bitlen64((uint64_t)s2) - 27;
	if (s < 0)
		s = 0;
	int64_t s2s = trk_shr64(s2, s);
	int64_t s4c = (2 * s >= 28) ? trk_shr64(s4, 2 * s - 28) : trk_shl64(s4, 28 - 2 * s); /* 2^2s */
	int64_t d = 2 * s2s * s2s - (int64_t)n * s4c;
	ch->m2_acc = 0;
	ch->m4_acc = 0;
	ch->el_acc = 0;
	ch->code_n = 0;
	if (d <= 0) {
		ch->cn0_cdb = -9999; /* -inf in the reference: no signal (and no code-lock decision) */
	} else {
		uint64_t nps = (uint64_t)trk_isqrt64((uint64_t)d); /* n Ps / 2^s (>= 1) */
		int64_t npn = s2s - (int64_t)nps;                    /* n Pn / 2^s */
		int64_t dd = s2s - trk_shr64(sel, s);                /* (S2 - SEL) / 2^s */
		bad = dd * 32768 < (int64_t)m->cfg.code_lock_q15 * (int64_t)nps;
		ch->code_d = dd < INT32_MIN ? INT32_MIN : (int32_t)dd; /* dd < s2s < 2^27 */
		ch->code_n = (uint32_t)nps;
		if (npn <= 0) {
			ch->cn0_cdb = 9999; /* +inf */
		} else {
			/* 10 log10(Ps / Pn) + 30 dB (1/T = 1000 Hz), in centi-dB: 3.0103 dB per octave */
			int32_t l2 = trk_log2_q16(nps) - trk_log2_q16((uint64_t)npn); /* Q16 */
			ch->cn0_cdb = (int32_t)(((int64_t)l2 * 301030) >> 16) / 1000 + 3000;
		}
	}
	if (!ch->locked) {
		ch->code_bad = 0;
	} else if (ch->cn0_cdb >= m->cfg.code_lock_min_cdb && m->cfg.code_lock_blocks) {
		ch->code_bad = bad ? (uint8_t)(ch->code_bad + 1) : 0;
		if (!bad && ch->code_strikes)
			ch->code_strikes--;
		if (ch->code_bad >= m->cfg.code_lock_blocks)
			code_fail(m, ch); /* (one call: GCC gave each of two tail calls its own 44 B epilogue) */
	}
}

/* ---------------------------------------------------------------------------- probe */

static TRK_COLD void probe_start(trk_manager_t *m, trk_channel_t *ch)
{
	int32_t f_lock = (int32_t)((ch->w_q16 + 32768) >> 16);
	ch->false_locks++;
	ch->locked = 0;
	ch->pullin = 1;
	ch->lock_run = 0;
	ch->probe_f[0] = f_lock + m->step_fcw;
	ch->probe_f[1] = f_lock - m->step_fcw;
	ch->probe_i = 0;
	ch->probe_n = -1;
	ch->probe_acc = 0;
	set_state(m, ch, TRK_PROBE);
}

/* Returns the carrier command (LSB) while probing; leaves PROBE when both candidates are done.
 * Each candidate discards one dump (the one still integrated at the old frequency). */
static TRK_COLD int32_t probe_step(trk_manager_t *m, trk_channel_t *ch, int32_t pi, int32_t pq)
{
	ch->probe_n++;
	if (ch->probe_n > 0) {
		ch->probe_acc += (uint64_t)((int64_t)pi * pi + (int64_t)pq * pq);
		if (ch->probe_n == (int16_t)m->cfg.probe_dumps) {
			/* same n for both: compare the sums (the first is kept, the second is still in probe_acc) */
			uint64_t acc = ch->probe_acc;
			ch->probe_i++;
			ch->probe_n = -1;
			ch->probe_acc = 0;
			if (ch->probe_i == 1) {
				ch->probe_pow0 = acc;
			} else {
				int32_t best = acc > ch->probe_pow0 ? ch->probe_f[1] : ch->probe_f[0];
				ch->vel_q16 = (int64_t)best << 16;
				ch->w_q16 = ch->vel_q16;
				ch->skip_fll = 2;
				set_state(m, ch, TRK_PULLIN);
				return best;
			}
		}
	}
	return ch->probe_f[ch->probe_i < 1 ? ch->probe_i : 1];
}

/* ---------------------------------------------------------------------------- rare events */

/* `gap` records were produced by the correlator but never read (mailbox overrun). */
static TRK_COLD void seq_gap(trk_manager_t *m, trk_channel_t *ch, uint32_t gap)
{
	ch->seq_gaps = (uint16_t)(ch->seq_gaps + gap > 65535 ? 65535 : ch->seq_gaps + gap);
	ch->n_dumps += gap; /* keep the dump index = the correlator's epoch count */
	ch->prev_valid = 0; /* the previous prompt is not from the previous dump: no FLL this epoch */
	if (ch->state == TRK_PULLIN)
		ch->pullin_dumps += gap;
	trk_nav_skip(&ch->nav, &m->cfg.nav, gap, &m->nav_sink, ch->idx);
}

/* Lock declaration / false-lock test at the end of a lock run (once per pull-in). */
static TRK_COLD void declare_lock(trk_manager_t *m, trk_channel_t *ch)
{
	if (false_lock(ch)) {
		probe_start(m, ch);
	} else {
		ch->locked = 1;
		ch->pullin = 0;
		ch->unlock_run = 0;
		ch->since_check = 0;
		set_state(m, ch, TRK_TRACKING);
	}
}

static TRK_COLD void unlock(trk_manager_t *m, trk_channel_t *ch)
{
	ch->locked = 0;
	ch->pullin = 1;
	ch->lock_run = 0;
	set_state(m, ch, TRK_PULLIN);
}

/* Pull-in timeout (TRK_LOST_PULLIN), or the code-lock test failed twice (TRK_LOST_CODE: the carrier holds
 * something that is not this code): re-acquisition needed. */
static TRK_COLD void give_up(trk_manager_t *m, trk_channel_t *ch, uint8_t reason)
{
	ch->locked = 0;
	ch->lost_reason = reason;
	set_state(m, ch, TRK_LOST);
}

/* A code-lock failure (cn0_block, at a block epoch: the lock decisions later in this epoch skip it and
 * lock_run restarts from 0): the first re-runs pull-in -- the wide DLL pulls a transient code error back --,
 * a second within TRK_CODE_STRIKE_BLOCKS decided good blocks gives the channel up. */
static TRK_COLD void code_fail(trk_manager_t *m, trk_channel_t *ch)
{
	ch->code_bad = 0;
	if (ch->code_strikes) {
		give_up(m, ch, TRK_LOST_CODE);
		return;
	}
	ch->code_strikes = TRK_CODE_STRIKE_BLOCKS;
	unlock(m, ch);
}

/* ---------------------------------------------------------------------------- the epoch */

TRK_HOT void trk_channel_process(trk_manager_t *m, uint8_t c, const trk_record_t *r)
{
	trk_channel_t *ch = &m->ch[c];
	const trk_config_t *cfg = &m->cfg;
	const int first = (r->flags & TRK_FLAG_FIRST) != 0;
	const int32_t pi = r->pi, pq = r->pq;
	int32_t ep, dphi = 0, de, f_cmd;
	uint32_t idx;
	int block_epoch = 0; /* the C/N0 block was closed this epoch: keep the false-lock test off it */

	if (ch->state == TRK_IDLE || ch->state == TRK_LOST)
		return;
	if (ch->state == TRK_HANDOFF)
		set_state(m, ch, TRK_PULLIN);

	/* ---- record sequence: missed records advance the dump index and the nav decoder */
	if (ch->have_seq) {
		uint16_t gap = (uint16_t)(r->seq - ch->last_seq - 1u);
		if (gap)
			seq_gap(m, ch, gap);
	}
	ch->have_seq = 1;
	ch->last_seq = r->seq;
	idx = ch->n_dumps++;

	/* ---- discriminators */
	ep = trk_atan_q29(pq, pi);
	if (ch->pullin && ch->prev_valid && !first && ch->skip_fll == 0)
		dphi = fll_dphi(ch->prev_pi, ch->prev_pq, pi, pq); /* k_fll == 0 in TRACKING anyway */
	if (ch->skip_fll)
		ch->skip_fll--;
	ch->prev_pi = pi;
	ch->prev_pq = pq;
	ch->prev_valid = 1;
	{
		/* DLL: E and L scaled by one shift to < 2^15: |E|^2 + ... < 2^31, exact 32-bit roots, and
		 * the ratio (|E| - |L|)/(|E| + |L|) is unchanged up to 2^-15 */
		int sh = trk_shift_to_bits(trk_abs32(r->ei) | trk_abs32(r->eq) | trk_abs32(r->li) |
		                               trk_abs32(r->lq),
		                           15);
		int32_t a = r->ei >> sh, b = r->eq >> sh, x = r->li >> sh, y = r->lq >> sh;
		uint32_t e2 = (uint32_t)(a * a + b * b), l2 = (uint32_t)(x * x + y * y);
		uint32_t ae = trk_isqrt32(e2);
		uint32_t al = trk_isqrt32(l2);
		int32_t ratio = trk_ratio_q15((int64_t)ae - al, (int64_t)ae + al); /* Q15 in [-1, 1] */
		de = (int32_t)(((int64_t)ratio * m->dll_scale_q29) >> 15);         /* Q29 chips */
		/* (|E|^2 + |L|^2) / 2^10 for the code-lock test, before the block close below so a block's
		 * E/L and P sums cover the same dumps.  From the same scaled squares (e2 + l2 < 2^32): sh is 0
		 * unless |E| or |L| >= 2^15 (above ~60 dB-Hz), and (e2 + l2) >> 10 << 2 sh stays < 2^32 for
		 * any 1 ms dump (|acc| < 2^20, sh <= 5; '& 31' only keeps corrupted records defined); 32-bit
		 * sums are exact enough (< 0.6 % truncation at 30 dB-Hz) and cost a third of a 64-bit
		 * accumulation in this path. */
		ch->el_acc += ((e2 + l2) >> 10) << ((sh + sh) & 31);
	}

	/* ---- lock detectors */
	pld_push(ch, pi, pq);
	{
		uint64_t a2 = (uint64_t)((int64_t)pi * pi + (int64_t)pq * pq);
		uint32_t a2s = trk_ushr64_32(a2 + (UINT64_C(1) << (CN0_A2_SHIFT - 1)), CN0_A2_SHIFT);
		ch->m2_acc += (int64_t)a2;
		ch->m4_acc += (int64_t)((uint64_t)a2s * a2s);
		if (++ch->cn0_n >= cfg->cn0_window_ms) {
			cn0_block(m, ch, ch->cn0_n);
			ch->cn0_n = 0;
			block_epoch = 1;
		}
	}
	if (ch->state == TRK_PROBE) {
		/* no lock decisions while probing */
	} else if (!ch->locked) {
		ch->lock_run = (ch->pld_q15 >= cfg->pld_lock_q15 && ch->ring_n == TRK_PLD_WINDOW)
		                   ? (uint16_t)(ch->lock_run + 1)
		                   : 0;
		if (ch->lock_run >= TRK_PLD_WINDOW && idx >= cfg->pullin_min_ms && !block_epoch)
			declare_lock(m, ch);
	} else {
		ch->unlock_run = ch->pld_q15 < cfg->pld_unlock_q15 ? (uint16_t)(ch->unlock_run + 1) : 0;
		ch->since_check++;
		if (ch->unlock_run >= cfg->unlock_ms) {
			unlock(m, ch);
		} else if (ch->since_check >= cfg->false_lock_check_ms && !block_epoch) {
			ch->since_check = 0;
			if (false_lock(ch))
				probe_start(m, ch);
		}
	}

	/* ---- carrier loop (Q16 carrier LSB) */
	if (ch->state == TRK_PROBE) {
		f_cmd = probe_step(m, ch, pi, pq);
	} else if (first) {
		f_cmd = (int32_t)((ch->w_q16 + 32768) >> 16);
	} else {
		const trk_gains_t *g = ch->pullin ? &m->g_pullin : &m->g_track;
		int64_t prev = ch->vel_q16;
		int64_t acc = (int64_t)g->k_int * ep + (int64_t)g->k_fll * dphi; /* Q16 x Q29 = Q45 */
		ch->vel_q16 = prev + (acc >> TRK_Q29);
		ch->w_q16 = ((ch->vel_q16 + prev) >> 1) + (((int64_t)g->k_prop * ep) >> TRK_Q29);
		f_cmd = (int32_t)((ch->w_q16 + 32768) >> 16);
	}
	ch->doppler_fcw = f_cmd - ch->f_if_fcw;

	/* ---- code loop (carrier aided; the discriminator `de` is formed above) */
	{
		const trk_gains_t *g = ch->pullin ? &m->g_pullin : &m->g_track;
		int64_t corr_q8 = first ? 0 : (((int64_t)g->k_dll * de) >> (16 + TRK_Q29 - 8));
		ch->code_fcw_cmd = trk_code_fcw_for(m->code_nominal_q8, ch->aid_q32, ch->doppler_fcw,
		                                    corr_q8);
	}
	ch->carr_fcw_cmd = (uint32_t)f_cmd;

	/* ---- navigation symbols */
	trk_nav_push(&ch->nav, &cfg->nav, idx, pi, pq, ch->locked, r->epoch_sample - r->n_samples,
	             r->epoch_sample, &m->nav_sink, c);

	/* ---- bookkeeping */
	ch->ep_q29 = ep;
	ch->dphi_q29 = dphi;
	ch->de_q29 = de;
	ch->epoch_sample = r->epoch_sample; /* with code_frac: the observable for the PVT */
	ch->code_frac = r->code_frac;

	/* ---- give up? */
	if (ch->state == TRK_PULLIN) {
		if (++ch->pullin_dumps >= cfg->pullin_timeout_ms)
			give_up(m, ch, TRK_LOST_PULLIN);
	}
}

/* ---------------------------------------------------------------------------- manager */

TRK_HOT int trk_manager_service(trk_manager_t *m)
{
	int n = 0;
	unsigned c;
	trk_record_t rec;
	const trk_hal_t *hal = m->hal;
	if (!hal)
		return 0;
	uint32_t active = m->active; /* one word instead of 15 channel states */
	for (c = 0; active; c++, active >>= 1) {
		trk_channel_t *ch = &m->ch[c];
		if (!(active & 1))
			continue;
		while (hal->read_record(hal->ctx, (uint8_t)c, &rec)) {
			trk_channel_process(m, (uint8_t)c, &rec);
			n++;
			if (ch->state == TRK_LOST) {
				hal->disable(hal->ctx, (uint8_t)c);
				break;
			}
			hal->commit(hal->ctx, (uint8_t)c, ch->carr_fcw_cmd, ch->code_fcw_cmd);
		}
	}
	return n;
}

uint32_t trk_manager_lost_mask(const trk_manager_t *m)
{
	uint32_t mask = 0;
	unsigned c;
	for (c = 0; c < TRK_MAX_CHANNELS; c++)
		if (m->ch[c].state == TRK_LOST)
			mask |= UINT32_C(1) << c;
	return mask;
}

int32_t trk_channel_doppler_mhz(const trk_manager_t *m, uint8_t c)
{
	return trk_fcw_to_mhz(m->ch[c].doppler_fcw, m->fs_hz);
}
