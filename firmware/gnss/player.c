/* player.c -- see player.h. */
#include "player.h"

#include "gnss_cfg.h"
#include "hal.h"
#include "vfe.h"

#define GLSC_HDR_LEN 64u
#define GLSC_CHAN_LEN 32u
#define GLSC_REC_LEN 44u
#define VFE_REC_MIN_LEAD 80 /* 16 samples fetch + SYM_GUARD-sized safety (frontend_sim.py) */

player_status_t player;

static const uint8_t *base;
static uint32_t rec_off, sym_off;
static uint32_t seed_i, seed_q, thresh;
static uint32_t ch_nsym[GNSS_VFE_MAX_CH];
static uint32_t ch_soff[GNSS_VFE_MAX_CH];
static uint32_t ch_next[GNSS_VFE_MAX_CH];

static inline __attribute__((always_inline)) uint32_t rd16(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }
static inline __attribute__((always_inline)) uint32_t rd32(const uint8_t *p)
{
	return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

int player_open(void)
{
	uint32_t total, n_ch, chan_off, c, vfe_ch;
	player.state = PL_NONE;
	player.error = 0;
	vfe_ch = vfe_probe();
	if (!vfe_ch)
		return player.error = PL_ERR_NO_VFE;
	base = hal_scenario_base();
	if (!base || base[0] != 'G' || base[1] != 'L' || base[2] != 'S' || base[3] != 'C')
		return player.error = PL_ERR_MAGIC;
	if (rd16(base + 4) != 1u || rd16(base + 6) != GLSC_HDR_LEN || rd32(base + 8) != GNSS_FS_HZ)
		return player.error = PL_ERR_FORMAT;
	total = rd32(base + 60);
	if (total < GLSC_HDR_LEN || total > hal_scenario_max())
		return player.error = PL_ERR_LENGTH;
	n_ch = rd16(base + 16);
	if (n_ch == 0 || n_ch > vfe_ch || n_ch > GNSS_VFE_MAX_CH)
		return player.error = PL_ERR_CHANNELS;
	chan_off = rd32(base + 48);
	rec_off = rd32(base + 52);
	sym_off = rd32(base + 56);
	player.n_records = rd32(base + 44);
	if (chan_off != GLSC_HDR_LEN || rec_off != chan_off + n_ch * GLSC_CHAN_LEN ||
	    sym_off != rec_off + player.n_records * GLSC_REC_LEN || sym_off > total)
		return player.error = PL_ERR_FORMAT;
	player.n_samples = rd32(base + 12);
	player.noise_en = (uint8_t)(rd16(base + 18) & 1u);
	seed_i = rd32(base + 20);
	seed_q = rd32(base + 24);
	thresh = rd32(base + 28);
	/* bytes 32..43 (t0, date) and the channel table's slot/k/C/N0/geometry: not read */
	for (c = 0; c < n_ch; c++) {
		const uint8_t *e = base + chan_off + c * GLSC_CHAN_LEN;
		ch_nsym[c] = rd32(e + 8);
		ch_soff[c] = rd32(e + 12);
		if (sym_off + ch_soff[c] + (ch_nsym[c] + 7u) / 8u > total)
			return player.error = PL_ERR_FORMAT;
	}
	player.n_ch = (uint8_t)n_ch;
	player.state = PL_READY;
	return 0;
}

static GNSS_ISR_TEXT uint32_t sym_word(uint32_t c, uint32_t s, uint32_t count)
{
	const uint8_t *p = base + sym_off + ch_soff[c] + (s >> 3);
	uint32_t nbytes = (ch_nsym[c] + 7u) / 8u, i0 = s >> 3, v = 0, i;
	for (i = 0; i < 3 && i0 + i < nbytes; i++)
		v |= (uint32_t)p[i] << (8u * i);
	v >>= (s & 7u);
	return v & ((1u << count) - 1u);
}

static GNSS_ISR_TEXT void refill_symbols(void)
{
	uint32_t ss = vfe_sym_status(), c;
	for (c = 0; c < player.n_ch; c++) {
		uint32_t q = (ss >> (2u * c)) & 3u;
		while (q < 2u && ch_next[c] < ch_nsym[c]) {
			uint32_t left = ch_nsym[c] - ch_next[c];
			uint32_t n = left < VFE_SYM_WORD_SYMBOLS ? left : VFE_SYM_WORD_SYMBOLS;
			vfe_push_symbols(c, n, sym_word(c, ch_next[c], n));
			ch_next[c] += n;
			player.symbols_pushed += n;
			q++;
		}
	}
}

static GNSS_ISR_TEXT void refill_records(uint64_t now, uint32_t max_n)
{
	uint32_t queued = VFE_ST_QUEUED(vfe_status()), n = 0, i;
	uint32_t w[VFE_REC_WORDS];
	while (queued < GNSS_PLAYER_REC_FILL && player.next_record < player.n_records && n < max_n) {
		const uint8_t *p = base + rec_off + player.next_record * GLSC_REC_LEN;
		int32_t lead;
		for (i = 0; i < VFE_REC_WORDS; i++)
			w[i] = rd32(p + 4u * i);
		lead = (int32_t)(w[0] - (uint32_t)now); /* apply_at[31:0] is compared wrap-safe */
		if (player.state == PL_RUNNING) { /* while priming the stream is stopped: no deadline */
			if (lead < player.min_lead)
				player.min_lead = lead;
			if (lead < VFE_REC_MIN_LEAD)
				player.late_pushes++;
		}
		vfe_push_record(w);
		player.next_record++;
		queued++;
		n++;
	}
}

int player_prime(void)
{
	uint32_t c;
	if (player.state == PL_NONE)
		return -1;
	vfe_run(0, player.noise_en);
	vfe_configure(seed_i, seed_q, thresh);
	vfe_soft_reset(player.noise_en); /* seeds load, counters and FIFOs cleared, RUN = 0 */
	player.next_record = 0;
	player.symbols_pushed = 0;
	player.max_gap = 0;
	player.min_lead = INT32_MAX;
	player.late_pushes = 0;
	player.vfe_sticky = 0;
	player.underflow = 0;
	player.services = 0;
	player.last_now = 0;
	for (c = 0; c < GNSS_VFE_MAX_CH; c++)
		ch_next[c] = 0;
	refill_records(0, VFE_REC_FIFO_DEPTH);
	refill_symbols();
	player.state = PL_PRIMED;
	return 0;
}

void player_run(void)
{
	if (player.state != PL_PRIMED)
		return;
	player.last_now = 0;
	player.state = PL_RUNNING;
	vfe_run(1, player.noise_en);
}

void player_stop(void)
{
	if (player.state == PL_NONE)
		return;
	vfe_run(0, player.noise_en);
	if (player.state == PL_RUNNING || player.state == PL_PRIMED)
		player.state = PL_STOPPED;
}

GNSS_ISR_TEXT void player_service(void)
{
	uint64_t now;
	uint32_t st;
	if (player.state != PL_RUNNING)
		return;
	now = vfe_sample_now();
	if (now - player.last_now > player.max_gap && player.services)
		player.max_gap = (uint32_t)(now - player.last_now);
	player.last_now = now;
	player.services++;
	st = vfe_status();
	player.vfe_sticky |= st & (VFE_ST_STICKY | VFE_ST_UNDERFLOW);
	if (now >= player.n_samples) {
		vfe_run(0, player.noise_en);
		player.state = PL_DONE;
		return;
	}
	refill_records(now, GNSS_PLAYER_MAX_RECS_PER_TICK);
	refill_symbols();
	if (st & VFE_ST_UNDERFLOW)
		player.underflow |= vfe_take_underflow();
}

uint32_t player_progress_s(void) { return (uint32_t)(player.last_now / GNSS_FS_HZ); }
