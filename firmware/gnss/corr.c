/* corr.c -- see corr.h. */
#include "corr.h"

#include "gnss_cfg.h"
#include "hal.h"

corr_stats_t corr_stats;

/* Last seq read per channel: a record whose completion re-set DUMP_PENDING between our clear and our
 * bank read is read once, then seen again on the next poll -- skip it the second time. */
static uint16_t last_seq[GNSS_MAX_CH];
static uint8_t have_seq[GNSS_MAX_CH];

uint32_t corr_probe(void)
{
	uint32_t caps;
	if (hal_corr_rd(CORR_A_ID) != CORR_ID_VALUE)
		return 0;
	caps = hal_corr_rd(CORR_A_CAPS);
	corr_stats.n_ch = caps & 0xFFu;
	return corr_stats.n_ch;
}

void corr_reset(int enable)
{
	unsigned c;
	hal_corr_wr(CORR_A_CTRL, CORR_CTRL_SOFT_RESET);
	hal_corr_wr(CORR_A_IRQ_MASK, 0);
	hal_corr_wr(CORR_A_STATUS, 1); /* clear SAMPLE_DROP */
	for (c = 0; c < GNSS_MAX_CH; c++)
		have_seq[c] = 0;
	if (enable)
		hal_corr_wr(CORR_A_CTRL, CORR_CTRL_EN);
}

void corr_enable(int enable) { hal_corr_wr(CORR_A_CTRL, enable ? CORR_CTRL_EN : 0u); }

uint64_t corr_sample_now(void)
{
	uint32_t lo = hal_corr_rd(CORR_A_SAMPLE_LO); /* latches HI */
	uint32_t hi = hal_corr_rd(CORR_A_SAMPLE_HI) & 0xFFFFu;
	return ((uint64_t)hi << 32) | lo;
}

uint32_t corr_sample_lo(void) { return hal_corr_rd(CORR_A_SAMPLE_LO); }

CORR_HOT void corr_set_irq_mask(uint32_t mask) { hal_corr_wr(CORR_A_IRQ_MASK, mask); }
uint32_t corr_irq_mask(void) { return hal_corr_rd(CORR_A_IRQ_MASK); }
uint32_t corr_pending(void) { return hal_corr_rd(CORR_A_PENDING); }

uint32_t corr_take_overrun(void)
{
	uint32_t v = hal_corr_rd(CORR_A_OVERRUN);
	if (v)
		hal_corr_wr(CORR_A_OVERRUN, v);
	corr_stats.overrun_bits |= v;
	return v;
}

int corr_take_sample_drop(void)
{
	uint32_t st = hal_corr_rd(CORR_A_STATUS);
	if (st & CORR_STATUS_SAMPLE_DROP) {
		hal_corr_wr(CORR_A_STATUS, 1);
		return 1;
	}
	return 0;
}

int corr_sample_drop_pending(void) { return (hal_corr_rd(CORR_A_STATUS) & CORR_STATUS_SAMPLE_DROP) != 0; }

int corr_read_record(void *ctx, uint8_t c, trk_record_t *rec)
{
	uint32_t w[TRK_RECORD_WORDS];
	uint32_t bit = 1u << c, b, a, i;
	(void)ctx;
	if (!(hal_corr_rd(CORR_A_PENDING) & bit))
		return 0;
	/* clear first: a record completing from here on sets the bit again and is read next time */
	hal_corr_wr(CORR_A_PENDING, bit);
	b = (hal_corr_rd(CORR_A_BANK) >> c) & 1u;
	a = CORR_A_MBOX(c, b);
	for (i = 0; i < TRK_RECORD_WORDS; i++)
		w[i] = hal_corr_rd(a + i);
	if (!trk_record_from_words(w, rec)) {
		corr_stats.torn_reads++;
		return 0;
	}
	if (have_seq[c] && rec->seq == last_seq[c])
		return 0;
	have_seq[c] = 1;
	last_seq[c] = rec->seq;
	return 1;
}

void corr_load(void *ctx, uint8_t c, const trk_load_t *ld)
{
	const uint32_t v[8] = {ld->carr_phase, ld->carr_fcw, ld->code_chip, ld->code_frac, ld->code_fcw,
	                       ld->half_spacing, ld->dump_epochs, ld->start_sample};
	uint32_t i;
	(void)ctx;
	for (i = 0; i < 8; i++)
		hal_corr_wr(CORR_A_CFG(c, CORR_W_LD_CARR_PHASE + i), v[i]);
	have_seq[c] = 0; /* seq restarts at 0 after a LOAD */
	hal_corr_wr(CORR_A_CFG(c, CORR_W_CH_CTRL), CORR_CH_LOAD);
}

void corr_commit(void *ctx, uint8_t c, uint32_t carr_fcw, uint32_t code_fcw)
{
	(void)ctx;
	/* corr_top.v: never write SH words while the loader still fetches the previous set */
	if (hal_corr_rd(CORR_A_CM_PENDING) & (1u << c)) {
		corr_stats.commit_skips++;
		return;
	}
	hal_corr_wr(CORR_A_CFG(c, CORR_W_SH_CARR_FCW), carr_fcw);
	hal_corr_wr(CORR_A_CFG(c, CORR_W_SH_CODE_FCW), code_fcw);
	hal_corr_wr(CORR_A_CFG(c, CORR_W_CH_CTRL), CORR_CH_COMMIT);
}

CORR_HOT void corr_disable(void *ctx, uint8_t c)
{
	(void)ctx;
	hal_corr_wr(CORR_A_CFG(c, CORR_W_CH_CTRL), CORR_CH_DISABLE);
}
