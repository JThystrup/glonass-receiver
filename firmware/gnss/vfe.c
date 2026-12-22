/* vfe.c -- see vfe.h. */
#include "vfe.h"

#include "gnss_cfg.h"
#include "hal.h"

uint32_t vfe_probe(void)
{
	uint32_t id;
	if (!hal_vfe_present())
		return 0;
	id = hal_vfe_rd(VFE_A_ID);
	if ((id >> 16) != VFE_ID_MAGIC)
		return 0;
	return (id >> 8) & 0xFFu;
}

void vfe_configure(uint32_t seed_i, uint32_t seed_q, uint32_t thresh)
{
	hal_vfe_wr(VFE_A_SEED_I, seed_i);
	hal_vfe_wr(VFE_A_SEED_Q, seed_q);
	hal_vfe_wr(VFE_A_THRESH, thresh & 0x1FFFFFFFu);
}

void vfe_soft_reset(int noise_en)
{
	hal_vfe_wr(VFE_A_CTRL, VFE_CTRL_SOFT_RESET | (noise_en ? VFE_CTRL_NOISE_EN : 0u));
	hal_vfe_wr(VFE_A_STATUS_CLR, VFE_ST_STICKY);
	hal_vfe_wr(VFE_A_SYM_UFL, 0xFFFFFFFFu);
}

void vfe_run(int run, int noise_en)
{
	hal_vfe_wr(VFE_A_CTRL, (run ? VFE_CTRL_RUN : 0u) | (noise_en ? VFE_CTRL_NOISE_EN : 0u));
}

GNSS_ISR_TEXT uint32_t vfe_status(void) { return hal_vfe_rd(VFE_A_STATUS); }
void vfe_clear_sticky(uint32_t bits) { hal_vfe_wr(VFE_A_STATUS_CLR, bits); }

GNSS_ISR_TEXT uint64_t vfe_sample_now(void)
{
	uint32_t lo = hal_vfe_rd(VFE_A_SAMPLE_LO);
	uint32_t hi = hal_vfe_rd(VFE_A_SAMPLE_HI) & 0xFFFFu;
	return ((uint64_t)hi << 32) | lo;
}

GNSS_ISR_TEXT void vfe_push_record(const uint32_t w[VFE_REC_WORDS])
{
	uint32_t i;
	for (i = 0; i < VFE_REC_WORDS; i++)
		hal_vfe_wr(VFE_A_REC_PUSH, w[i]);
}

GNSS_ISR_TEXT void vfe_push_symbols(uint32_t ch, uint32_t count, uint32_t bits)
{
	hal_vfe_wr(VFE_A_SYM_PUSH, ((ch & 0xFu) << 24) | (((count - 1u) & 0xFu) << 16) | (bits & 0xFFFFu));
}

GNSS_ISR_TEXT uint32_t vfe_sym_status(void) { return hal_vfe_rd(VFE_A_SYM_STATUS); }

GNSS_ISR_TEXT uint32_t vfe_take_underflow(void)
{
	uint32_t v = hal_vfe_rd(VFE_A_SYM_UFL);
	if (v)
		hal_vfe_wr(VFE_A_SYM_UFL, v);
	return v;
}
