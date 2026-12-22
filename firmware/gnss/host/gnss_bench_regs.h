/* gnss_bench_regs.h -- inline correlator register access for the rv32sim bench (gnss_bench.c):
 * a 1024-word RAM image of the correlator map, with DUMP_PENDING / DUMP_OVERRUN write-1-to-clear. */
#ifndef GNSS_BENCH_REGS_H
#define GNSS_BENCH_REGS_H

#include <stdint.h>

extern volatile uint32_t bench_corr[1024];
#define HAL_CYCLES_PERIOD 1u

static inline uint32_t hal_corr_rd(uint32_t a) { return bench_corr[a]; }
static inline void hal_corr_wr(uint32_t a, uint32_t v)
{
	if (a == 0x006u || a == 0x007u)
		bench_corr[a] &= ~v;
	else
		bench_corr[a] = v;
}
static inline const volatile uint32_t *hal_corr_mbox(uint32_t c, uint32_t b) { return bench_corr + 0x200u + 32u * c + 16u * b; }
static inline uint32_t hal_cycles(void) { return 0; }

#endif
