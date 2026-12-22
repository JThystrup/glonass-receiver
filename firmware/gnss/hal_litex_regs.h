/* hal_litex_regs.h -- inline register access of hal.h on the LiteX SoC (included by hal.h when the
 * Makefile defines GNSS_HAL_LITEX_INLINE).  CORR_BASE / VFE_BASE come from the generated mem.h of a
 * SoC that has the correlator and the virtual front end; for one without them the placeholders below
 * let the firmware compile, and it finds nothing at those addresses. */
#ifndef GNSS_HAL_LITEX_REGS_H
#define GNSS_HAL_LITEX_REGS_H

#include <stdint.h>

#include <generated/csr.h>
#include <generated/mem.h>
#include <generated/soc.h>

#ifndef CORR_BASE
#define CORR_BASE 0x30000000L /* placeholder: this SoC has no correlator */
#define GNSS_CORR_BASE_PLACEHOLDER 1
#endif
#ifndef VFE_BASE
#define VFE_BASE 0x30001000L  /* placeholder: this SoC has no virtual front end */
#define GNSS_VFE_BASE_PLACEHOLDER 1
#endif

#define HAL_CYCLES_PERIOD (CONFIG_CLOCK_FREQUENCY / 1000u) /* timer0 reload + 1 (1 kHz tick) */

static inline uint32_t hal_corr_rd(uint32_t a) { return ((volatile uint32_t *)CORR_BASE)[a]; }
static inline void hal_corr_wr(uint32_t a, uint32_t v) { ((volatile uint32_t *)CORR_BASE)[a] = v; }
static inline const volatile uint32_t *hal_corr_mbox(uint32_t c, uint32_t b)
{
	return (const volatile uint32_t *)CORR_BASE + 0x200u + 32u * c + 16u * b;
}
static inline uint32_t hal_vfe_rd(uint32_t a) { return ((volatile uint32_t *)VFE_BASE)[a]; }
static inline void hal_vfe_wr(uint32_t a, uint32_t v) { ((volatile uint32_t *)VFE_BASE)[a] = v; }

/* timer0 counts down from HAL_CYCLES_PERIOD - 1 once per millisecond */
static inline uint32_t hal_cycles(void)
{
	timer0_update_value_write(1);
	return HAL_CYCLES_PERIOD - 1u - timer0_value_read();
}

#endif
