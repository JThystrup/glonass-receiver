/* main_litex.c -- entry point of the receiver application on the LiteX SoC.
 *
 * Started by the BIOS from the firmware slot: after the BIOS copied it into the SDRAM (the SDRAM SoC,
 * linker_sdram.ld) or in place (the XIP SoC, linker.ld).  crt0.S has copied .data + .ramtext into block
 * RAM and executed fence.i.  Before touching any peripheral the SoC identifier must equal the one this
 * image was compiled against (LiteX moves CSR blocks when a core is added); otherwise control goes back
 * to the BIOS and its prompt (docs/guides/updating-the-receiver.md: writing an image from there).
 */
#include <irq.h>
#include <stdint.h>
#include <system.h>

#include <generated/csr.h>
#include <generated/soc.h>

#include "gnss.h"
#include "hal.h"

int main(void);

/* newlib's libm (xPack toolchain) reports domain errors through __errno(); LiteX's minimal libc has
 * none. */
int *__errno(void);
int *__errno(void)
{
	static int e;
	return &e;
}

static int soc_matches_build(void)
{
#if defined(CSR_IDENTIFIER_MEM_BASE) && defined(CONFIG_IDENTIFIER)
	static const char want[] = CONFIG_IDENTIFIER;
	uint32_t i;
	for (i = 0; i < sizeof want; i++)
		if ((*(volatile uint32_t *)(CSR_IDENTIFIER_MEM_BASE + 4u * i) & 0xFFu) != (uint8_t)want[i])
			return 0;
#endif
	return 1;
}

int main(void)
{
	irq_setmask(0);
	irq_setie(0);
	if (!soc_matches_build())
		((void (*)(void))CONFIG_CPU_RESET_ADDR)();
	hal_init();
	gnss_init();
	for (;;)
		gnss_poll();
	return 0;
}
