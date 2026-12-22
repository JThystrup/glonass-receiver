/* engine_dll.c -- what src/engine_port.c needs of the STM32 when it runs on the host (firmware/stm32/host/engine_host.py). */
#include <stdint.h>
#include <string.h>

#include "engine_port.h"
#include "settings.h"

/* The cycle counter.  The host has none, so the profile fields read 0 -- unless a test gives it one:
 * host_engine_cycles(step, hz) makes every read advance `step` cycles of a counter that runs at `hz` cycles a
 * second (two reads around a piece of work are then step * 1e6 / hz microseconds apart). */
static uint32_t cyc, cyc_step, cyc_hz = 1000000u;

void host_engine_cycles(uint32_t step, uint32_t hz)
{
	cyc_step = step;
	cyc_hz = hz;
}

uint32_t engine_port_cycles(void)
{
	cyc += cyc_step;
	return cyc;
}

uint32_t engine_port_cycle_hz(void)
{
	return cyc_hz;
}

/* ---- the settings area (src/settings.h): two pages in RAM ---------------------------------------------------
 * A power cut can be planned: host_flash_cut(n) lets n more double words program, then the next one is torn (its
 * first word in, the double word fails the ECC from then on: sf_read -1) and nothing programs or erases any more;
 * an erase in flight when the cut comes leaves its page torn throughout.  The image (the bytes, then a byte per
 * double word: 1 = torn) goes from one engine to the next as the flash outlives the power: host_flash_image /
 * host_flash_load. */
#define HF_SIZE (2u * SETTINGS_PAGE)
static uint8_t hf[HF_SIZE], hf_torn[HF_SIZE / 8u];
static int hf_init, hf_cut = -1, hf_dead, hf_erase_page = -1, hf_erase_polls, hf_usable = 1;

static void hf_start(void)
{
	if (!hf_init) {
		hf_init = 1;
		memset(hf, 0xFF, sizeof hf);
	}
}

uint32_t host_flash_image(uint8_t *out, uint32_t cap)
{
	hf_start();
	if (cap < HF_SIZE + sizeof hf_torn)
		return 0;
	memcpy(out, hf, HF_SIZE);
	memcpy(out + HF_SIZE, hf_torn, sizeof hf_torn);
	return HF_SIZE + sizeof hf_torn;
}

int host_flash_load(const uint8_t *in, uint32_t n)
{
	if (n != HF_SIZE + sizeof hf_torn)
		return -1;
	hf_init = 1;
	memcpy(hf, in, HF_SIZE);
	memcpy(hf_torn, in + HF_SIZE, sizeof hf_torn);
	return 0;
}

void host_flash_cut(int n)
{
	hf_cut = n;
}

void host_flash_single_bank(void)
{
	hf_usable = 0;
}

int sf_usable(void)
{
	hf_start();
	return hf_usable;
}

void sf_scan_done(void)
{
}

int sf_read(uint32_t off, uint32_t *w)
{
	hf_start();
	if (off + 4u > HF_SIZE || hf_torn[off / 8u])
		return -1;
	memcpy(w, hf + off, 4);
	return 0;
}

void sf_erase_start(uint32_t page)
{
	hf_start();
	if (hf_dead)
		return;
	hf_erase_page = (int)(page & 1u);
	hf_erase_polls = 3; /* (done at the third sf_busy: the main loop goes on meanwhile) */
	if (hf_cut == 0) {  /* the power goes in the middle of it */
		memset(hf_torn + hf_erase_page * (SETTINGS_PAGE / 8u), 1, SETTINGS_PAGE / 8u);
		hf_dead = 1;
		hf_erase_page = -1;
	}
}

int sf_busy(void)
{
	if (hf_erase_page < 0)
		return 0;
	if (--hf_erase_polls > 0)
		return 1;
	memset(hf + hf_erase_page * SETTINGS_PAGE, 0xFF, SETTINGS_PAGE);
	memset(hf_torn + hf_erase_page * (SETTINGS_PAGE / 8u), 0, SETTINGS_PAGE / 8u);
	hf_erase_page = -1;
	return 0;
}

int sf_program(uint32_t off, const uint32_t w[2])
{
	uint32_t i;
	hf_start();
	if (hf_dead || off % 8u || off + 8u > HF_SIZE)
		return -1;
	for (i = 0; i < 8u; i++)
		if (hf[off + i] != 0xFFu || hf_torn[off / 8u])
			return -1; /* (a double word is programmed once after its erase: PROGERR) */
	if (hf_cut == 0) {
		memcpy(hf + off, &w[0], 4);
		hf_torn[off / 8u] = 1;
		hf_dead = 1;
		return -1;
	}
	if (hf_cut > 0)
		hf_cut--;
	memcpy(hf + off, w, 8);
	return 0;
}
