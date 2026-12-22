/* pps_mock.c -- firmware/gnss/hal_litex_pps.h on the host against mock_csr/generated/csr.h (tests/test_fw_pps.py).
 * Every CSR write is logged in order; every read of a register returns the next value of a script the test
 * loads (the last value repeats), so a torn status / last read can be staged. */
#include <stdint.h>

#include "generated/csr.h"
#include "hal.h"

#define EXPORT __declspec(dllexport)
#define NLOG 64
#define NSCRIPT 16

#ifndef MOCK_NO_PPS
static uint32_t log_reg[NLOG], log_val[NLOG], n_log;
static uint32_t script[MOCK_NREG][NSCRIPT], n_script[MOCK_NREG], pos[MOCK_NREG], n_reads;

void mock_write(int reg, uint32_t v)
{
	if (n_log < NLOG) {
		log_reg[n_log] = (uint32_t)reg;
		log_val[n_log] = v;
	}
	n_log++;
}

uint32_t mock_read(int reg)
{
	uint32_t i = pos[reg];
	n_reads++;
	if (!n_script[reg])
		return 0;
	if (i + 1u < n_script[reg])
		pos[reg]++;
	return script[reg][i];
}

EXPORT void mock_reset(void)
{
	uint32_t r;
	n_log = n_reads = 0;
	for (r = 0; r < MOCK_NREG; r++)
		n_script[r] = pos[r] = 0;
}
EXPORT void mock_script(int reg, const uint32_t *v, uint32_t n)
{
	uint32_t i;
	for (i = 0; i < n && i < NSCRIPT; i++)
		script[reg][i] = v[i];
	n_script[reg] = n < NSCRIPT ? n : NSCRIPT;
	pos[reg] = 0;
}
EXPORT uint32_t mock_log(uint32_t i, uint32_t *reg, uint32_t *val)
{
	if (i < n_log && i < NLOG) {
		*reg = log_reg[i];
		*val = log_val[i];
	}
	return n_log;
}
EXPORT uint32_t mock_reads(void) { return n_reads; }
#endif

#include "hal_litex_pps.h"

EXPORT int pps_present(void) { return hal_pps_present(); }
EXPORT void pps_arm(uint64_t target, uint32_t width, uint32_t period) { hal_pps_arm(target, width, period); }
EXPORT void pps_ctrl(uint32_t ctrl) { hal_pps_ctrl(ctrl); }
EXPORT void pps_status(uint32_t *status, uint64_t *last48) { hal_pps_status(status, last48); }
