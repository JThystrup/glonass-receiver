/* hal_litex_pps.h -- the PPS part of hal.h against the gateware's "pps" CSR bank (PPSGen, interface v1.1):
 * target_lo / target_hi (the core takes bits 47..0), width, period, ctrl (OUTPUT_EN, INVERT), arm (any write
 * latches target / width / period and arms), status (ARMED, LATE, RUNNING, FIRED in bits 8..31), last_lo /
 * last_hi (bits 47..32).  Included by hal_litex.c only; it needs <generated/csr.h> and hal.h before it.
 * A SoC without the core (no CSR_PPS_BASE) builds the stubs: present 0, status 0. */
#ifndef GNSS_HAL_LITEX_PPS_H
#define GNSS_HAL_LITEX_PPS_H

#ifdef CSR_PPS_BASE
int hal_pps_present(void) { return 1; }
void hal_pps_arm(uint64_t target, uint32_t width, uint32_t period)
{
	pps_target_lo_write((uint32_t)target);
	pps_target_hi_write((uint32_t)(target >> 32) & 0xFFFFu); /* the core ignores bits 63..48 */
	pps_width_write(width);
	pps_period_write(period);
	pps_arm_write(1); /* any write latches target / width / period and arms */
}
void hal_pps_ctrl(uint32_t ctrl) { pps_ctrl_write(ctrl & (HAL_PPS_OUTPUT_EN | HAL_PPS_INVERT)); }
void hal_pps_status(uint32_t *status, uint64_t *last48)
{
	uint32_t s0, s1, hi, lo, hi2;
	/* an edge between the reads changes FIRED (and last): read again until status, last_hi, last_lo and
	 * last_hi agree (an edge comes once a second, so this loops at most once) */
	do {
		s0 = pps_status_read();
		hi = pps_last_hi_read();
		lo = pps_last_lo_read();
		hi2 = pps_last_hi_read();
		s1 = pps_status_read();
	} while (hi != hi2 || (s0 >> HAL_PPS_FIRED_SHIFT) != (s1 >> HAL_PPS_FIRED_SHIFT));
	*status = s1;
	*last48 = ((uint64_t)(hi & 0xFFFFu) << 32) | lo; /* last_hi carries bits 47..32 only */
}
#else
int hal_pps_present(void) { return 0; }
void hal_pps_arm(uint64_t target, uint32_t width, uint32_t period)
{
	(void)target;
	(void)width;
	(void)period;
}
void hal_pps_ctrl(uint32_t ctrl) { (void)ctrl; }
void hal_pps_status(uint32_t *status, uint64_t *last48)
{
	*status = 0;
	*last48 = 0;
}
#endif

#endif
