/* trk_nco.c -- see trk_nco.h.  Slow path (channel start, config; 64-bit divisions allowed) except
 * trk_code_fcw_for, which the epoch runs (TRK_HOT, multiply and shift only). */
#include "trk_nco.h"

#include "trk_math.h"

int32_t trk_fcw_from_hz(int32_t f_hz, uint32_t fs_hz)
{
	/* multiply, not shift: a left shift of a negative value is undefined in C99 */
	return (int32_t)trk_div_round((int64_t)f_hz * INT64_C(4294967296), (int64_t)fs_hz);
}

int32_t trk_fcw_from_mhz(int32_t f_mhz, uint32_t fs_hz)
{
	/* f_mhz * 2^32 < 2^63 for |f_mhz| < 2^31; 1000 * fs < 2^35. */
	return (int32_t)trk_div_round((int64_t)f_mhz * INT64_C(4294967296), (int64_t)fs_hz * 1000);
}

int32_t trk_fcw_to_mhz(int32_t fcw, uint32_t fs_hz)
{
	/* fcw * fs * 1000 / 2^32: |fcw| * fs < 2^56, * 1000 < 2^66 -- split the 1000. */
	int64_t hz_q32 = (int64_t)fcw * (int64_t)fs_hz; /* Hz * 2^32 */
	int64_t whole = hz_q32 >> 32;                    /* floor Hz */
	int64_t rem = hz_q32 - (whole << 32);            /* 0 <= rem < 2^32 */
	return (int32_t)(whole * 1000 + trk_div_round(rem * 1000, INT64_C(1) << 32));
}

int64_t trk_code_nominal_q8(uint32_t fs_hz)
{
	uint64_t num = (uint64_t)TRK_CODE_RATE_HZ << 32; /* 2.2e15 */
	uint64_t q = num / fs_hz;
	uint64_t r = num % fs_hz;
	return (int64_t)((q << 8) + ((r << 8) / fs_hz));
}

uint32_t trk_code_aid_q32(uint32_t f_k_hz)
{
	return (uint32_t)trk_div_round((int64_t)TRK_CODE_RATE_HZ << 32, (int64_t)f_k_hz);
}

TRK_HOT uint32_t trk_code_fcw_for(int64_t nominal_q8, uint32_t aid_q32, int32_t dopp_fcw, int64_t corr_q8)
{
	/* dopp (< 2^31) * aid (< 2^21 for f_k ~ 1.6 GHz) < 2^52; >> 24 turns Q32 into Q8. */
	int64_t q8 = nominal_q8 + (((int64_t)dopp_fcw * (int64_t)aid_q32) >> 24) + corr_q8;
	int64_t v = (q8 + 128) >> 8;
	if (v < 0)
		return 0;
	if (v > (int64_t)TRK_CODE_FCW_MAX)
		return TRK_CODE_FCW_MAX;
	return (uint32_t)v;
}

uint64_t trk_code_phase_advance(uint64_t phase_q32, uint32_t n_samples, uint32_t fcw)
{
	/* n * fcw can reach 2^64: split n into 16-bit halves and reduce mod the period (< 2^41). */
	uint64_t hi = ((uint64_t)(n_samples >> 16) * fcw) % TRK_CODE_PERIOD_Q32; /* < 2^41 */
	hi = (hi << 16) % TRK_CODE_PERIOD_Q32;                                    /* < 2^57 before mod */
	uint64_t lo = (uint64_t)(n_samples & 0xFFFFu) * fcw;                      /* < 2^48 */
	return (phase_q32 % TRK_CODE_PERIOD_Q32 + hi + lo) % TRK_CODE_PERIOD_Q32;
}
