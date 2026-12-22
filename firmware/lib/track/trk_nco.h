/* trk_nco.h -- NCO word arithmetic in the exact fixed-point formats of glonass/correlator_model.py.
 *
 *   carrier FCW   u32   f * 2^32 / fs, two's-complement wrap for negative f     (carrier_fcw())
 *   code FCW      u32   chip_rate * 2^32 / fs, committed value clamped to
 *                       [CODE_FCW_MIN = 511 * 2^17, 2^32 - 1]                      (code_fcw())
 *   code phase    u64   chips * 2^32 in [0, 511 * 2^32): chip = >> 32, frac = low 32 bits
 *                                                                              (code_phase_words())
 *   half spacing  u32   (d / 2) * 2^32 chips                                  (half_spacing_word())
 *
 * All conversions are exact integer arithmetic on integer Hz / milli-Hz inputs (no float), so the
 * words are reproducible on the host and on the target.  Frequencies are split into an integer-Hz
 * IF part and a milli-Hz Doppler part because f * 2^32 * 1000 does not fit in 64 bits for a 4 MHz
 * IF; each part is rounded separately, so the sum can differ from round(f_total * 2^32 / fs) by
 * one LSB (4.5 mHz), which the loops absorb.
 */
#ifndef TRK_NCO_H
#define TRK_NCO_H

#include <stdint.h>

#include "trk_math.h" /* TRK_HOT */

#define TRK_CODE_CHIPS 511u
#define TRK_CODE_RATE_HZ 511000u
#define TRK_CODE_PERIOD_Q32 ((uint64_t)TRK_CODE_CHIPS << 32)
#define TRK_CODE_FCW_MIN (TRK_CODE_CHIPS << 17) /* 66_977_792: <= 32768 samples per epoch */
#define TRK_CODE_FCW_MAX UINT32_C(0xFFFFFFFF)
#define TRK_MAX_DUMP_EPOCHS 10u

#define TRK_L1_BASE_HZ UINT32_C(1602000000)
#define TRK_L1_SPACING_HZ UINT32_C(562500)

/* Carrier frequency f_k of FDMA channel k (-7..6) in Hz. */
static inline uint32_t trk_channel_hz(int k)
{
	return TRK_L1_BASE_HZ + (uint32_t)((int32_t)k * (int32_t)TRK_L1_SPACING_HZ);
}

/* round(f_hz * 2^32 / fs) as a signed number of NCO LSB (|f_hz| < fs/2). */
int32_t trk_fcw_from_hz(int32_t f_hz, uint32_t fs_hz);
/* round(f_mhz * 2^32 / (1000 fs)) for a milli-Hz frequency (|f_mhz| <= 2^31). */
int32_t trk_fcw_from_mhz(int32_t f_mhz, uint32_t fs_hz);
/* Inverse: signed NCO LSB -> milli-Hz (rounded). */
int32_t trk_fcw_to_mhz(int32_t fcw, uint32_t fs_hz);

/* Nominal code FCW (511 kHz) in Q8: (511000 << 40) / fs computed without overflow. */
int64_t trk_code_nominal_q8(uint32_t fs_hz);
/* Carrier-aiding factor round(511000 * 2^32 / f_k): code FCW LSB per carrier FCW LSB, Q32. */
uint32_t trk_code_aid_q32(uint32_t f_k_hz);
/* Code FCW for Doppler `dopp_fcw` (carrier NCO LSB) plus a rate correction in Q8 code-FCW units:
 * round(nominal_q8 + dopp * aid / 2^24 + corr_q8) clamped to [0, 2^32 - 1]. */
uint32_t trk_code_fcw_for(int64_t nominal_q8, uint32_t aid_q32, int32_t dopp_fcw, int64_t corr_q8);

/* Code phase advanced by n samples at code FCW `fcw`: (phase + n * fcw) mod (511 * 2^32). */
uint64_t trk_code_phase_advance(uint64_t phase_q32, uint32_t n_samples, uint32_t fcw);
/* Split a code phase into the LOAD words (chip 0..510, frac). */
static inline void trk_code_phase_split(uint64_t phase_q32, uint32_t *chip, uint32_t *frac)
{
	phase_q32 %= TRK_CODE_PERIOD_Q32;
	*chip = (uint32_t)(phase_q32 >> 32);
	*frac = (uint32_t)phase_q32;
}
/* Early-late spacing d (chips, in 2^-16 units) -> half-spacing word round(d/2 * 2^32). */
static inline uint32_t trk_half_spacing_word(uint32_t d_q16)
{
	return (uint32_t)(((uint64_t)d_q16 << 15)); /* d/2 * 2^32 = d_q16 * 2^15 */
}

static inline uint32_t trk_clamp_code_fcw(uint32_t fcw)
{
	return fcw < TRK_CODE_FCW_MIN ? TRK_CODE_FCW_MIN : fcw;
}

#endif
