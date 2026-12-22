/* trk_math.h -- integer primitives for the per-epoch tracking path (no floating point).
 *
 * Number formats used throughout firmware/lib/track (see README.md):
 *   Q29   int32_t, 1.0 = 2^29.  Used for angles in radians (|angle| <= pi fits: pi*2^29 = 1.69e9 <
 *         2^31) and for code-phase errors in chips (|e| <= 1).
 *   Q16   int32_t gains, 1.0 = 2^16 (loop gains in NCO-LSB per rad or per chip).
 *   Q15   ratios in [-1, 1] (lock-detector outputs).
 *
 * Every routine here compiles to plain rv32im with no libgcc helper: the only divisions are 32-bit
 * (one hardware `div`/`divu` each), 64-bit values appear only as products of two 32-bit operands
 * or as accumulators, high words of products come from `mulh`/`mulhsu` (trk_mulh*), and shifts
 * of 64-bit values by a variable amount go through trk_shr64* (two 32-bit shifts), never through
 * __ashrdi3/__lshrdi3/__ashldi3 -- those would sit in flash on the target and cost a 500+ cycle
 * I-cache miss per call.  Right shifts of negative values rely on the arithmetic shift GCC
 * guarantees (the code is compiled with -fwrapv).
 *
 * Code placement: TRK_HOT marks the functions of the per-epoch path (section .ramtext.trk_hot,
 * to be linked contiguously into block RAM: together they are < 4 KiB, so they never evict each
 * other from the 4 KiB direct-mapped I-cache); TRK_COLD marks the rarely run parts (C/N0 block
 * close, false-lock test, probe, string decode, state changes) that must not be inlined into
 * the hot path.  Both default to plain section attributes and can be overridden by the build.
 */
#ifndef TRK_MATH_H
#define TRK_MATH_H

#include <stdint.h>

#ifndef TRK_HOT
#define TRK_HOT __attribute__((section(".ramtext.trk_hot")))
#endif
#ifndef TRK_COLD
#define TRK_COLD __attribute__((noinline, cold, section(".ramtext.trk_cold")))
#endif

#define TRK_Q29 29
#define TRK_ONE_Q29 (INT32_C(1) << TRK_Q29)
#define TRK_PI_4_Q29 INT32_C(421657428)  /* round(pi/4 * 2^29) */
#define TRK_PI_2_Q29 INT32_C(843314857)  /* round(pi/2 * 2^29) */
#define TRK_PI_Q29 INT32_C(1686629713)   /* round(pi * 2^29) */

/* floor(log2 v) + 1, 0 for v == 0 (branchless binary search: rv32im has no clz).  Out of line:
 * one copy (60 B) in the hot section instead of ~10 inlined copies. */
int trk_bitlen32(uint32_t v);
int trk_bitlen64(uint64_t v);

uint32_t trk_popcount32(uint32_t v);

/* High word of a 32 x 32 -> 64 product: one `mulh` / `mulhsu` on rv32im.  (a * b) >> 32 is the
 * Horner step for Q29 * Q32 -> Q29 polynomials. */
static inline __attribute__((always_inline)) int32_t trk_mulh(int32_t a, int32_t b)
{
	return (int32_t)(((int64_t)a * (int64_t)b) >> 32);
}
static inline __attribute__((always_inline)) int32_t trk_mulhsu(int32_t a, uint32_t b)
{
	return (int32_t)(((int64_t)a * (int64_t)b) >> 32);
}

/* (int32_t)(v >> s) for 0 <= s <= 63 without libgcc (the caller knows the result fits). */
static inline __attribute__((always_inline)) int32_t trk_shr64_32(int64_t v, int s)
{
	uint32_t lo = (uint32_t)v;
	int32_t hi = (int32_t)(v >> 32);
	if (s >= 32)
		return hi >> (s - 32);
	if (s == 0)
		return (int32_t)lo;
	return (int32_t)((lo >> s) | ((uint32_t)hi << (32 - s)));
}
static inline __attribute__((always_inline)) uint32_t trk_ushr64_32(uint64_t v, int s)
{
	uint32_t lo = (uint32_t)v, hi = (uint32_t)(v >> 32);
	if (s >= 32)
		return hi >> (s - 32);
	if (s == 0)
		return lo;
	return (lo >> s) | (hi << (32 - s));
}
/* Full-width v >> s (arithmetic) and v << s for 0 <= s <= 63, without libgcc. */
static inline __attribute__((always_inline)) int64_t trk_shr64(int64_t v, int s)
{
	uint32_t lo = (uint32_t)v;
	int32_t hi = (int32_t)(v >> 32);
	if (s == 0)
		return v;
	if (s >= 32)
		return (int64_t)(hi >> (s - 32));
	/* assembled through uint64_t: shifting a negative int64_t left is undefined in C99 */
	return (int64_t)(((uint64_t)(uint32_t)(hi >> s) << 32) |
	                 (uint64_t)((lo >> s) | ((uint32_t)hi << (32 - s))));
}
static inline __attribute__((always_inline)) int64_t trk_shl64(int64_t v, int s)
{
	uint32_t lo = (uint32_t)v, hi = (uint32_t)((uint64_t)v >> 32);
	if (s == 0)
		return v;
	if (s >= 32)
		return (int64_t)((uint64_t)(lo << (s - 32)) << 32);
	return (int64_t)(((uint64_t)((hi << s) | (lo >> (32 - s))) << 32) | (uint64_t)(lo << s));
}

/* Shift that brings a magnitude below 2^bits: max(bitlen(maxabs) - bits, 0).  The hot path
 * scales the four operands of a discriminator by one shared shift (from the OR of their
 * magnitudes, whose bit length is that of the maximum) so that products and sums fit 32 bits:
 * a ratio of two such quantities is unchanged up to the 2^-bits quantisation. */
static inline __attribute__((always_inline)) uint32_t trk_abs32(int32_t v)
{
	return (uint32_t)(v < 0 ? -v : v);
}
static inline __attribute__((always_inline)) int trk_shift_to_bits(uint32_t maxabs, int bits)
{
	int s = trk_bitlen32(maxabs) - bits;
	return s < 0 ? 0 : s;
}

/* floor(sqrt(v)), exact: seed within +-25 % of the root from the bit length (sqrt(v) lies in
 * [2^((b-1)/2), 2^(b/2)) for bit length b), three Newton steps with the hardware divider
 * (relative error 0.25 -> 0.025 -> 3.1e-4 -> 4.7e-8, plus < 1 LSB of integer truncation per
 * step), then a +-1 fix-up that runs at most two iterations.  The 64-bit version is exact below
 * 2^32 and has relative error <= 2^-16 above (it shifts the argument down to 32 bits by an even
 * amount, roots, and shifts back; cold: used by the C/N0 block close only). */
uint32_t trk_isqrt32(uint32_t v);
uint32_t trk_isqrt64(uint64_t v);

/* Two-quadrant atan(y/x) in Q29 radians, result in [-pi/2, pi/2]: sign(x*y) * atan(|y|/|x|),
 * +-pi/2 for x == 0 (sign of y), 0 for x == y == 0.  Odd minimax polynomial of order 11 on [0, 1]
 * after octant reduction (Horner in Q29 with mulhsu steps); max error 1.7e-6 rad plus the 2^-16
 * ratio quantisation (1.5e-5 rad).  Accepts any int32_t except INT32_MIN.  The 64-bit form first
 * shifts both arguments down to 32 bits (same relative precision); it is not on the epoch path
 * (the FLL scales its prompts to 14 bits and uses the 32-bit form). */
int32_t trk_atan_q29(int32_t y, int32_t x);
int32_t trk_atan_q29_64(int64_t y, int64_t x);

/* num/den in Q15 for |num| <= den, den > 0 (den == 0 returns 0).  Shifts both down to 15 bits
 * first, so one 32-bit signed division does the work; error <= 2^-15 + 2^-14 (from the shift). */
int32_t trk_ratio_q15(int64_t num, int64_t den);

/* log2(v) in Q16 for v > 0 (v == 0 returns 0).  Integer part exact, fractional part from an
 * order-4 polynomial in the Q30 mantissa (max error 1.0e-4, i.e. 3e-4 dB).  Cold (C/N0 only). */
int32_t trk_log2_q16(uint64_t v);

/* round(num / den) for den > 0, both int64_t, |num| + den/2 must not overflow.  Slow path only
 * (64-bit division = libgcc __divdi3). */
static inline int64_t trk_div_round(int64_t num, int64_t den)
{
	return num >= 0 ? (num + den / 2) / den : -((-num + den / 2) / den);
}

#endif
