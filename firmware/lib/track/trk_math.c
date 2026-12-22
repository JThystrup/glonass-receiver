/* trk_math.c -- see trk_math.h. */
#include "trk_math.h"

TRK_HOT int trk_bitlen32(uint32_t v)
{
	int n = (v > 0xFFFFu) << 4;
	v >>= n;
	int s = (v > 0xFFu) << 3;
	v >>= s;
	n |= s;
	s = (v > 0xFu) << 2;
	v >>= s;
	n |= s;
	s = (v > 0x3u) << 1;
	v >>= s;
	n |= s;
	return n + (int)(v > 1) + (int)(v > 0);
}

TRK_HOT int trk_bitlen64(uint64_t v)
{
	uint32_t hi = (uint32_t)(v >> 32);
	return hi ? 32 + trk_bitlen32(hi) : trk_bitlen32((uint32_t)v);
}

TRK_COLD uint32_t trk_popcount32(uint32_t v) /* time-mark check and string completion only */
{
	v = v - ((v >> 1) & 0x55555555u);
	v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
	v = (v + (v >> 4)) & 0x0F0F0F0Fu;
	return (v * 0x01010101u) >> 24;
}

TRK_HOT uint32_t trk_isqrt32(uint32_t v)
{
	uint32_t r;
	int b;
	if (v < 4)
		return v > 0;
	b = trk_bitlen32(v); /* 3..32: sqrt(v) in [2^((b-1)/2), 2^(b/2)) */
	r = UINT32_C(1) << ((b + 1) >> 1);
	if (b & 1)
		r = (r >> 1) + (r >> 3); /* odd b: root in [x, 1.414 x), x = 2^((b-1)/2); seed 1.25 x */
	else
		r -= r >> 3; /* even b: root in [0.707 x, x), x = 2^(b/2); seed 0.875 x */
	/* |r/sqrt(v) - 1| <= 0.25 -> 0.025 -> 3.1e-4 -> 4.7e-8 (Newton from either side converges
	 * quadratically: e' = e^2 / (2 (1 + e))); each integer step truncates by < 1. */
	r = (r + v / r) >> 1;
	r = (r + v / r) >> 1;
	r = (r + v / r) >> 1;
	if (r > 0xFFFFu)
		r = 0xFFFFu;
	while (r * r > v) /* at most two iterations (|r - sqrt(v)| < 2 after the three steps) */
		r--;
	while (r < 0xFFFFu && (r + 1) * (r + 1) <= v)
		r++;
	return r;
}

TRK_COLD uint32_t trk_isqrt64(uint64_t v)
{
	if (v < (UINT64_C(1) << 32))
		return trk_isqrt32((uint32_t)v);
	int s = trk_bitlen64(v) - 32; /* 1..32 */
	s = (s + 1) & ~1;             /* even, so the root shifts back by s/2 exactly */
	return trk_isqrt32(trk_ushr64_32(v, s)) << (s >> 1);
}

/* atan(x) ~= x * (C1 + x^2 (C3 + x^2 (C5 + x^2 (C7 + x^2 (C9 + x^2 C11))))) on [0, 1], Q29.
 * Coefficients: 0.99997725 -0.3326236 0.19354541 -0.11643954 0.05266192 -0.01172497
 * (max error 1.7e-6 rad; least-squares/Remez fit checked numerically against numpy.arctan). */
#define ATAN_C1 INT32_C(536858699)
#define ATAN_C3 INT32_C(-178575935)
#define ATAN_C5 INT32_C(103908899)
#define ATAN_C7 INT32_C(-62513004)
#define ATAN_C9 INT32_C(28272654)
#define ATAN_C11 INT32_C(-6294793)

/* atan(num/den) for 0 <= num <= den, den > 0.  The ratio is a Q16 word r < 2^16 (num == den
 * returns pi/4 exactly), x^2 = r^2 is Q32 in a uint32, and every Horner step is one mulhsu:
 * (p_q29 * x2_q32) >> 32 = Q29. */
static inline __attribute__((always_inline)) int32_t atan_unit(uint32_t num, uint32_t den)
{
	int bl = trk_bitlen32(den);
	if (bl > 15) { /* bring den into [2^14, 2^15] so num << 16 fits in 32 bits (rounded) */
		int s = bl - 15;
		uint32_t half = UINT32_C(1) << (s - 1);
		den = (den + half) >> s;
		num = (num + half) >> s;
	}
	if (num >= den)
		return TRK_PI_4_Q29;
	uint32_t r16 = (num << 16) / den; /* ratio in Q16, 0..65535 */
	uint32_t x2 = r16 * r16;          /* Q32 */
	int32_t p = ATAN_C11;
	p = ATAN_C9 + trk_mulhsu(p, x2);
	p = ATAN_C7 + trk_mulhsu(p, x2);
	p = ATAN_C5 + trk_mulhsu(p, x2);
	p = ATAN_C3 + trk_mulhsu(p, x2);
	p = ATAN_C1 + trk_mulhsu(p, x2);
	return trk_mulhsu(p, r16 << 16); /* Q29 * Q32 >> 32 */
}

TRK_HOT int32_t trk_atan_q29(int32_t y, int32_t x)
{
	uint32_t ax = (uint32_t)(x < 0 ? -x : x);
	uint32_t ay = (uint32_t)(y < 0 ? -y : y);
	int swap = ay > ax; /* one call site for the (inlined) polynomial */
	int32_t a;
	if ((ax | ay) == 0)
		return 0;
	a = atan_unit(swap ? ax : ay, swap ? ay : ax);
	if (swap)
		a = TRK_PI_2_Q29 - a;
	return ((x < 0) != (y < 0)) ? -a : a;
}

/* Not TRK_COLD: nothing in the epoch path calls it (the FLL scales to 14 bits), and in the firmware a
 * plain function is dropped by --gc-sections -- in the shared .ramtext.trk_cold section it sat in
 * block RAM unused (244 B). */
int32_t trk_atan_q29_64(int64_t y, int64_t x)
{
	uint64_t ax = (uint64_t)(x < 0 ? -x : x);
	uint64_t ay = (uint64_t)(y < 0 ? -y : y);
	uint64_t m = ax > ay ? ax : ay;
	int bl = trk_bitlen64(m);
	if (bl > 31) {
		int s = bl - 31; /* arithmetic: keeps the sign, magnitude < 2^31 */
		return trk_atan_q29(trk_shr64_32(y, s), trk_shr64_32(x, s));
	}
	return trk_atan_q29((int32_t)y, (int32_t)x);
}

TRK_HOT int32_t trk_ratio_q15(int64_t num, int64_t den)
{
	int32_t n, d;
	if (den <= 0)
		return 0;
	int bl = trk_bitlen64((uint64_t)den);
	if (bl > 15) {
		int s = bl - 15;
		d = trk_shr64_32(den, s);
		n = trk_shr64_32(num, s);
	} else {
		d = (int32_t)den;
		n = (int32_t)num;
	}
	if (d == 0)
		return 0;
	return (n * 32768) / d; /* |n| <= d + 1 < 2^15 */
}

/* log2(1 + t) ~= t (L1 + t (L2 + t (L3 + t L4))) on [0, 1), Q30:
 * 1.4390143 -0.67994172 0.32559158 -0.08476647 (max error 1.0e-4 = 3e-4 dB).  Horner with
 * mulhsu steps on t as a Q32 word: (p_q30 * t_q32) >> 32 = Q30. */
#define LOG_L1 INT32_C(1545129842)
#define LOG_L2 INT32_C(-730081863)
#define LOG_L3 INT32_C(349601297)
#define LOG_L4 INT32_C(-91017305)

TRK_COLD int32_t trk_log2_q16(uint64_t v)
{
	if (v == 0)
		return 0;
	int bl = trk_bitlen64(v);
	uint32_t m = bl > 31 ? trk_ushr64_32(v, bl - 31) : (uint32_t)v << (31 - bl); /* [2^30, 2^31) */
	uint32_t t = (m - (UINT32_C(1) << 30)) << 2;                                  /* Q32 in [0, 1) */
	int32_t p = LOG_L4;
	p = LOG_L3 + trk_mulhsu(p, t);
	p = LOG_L2 + trk_mulhsu(p, t);
	p = LOG_L1 + trk_mulhsu(p, t);
	int32_t frac = trk_mulhsu(p, t); /* Q30, 0..1 */
	return ((bl - 1) << 16) + (frac >> 14);
}
