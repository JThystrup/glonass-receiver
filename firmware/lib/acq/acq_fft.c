/*
 * int16 radix-2 decimation-in-time FFT with a fixed per-stage scaling schedule.
 * Mirrors glonass.acquire_fw_model.fft16 exactly:
 *   - bit-reversal permutation of the input, then log2(N) stages;
 *   - twiddle multiply in Q15 (W_k = round(32767 e^{-2 pi j k/N})), round half up (+2^14, >>15);
 *   - stage s halves both butterfly outputs with round half up when bit s of the shift
 *     mask is set (5 of 10 stages for N = 1024: the noise standard deviation is unchanged
 *     end to end, see ACQUISITION_DESIGN.md "Fixed-point scaling");
 *   - every store wraps to int16 (two's complement).
 * The inverse transform uses conjugate twiddles and the same schedule (no 1/N).
 *
 * Bounds: |b| <= 32768, |w| <= 32767 -> |br*wr - bi*wi| <= 2^31 - 65536, so the int32
 * products cannot overflow even at the int16 extremes.
 */
#include "acq_tables.h"

static inline int16_t acq_wrap16(int32_t x)
{
    return (int16_t)(uint16_t)x;
}

void acq_fft16(int16_t *re, int16_t *im, int inverse)
{
    const uint32_t mask = inverse ? ACQ_TAB_IFFT_SHIFT_MASK : ACQ_TAB_FFT_SHIFT_MASK;
    uint32_t i, j, s;

    /* bit reversal */
    j = 0;
    for (i = 1; i < ACQ_N; i++) {
        uint32_t bit = ACQ_N >> 1;
        while (j & bit) {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if (i < j) {
            int16_t t = re[i]; re[i] = re[j]; re[j] = t;
            t = im[i]; im[i] = im[j]; im[j] = t;
        }
    }

    for (s = 0; s < ACQ_LOG2N; s++) {
        const uint32_t half = 1u << s;
        const uint32_t stride = ACQ_N >> (s + 1);
        const int32_t sh = (int32_t)((mask >> s) & 1u);
        uint32_t base;
        for (base = 0; base < ACQ_N; base += 2 * half) {
            int16_t *ar = re + base, *ai = im + base;
            int16_t *br = ar + half, *bi = ai + half;
            const int16_t (*w)[2] = acq_twiddle;
            for (i = 0; i < half; i++, w += stride) {
                int32_t wr = (*w)[0];
                int32_t wi = inverse ? -(int32_t)(*w)[1] : (int32_t)(*w)[1];
                int32_t xr = br[i], xi = bi[i];
                int32_t tr = (xr * wr - xi * wi + 16384) >> 15;
                int32_t ti = (xr * wi + xi * wr + 16384) >> 15;
                int32_t yr = ar[i], yi = ai[i];
                ar[i] = acq_wrap16((yr + tr + sh) >> sh);
                ai[i] = acq_wrap16((yi + ti + sh) >> sh);
                br[i] = acq_wrap16((yr - tr + sh) >> sh);
                bi[i] = acq_wrap16((yi - ti + sh) >> sh);
            }
        }
    }
}
