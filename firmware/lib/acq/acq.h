/*
 * GLONASS L1OF acquisition for the VexRiscv soft CPU (rv32im, no FPU).
 *
 * Bit-exact C99 implementation of glonass/acquire_fw_model.py: an int16 FFT search
 * over code phase, per Doppler bin, on 1 ms blocks decimated from a 2-bit snapshot to
 * ACQ_N bins per millisecond. The design, its numbers and the reasons for them are in
 * docs/reference/ACQUISITION_DESIGN.md. The Python model is the specification;
 * tests/test_fw_acq.py checks this code against it word for word.
 *
 * Freestanding: no libc calls, no malloc, no floating point, no doubles. Every buffer is
 * supplied by the caller (firmware decides how many blocks it can afford: 2 KiB each).
 * int32 shifts of negative values are arithmetic (gcc); see ACQ_STATIC_ASSERT below.
 *
 * Absolute-grid convention. One code period is exactly 19200 samples at 19.2 MSPS.
 * Sample g of the ADC stream falls into decimation bin ((g mod 19200) * N) / 19200,
 * stored at array position (bin mod N). A correlation lag m therefore means "the received
 * code phase at any sample g with g mod 19200 == 0 is ((N - m) mod N) * 511 / N chips";
 * acq_result_t.ref_sample names one such g (block 0's millisecond boundary) so that the
 * caller can propagate the phase to a correlator LOAD with acq_propagate_code_phase().
 */
#ifndef ACQ_H
#define ACQ_H

#include <stdint.h>

#ifndef ACQ_LOG2N
#define ACQ_LOG2N 10 /* 1024 bins/ms = 2.0 bins per chip; 11 -> 2048 (4/chip), twice the time */
#endif
#define ACQ_N (1 << ACQ_LOG2N)
#define ACQ_SAMPLES_PER_MS 19200u
#define ACQ_CODE_CHIPS 511
#define ACQ_MAX_BLOCKS 15   /* |corr|^2 >> 3 <= 2^28 per block: 15 blocks < 2^32 */
#define ACQ_POW_SHIFT 3
#define ACQ_MAX_DOPPLER_BINS 64
#define ACQ_ROT_PHASE_BITS 6
#define ACQ_DEFAULT_THRESHOLD_Q8 640 /* peak/second >= 2.5, the glonass.acquire rule */
#define ACQ_CODE_FCW_NOMINAL 114308765u /* correlator code FCW for 511.000 kchip/s */

/* One millisecond of one channel's baseband on the absolute grid (int8 bin sums). */
typedef struct {
    int8_t re[ACQ_N];
    int8_t im[ACQ_N];
    uint16_t b_start;  /* array position of the earliest bin (time order starts here) */
    int64_t t_offset;  /* this block's grid origin minus ref_sample, in samples */
} acq_block_t;

/* Per-Doppler-bin summary of the accumulated power array. */
typedef struct {
    int32_t fd_hz;
    uint32_t peak;
    uint32_t pm, pp;     /* power at peak-1 and peak+1 (circular), for interpolation */
    uint32_t second;     /* largest power outside the +/-guard around the peak */
    uint64_t sum_out;    /* power sum outside the guard */
    uint16_t idx;
} acq_bin_t;

/* Scratch for one channel search: 8 KiB + 1 KiB (N = 1024). */
typedef struct {
    int16_t re[ACQ_N];
    int16_t im[ACQ_N];
    uint32_t pw[ACQ_N];
    acq_bin_t bins[ACQ_MAX_DOPPLER_BINS];
} acq_work_t;

typedef struct {
    int8_t k;
    uint8_t detected;      /* metric_q8 >= threshold (peak / second peak) */
    uint8_t detected_ptm;  /* ptm_q8 >= acq_ptm_threshold_q8[n_blocks] (CFAR, non-saturating) */
    uint8_t n_blocks;
    uint16_t n_bins;
    uint16_t peak_idx;
    int32_t metric_q8;
    int32_t ptm_q8;
    int32_t doppler_hz;        /* bin centre */
    int32_t doppler_fine_hz;   /* amplitude-parabola interpolation across bins */
    uint32_t code_phase_q16;   /* chips * 2^16 at ref_sample, peak bin only */
    uint32_t code_phase_fine_q16;
    int32_t cn0_x10;           /* 0.1 dB-Hz; -9999 when undefined */
    uint32_t input_power;      /* sum(re^2 + im^2) of block 0: dead-input / AGC check */
    uint64_t ref_sample;
} acq_result_t;

extern const int32_t acq_ptm_threshold_q8[ACQ_MAX_BLOCKS + 1];

/* Mix channel k to baseband and box-decimate the FW-7 packed snapshot (two samples per
 * byte, sample 2i in bits [3:0]) whose first sample has absolute index start_sample.
 * Appends whole blocks to blocks[n_have ..] up to max_blocks in total and returns the new
 * count. When n_have == 0, *ref_sample is set to block 0's millisecond boundary; later
 * snapshots pass it back in unchanged. Only bins fully inside the snapshot are used, so a
 * snapshot of 3 ms + 38 samples always yields 3 blocks (exactly 3 ms may yield 2). */
int acq_decimate(const uint8_t *packed, uint32_t n_samples, uint64_t start_sample, int k,
                 acq_block_t *blocks, int n_have, int max_blocks, uint64_t *ref_sample);

/* Search fd_min .. fd_max (inclusive, integers, exact multiples of step) for channel k.
 * Returns 0, or -1 on a bad argument (no blocks, too many blocks or bins, bad step). */
int acq_search(const acq_block_t *blocks, int n_blocks, uint64_t ref_sample, int k,
               int32_t fd_min_hz, int32_t fd_max_hz, int32_t step_hz, int32_t threshold_q8,
               acq_work_t *w, acq_result_t *r);

/* Building blocks, exported for the bit-exact host tests. */
void acq_fft16(int16_t *re, int16_t *im, int inverse);
void acq_rotate_block(const acq_block_t *b, uint32_t dphi, int16_t *re, int16_t *im);
void acq_multiply_code_spectrum(int16_t *re, int16_t *im);
uint32_t acq_rotation_phase_step(int32_t fd_hz);
int32_t acq_code_doppler_shift_bins(int32_t fd_hz, int64_t t_offset, int k);
void acq_correlate_bin(const acq_block_t *blocks, int n_blocks, int k, int32_t fd_hz,
                       acq_work_t *w); /* result in w->pw */
void acq_summarize_bin(const uint32_t *pw, int32_t fd_hz, acq_bin_t *out);
void acq_finish(const acq_bin_t *bins, int n_bins, const acq_block_t *blocks, int n_blocks,
                int k, int32_t threshold_q8, acq_result_t *r);
int32_t acq_interp3_amp_q8(uint32_t pm, uint32_t p0, uint32_t pp);
uint32_t acq_isqrt(uint32_t x);
int32_t acq_ratio_db_x10(uint64_t num, uint64_t den);
uint32_t acq_code_phase_q16_from_lag(int32_t lag_q8);

/* Handoff to the correlator (glonass.correlator_model word conventions). */
uint32_t acq_carrier_fcw(int32_t f_hz);              /* round(f * 2^32 / 19.2e6) */
uint32_t acq_code_fcw(int k, int32_t fd_hz);         /* nominal + round(nominal * fd / f_k) */
int32_t acq_channel_hz(int k);                       /* f_k = 1602e6 + k * 562500 */
void acq_propagate_code_phase(uint32_t phase_q16, uint64_t ref_sample, uint64_t target_sample,
                              int k, int32_t fd_hz, uint32_t *chip, uint32_t *frac);

#define ACQ_STATIC_ASSERT(cond, name) typedef char acq_static_assert_##name[(cond) ? 1 : -1]
ACQ_STATIC_ASSERT(((-1) >> 1) == -1, arithmetic_shift);
ACQ_STATIC_ASSERT(sizeof(acq_block_t) >= 2 * ACQ_N + 10, block_layout);

#endif /* ACQ_H */
