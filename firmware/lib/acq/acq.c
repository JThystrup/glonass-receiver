/*
 * Acquisition: decimation, per-Doppler-bin correlation, statistics, handoff.
 * Bit-exact mirror of glonass/acquire_fw_model.py (see acq.h and ACQUISITION_DESIGN.md).
 */
#include "acq_tables.h"

/* gammaincinv(M, 1 - 1e-8) / M in Q8, M = 1..15 (index 0 unused). */
const int32_t acq_ptm_threshold_q8[ACQ_MAX_BLOCKS + 1] = {
    0, 4716, 2757, 2063, 1701, 1476, 1321, 1207, 1120, 1050, 993, 946, 905, 871, 840, 813,
};

/* round(num / den), halves away from zero, den > 0 */
static int64_t acq_div_round64(int64_t num, int64_t den)
{
    if (num >= 0)
        return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}

static int32_t acq_div_round32(int32_t num, int32_t den)
{
    if (num >= 0)
        return (num + den / 2) / den;
    return -((-num + den / 2) / den);
}

int32_t acq_channel_hz(int k)
{
    return 1602000000 + k * 562500;
}

uint32_t acq_carrier_fcw(int32_t f_hz)
{
    return (uint32_t)acq_div_round64((int64_t)f_hz << 32, 19200000);
}

uint32_t acq_code_fcw(int k, int32_t fd_hz)
{
    int64_t num = (int64_t)ACQ_CODE_FCW_NOMINAL * fd_hz;
    return ACQ_CODE_FCW_NOMINAL + (uint32_t)(int32_t)acq_div_round64(num, acq_channel_hz(k));
}

/* ---------------------------------------------------------------------------------
 * Decimation
 * ------------------------------------------------------------------------------- */
static inline uint32_t acq_bin_start(uint32_t b)
{
    return (b * ACQ_SAMPLES_PER_MS + ACQ_N - 1) >> ACQ_LOG2N;
}

static inline int8_t acq_sat8(int32_t v)
{
    return (int8_t)(v > 127 ? 127 : (v < -128 ? -128 : v));
}

int acq_decimate(const uint8_t *packed, uint32_t n_samples, uint64_t start_sample, int k,
                 acq_block_t *blocks, int n_have, int max_blocks, uint64_t *ref_sample)
{
    /* g mod 19200 from the 64-bit index: 2^32 mod 19200 == 4096 */
    uint32_t lo = (uint32_t)start_sample, hi = (uint32_t)(start_sample >> 32);
    uint32_t r0 = (uint32_t)(((uint64_t)lo + 4096ull * hi) % ACQ_SAMPLES_PER_MS);
    uint64_t g_ref = start_sample - r0;
    uint32_t b0, b_end, n_full, r_end, s, b;
    int n_blocks, j;
    uint32_t fcw, ph;
    const uint8_t *bp;

    if (n_have == 0)
        *ref_sample = g_ref;
    if (n_have >= max_blocks)
        return n_have;

    b0 = (uint32_t)(((uint64_t)r0 * ACQ_N) / ACQ_SAMPLES_PER_MS);
    if (acq_bin_start(b0) < r0)
        b0++;
    r_end = r0 + n_samples;
    b_end = (uint32_t)(((uint64_t)r_end * ACQ_N) / ACQ_SAMPLES_PER_MS);
    n_full = b_end - b0;
    n_blocks = (int)(n_full / ACQ_N);
    if (n_blocks > max_blocks - n_have)
        n_blocks = max_blocks - n_have;
    if (n_blocks <= 0)
        return n_have;

    fcw = acq_carrier_fcw(k * 562500);
    s = acq_bin_start(b0);                        /* grid offset of the first used sample */
    ph = fcw * (lo + (s - r0));                   /* (fcw * g) mod 2^32 at that sample */
    bp = packed;
    for (j = 0; j < n_blocks; j++) {
        acq_block_t *blk = &blocks[n_have + j];
        uint32_t bs = b0 + (uint32_t)j * ACQ_N;
        blk->b_start = (uint16_t)(bs & (ACQ_N - 1));
        blk->t_offset = (int64_t)(g_ref - *ref_sample) + (int64_t)(bs >> ACQ_LOG2N) * ACQ_SAMPLES_PER_MS;
        for (b = bs; b < bs + ACQ_N; b++) {
            uint32_t s_end = acq_bin_start(b + 1);
            int32_t si = 0, sq = 0;
            for (; s < s_end; s++) {
                uint32_t i = s - r0;
                uint32_t nib = (bp[i >> 1] >> ((i & 1) << 2)) & 0xF;
                uint32_t addr = ((ph >> 28) << 4) | nib;
                si += acq_mixer_rom[addr][0];
                sq += acq_mixer_rom[addr][1];
                ph += fcw;
            }
#if ACQ_TAB_BLK_SHIFT > 0
            si = (si + (1 << (ACQ_TAB_BLK_SHIFT - 1))) >> ACQ_TAB_BLK_SHIFT;
            sq = (sq + (1 << (ACQ_TAB_BLK_SHIFT - 1))) >> ACQ_TAB_BLK_SHIFT;
#endif
            blk->re[b & (ACQ_N - 1)] = acq_sat8(si);
            blk->im[b & (ACQ_N - 1)] = acq_sat8(sq);
        }
    }
    return n_have + n_blocks;
}

/* ---------------------------------------------------------------------------------
 * Per-Doppler-bin correlation
 * ------------------------------------------------------------------------------- */
uint32_t acq_rotation_phase_step(int32_t fd_hz)
{
    return (uint32_t)acq_div_round64((int64_t)fd_hz << 32, 1000 * (int64_t)ACQ_N);
}

void acq_rotate_block(const acq_block_t *b, uint32_t dphi, int16_t *re, int16_t *im)
{
    uint32_t ph = 0;
    uint32_t p = b->b_start;
    uint32_t i;
    for (i = 0; i < ACQ_N; i++) {
        uint32_t idx = ph >> (32 - ACQ_ROT_PHASE_BITS);
        int32_t c = acq_rot_lut[idx][0], s = acq_rot_lut[idx][1];
        int32_t vr = b->re[p], vi = b->im[p];
        re[p] = (int16_t)(vr * c + vi * s);
        im[p] = (int16_t)(vi * c - vr * s);
        ph += dphi;
        p = (p + 1) & (ACQ_N - 1);
    }
}

void acq_multiply_code_spectrum(int16_t *re, int16_t *im)
{
    const int32_t rnd = 1 << (ACQ_TAB_MUL_SHIFT - 1);
    uint32_t i;
    for (i = 0; i < ACQ_N; i++) {
        int32_t xr = re[i], xi = im[i];
        int32_t cr = acq_code_spec[i][0], ci = acq_code_spec[i][1];
        re[i] = (int16_t)(uint16_t)((xr * cr - xi * ci + rnd) >> ACQ_TAB_MUL_SHIFT);
        im[i] = (int16_t)(uint16_t)((xr * ci + xi * cr + rnd) >> ACQ_TAB_MUL_SHIFT);
    }
}

int32_t acq_code_doppler_shift_bins(int32_t fd_hz, int64_t t_offset, int k)
{
    int64_t num = (int64_t)fd_hz * t_offset * ACQ_N; /* |t_offset| < 2^32 samples keeps this in range */
    int64_t den = (int64_t)ACQ_SAMPLES_PER_MS * acq_channel_hz(k);
    return (int32_t)acq_div_round64(num, den);
}

void acq_correlate_bin(const acq_block_t *blocks, int n_blocks, int k, int32_t fd_hz,
                       acq_work_t *w)
{
    uint32_t dphi = acq_rotation_phase_step(fd_hz);
    uint32_t i;
    int j;
    for (i = 0; i < ACQ_N; i++)
        w->pw[i] = 0;
    for (j = 0; j < n_blocks; j++) {
        const acq_block_t *b = &blocks[j];
        uint32_t shift = (uint32_t)acq_code_doppler_shift_bins(fd_hz, b->t_offset, k) & (ACQ_N - 1);
        acq_rotate_block(b, dphi, w->re, w->im);
        acq_fft16(w->re, w->im, 0);
        acq_multiply_code_spectrum(w->re, w->im);
        acq_fft16(w->re, w->im, 1);
        for (i = 0; i < ACQ_N; i++) {
            int32_t zr = w->re[i], zi = w->im[i];
            uint32_t pw = ((uint32_t)(zr * zr) + (uint32_t)(zi * zi)) >> ACQ_POW_SHIFT;
            w->pw[(i + shift) & (ACQ_N - 1)] += pw;
        }
    }
}

/* ---------------------------------------------------------------------------------
 * Statistics
 * ------------------------------------------------------------------------------- */
void acq_summarize_bin(const uint32_t *pw, int32_t fd_hz, acq_bin_t *out)
{
    uint32_t i, idx = 0, peak = pw[0], second = 0;
    uint64_t sum = 0;
    for (i = 1; i < ACQ_N; i++) {
        if (pw[i] > peak) {
            peak = pw[i];
            idx = i;
        }
    }
    for (i = 0; i < ACQ_N; i++) {
        int32_t off = (int32_t)((i - idx) & (ACQ_N - 1));
        if (off > ACQ_N / 2)
            off -= ACQ_N;
        if (off > ACQ_TAB_GUARD_BINS || off < -ACQ_TAB_GUARD_BINS) {
            if (pw[i] > second)
                second = pw[i];
            sum += pw[i];
        }
    }
    out->fd_hz = fd_hz;
    out->peak = peak;
    out->idx = (uint16_t)idx;
    out->pm = pw[(idx - 1) & (ACQ_N - 1)];
    out->pp = pw[(idx + 1) & (ACQ_N - 1)];
    out->second = second;
    out->sum_out = sum;
}

uint32_t acq_isqrt(uint32_t x)
{
    uint32_t res = 0, bit = 1u << 30;
    while (bit > x)
        bit >>= 2;
    while (bit) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

static int32_t acq_interp3_q8(int32_t pm, int32_t p0, int32_t pp)
{
    int32_t den = 2 * (2 * p0 - pm - pp);
    int32_t v;
    if (den <= 0)
        return 0;
    v = acq_div_round32((pp - pm) * 256, den);
    return v > 127 ? 127 : (v < -128 ? -128 : v);
}

int32_t acq_interp3_amp_q8(uint32_t pm, uint32_t p0, uint32_t pp)
{
    return acq_interp3_q8((int32_t)acq_isqrt(pm), (int32_t)acq_isqrt(p0), (int32_t)acq_isqrt(pp));
}

/* round(log2(x) * 2^16): bit scan + 32-entry table + linear interpolation (x > 0) */
static const uint32_t acq_log2_frac[33] = {
    0, 2909, 5732, 8473, 11136, 13727, 16248, 18704, 21098, 23433, 25711, 27936, 30109,
    32234, 34312, 36346, 38337, 40286, 42196, 44068, 45904, 47705, 49472, 51207, 52911,
    54584, 56229, 57845, 59434, 60997, 62534, 64047, 65536,
};

static int64_t acq_log2_q16(uint64_t x)
{
    int e = 63;
    uint64_t m;
    uint32_t f, i, r, lo, hi;
    while (!((x >> e) & 1))
        e--;
    m = e >= 16 ? (x >> (e - 16)) : (x << (16 - e));
    f = (uint32_t)(m - 65536);
    i = f >> 11;
    r = f & 2047;
    lo = acq_log2_frac[i];
    hi = acq_log2_frac[i + 1];
    return ((int64_t)e << 16) + lo + (((int64_t)(hi - lo) * r) >> 11);
}

/* round(100 log10(2^(l2/2^16))) in 0.1 dB: l2 * 1972839 / 2^32 (round half up) */
static int32_t acq_db_from_log2(int64_t l2)
{
    if (l2 >= 0)
        return (int32_t)((l2 * 1972839 + ((int64_t)1 << 31)) >> 32);
    return -(int32_t)((-l2 * 1972839 + ((int64_t)1 << 31)) >> 32);
}

int32_t acq_ratio_db_x10(uint64_t num, uint64_t den)
{
    if (num == 0 || den == 0)
        return -9999;
    return acq_db_from_log2(acq_log2_q16(num) - acq_log2_q16(den));
}

uint32_t acq_code_phase_q16_from_lag(int32_t lag_q8)
{
    const int64_t n256 = (int64_t)ACQ_N * 256;
    int64_t lag = ((n256 - lag_q8) % n256 + n256) % n256;
    int64_t num = lag * ACQ_CODE_CHIPS * 65536;
    return (uint32_t)((num + n256 / 2) / n256);
}

void acq_finish(const acq_bin_t *bins, int n_bins, const acq_block_t *blocks, int n_blocks,
                int k, int32_t threshold_q8, acq_result_t *r)
{
    int best = 0, i;
    const acq_bin_t *b;
    uint32_t second;
    uint64_t sum_out = 0, n_out, mean_num;
    int64_t snr_num;
    int32_t step, dq8, cq8;
    uint32_t nm = 0, np = 0;
    uint32_t input_power = 0;

    for (i = 1; i < n_bins; i++)
        if (bins[i].peak > bins[best].peak)
            best = i;
    b = &bins[best];
    second = b->second;
    for (i = 0; i < n_bins; i++) {
        int32_t d = (int32_t)((bins[i].idx - b->idx) & (ACQ_N - 1));
        uint32_t cand;
        if (d > ACQ_N / 2)
            d -= ACQ_N;
        cand = (d > ACQ_TAB_GUARD_BINS || d < -ACQ_TAB_GUARD_BINS) ? bins[i].peak : bins[i].second;
        if (cand > second)
            second = cand;
        sum_out += bins[i].sum_out;
    }
    n_out = (uint64_t)n_bins * (ACQ_N - (2 * ACQ_TAB_GUARD_BINS + 1));
    mean_num = sum_out;

    r->k = (int8_t)k;
    r->n_blocks = (uint8_t)n_blocks;
    r->n_bins = (uint16_t)n_bins;
    r->peak_idx = b->idx;
    r->metric_q8 = second ? (int32_t)(((uint64_t)b->peak * 256) / second) : 0x7FFFFFFF;
    r->ptm_q8 = mean_num ? (int32_t)(((uint64_t)b->peak * 256 * n_out) / mean_num) : 0x7FFFFFFF;
    snr_num = (int64_t)((uint64_t)b->peak * n_out) - (int64_t)sum_out;
    r->cn0_x10 = (snr_num > 0 && sum_out > 0) ? acq_ratio_db_x10((uint64_t)snr_num, sum_out) + 300 : -9999;
    r->detected = (uint8_t)(r->metric_q8 >= threshold_q8);
    r->detected_ptm = (uint8_t)(r->ptm_q8 >= acq_ptm_threshold_q8[n_blocks > ACQ_MAX_BLOCKS ? ACQ_MAX_BLOCKS : n_blocks]);

    /* fine Doppler from neighbours whose own peak lies within one lag of ours */
    for (i = best - 1; i <= best + 1; i += 2) {
        if (i >= 0 && i < n_bins) {
            int32_t d = (int32_t)((bins[i].idx - b->idx) & (ACQ_N - 1));
            if (d > ACQ_N / 2)
                d -= ACQ_N;
            if (d >= -1 && d <= 1) {
                if (i < best)
                    nm = bins[i].peak;
                else
                    np = bins[i].peak;
            }
        }
    }
    step = n_bins > 1 ? bins[1].fd_hz - bins[0].fd_hz : 0;
    dq8 = acq_interp3_amp_q8(nm, b->peak, np);
    r->doppler_hz = b->fd_hz;
    r->doppler_fine_hz = b->fd_hz + (step ? acq_div_round32(step * dq8, 256) : 0);

    cq8 = acq_interp3_amp_q8(b->pm, b->peak, b->pp);
    r->code_phase_q16 = acq_code_phase_q16_from_lag((int32_t)b->idx * 256);
    r->code_phase_fine_q16 = acq_code_phase_q16_from_lag((int32_t)b->idx * 256 + cq8);

    for (i = 0; i < ACQ_N; i++) {
        int32_t re = blocks[0].re[i], im = blocks[0].im[i];
        input_power += (uint32_t)(re * re + im * im);
    }
    r->input_power = input_power;
}

int acq_search(const acq_block_t *blocks, int n_blocks, uint64_t ref_sample, int k,
               int32_t fd_min_hz, int32_t fd_max_hz, int32_t step_hz, int32_t threshold_q8,
               acq_work_t *w, acq_result_t *r)
{
    int n_bins, i;
    r->ref_sample = ref_sample;
    if (n_blocks <= 0 || n_blocks > ACQ_MAX_BLOCKS || step_hz <= 0 || fd_max_hz < fd_min_hz)
        return -1;
    if ((fd_max_hz - fd_min_hz) % step_hz)
        return -1;
    n_bins = (fd_max_hz - fd_min_hz) / step_hz + 1;
    if (n_bins > ACQ_MAX_DOPPLER_BINS)
        return -1;
    for (i = 0; i < n_bins; i++) {
        int32_t fd = fd_min_hz + i * step_hz;
        acq_correlate_bin(blocks, n_blocks, k, fd, w);
        acq_summarize_bin(w->pw, fd, &w->bins[i]);
    }
    acq_finish(w->bins, n_bins, blocks, n_blocks, k, threshold_q8, r);
    return 0;
}

/* ---------------------------------------------------------------------------------
 * Handoff
 * ------------------------------------------------------------------------------- */
void acq_propagate_code_phase(uint32_t phase_q16, uint64_t ref_sample, uint64_t target_sample,
                              int k, int32_t fd_hz, uint32_t *chip, uint32_t *frac)
{
    /* u = phase * 2^32 + dn * code_fcw, modulo 511 * 2^32. Exact for dn < 2^36 samples
     * (fcw < 2^27), i.e. about an hour; the contract is dn < 2^32 (about 220 s). */
    const uint64_t period = (uint64_t)ACQ_CODE_CHIPS << 32;
    uint64_t dn = target_sample - ref_sample;
    uint64_t u = ((uint64_t)phase_q16 << 16) % period;
    uint64_t adv = (dn * (uint64_t)acq_code_fcw(k, fd_hz)) % period;
    u = (u + adv) % period;
    *chip = (uint32_t)(u >> 32);
    *frac = (uint32_t)u;
}
