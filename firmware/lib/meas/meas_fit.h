/* meas_fit.h -- measurement formation: satellite time at the fix epoch from the 1 ms records.
 *
 * Implements step 3-4 of the receiver-side specification in glonass/scenario.py (reference:
 * glonass/observables.py transmit_time_at): for one channel, the code-derived quantity
 *
 *     q_j = t_sv[j] - n_j / fs
 *
 * (satellite clock minus receiver sample time at every dump j) is fitted with a straight line
 * over the last ~1 s of dumps and evaluated at the common measurement sample N.  The DLL's 1 ms
 * thermal noise (1.7 m at 45 dB-Hz) averages down by ~sqrt(1000); range acceleration (<= 0.2
 * m/s^2) biases the end of a 1 s linear fit by < 0.1 m.
 *
 * Split into a HOT part (one call per record, int64 only: a few adds and one multiply) and a
 * SLOW part (once per fix, doubles).  Nothing here needs the satellite time until the fix:
 *
 *   t_sv[j] = T_a + (j - j_a) * 1e-3 + phi_j / (2^32 * 511000)      (spec step 3)
 *
 * with T_a the satellite time of the anchor code epoch (dump j_a, sample n_a: the first data
 * symbol of a decoded string) and phi_j = CODE_FRAC of record j.  Writing n_j = n0 + x_j * 19200
 * + r_j relative to the first dump (j0, n0) of the fit block, x_j = j - j0, gives
 *
 *   q_j = [T_a + (j0 - j_a) * 1e-3 - n0 / fs] + y_j / (2^32 * 511000),
 *   y_j = phi_j - r_j * FCW_NOMINAL          (2^-32 chip; FCW_NOMINAL = 511000 * 2^32 / fs)
 *
 * because 19200 samples are exactly 1 ms at the nominal fs.  y_j is the only part that varies
 * (the code-rate offset from Doppler and TCXO: tens of samples per second, i.e. |y| < 2^40 over
 * a 1 s block after the >> 16 below), so the accumulators hold x, x^2, y, x*y, y^2 in int64
 * with y in 2^-16 chip units (4.5 mm), which keeps sum(y^2) below 2^50 for a 1000-dump block
 * even with r_j of a few thousand samples.  The fit evaluated at x_N = (N - n0) / 19200 dumps
 * gives
 *
 *   t_sv(N) = T_a + (j0 - j_a) * 1e-3 + (N - n0) / fs + y(x_N) / (2^16 * 511000)   mod 86400.
 *
 * Firmware use: reset the block at every fix, push every record, solve at the next fix sample N
 * (the block then spans the previous fix interval).  The dump index j is the channel's running
 * dump count (records + lost records), so a missed mailbox record does not shift the time base.
 *
 * Freestanding C99: no libc, no malloc; doubles only in meas_fit_solve / meas_anchor_from_coarse.
 */
#ifndef GLONASS_MEAS_FIT_H
#define GLONASS_MEAS_FIT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MEAS_FCW_NOMINAL UINT32_C(114308765) /* round(511000 * 2^32 / 19.2e6): 2^-32 chip per sample */
#define MEAS_SAMPLES_PER_MS 19200
#define MEAS_Y_SHIFT 16                       /* y kept in 2^-16 chip = 4.5 mm units */
#define MEAS_CODE_RATE_HZ 511000.0
#define MEAS_SECONDS_PER_DAY 86400.0
#define MEAS_FRAME_S 30.0
#define MEAS_STRING_S 2.0

typedef struct {
    uint8_t have_ref;
    uint32_t j0, n0;      /* first dump of the block: dump index and its EPOCH_SAMPLE */
    uint32_t j_last, n_last;
    int64_t y_last;       /* y of the last dump (2^-16 chip) */
    uint32_t n;           /* dumps in the block */
    int64_t sx, sxx, sy, sxy, syy;
} meas_fit_t;

void meas_fit_reset(meas_fit_t *f);
/* HOT: one record. j = running dump index of the channel (counts lost records too);
 * epoch_sample = record word 7 (EPOCH_SAMPLE); code_frac = word 8 (CODE_FRAC). */
void meas_fit_push(meas_fit_t *f, uint32_t j, uint32_t epoch_sample, uint32_t code_frac);

typedef struct {
    double t_sv_s;              /* satellite clock time of the signal at sample n_meas, s of day */
    double rms_m;               /* residual rms of the fit, metres (0 when n < 3) */
    double slope_chip_per_ms;   /* fitted dy/dx: code-rate offset from nominal, chips per dump */
    uint32_t n_used;
} meas_result_t;

/* SLOW (once per fix).  anchor_j: dump index whose EPOCH_SAMPLE is the anchor code epoch n_a;
 * anchor_t_s: satellite time T_a of that code epoch (string start: tk + 2 (m - 1), or the
 * coarse-resolved value from meas_anchor_from_coarse), seconds of day.  n_meas: the common
 * measurement sample (low 32 bits; |n_meas - n0| < 2^31).  Returns 0, or -1 with n == 0.
 * With fewer than 3 dumps the last dump is extrapolated at the nominal rate (no fit). */
int meas_fit_solve(const meas_fit_t *f, uint32_t n_meas, uint32_t anchor_j, double anchor_t_s,
                   double fs_hz, meas_result_t *out);

/* Spec step 2, ambiguous case: a string m whose frame start tk is unknown starts at satellite
 * time 2 (m - 1) + 30 q; pick the q that puts it nearest coarse_sat_time_s (a coarse estimate of
 * the satellite time at the anchor sample: another channel's absolute time, or the receiver
 * clock minus a nominal 70 ms; |error| must be < 15 s).  Result in [0, 86400). */
double meas_anchor_from_coarse(int m, double coarse_sat_time_s);

/* Spec step 2, absolute case: T_a of a string whose first data symbol has stream index
 * `symbol_index`, given a decoded string 1 (tk_s) whose first data symbol had index
 * `tk_symbol_index` in the same channel (10 ms per symbol). */
double meas_anchor_from_tk(uint32_t tk_s, uint32_t tk_symbol_index, uint32_t symbol_index);

#ifdef __cplusplus
}
#endif
#endif
