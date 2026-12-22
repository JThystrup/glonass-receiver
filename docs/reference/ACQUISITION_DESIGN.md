# Firmware acquisition: design, numbers, results

How the firmware finds satellites: the search over frequency channel, Doppler and code phase that runs on the FPGA's
small CPU, with its design choices and measured costs.

Status: implemented, and tested on the host. Model `glonass/acquire_fw_model.py`,
C99 library `firmware/lib/acq/`, tests `tests/test_acquire_fw_model.py` (model vs
`glonass/acquire.py`, 12 tests) and `tests/test_fw_acq.py` (C vs model, bit-exact,
23 tests). The figures in this document are host results (**Simulation only**). **Verified on hardware:**
this search finds real satellites on the first carrier board ([Status](../STATUS.md)); its timings there
have not been measured. Nothing here touches the gateware.

## 1. The problem

Find every visible satellite: 14 FDMA channels x Doppler (+/-5 kHz geometry, +/-3.2 kHz for a
+/-2 ppm TCXO; the range is a parameter) x 511 code phases, from what the carrier's
execute-in-place image actually has: a 32 KiB block-RAM capture buffer (3.41 ms of 2-bit samples), a 48 MHz VexRiscv
without FPU (hardware 32x32 multiply), about 40 KiB of data RAM for the whole firmware, and
code executing in place from SPI flash except for what is copied to block RAM. Goal: cold
acquisition of all visible satellites in under 60 s.

## 2. Candidates compared

Common assumptions: 1 ms coherent integration (the 10 ms meander symbol and the unknown
symbol phase make longer coherent dwells unreliable without symbol sync), 500 Hz Doppler
step (worst-case sinc loss 0.9 dB), 33 bins for +/-8 kHz, 1 instruction per cycle from
block RAM, hardware multiply. Detection needs about 10 dB post-correlation SNR per cell for
the false-alarm rates below, which is 40 dB-Hz at 1 ms x 3 blocks and 38 dB-Hz at 10 blocks
(measured, section 6).

| | (i) Firmware FFT from the snapshot (chosen) | (ii) Hardware correlators as a parallel serial search | (iii) Hybrid: (i) + hardware verification |
|---|---|---|---|
| Hypotheses tested per ms | 1024 code lags x 1 Doppler per FFT pair (about 10 ms of CPU) | 15 channels x 3 taps (E/P/L at 0.5-chip spacing) = 45 per 1 ms dump | as (i) |
| Cold search, 14 k, +/-8 kHz, 3 ms of data | 33 bins x 3 blocks x 14 channels x 9.7 ms = **13.5 s** (+0.3 s decimation); **8.6 s** for +/-5 kHz | 14 x 33 x 1022 half-chip cells / 45 per ms = 10.5 s per pass; a pass is one 1 ms dwell per cell, which detects only above about 44 dB-Hz. 3 dwells per cell (equivalent data to (i)): **31 s**; 10 dwells for 38 dB-Hz: 105 s | 13.5 s for the FFT pass at a permissive threshold, then 20-50 ms hardware dwells on up to 15 candidates in parallel (**< 1 s**) |
| Time to first satellite | after its channel: 1 s per channel, strongest first if a hint exists | uniform sweep: expected half a pass, 5 s x dwells | as (i) |
| Data RAM | blocks 3 x 2064 B + work 10 KiB + tables 6.8 KiB in RAM = **23 KiB** (16 KiB with the tables left in flash, but flash data reads are uncached; see section 7) | about 200 B | as (i) |
| Code (rv32im -O2) | 7.1 KiB + 6.8 KiB tables | about 1 KiB | as (i) + about 1 KiB |
| Sensitivity | 40 dB-Hz with 3 ms; more snapshots add noncoherently (10 ms -> 38 dB-Hz) | one dwell = one cell: 3 dB worse than (i) per ms because E/P/L sample the triangle at 0.5-chip steps (mean loss 1.2 dB) and the search is serial (no reuse) | (i), and weak candidates are confirmed by long dwells |
| Needs the live stream? | no: works from a stored snapshot, and offline from a file | yes, and it occupies the channels that tracking needs later | as (i) |
| Interaction with tracking | none; runs between tracking updates (the per-ms tracking path uses 145 us/ms from BRAM, so 85 % of the CPU is free) | needs idle channels; contends for them while satellites are being added | as (i) |

(ii) is attractive for its memory (nothing) and simplicity, and it is the right tool for
*re*-acquisition of a single satellite with a good prior (a few hundred cells). For a cold
start it is 2-8x slower than the FFT for the same sensitivity and it ties up the correlators.
(i) is chosen; (iii) is the recommended operating mode once the correlator RTL exists (the
FFT search reports per-Doppler-bin peaks, which are exactly the candidates a verification
dwell needs), because it lets the FFT threshold drop to the CFAR value for 3 blocks and
reach 38 dB-Hz without a 20 KiB block store.

**Expected cold acquisition of all 14 channels: 13.5 s at +/-8 kHz (8.6 s at +/-5 kHz) with a
single 3 ms snapshot, at 1 instruction per cycle; at a pessimistic 1.3 cycles per instruction
(multiply and load stalls) 17.5 s / 11 s. Well inside the 60 s goal.** The FFT butterfly is
40 instructions as compiled (`docs/reference` numbers come from
`riscv-none-elf-objdump` of the -O2 object); radix-4 or a special-cased first two stages
would cut 25-35 %, and storing two int8 spectra per block instead of the int8 time blocks
would halve the search time for +6 KiB (section 8).

## 3. The algorithm (per channel k)

1. **Mix + decimate** the snapshot to N = 1024 bins per ms (1.024 MSPS, 2.0 bins per chip).
   The mixer is the correlator's own 16-phase LUT ROM (`correlator_model.mixer_rom`,
   |mi|,|mq| <= 21), carrier FCW = k x 562.5 kHz, phase = FCW x g (mod 2^32) so it is
   continuous in the absolute sample index g. Bins are box sums of 18 or 19 samples on an
   **absolute grid**: sample g lands in bin `((g mod 19200) * N) // 19200`, stored at array
   position `bin mod N`. Because one code period is exactly 19200 samples, blocks from
   different snapshots line up on this grid with no resampling, and the correlation lag
   gives the code phase at a millisecond boundary of the sample counter directly. Bin sums
   are stored as int8 (`(sum + 2) >> 2`; the maximum is 99, the noise std 10.5).
   Only bins fully inside the snapshot are used and only whole blocks of N bins are kept:
   3 ms + 38 samples always gives 3 blocks, exactly 3 ms may give 2.
2. **Per Doppler bin fd, per block**: rotate by the residual Doppler with a 64-phase int8
   LUT (amplitude 76, phase step `round(fd * 2^32 / 1.024e6)`, applied in *time* order
   starting at the block's first bin), forward FFT, multiply by the stored conjugate
   spectrum of the **box-averaged replica** (the matched filter for the decimated data:
   +0.36 dB over a +/-1 replica), inverse FFT, add `|corr|^2 >> 3` into a uint32 power
   array. The array index is circularly shifted by the code-Doppler drift between this
   block and block 0, `round(fd * dt_samples * N / (19200 * f_k))`, so blocks seconds
   apart still add coherently in code phase (3 bins at 5 kHz over 1 s; verified with two
   snapshots 1 s apart).
3. **Per Doppler bin**: a summary (peak, position, the two neighbours, largest value
   outside a +/-2-chip guard, power sum outside the guard). Memory does not allow keeping
   33 power arrays, so the guard is applied per bin around each bin's own peak and the
   channel-level second peak is the largest of {other bins' peaks if outside the guard
   around the global peak, else their own second}. The resulting `metric = peak / second`
   is the statistic of `glonass.acquire` to within the measured 25 % (it is usually a
   little higher, because of the matched replica).
4. **Result**: `detected` (metric >= 2.5, the `acquire.py` rule, Q8), `detected_ptm`
   (peak-to-mean >= a CFAR table indexed by the block count, section 6), Doppler bin and
   an interpolated Doppler, code phase (Q16 chips at `ref_sample`) coarse and interpolated,
   C/N0 in 0.1 dB from an integer log2, and `input_power` (sum of squares of block 0) as a
   dead-input / AGC sanity figure. Interpolation is a 3-point parabola through the
   *amplitudes* (integer square roots): for the sinc Doppler response and the near-triangle
   code correlation it is within 12 % of the true offset (< 12 Hz, < 0.01 chip bias);
   through the powers it is up to 31 % low.

## 4. Fixed-point design

Everything is int16/int32 with one deliberate property: **the input statistics are known**.
The MAX2769B AGC holds the magnitude-bit density at 170/512, so after the fixed mixer ROM
the per-sample variance is fixed (std 9.8 in mixer units) and the bin-sum std is 42.2
(10.5 after the int8 shift) whatever the sky looks like -- the signal is 25 dB below the
noise per sample. Every later std is therefore known a priori and the FFTs run a **fixed
schedule** (right shift by one, round half up, at stages 0, 2, 4, 6, 8 for N = 1024: mask
0x155) instead of block floating point, saving the per-stage maximum scan that would
double the FFT cost. Measured on simulated captures (N = 1024):

| point | std | max seen | int16 headroom |
|---|---|---|---|
| int8 block | 10.5 | 34 | |
| after rotation (x76) | 800 | 2.5 k | |
| FFT output (5 shifts of 10) | 780 | 2.5 k | |
| after x conj(code) >> 13 (code table scale 300, max 13 894) | 880 | 3.8 k | |
| IFFT output | 860 | 6.4 k at 50 dB-Hz | 32 767 = 38 std = 31 dB above the noise |

So the noise sits near 2^10 through both transforms (quantisation loss < 0.01 dB; the FFT
agrees with float64 to -52 dB) and the correlation peak cannot wrap below about 60 dB-Hz
with 1 ms coherent integration. Twiddles are `round(32767 e^{-2 pi j k/N})`, Q15 products
`(a*b + 2^14) >> 15`; `|b| <= 32768, |w| <= 32767` keeps every int32 product sum below
2^31 - 65536. Every store wraps modulo 2^16 identically in C and in the model, so a gross
interferer degrades both the same way rather than differently. Power per block is
`|corr|^2 >> 3 <= 2^28`, so 15 blocks fit a uint32 (`ACQ_MAX_BLOCKS`).

N = 2048 (4 bins per chip) is supported by the same code with its own pinned parameter
set (`AcqParams.for_n(2048)`, tables `acq_tables_2048.h`): about 1 dB more peak-to-mean
(finer code grid, narrower decimation box) for twice the FFT time and 4 KiB more RAM.

## 5. Interfaces

Python (`glonass/acquire_fw_model.py`): `decimate(nibbles, start_sample, k, p, max_blocks,
ref_sample) -> [Block]`, `search(blocks, k, fd_min, fd_max, step, p, threshold_q8) ->
FwAcqResult`, `to_acquisition_result(r, at_sample)` (an `AcquisitionResult` that
`glonass.track.ChannelInit.from_acquisition` accepts), `propagate_code_phase`,
`carrier_fcw_int`, `code_fcw_int`, `write_c_tables`.

C (`firmware/lib/acq/acq.h`):

```c
int  acq_decimate(const uint8_t *packed, uint32_t n_samples, uint64_t start_sample, int k,
                  acq_block_t *blocks, int n_have, int max_blocks, uint64_t *ref_sample);
int  acq_search(const acq_block_t *blocks, int n_blocks, uint64_t ref_sample, int k,
                int32_t fd_min_hz, int32_t fd_max_hz, int32_t step_hz, int32_t threshold_q8,
                acq_work_t *w, acq_result_t *r);
void acq_propagate_code_phase(uint32_t phase_q16, uint64_t ref_sample, uint64_t target_sample,
                              int k, int32_t fd_hz, uint32_t *chip, uint32_t *frac);
uint32_t acq_carrier_fcw(int32_t f_hz);  uint32_t acq_code_fcw(int k, int32_t fd_hz);
```

Handoff to a correlator channel (CORRELATOR_SPEC.md section 8): `carr_fcw =
acq_carrier_fcw(k * 562500 + r.doppler_fine_hz)`, `code_fcw = acq_code_fcw(k,
r.doppler_fine_hz)`, and `acq_propagate_code_phase(r.code_phase_fine_q16, r.ref_sample,
start_sample, k, fd)` gives `LD_CODE_CHIP` / `LD_CODE_FRAC` for the chosen
`LD_START_SAMPLE`, using the same 2^-32-chip FCW arithmetic as the NCO (within 1 FCW LSB of
the float `code_fcw`/`carrier_fcw` of `correlator_model`, tested). Several snapshots: call
`acq_decimate` again with the previous count and `ref_sample`; the blocks carry their own
`t_offset`. The capture must expose the 64-bit start sample of the snapshot (P2 latch).

## 6. Results (host, simulated 2-bit captures; seeds in the tests)

Against `glonass.acquire` on identical samples (`sim_capture`, AGC-quantised, and the
bit-exact virtual front end `frontend_sim`):

* Detection decisions agree at every level tested (48/44/41/38 dB-Hz, 3-10 blocks) except
  within +/-0.4 of the 2.5 threshold, where the two slightly different statistics may fall
  either side; metrics agree within 25 %.
* Code phase: within 0.07 chip of truth at 44-48 dB-Hz, 3 blocks (0.041 chip rms over 40
  trials at 45 dB-Hz); always within 0.5 chip of the reference's estimate.
* Doppler: same 500 Hz bin as the reference; interpolated Doppler 80 Hz rms, 284 Hz worst
  over 40 trials at 45 dB-Hz / 3 blocks (noise, not bias). The tracker's FLL pull-in is
  +/-250 Hz and its false-lock check covers +/-500 Hz.
* C/N0 estimate within 1.5 dB of the reference (0.8 dB typical).
* Noise only (4 seeds, +/-8 kHz): no detection by either rule; peak/second <= 1.3.
* Sensitivity with the `acquire.py` rule (peak/second >= 2.5), 6 seeds each:

  | C/N0 | 3 blocks | 6 blocks | 10 blocks |
  |---|---|---|---|
  | 42 dB-Hz | 2/6 (ref 2/6) | 6/6 (6/6) | 6/6 (6/6) |
  | 40 dB-Hz | 0/6 (0/6) | 2/6 (3/6) | 4/6 (4/6) |
  | 38 dB-Hz | 0/6 (0/6) | 0/6 (0/6) | 0/6 (1/6) |

  That rule saturates with the block count (the reference's own docstring says so), which
  is why the result also carries `detected_ptm`: peak-to-mean against
  `gammaincinv(M, 1 - 1e-8) / M` (Q8 table for M = 1..15, cell false alarm 1e-8, about
  3e-4 per channel search). Measured peak-to-mean at 38 dB-Hz is 5.6-5.9 (noise maximum
  3.7-5.2), so with that rule 38 dB-Hz is detected at 10 blocks (threshold 3.88) and
  marginally at 6 (5.16); 41 dB-Hz at 6 blocks. This is the rule the firmware should use,
  ideally with the hardware verification of section 2 (iii).
* Snapshot start offset: the same signal captured from 8 different grid offsets (0..2
  ms + 9999 samples) gives the same phase at sample 0 within 0.1 chip after propagation.
* Two snapshots 1 s apart at 42 dB-Hz / -4.8 kHz combine correctly (shift -3 bins): metric
  rises, phase error 0.006 chip.

C vs model: bit-exact on every word for the FFT (random data at four scales, forward and
inverse, and full-scale wrap-around), decimation from eight start offsets including
> 2^32, per-bin power arrays and summaries, full channel results for present and absent
channels, two combined snapshots, noise-only, the N = 2048 variant, and all scalar
helpers (isqrt, log, interpolation, FCW conversions, code-Doppler shift, propagation).
The generated tables are pinned (`test_generated_tables_in_sync`).

## 7. Cost on the target (N = 1024, rv32im, from the -O2 disassembly)

| item | instructions | at 48 MHz, 1 IPC |
|---|---|---|
| FFT (5120 butterflies x 40 + bit reversal 10 k) | 215 k | 4.5 ms |
| one (Doppler bin, block): rotate 14 k + FFT + multiply 12 k + IFFT + power 10 k | 466 k | 9.7 ms |
| one channel, 33 bins x 3 blocks (+ 33 summaries x 16 k) | 46.6 M | 0.97 s |
| decimation, 3 ms, 19 instructions per sample | 1.1 M | 23 ms |
| 14 channels, +/-8 kHz | | **13.5 s** (+/-5 kHz: 8.6 s) |

Code size (`riscv-none-elf-size`, tables excluded): acq.c 4.8 KiB, acq_fft.c 0.6 KiB at
-O2 (7.1 KiB total including the small helpers); -Os saves about 2 KiB. Const tables: code
spectrum 4 KiB, twiddles 2 KiB, mixer ROM 512 B, rotation LUT 128 B, log table 132 B,
CFAR table 64 B = 6.8 KiB. **The FFT and the search loops must run from block RAM** (the
measured XIP miss costs 536-1072 cycles per 32-byte line; a 40-instruction loop body fits
in the 4 KiB I-cache but the flash fetch of the 7 KiB working set on every cold entry is
what the copy avoids), and the tables must be in RAM too because data reads from the
memory-mapped flash are uncached.

Data RAM: `acq_block_t` 2064 B each (3 for one snapshot: 6.2 KiB), `acq_work_t` 10 240 B
(4 KiB FFT work, 4 KiB power, 2 KiB for up to 64 bin summaries), `acq_result_t` 48 B,
tables 6.8 KiB: **23 KiB** total for a 3-block search with everything in RAM; the FFT work
and power arrays can be a union with tracking's non-persistent scratch, and the block store
is only needed during the search. With the firmware budget of about 40 KiB this is the
largest single consumer, which is the reason for choosing the "recompute the spectrum per
bin" variant over the twice-as-fast "store two spectra per block" one (section 8).

## 8. Options not taken, and next steps

* Store two int8 spectra (0 and +500 Hz) per block and shift them by whole bins per Doppler
  step: one IFFT per (bin, block) instead of FFT + IFFT, **6.8 s** cold at +/-8 kHz, for
  +6 KiB (12 KiB of spectra for 3 blocks). Worth it if RAM allows after tracking and nav are
  sized.
* Radix-4 or special-cased stages 0/1 (trivial twiddles): 25-35 % off the FFT.
* Block floating point instead of the fixed schedule: robust to a broken AGC or a CW
  interferer at the price of about 2x FFT time; not needed for GNSS statistics.
* On the board: capture 3 ms + 38 samples with the latched start sample, run
  `acq_search` for each k, print `acq_result_t`, and compare with `acquire_fw_model.search`
  on the same file (the same word-for-word check the tests do on the host). Then hand off to
  the correlator and confirm pull-in.
* Weak-signal mode (38 dB-Hz): either 10 blocks from 4 snapshots (20 KiB) with the
  `detected_ptm` rule, or the hybrid: CFAR threshold on 3 blocks, top candidates verified
  by 20-50 ms correlator dwells on spare channels.
