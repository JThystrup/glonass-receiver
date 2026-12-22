# firmware/lib/track: per-channel GLONASS L1OF tracking in C99 (integer hot path)

The tracking firmware for the VexRiscv soft CPU: one call per 1 ms correlator record turns the
six E/P/L accumulators into new NCO words, lock state, C/N0, 10 ms symbols, time marks and
navigation bits. It is a line-by-line mirror of the verified Python reference
`glonass/track.py` on the record format of `docs/reference/CORRELATOR_SPEC.md` (section 7.3) as
modelled by `glonass/correlator_model.py`, and it is tested against both
(`tests/test_fw_track.py`, 23 tests, about 35 s with the cached capture).

| File | Contents |
|---|---|
| `track.h/.c` | discriminators, PLL/FLL/DLL, lock detectors, C/N0, false-lock probe, state machine, seq-gap handling, channel manager, HAL |
| `trk_nav.h/.c` | symbol sync, 10 ms symbols, time-mark detection, Manchester bits, deferred string decode, lost-record placeholders (streaming `NavDecoder`) |
| `trk_nco.h/.c` | NCO word arithmetic in the correlator's exact formats (slow path, 64-bit divisions allowed; `trk_code_fcw_for` is hot) |
| `trk_math.h/.c` | integer atan, isqrt, log2, ratio, bit length, popcount, libgcc-free 64-bit shifts, `mulh`/`mulhsu` helpers, `TRK_HOT`/`TRK_COLD` |
| `../../host_tests/track_host.c` | DLL wrapper (queues as the HAL) for pytest via ctypes |
| `../../host_tests/rv_bench.c`, `.ld` | bare-metal rv32im harness for `rv32sim.py` (1..15 channels, per-channel mailboxes) |
| `../../host_tests/rv32sim.py` | RV32IM simulator with the VexRiscv cycle model and 4 KiB direct-mapped I-/D-caches |
| `../../host_tests/trk_cycles.py` | the cost measurement below (`python firmware/host_tests/trk_cycles.py`) |
| `../../host_tests/track_build.py` | builds the DLL (mingw gcc) and the rv32im objects/ELF, prints sizes |

Rules kept: plain C99, no malloc, no printf, no `double` anywhere. `float` appears only in
`trk_gains_from_bw()` (bandwidth -> integer gains, run once at configuration). The per-epoch
path is integer only; every division in it is a 32-bit hardware `div`; it calls no libgcc
routine (64-bit values are only products of 32-bit operands or accumulators; variable shifts of
64-bit values go through two 32-bit shifts; high words come from `mulh`/`mulhsu`).

## Using it

```c
trk_manager_t mgr;                 /* 13 480 B for TRK_MAX_CHANNELS = 15 (888 B per channel) */
trk_config_t cfg; trk_config_default(&cfg);
trk_manager_init(&mgr, &cfg, 19200000u, 1602000000u, &hal);   /* hal: trk_hal_t callbacks */

trk_init_t init = { .k = -7, .doppler_mhz = 1234500, .code_phase_q32 = chips_x_2p32,
                    .ref_sample = acq_block_start, .start_sample = now + margin, .carr_phase = 0 };
trk_channel_start(&mgr, ch, &init);   /* LOAD words -> hal->load(), state HANDOFF */

for (;;) trk_manager_service(&mgr);   /* hal->read_record() -> process -> hal->commit() */
```

`trk_manager_service()` polls `hal->read_record()` for every active channel (one `active` mask
word, not 15 channel states), runs `trk_channel_process()` and writes `carr_fcw_cmd` /
`code_fcw_cmd` through `hal->commit()` (shadow registers + COMMIT_REQ: in effect two periods
later, exactly the latency the loops were designed for in the reference). Channels that give up
go to `TRK_LOST`, are disabled through the HAL and appear in `trk_manager_lost_mask()` -- the
re-acquisition trigger. Symbols, time marks, strings and state changes arrive through optional
HAL callbacks. `trk_channel_process()` itself is pure (no register access), which is how the
host tests and the RISC-V bench drive it.

State machine: `IDLE -> HANDOFF` (LOAD issued, waiting for the first partial record) `-> PULLIN`
(FLL-assisted PLL 25 Hz / 10 Hz, DLL 5 Hz) `-> TRACKING` (phase-lock detector >= 0.6 for 20
consecutive dumps after >= 100 ms, and the false-lock test passes; PLL 15 Hz, FLL off, DLL 1 Hz).
`TRACKING -> PULLIN` after 50 dumps with the detector < 0.3; `-> PROBE` when consecutive prompts
alternate in sign (the +-500 Hz Costas/FLL alias): 20 ms at f + 500 and f - 500 Hz, keep the
stronger, `-> PULLIN`. `PULLIN -> LOST` after `pullin_timeout_ms` (3000) without lock
(`lost_reason` `TRK_LOST_PULLIN`).

Code-lock test. The phase-lock detector only proves a steady phasor in the prompt arm,
and an in-band CW makes one: wiped off by the replica code it leaves the code's 1 kHz spectral
lines, the carrier loop locks onto the nearest line (fault injection: Doppler dragged -1719 ->
-1000 Hz, C/N0 51 dB-Hz) while the code free-runs on carrier aiding, and the channel stayed TRACKING
(an 818 m fix). A CW line has the same magnitude at every code offset, `|E| = |P| = |L|`; a
code-locked signal has `|E| = |L| = (1 - d/2)|P|`. Each 100-dump C/N0 block also closes
`g = (S2 - SEL) / (n Ps)` (`S2` = sum `|P|^2`, `SEL` = sum `(|E|^2 + |L|^2)/2`, `n Ps` = the block's
M2M4 signal power -- noise enters `S2` and `SEL` alike): 0.44 for a centred replica at 0.5 chip
spacing, 0 for a CW or noise. Measured on the correlator model: 0.36..0.52 for locked channels at
36-45 dB-Hz, -0.01..+0.04 CW-captured. Decided only at a block C/N0 >= 35 dB-Hz (sigma(g) < 0.05
there; a weak channel is never judged); two failing blocks in a row while TRACKING are a failure.
The first one only re-runs pull-in: the wide DLL pulls a transient code error back (fault case
aided_faults_3sat: commits held for 300 ms drift the replica 0.2 chip, g 0.14). A second one within
`TRK_CODE_STRIKE_BLOCKS` (20) decided good blocks -> `LOST`, `lost_reason` `TRK_LOST_CODE` (`rx.c`
then re-acquires instead of restarting from the loop state, which is the interferer's): a CW line,
or a zero-IF image (mirrored carrier Doppler, true code Doppler: the carrier-aided 1 Hz DLL lags
~0.3 chip at 1.8 kHz -- a 170 m late pseudorange), fails again right after the re-lock. In
integers: a 32-bit `(|E|^2 + |L|^2) / 2^10` sum per epoch from the
DLL's own scaled squares, and at the block close `2^15 dd < thr nps` in the M2M4's `2^s` units -- no
division; `code_d` / `code_n` keep the two numbers. Config `code_lock_q15` (0.15),
`code_lock_min_cdb` (3500), `code_lock_blocks` (2, 0 = off). Python reference
`glonass.track.code_lock_metric` and `ChannelTracker` (same blocks, same decision; tests
`TestCodeLock`: block metric C vs Python within 2e-3, a CW line after lock -> LOST after two blocks,
weak locked signals at 30 / 35.5 / 38 dB-Hz never given up over 60 s, the CW capture end to end on
the correlator model LOST at 1.598 s in C and 1.599 s in the reference, after one pull-in re-run).
Block-RAM cost on the firmware: ~150 B.

Missed records: records carry the correlator's 16-bit `seq`. A gap (a mailbox record overwritten
before the CPU read it) is counted in `ch->seq_gaps`, advances the dump index by the number of
lost dumps, skips the FLL for that epoch and tells the nav decoder (`trk_nav_skip`), which keeps
its dump phase, discards the partial symbol and inserts an invalid placeholder for every symbol
lost in whole or in part (no bit, no time-mark declaration on it). Later symbol edges, marks and
bit pairing stay aligned to the transmitted string; the only loss is the bit(s) whose symbol pair
was hit. Without this, one dropped record after symbol sync would move every later time mark by exactly
1.000 ms (19 200.6 samples = 300 km of pseudorange) while everything else looks healthy. A gap of
a whole string (2000 dumps) resets the decoder to resync.

## Number formats and why nothing overflows

| Quantity | Format | Bound |
|---|---|---|
| accumulators E/P/L I/Q | int32 (24-bit in hardware) | `|acc| <= 21 * 32768 * n_epochs` (correlator FCW clamp); tracking uses 1 ms dumps, `|acc| < 2^20` |
| angles (Costas error, FLL phase advance) and DLL error (chips) | Q29 int32 | `|x| <= pi`, `pi * 2^29 = 1.69e9 < 2^31` |
| loop gains | Q16 int32, NCO LSB per rad / chip | `<= 32767`: PLL bw <= 60 Hz, FLL <= 100 Hz, DLL <= 35 Hz |
| carrier loop state `vel`, `w` | int64, NCO LSB x 2^16 | `|f| <= fs/2 -> < 2^47`; each `gain * angle` product `< 2^57` |
| code NCO command | int64 Q8 code LSB | `nominal + dopp * aid/2^24 + K_dll * e`, all terms `< 2^45` |
| FLL cross/dot | int32 after scaling both prompts to < 2^14 by one shift | `< 2^29`; the angle is unchanged up to 2^-14 (6e-5 rad) |
| DLL `|E|`, `|L|` | uint32 roots of int32 sums after scaling E and L to < 2^15 by one shift | `a^2 + b^2 < 2^31`; the ratio is unchanged up to 2^-15 |
| phase-lock sums `sum(I^2 -+ Q^2)` | int64 over 20 dumps | `< 2^45` |
| C/N0 block sums | int64: `S2 = sum |P|^2 < 2^47`; `S4` from `(|P|^2 >> 14)^2 < 2^52` per term, x128 `< 2^59` | `s2s = S2 >> s < 2^27`, so `2 s2s^2 < 2^55`; `S4 <= S2^2` for ANY block (each `|P_k|^4 <= (sum |P_j|^2)^2`), so `n S4 / 2^2s < 2^7 * 2^54 * 1.02 < 2^62`: `d = 2 s2s^2 - n s4c` never wraps |
| false-lock sums | uint32 after scaling prompts to 12 bits | 19 terms x `2^27 < 2^32` |
| symbol sums | int32 over 10 dumps | `< 2^24` |

The C/N0 bound has to hold for any block. The tempting `n S4 <= 2 S2^2` (with `s2s < 2^30`) is only true
when `M4 <= 2 M2^2`, the very condition the estimator tests: one saturated dump
(`|P|^2 = 2 (21 * 32768)^2`) or two to five `|P| = 30 000` dumps among weak ones would make `n S4`
wrap to a positive `d` and report +inf ("perfect signal") instead of -inf ("no signal"). Tested
in `TestCN0Block` against `glonass.track.cn0_m2m4` for steady blocks (within 0.05 dB) and bursts.

Derivation of the loop arithmetic from the reference (`CarrierLoop.update`, `T` = 1 ms):
`vel += T (w0p^2 e_phi + w0f e_f)` with `e_f = dphi/T` becomes `vel += K_int e_phi + K_fll dphi`,
`w = (vel + vel_prev)/2 + K_prop e_phi`, where `K_int = T w0p^2/(2 pi) * 2^32/fs`,
`K_fll = w0f/(2 pi) * 2^32/fs`, `K_prop = 1.414 w0p/(2 pi) * 2^32/fs`; the code rate
`511000 (1 + f_d/f_k) + (B/0.25) e_code` becomes `nominal_q8 + D * round(511000 * 2^32/f_k) >> 24
+ K_dll e_code` with `D` the Doppler in carrier LSB. The DLL discriminator is
`(1 - d/2)(|E| - |L|)/(|E| + |L|)` with exact integer square roots. Angles come from an order-11
odd minimax polynomial after octant reduction (1.7e-6 rad; Horner in Q29 with one `mulhsu` per
step) on a 16-bit ratio (<= 1e-4 rad in total; the 1 ms phase noise at 45 dB-Hz is 0.13 rad).
C/N0 is Pauluzzi & Beaulieu's M2M4 on 100-dump blocks, evaluated from sums (the ratio Ps/Pn is
scale free) and a Q16 log2, in centi-dB. `trk_isqrt32` seeds within +-25 % of the root from the
bit length (1.25 x for odd, 0.875 x for even bit lengths), takes three Newton steps (relative
error 4.7e-8 plus truncation) and fixes up by at most two steps.

The streaming time-mark detector fires on the first window with `|30 - 2 mismatches| >= 26`
(ICD GLONASS 5.1 section 3.3.2.2, PDF p. 18; string structure section 4.3.3, p. 29); this equals
the reference's batch correlation with non-maximum suppression because the mark's partial
autocorrelations at shifts 1..9 leave >= 9 mismatches (`|corr| <= 12`), so no window adjacent to
the true mark can cross the threshold. The 170 symbols after a mark are paired into 85 bits as
they arrive; the 170 before it are decoded from a 200-symbol history ring (400 B per channel,
`TRK_SYM_HISTORY`, set to 0 to save the RAM) unless the previous mark already produced that
string. That decode is not done in the mark's epoch: it runs 10 bits per dump over the following
nine dumps (`TRK_DECODE_CHUNK`), oldest pair first, and the string is emitted when complete.

## Measured (tests/test_fw_track.py, 4 satellites, 3 s, 2-bit capture, integer correlator model)

| k | C/N0 | code RMS vs truth | Doppler bias vs truth | C - reference Doppler (bias / rms) | C/N0 estimate | bits (C / ref) |
|---|---|---|---|---|---|---|
| -7 | 45 | 0.0032 chip | +0.001 Hz | 0.000 / 0.01 Hz | 44.4 | 108 / 108 |
| -2 | 45 | 0.0025 chip | -0.001 Hz | 0.000 / 0.01 Hz | 44.5 | 96 / 96 |
| +3 | 36 | 0.0090 chip | -0.002 Hz | 0.000 / 0.47 Hz | 35.3 | 85 / 85 |
| +6 | 45 | 0.0024 chip | +0.001 Hz | 0.000 / 0.01 Hz | 44.5 | 117 / 117 |

All bits equal the transmitted bits, every time mark is within 2 samples of the true string
boundary and the mark lists equal the reference's; symbol boundaries and symbol edges are the
reference's. Lock loss (signal replaced by noise for 0.4 s) is detected within 70 ms, the channel
returns to pull-in and re-locks without re-acquisition; a longer gap with a 400 ms pull-in
timeout ends in `LOST` (channel disabled, lost mask set) and a restart from a new hand-off
(phase given 0.1 s before the start sample) tracks again. A hand-off 500 Hz off (the Costas/FLL
alias) goes `PULLIN -> PROBE -> PULLIN -> TRACKING` with `false_locks = 1` and ends within
0.01 Hz of the truth, like the reference. Dropping 1 or 12 records at 0.7 s leaves every later
time mark and symbol edge within 2 samples of the no-drop run, with `seq_gaps` = 1 / 12 and
`lost_symbols` = 1 / 2.

## Cost on the target (rv32im -Os, VexRiscv 48 MHz, 4 KiB direct-mapped I- and D-caches)

Measured with `firmware/host_tests/rv32sim.py` (1 cycle/instruction, +3 per taken branch, +1
load-use, +1 per mul, +33 per div, **+29 per I-fetch or load miss** in a direct-mapped 128-line
cache of 32-byte lines for both instructions and data -- the I-cache refill from block RAM
measured on hardware; the D-cache is modelled write-through without write
allocate). The window is the k=-7 record stream of the test capture through the HAL path
(`bench_service`: mailbox read + seqlock, epoch, commit): 1300 epochs covering HANDOFF, PULLIN,
lock at epoch 124, TRACKING with the 100 ms C/N0 block closes and 200 ms false-lock tests,
symbol sync, the time mark at epoch 1049 and the nine decode chunks after it. The rv32im build is
bit-exact with the host DLL over all 1300 epochs. Run `python firmware/host_tests/trk_cycles.py`
for the table.

* `.text`: track 6 868 + trk_math 1 536 + trk_nav 2 680 + trk_nco 772 = **11 856 B**; `.data` 0;
  `.bss` = the caller's `trk_manager_t` (13 464 B for 15 channels; 888 B per channel, of which
  548 B is the nav decoder incl. the 400 B history, 160 B the phase-lock ring). The bench ELF
  adds libgcc soft-float used only by the config-time gain conversion and
  `__divdi3`/`__umoddi3` used only by the channel-start LOAD arithmetic.
* Code placement: the every-epoch path is in `TRK_HOT` functions, section `.ramtext.trk_hot`,
  **124 lines = 3 968 B**, linked first and contiguously so it never evicts itself from the
  128-line I-cache; everything that runs on a few epochs per second (`cn0_block`, `false_lock`,
  `probe_*`, `fll_dphi` (pull-in only), `nav_symbol` (one epoch in ten), `nav_sync`,
  `mark_found`, `decode_chunk`, `seq_gap`, state changes) is `TRK_COLD`, section
  `.ramtext.trk_cold`, 148 lines, out of line. Both must be placed in block RAM (`.ramtext`):
  code executing in place from flash costs hundreds of cycles per miss.
* Per channel-epoch, single channel, caches warm across epochs: **TRACKING 1 780 cycles mean =
  37.1 us** (core 1 646, 4.6 I-misses, 0.0 D-misses), PULLIN 2 590 mean (the FLL and the sync
  search are cold visitors on every pull-in epoch), time-mark epoch 2 572, decode-chunk epochs
  2 551 mean / 3 138 max, all 1300 epochs 1 858 mean. 17 epochs exceed the 2880-cycle (60 us)
  budget: the cold start (5 462), the lock epoch and the C/N0 block closes (up to 4 556:
  `cn0_block` + `isqrt64` + `log2` visit ~30 cold lines and evict as many hot ones).
* **14 channels per millisecond** (hand-offs 1 ms apart, so the channels' 10 / 100 / 200 ms
  events fall in different milliseconds, as on the target), measured directly with 14
  `trk_channel_t` streaming through the D-cache: **708 us/ms mean, 864 us/ms max with caches
  warm; 812 us/ms mean, 965 us/ms max with both caches flushed before every service call** (the
  slow path having evicted everything in between). Per channel-epoch that is 2 428 / 2 784 cycles
  mean (warm / flushed).

So 14 channels would take 71..81 % of the CPU and fit real time; the carrier's images track up to 8
(`TRACK_MAX`, [configuration](../../../docs/firmware/configuration.md)). What the firmware around it has to do:

* The tracking service must pre-empt the slow path every millisecond (timer or mailbox interrupt). The
  mailbox has two banks (`bank = seq & 1`), so a service call may spill into the next millisecond once
  without losing a record, and a lost record is detected and handled rather than silently shifting the
  timing.
* The hot set leaves 4 of 128 I-cache lines for the interrupt entry and the CSR HAL, and 14 x 888 B of
  channel state cycle through the 4 KiB D-cache. An 8 KiB I-cache would make the cold visitors nearly free
  as well (1.7 misses per epoch with 256 lines), and 8 KiB of D-cache would keep all 14 channels' hot state
  resident. Neither is needed for real time.

Run the tests (about 60 s the first time, 35 s with the cached capture):

```
"<repo>/.venv/Scripts/python" -m pytest -q -o addopts="" tests/test_fw_track.py -s
"<repo>/.venv/Scripts/python" firmware/host_tests/track_build.py     # sizes only
"<repo>/.venv/Scripts/python" firmware/host_tests/trk_cycles.py      # the cost table
```
