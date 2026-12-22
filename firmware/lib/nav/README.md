# firmware/lib/nav: GLONASS L1OF navigation library (C99, freestanding)

The slow-path firmware modules of the receiver: navigation-message decoding, broadcast
ephemeris propagation, single-point PVT and NMEA output.  Each module is a line-by-line port
of a Python reference in `glonass/` and is host-tested against it through a mingw DLL
(`tests/test_fw_nav.py`, `test_fw_pvt.py`, `test_fw_nmea.py`; 47 tests, ~4 s), and the
rv32im build is executed in an instruction-set simulator against the same DLL
(`tests/test_fw_nav_rv32.py`; 9 tests, ~20 s), which is also where the cycle and stack
numbers below come from.

| module | reference | arithmetic | what it does |
|---|---|---|---|
| `navmsg.c` | `glonass/navmsg.py` | integer only | 85-bit string words, Hamming check/single-error correction (ICD 5.1 4.7), relative code, Manchester symbols -> bits, field extraction strings 1-15 (Tables 4.5/4.6/4.9/4.11), symbol-stream string assembler (time-mark lock), frame collector -> raw ephemeris + shared almanac table |
| `ephemeris.c` | `glonass/ephemeris.py` | double | raw fields -> SI, `glo_sat_state` (ICD A.3.1.2 RK4 with J2 + lunisolar terms), clock bias, incremental propagator for a 1 Hz loop, calendar (N_T/N_4, UTC) |
| `pvt.c` | `glonass/pvt.py` | double | WLS solver (light-time/Sagnac, Saastamoinen troposphere, elevation mask, weights, DOPs, residuals, velocity from Doppler, status codes), pseudorange formation from correlator snapshots, receiver clock model.  `pvt_solve` = the reference; `pvt_solve_prop` + `skip_coarse` = the 1 Hz path (below) ; `pvt_solve_time` = the time-only solution at a held position (below) |
| `geoid.c` | GeographicLib EGM96 | integer only | 10x10 degree EGM96 geoid table, bilinear, cm output |
| `nmea.c` | `scripts/nmea_map.py` (parser) | integer only | GGA, RMC, GSA, GSV (multi-sentence), VTG, ZDA with checksums; own fixed-point formatting, no libc |
| `nav_report.c` | -- | double (glue) | `pvt_solution_t` -> `nmea_fix_t`: UTC, MSL altitude via geoid, speed/course, satellite lists |
| `nav_kf.c` | `glonass/nav_kf.py` | double | the navigation Kalman filter of the STM32 engine: position, velocity, clock and per-satellite bias states, each pseudorange and Doppler as a scalar update on `pvt_linearize` (pvt.c's satellite model), static / walking / vehicle models, start and restart from the snapshot solutions.  Not in the FPGA firmware: it builds pvt.c with `PVT_LINEARIZE=0`.  `tests/test_fw_nav_kf.py` runs it beside the Python reference |

Headers document the units, conventions and ICD page numbers; `pvt.h` holds the complete
measurement model.  `nav_common.h` has the constants (PZ-90.11, WGS-84).

## Build and test

```
# host DLL (mingw-w64) + the reference-agreement tests; the DLL rebuilds itself when a source changes
"<repo>/.venv/Scripts/python" -m pytest -q -o addopts="" tests/test_fw_nav.py tests/test_fw_pvt.py tests/test_fw_nmea.py
# rv32im build run in the simulator: bit-exactness vs the DLL, measured cycles, stack (~20 s)
"<repo>/.venv/Scripts/python" -m pytest -q -o addopts="" tests/test_fw_nav_rv32.py
# RISC-V (rv32im/ilp32, -Os) sizes and soft-float audit; the cycle/stack measurement with its table
python firmware/host_tests/build_nav_dll.py --riscv
python firmware/host_tests/cycle_estimate.py
```
Outputs go to `<build-root>/host_tests/` (`fwnav.dll`, `riscv/*.o`, `riscv_sizes.json`,
`rv_nav/nav_bench.elf` + `*.su`, `cycle_estimate.json`).  `firmware/host_tests/fwnav.py` is the ctypes
mirror of the headers; it asserts every struct size against the compiler, so a layout drift fails
immediately (the simulator does the same against the rv32im build before copying bytes in and out).
`firmware/host_tests/nav_bench.c` + `nav_bench.ld` are the bare-metal harness the simulator drives
(`rv32sim.py`, shared with `firmware/lib/track`).  Compiler flags for the firmware sources:
`-std=c99 -Wall -Wextra -Wshadow -Wconversion -Wdouble-promotion -pedantic -Werror` (clean).

## Agreement with the Python references (host tests)

* navmsg: Hamming check bits, every single-bit error (corrected/check-bit/erased), all double
  errors, relative code, field pack/unpack of every kind with random values, and a whole
  superframe (75 strings + almanac) through assembler + frame collector: bit-identical to
  `glonass.navmsg`, including the emitted string indices and the inverted-polarity case.
* ephemeris: `glo_sat_state` vs `ephemeris.sat_state` on all 48 RINEX records x 9 offsets:
  0.0 m / 0.0 m/s / 0.0 s (same operation order; requirement was 1 mm / 1e-9 s).
  RK4 step 60 s vs 5 s: 0.45 mm; 300 s vs 5 s: 0.28 m (ICD PDF p.56).
  Incremental propagation (1 s steps for 20 min) vs direct: 0.86 mm.
* pvt: all 7 reference vectors in `tests/data/pvt_vectors.json`: ECEF within 1e-8 m (requirement
  1 cm), same iteration counts, exclusions, residuals, DOPs, velocities, and the same error
  statuses (TOO_FEW_SATELLITES, RESIDUALS, EPHEMERIS_AGE); further error paths exercised
  (BAD_INPUT variants, NO_CONVERGENCE, SINGULAR_GEOMETRY via PDOP, IMPLAUSIBLE_SOLUTION, mask).
  Warm start `x0` = last fix: 8 -> 5 iterations with the reference's coarse+fine sequence,
  8 -> 2 with `skip_coarse` (same fix to 1e-3 m; without `x0` the flag changes nothing).
  `pvt_solve_prop` over six 1 Hz epochs: 0.02 mm from `pvt_solve`, 2 iterations per epoch.
* pvt integrity (`glonass/pvt.py` notes steps 9-10, `pvt.h` PVT_FDE_MIN_USED): fault
  detection on the weighted SSE (chi-square limit `raim_scale` 3.3 x the 1e-4 quantile -- the live
  sky's 1 420 height-aided 4-satellite fixes had SSE <= 38 under the dof-1 limit 50,
  none refused) besides the 100 m residual test; identification with >= 2 redundancies by
  `w v^2 / (1 - h)` (the satellite whose exclusion best restores consistency), refused when another
  exclusion would restore it too and move the position > `raim_ambiguity_m` (50 m) away; the same
  on the range rates (`sigma_rr_mps` 0.5 / sin el), which also names the satellite the position test
  cannot (a clock running off moves code and carrier together); height-aided fixes hold the vertical
  velocity too (`height_aid_vsigma_mps` 1: the live 4-satellite height-aided fixes had reported 4 m/s
  median, 486 m/s at the 99th percentile, 10 km/s at worst, for a static antenna -- replayed with
  IGS orbits: 0.04 m/s median, 0.11 m/s max).  `test_fw_pvt.py`: six-satellite subsets of the test
  epoch where the old largest-residual rule (`raim_scale` 0) excluded a healthy satellite and
  reported 230 m - 1.9 km now exclude the faulty one or refuse; a 40 m/s range-rate fault excluded
  (9 satellites) or refused (5); C and Python agree on every outcome.  `pvt_config_t` +40 B.
* rv32im build (simulator, `test_fw_nav_rv32.py`): cold 8-satellite fix and RK4 step bit-identical
  to the host DLL (newlib libm vs mingw libm makes no difference), NMEA text identical.
* nmea: every sentence parses in `scripts/nmea_map.py` with matching lat/lon (1e-7 deg),
  altitude, DOPs, time/date, speed/course, satellite lists (IDs 65..96 = slot + 64), and passes an
  independent checksum; no-fix epochs; GSV 1..4 sentences; course field empty below 0.1 m/s.
* geoid: table nodes exact; bilinear vs EGM96 at 33 off-node points: RMS 4.6 m, max 14.1 m
  (35N 75E, Karakoram); Moscow/Easter Island/Wettzell within 1.5 m.

## Measurement model (summary; full text in `pvt.h`)

Receiver time is the sample counter: `t_rx(n) = T_RX0 + n / 19.2e6` s, anchored once at
`max_i t_sv_i + 68 ms` (`pvt_rx_time_init`) so pseudoranges come out near their true 65..90 ms;
the solver estimates whatever bias that leaves (`clock_bias_s`), and `time_s = t_rx - bias` is
GLONASS time.  For channel `i` with epoch record `(EPOCH_SAMPLE g, CODE_FRAC, CODE_FCW)` and the
decoded string timing (string start `tk + 2(m-1)`, `ms` code epochs since its first symbol):

```
t_sv_i(g)      = string_start + 1e-3*ms + (CODE_FRAC/2^32)/511000
t_sv_i(n_meas) = t_sv_i(g) + (n_meas - g) * (CODE_FCW/2^32)/511000      (extrapolate <= 1 ms)
P_i            = c * wrap(t_rx(n_meas) - t_sv_i(n_meas))
```
Times are carried as whole seconds + fraction (`pvt_time_split_t`): a seconds-of-day double
resolves only 1.5e-11 s = 4.4 mm of range (test: 1.15 mm fix error), the split form gives 1e-5 m.
Doppler = `CARR_FCW/2^32 * fs - (f_k - 1602 MHz)`.

## The 1 Hz path: `pvt_solve_prop` + `skip_coarse`

`pvt_solve` is the reference: every fix integrates each satellite from tb (10 RK4 steps of 60 s at
10 min from tb, 30 at 30 min) and runs the coarse phase (no mask/troposphere/weights) before the
fine one -- even from a warm start `x0`, where the coarse phase first moves x away from the last
fix and the fine phase then needs 4 iterations to walk it back (measured: 5 iterations, not 3).
The firmware loop uses two additions that keep the reference behaviour as the default:

* `pvt_config_t.skip_coarse` (with `has_x0`): the fine phase starts directly at `x0`; 2 iterations
  from the previous fix.
* `pvt_solve_prop(..., prop_by_slot, ...)`: per-slot `glo_prop_t` kept by the caller across fixes;
  the satellite state is `glo_sat_state_incremental` from the state left by the previous fix (one
  RK4 step of ~1 s per satellite), re-integrating from tb after a gap > `PVT_PROP_MAX_GAP_S`
  (120 s) or an ephemeris change.  A NULL entry falls back to `glo_sat_state`.

## Time-only solution at a held position: `pvt_solve_time`

The receiver clock bias from >= 1 satellite when the antenna position is known (survey-in or entered,
`firmware/lib/engine/engine.h`): the PVT's steps 1-3 and its light-time / Sagnac / mask / troposphere evaluation, once,
at the held position; then a linear estimate of the bias with the position offset as three more parameters
under the prior N(0, sigma_p^2 I) -- the held position's error is correlated across the lines of sight (a
one-sided sky sees nearly the same error on every one, and the bias absorbs it).  Stated sigma from (2 sigma_m /
sin el)^2 + code noise, x max(1, SSE/dof); one satellite has dof 0 and nothing to cross-check.  2+ satellites:
the chi-square test (the prior term included) and the range-rate test; 3+: every single exclusion tried, an
ambiguous pick refused.  Drift from the range rates with the receiver static.  Reference
`glonass/pvt.py solve_time` (its docstring is the specification), parity `tests/test_fw_time_solve.py`
(clock bias to 0.03 mm of range, sigma to 1e-9).  Stack: at most `PVT_TIME_MAX_SATS` (10) observations, and
the linear part / output in a noinline stage that runs after `evaluate()` -- the chain stays below
`pvt_solve_prop > evaluate > libm` (`host/gnss_map.py`).

## Footprint (rv32im, -Os, `riscv_sizes.json`)

| module | .text | notes |
|---|---|---|
| navmsg | 5 940 | no soft-float, no libm |
| ephemeris | 5 328 | libgcc double ops, sqrt/ceil/fabs/fmod |
| pvt | 17 216 | + sin/cos/atan/atan2/asin/exp/pow/floor |
| geoid | 2 220 | 1 368 B of that is the table; no soft-float |
| nmea | 4 709 | no soft-float, no libm |
| nav_report | 3 120 | double glue |
| whole library linked with libm + libgcc | 72 208 | of which ~37.9 KB is libgcc soft-double + newlib libm |

**RAM** (`test_ram_footprint_per_channel`, sizes from the compiler; stack from the simulator):

| | bytes |
|---|---|
| per channel: `nav_asm_t` 288 + `nav_decoder_t` 256 + `glo_eph_t` 152 + `glo_prop_t` 72 + `pvt_obs_t` 40 + `nav_report_sat_t` 16 | 824 |
| 14 channels | 11 536 |
| shared: `nav_almanac_t` 1 452 + `pvt_solution_t` 2 112 + `pvt_config_t` 264 + `nmea_fix_t` 160 + `nav_string_t` scratch 56 + `pvt_rx_clock_t` 32 + NMEA output buffer 1 024 | 5 100 |
| stack budget for the nav path (peak measured 5 488 B in `pvt_solve`, see below) | 8 192 |
| **total** | **24 828** |

The stack matters: `pvt_solve_prop` has a 4 336 B static frame (`-fstack-usage`), because the
`PVT_MAX_SATS = 16` working arrays (`pr`, `ev`, `G`, `v`, `w`) live on it, and the simulator's
high-water mark during a cold fix is 5 488 B (steady state 5 424 B, NMEA 400 B).  This frame sits on the
receiver firmware's deepest stack path, so the velocity step reuses `G` / `v` / `w`, and the DOPs are a
noinline function of their own.
The firmware linker script must give the task that calls the solver >= 8 KiB of stack (or the
arrays move to a static area, which changes nothing else).  No heap.  Everything above fits the
~40 KB data budget with the tracking state (`firmware/lib/track`) still to add.

**Float audit**: `navmsg.o`, `nmea.o`, `geoid.o` reference no `__*df3`/`__*sf3` and no libm
symbol (checked by `nm` in `test_riscv_sizes_and_soft_float_audit`; source scan too).
Doubles occur only in `ephemeris.c`, `pvt.c` and the `nav_report.c` glue -- all slow path
(per fix, not per millisecond).  No `float` anywhere (`-Wdouble-promotion` clean).

## Measured cycles for one PVT fix (`cycle_estimate.py`, `test_fw_nav_rv32.py`)

Method (no hardware, but nothing static): the library is cross-compiled for rv32im (-Os, newlib
libm + libgcc soft double) with `nav_bench.c`, and the ELF is *executed* by `rv32sim.py` with the
SoC's caches modelled (4 KiB direct-mapped I- and D-cache, 32-byte lines).  The simulator's cycle
model (1/instruction, +3 taken branch, +1 load-use, +1 mul, +33 div, +29 per miss from BRAM) is
calibrated on one kernel that was timed on hardware: `rk4_glonass` of
`firmware/host_tests/rk4_kernel.c`, on an earlier development board with the same CPU, clock and caches.
The simulator links and runs it too, and its result matches the board's checksum word.  Two unknowns, two
board timings of the same warm step: 65 844 cycles from BRAM and 840 861 from flash at 12 MHz (a flash refill
costs 1 090 cycles there, 568 at 24 MHz) give the kernel's real miss count (731 per step), then `a` = 0.69 for
the core cycles (VexRiscv "standard" predicts branches; the flat 3-cycle penalty is pessimistic) and `k` = 0.68
for the simulated I-misses (a direct-mapped cache's conflict misses depend on where the linker put each
function, and this ELF is not laid out like the board image).  Cross-checks on the two board points not used
in the fit: flash at 24 MHz predicted 459 k vs 468 k measured (-1.8 %), cold BRAM step 68.1 k vs 68.4 k (-0.4 %).
Every per-fix measurement starts with cold caches (the tracking loop owns them in between).

| phase (8 satellites, Wettzell, 10 min from tb) | BRAM | flash @24 MHz | flash @12 MHz |
|---|---|---|---|
| `glo_rk4_step` 60 s (warm) | 1.0 ms | 7.9 ms | 14.6 ms |
| `glo_sat_state` from tb, 1 satellite (10 steps) | 9.9 ms | 83 ms | 154 ms |
| **cold fix** `pvt_solve`, 8 iterations + final evaluation | **226 ms** | **1.99 s** | **3.70 s** |
| warm `x0`, reference coarse+fine, 5 iterations | 201 ms | 1.76 s | 3.28 s |
| warm `x0` + `skip_coarse`, 2 iterations | 162 ms | 1.41 s | 2.62 s |
| **steady state** `pvt_solve_prop` + `x0` + `skip_coarse`, 2 iterations | **91 ms** | **815 ms** | **1.52 s** |
| `glo_sat_state_incremental` +1 s, 1 satellite | 1.1 ms | 10.0 ms | 18.7 ms |
| `nav_report_fix` + `nmea_epoch` (420 B) | 2.1 ms | 15.3 ms | 28.2 ms |
| **1 Hz steady state incl. NMEA** | **93 ms** | **831 ms** | **1.55 s** |

The two flash columns are the development board's flash.  The carrier refills a cache line faster (377 cycles from its
flash in the XIP fallback, less from the SDRAM: [the CPU budget](../../../docs/CARRIER_BRINGUP.md)), and in the
primary image the STM32 solves the position, in 18 ms per second ([firmware/stm32](../../stm32/README.md)).

Bounds for the cold fix from BRAM: 130 ms if no instruction ever missed the I-cache, 270 ms if
every simulated miss is taken at face value (`k` = 1).  A cold fix touches 1 105 distinct 32-byte
lines = 35 KB of code (soft-double + libm + `pvt.o` + `ephemeris.o`) against a 4 KiB I-cache and
takes 230 k simulated I-misses; from BRAM the refills are ~40 % of the time, from flash they are
nearly all of it -- which is why the flash factor is x8.8 for the fix, not the x7 of the small RK4
kernel.

Against a budget of 300 ms per fix: **from block RAM the PVT fits** -- 226 ms for a cold fix and 93 ms per second in
steady state.  **From that flash it does not**, not even in steady state.  What helps, in order of leverage:

1. Run it somewhere faster than flash: the SDRAM (`ENGINE=local` in an SDRAM image) or the STM32 (`ENGINE=mcu`).
2. Run the 1 Hz loop as `pvt_solve_prop` with `x0` = last fix and `skip_coarse`: 226 -> 93 ms.
3. If only flash is available: the steady state costs the same whatever the RK4 step (the incremental path is already
   one step per satellite; the WLS is the cost), and `step_s` = 300 s (3 RK4 steps per satellite from tb, 0.28 m
   orbit error) shortens the first fix by about a quarter.  The tracking path is untouched by any of this (integer
   only, `navmsg.c` for the 10 ms symbols).

## Decisions and caveats

* Slot range is 1..32 (`GLO_MAX_SLOT`): the RINEX fixture carries R25-R27 test satellites and
  the almanac slot field is 5 bits; NMEA IDs 65..96 cover it.
* The frame collector re-completes the ephemeris at string 5 of every frame (N4 arrives there),
  exactly as `navmsg.NavDecoder`; consumers should key on the (slot, tb) change.
* The string assembler needs the time mark *before* the first string to lock, so the very first
  string of a stream is lost (0.3 s latency for every string thereafter), as in the reference.
* The Hamming decoder erases a lone beta8 error (ICD wording followed, as in the reference).
* `nav_report_fix(rx_day, ...)`: `rx_day` is the Moscow-time day of the *receiver* epoch
  `sol->time_s`, which the caller keeps; `eph->day` is the day of tb and lags it for up to 30 min
  after Moscow midnight (rule in `nav_report.h`).  No-fix epochs carry the satellite list but no
  time/date fields (the clock bias is unsolved).
* Geoid: 10 deg table; MSL altitude typically within ~5 m of EGM96, up to ~15 m in the Himalaya /
  Indonesia; the geodetic position is unaffected.  The table comes from GeographicLib (`geoid.c`).
* `nmea.c` prints minutes with 6 decimals (1e-7 deg inputs); sentence order per epoch is
  ZDA, GGA, RMC, GSA, GSV..., VTG (same as `scripts/nmea_sim.py`).  The course field is empty below
  `NMEA_COURSE_MIN_MMPS` = 0.1 m/s (a static receiver would otherwise print the heading of its
  velocity noise).
* The PVT needs doubles (`glonass/pvt.py` notes: float32 is off by metres at 2.2e7 m ranges); what
  they cost in software is quantified above.
* Cycle numbers are a calibrated model, not a board measurement: the core scale is anchored on one
  kernel (2 % on the held-out points) and the I-miss count of the nav code depends on the final
  firmware image layout; treat the BRAM figures as +-15 % and the flash figures as +-30 %.
