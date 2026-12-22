# firmware/lib: the receiver's signal-processing and navigation modules (C99, freestanding)

Four libraries, each a port of a verified Python reference in `glonass/`, each tested on the
host against that reference through a mingw DLL and ctypes (`tests/`), and each
cross-compiled for the target (rv32im, ilp32, no FPU) for size and, where it matters, executed in
`firmware/host_tests/rv32sim.py` for bit-exactness and cycle counts. Nothing here touches
hardware or the SoC. They are linked into the receiver application `firmware/gnss`
(`firmware/gnss/Makefile` takes the sources from here).

| Directory | What | Reference | Runs where on the target | Tests |
|---|---|---|---|---|
| `acq/` | cold acquisition: mix + decimate a 2-bit snapshot to 1024 bins/ms on an absolute sample grid, int16 FFT search per Doppler bin, matched replica spectrum, peak/second and CFAR peak-to-mean rules, hand-off words for a correlator LOAD | `glonass/acquire_fw_model.py` (which is checked against `glonass/acquire.py`) | slow path: code in flash, tables (6.8 KiB) and work (16.4 KiB) in RAM; not real time | `tests/test_fw_acq.py` (bit-exact), `test_acquire_fw_model.py` |
| `track/` | per-channel tracking on the correlator's 1 ms records: discriminators, PLL/FLL/DLL, lock detectors, C/N0, false-lock probe, symbol sync, time marks, string bits, channel manager and HAL, seq-gap handling | `glonass/track.py` on `glonass/correlator_model.py` | **1 kHz interrupt path, block RAM** (`.ramtext.trk_hot` 3 968 B first and contiguous, then `.ramtext.trk_cold`); integer only, no libgcc calls per epoch | `tests/test_fw_track.py` |
| `meas/` | measurement formation: the straight-line fit of satellite time vs receiver sample over the last fix interval (int64 per record), evaluated at the fix sample with the string anchor (doubles per fix) | `glonass/observables.py` (spec in `glonass/scenario.py`) | `meas_fit_push` in block RAM (404 B), the rest slow path | `tests/test_e2e_c_chain.py` |
| `nav/` | navigation message (Hamming, relative code, strings 1-15, frame collector, almanac), broadcast ephemeris (ICD RK4, incremental 1 Hz propagator), WLS PVT (light time, Sagnac, troposphere, DOPs, velocity), EGM96 geoid, NMEA formatting, PVT -> NMEA glue | `glonass/navmsg.py`, `ephemeris.py`, `pvt.py`; `scripts/nmea_map.py` parses the output | slow path from flash; doubles only in `ephemeris.c`, `pvt.c`, `nav_report.c` | `tests/test_fw_nav.py`, `test_fw_pvt.py`, `test_fw_nmea.py`, `test_fw_nav_rv32.py` (rv32im in the simulator) |

A fifth directory, `engine/`, is the position engine built on `nav/`: the receiver clock, the PVT call, the
plausibility gate, the held position, time-only epochs and the position sentences, behind a three-call boundary
(`engine/engine.h`). It is linked into `firmware/gnss` (`ENGINE=local`) or runs on the carrier's STM32
(`firmware/stm32`, `ENGINE=mcu`): `docs/firmware/README.md`, "Where the position is solved".

Per-library detail: `track/README.md`, `nav/README.md`, `meas/README.md`; for `acq/` the
header `acq/acq.h` and `docs/reference/ACQUISITION_DESIGN.md`. The end-to-end run that
chains all four on the host is `firmware/host_tests/e2e_chain.py`.

## Rules every module keeps

* Plain C99, `-Wall -Wextra -Wshadow -pedantic` clean (`nav` also `-Wconversion
  -Wdouble-promotion -Werror`). No malloc, no printf, no libc in hot paths, fixed-width
  integers. Every buffer is the caller's.
* Doubles only in the slow path (`nav/ephemeris.c`, `nav/pvt.c`, `nav/nav_report.c`,
  `meas/meas_fit_solve`); never in anything called per millisecond. `track/` has no `double`
  at all and one configuration-time `float` (`trk_gains_from_bw`). The rv32im size builds audit
  this with `nm` (no `__*df3` / `__*sf3` symbols in the integer modules).
* Bit-exact where the reference is integer (`acq`, `track` hot path vs the Python models;
  rv32im builds vs the host DLLs), reference-equal to stated tolerances where it is float
  (`nav`: 0.0 m on the ephemeris vectors, 1e-8 m on the PVT vectors).
* Deterministic tests, seeded, no hardware. Build outputs go to
  `<build-root>/host_tests/` (no spaces in the path).

## Sizes on the target (rv32im, -Os unless stated; from the libraries' own reports)

| | code | data RAM | note |
|---|---|---|---|
| `acq` | 7.1 KiB (-O2) + 6.8 KiB const tables | 3 blocks 6 192 B + work 10 240 B + tables 6 980 B = 23.4 KB during a search | work area can be a union with the tracking state |
| `track` | 11 856 B (hot and cold parts in BRAM, the rest slow path) | 888 B per channel (13 464 B for 15; 548 B of it the nav decoder incl. a 400 B symbol history) | 1 780 cycles per channel-epoch; 14 channels 708-965 us/ms |
| `meas` | 2 844 B (404 B hot) | ~100 B per channel | |
| `nav` | 38.5 KB + 37.9 KB libgcc soft-double and newlib libm | 824 B per channel + 5 100 B shared + 8 KiB stack (peak 5 488 B in `pvt_solve`) | cold fix 226 ms, 1 Hz steady state 93 ms with the code in block RAM; slower from flash (`nav/README.md`) |

## Build and test

```
PY="<repo>/.venv/Scripts/python"
"$PY" -m pytest -q -o addopts="" tests/test_fw_acq.py tests/test_acquire_fw_model.py
"$PY" -m pytest -q -o addopts="" tests/test_fw_track.py
"$PY" -m pytest -q -o addopts="" tests/test_fw_nav.py tests/test_fw_pvt.py tests/test_fw_nmea.py
"$PY" -m pytest -q -o addopts="" tests/test_fw_nav_rv32.py        # rv32im in the simulator, ~20 s
"$PY" -m pytest -q -m slow tests/test_e2e_c_chain.py              # all four chained, ~2 min (slow tier)
"$PY" firmware/host_tests/track_build.py                                   # track: DLL + rv32im sizes
"$PY" firmware/host_tests/trk_cycles.py                                    # track: cycle table
"$PY" firmware/host_tests/build_nav_dll.py --riscv                         # nav: DLL + rv32im sizes + float audit
"$PY" firmware/host_tests/cycle_estimate.py                                # nav: calibrated cycle/stack table
make -C firmware/lib/acq host size                                         # acq: DLLs + rv32im sizes
```

The host DLLs rebuild themselves when a source changes. Toolchains: mingw-w64 gcc 15.2
(`<mingw-gcc>`, see `glonass/devpaths.py`), xPack riscv-none-elf-gcc 15.2 (`-march=rv32im
-mabi=ilp32`), GNU make 4.4.1; their locations come from `glonass/devpaths.py` (environment
variables `MINGW_GCC_DIR`, `RISCV_GCC_DIR`, `XPACK_BUILD_TOOLS_DIR`; `acq/Makefile` reads the same
variables). Without the mingw-w64 gcc the host tests skip.

## How firmware/gnss links them

What the libraries need from the firmware that links them; `firmware/gnss` provides all of it
(its linker script, 1 kHz correlator interrupt and HAL):

* Linker script: `.ramtext.trk_hot` first and contiguous, then `.ramtext.trk_cold`, then the
  rest of `.ramtext` (`meas_fit_push`, the interrupt entry and the CSR HAL, which share the 4
  spare I-cache lines); an assert of >= 8 KiB of stack for the task that calls `pvt_solve`.
* A 1 kHz service (correlator IRQ or timer) that calls `trk_manager_service` and
  `meas_fit_push` and pre-empts the slow path; the two-bank mailbox tolerates one spill of the
  1 ms slot; a lost record is detected through the record `seq` and handled.
* One 48-bit sample counter shared by the capture engine, the correlator and the virtual
  front end (acquisition hands a code phase referred to a capture start sample to the
  correlator's `LD_START_SAMPLE`).
* `acq` const tables copied from flash to RAM at the start of a search (data reads from the
  memory-mapped flash are uncached).
