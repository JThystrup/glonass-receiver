# firmware/host_tests: PC-side harnesses for firmware/lib (no hardware)

Everything the `tests/test_fw_*.py` and `test_e2e_c_chain.py` suites need to run the C
modules of `firmware/lib` on the PC: build helpers for the mingw DLLs and the rv32im objects,
ctypes bindings, a small RV32IM instruction-set simulator with a VexRiscv cycle model, the
cycle-measurement scripts whose tables the library READMEs quote, and the end-to-end chain
driver. Nothing here is part of the firmware image and nothing opens a serial port.

| File | Role | Used by |
|---|---|---|
| `track_build.py` | builds `firmware/lib/track` + `track_host.c` into `host_tests/track_host/track_host.dll` (mingw, -O2 -fwrapv) and cross-compiles the module for rv32im (-Os), reporting `.text/.data/.bss` per object; links `rv_bench.elf` | `test_fw_track.py`, `trk_cycles.py`; run as a script for the size report |
| `track_host.c` | host glue around the tracking module: opaque handles, a `trk_hal_t` made of queues (records in; commits, loads, symbols, strings, state changes out), exports of the integer primitives for unit tests against numpy | `test_fw_track.py` |
| `rv_bench.c`, `rv_bench.ld` | bare-metal rv32im harness for the tracking module: `bench_step` (one channel) and `bench_service` (n channels through the HAL path with per-channel mailboxes); HAL stand-ins are `TRK_HOT` like the SoC's CSR HAL must be | `rv32sim.py`, `trk_cycles.py`, `test_fw_track.py::TestRiscV` |
| `rv32sim.py` | RV32IM simulator (RV32I + M, no CSRs, no compressed) with a documented VexRiscv-flavoured cycle model: 1 cycle per instruction, +3 per taken branch/JAL/JALR, +1 load-use, +1 per MUL, +33 per DIV, and optional direct-mapped 4 KiB I- and D-caches (32-byte lines, +29 cycles per miss, write-through no-allocate D-cache, state persistent across calls, `flush_caches()`); reports instructions, cycles, misses and distinct I-cache lines touched | both benches |
| `trk_cycles.py` | cycle cost of tracking on the real k = -7 record stream: single channel by state (1 300 epochs), and 1-15 channels per millisecond with warm or flushed caches; the numbers in `firmware/lib/track/README.md` | `test_fw_track.py::TestRiscV`, README table |
| `build_nav_dll.py` | builds `firmware/lib/nav` + `host_api.c` into `host_tests/fwnav.dll`; `--riscv` also builds the rv32im objects, prints sizes and runs the soft-float audit (`riscv_sizes.json`) | `fwnav.py`, `test_fw_nav.py` |
| `host_api.c` | extra DLL entry points: `sizeof` of every mirrored struct (so the ctypes layouts are asserted), flat-array wrappers for `pvt_solve` and friends | `fwnav.py` |
| `fwnav.py` | ctypes bindings for the nav DLL, field-for-field mirrors of the headers, `check_layout()` | nav tests, `e2e_chain.py` |
| `nav_bench.c`, `nav_bench.ld` | bare-metal rv32im harness for the nav library (cold fix, warm starts, `pvt_solve_prop` steady state, RK4 steps, NMEA), linked with newlib libm + libgcc and with the calibration kernel | `cycle_estimate.py` |
| `rk4_kernel.c`, `rk4_kernel.h` | the calibration kernel: one ephemeris integration step in soft double, timed on hardware (an earlier development board with the same CPU, clock and caches) | `cycle_estimate.py` |
| `cycle_estimate.py` | executes `nav_bench.elf` in `rv32sim.py` with the caches modelled, cold caches per fix; calibrates the cycle model on the kernel timed on hardware (core scale a = 0.69, I-miss scale k = 0.68; the two timings it was not fitted on within 2 %) and reports ms per phase from BRAM / flash 24 MHz / flash 12 MHz, the stack high-water mark and `-fstack-usage` frames; writes `host_tests/cycle_estimate.json` | `test_fw_nav_rv32.py`, `firmware/lib/nav/README.md` |
| `e2e_chain.py` | the firmware main loop in prototype: `acq` on capture-buffer snapshots, the integer correlator model as the RTL stand-in, `track` per record through the HAL, `nav` decode per string, `meas` fit per record and per fix, PVT + NMEA at the epoch; results kept in plain Python containers for comparison with the Python chain and the truth | `test_e2e_c_chain.py` |

## Commands

```
PY="<repo>/.venv/Scripts/python"
"$PY" firmware/host_tests/track_build.py            # track DLL + rv32im sizes
"$PY" firmware/host_tests/trk_cycles.py [n_epochs] [n_ch] [n_ms]
"$PY" firmware/host_tests/build_nav_dll.py --riscv  # nav DLL + rv32im sizes + float audit
"$PY" firmware/host_tests/cycle_estimate.py [--sats 8] [--json out.json]
```

Outputs: `<build-root>/host_tests/` -- `track_host/track_host.dll`,
`rv/{track,trk_math,trk_nav,trk_nco}.o` + `rv_bench.elf`, `fwnav.dll`, `riscv/*.o` +
`riscv_sizes.json`, `rv_nav/nav_bench.elf` + `*.su`, `cycle_estimate.json`, `e2e/*.dll`,
`captures/` (the cached 4-satellite test capture). Override the root with `GLONASS_HOST_TESTS_BUILD`.

Toolchains (locations from `glonass/devpaths.py`, overridable with MINGW_GCC_DIR / RISCV_GCC_DIR; tests skip when absent): mingw-w64 gcc 15.2
in `<mingw-gcc>/bin` (the DLLs are linked with
`-static-libgcc`, or the tests add that directory with `os.add_dll_directory`), xPack
riscv-none-elf-gcc 15.2 in `<riscv-gcc>/bin`.

## What the cycle numbers are, and are not

`rv32sim.py` is a functional simulator with a cycle *model*, not a VexRiscv RTL simulation.
The tracking figures use the model as documented (flat 3-cycle taken-branch penalty, 29 cycles
per miss from block RAM, measured on hardware); the nav figures apply the
two-parameter calibration of `cycle_estimate.py` (the `rk4_glonass` kernel, timed on hardware, runs
bit-identically in the simulator; a = 0.69 says the flat branch penalty is pessimistic for the
`standard` VexRiscv, k = 0.68 corrects the direct-mapped conflict misses of an ELF laid out
differently from the board image). Treat BRAM figures as about +-15 %, flash figures as
+-30 %; the tracking numbers are uncalibrated and therefore on the pessimistic side. The running
firmware measures itself: the `$PGLNS,P` line and its registers ([registers](../../docs/firmware/registers.md)).
