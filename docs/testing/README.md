# How the project is tested

The receiver is tested in layers, from Python unit tests up to a board on the real sky. Everything except the last two layers runs on a PC with no hardware attached. Those two need a carrier board: the first one has been brought up and has tracked real satellites, and this page says what has been done on it and what has not.

## The idea

A satellite receiver is hard to debug on a roof: you cannot control the sky. So the project builds every block three times (Python, Verilog, C) and checks each against the one before it, then feeds the whole receiver a simulated sky built from real broadcast orbits, where the true position is known.

```
Python reference (glonass/)           defines the behaviour
   |  bit-exact / word-for-word / within a stated tolerance
   v
Verilog blocks (gateware/rtl)         tested in simulation against the Python models
C firmware (firmware/lib, gnss)       compiled for the PC and tested against the Python models
   |
   v
whole receiver on the PC              scenario in, NMEA out, graded against the truth
   |  + 89 injected faults
   v
board checks, then the real sky       the first board: brought up, 2D fixes by a window
```

## The layers

| Layer | What it proves | Run it | Needs |
|---|---|---|---|
| Python unit tests | the reference receiver is right; the host tools work against fake boards | `pytest` | Python |
| RTL testbenches and bit-exact regressions | each Verilog block matches its testbench and its Python model | `bash gateware/sim/run_all.sh` | Icarus Verilog (OSS CAD Suite); Verilator optional |
| Host-compiled firmware | the C libraries match Python; the whole firmware, run on the PC, gets the right fix | `pytest` (the `test_fw_*` files) | mingw-w64 gcc |
| Fault injection | the receiver survives 89 injected faults without reporting a wrong fix | `.venv/Scripts/python scripts/fault_matrix.py` | mingw-w64 gcc |
| Carrier tests | the SoC generator, the flash map, the boot of the receiver images in a model of the SoC, the link to the STM32, the position engine on the STM32, the programming tool | `pytest` (the `test_carrier_*` files and others, [listed below](#the-carriers-tests)) | Python; some need LiteX, a RISC-V compiler or the mingw-w64 gcc |
| Board checks | each hardware block of a carrier works | [the bring-up procedure](../CARRIER_BRINGUP.md), then `.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier` on a receiver image | a carrier |
| On-air checks | live signals give fixes | a logger on the receiver | a carrier, RF module, antenna |

[tests/README.md](../../tests/README.md) lists the test files. [Fault injection](fault-injection.md) has its own page.

**Status.** The first five layers run without hardware, so what they prove is **Simulation only**, and it stays that where the board now agrees. The two hardware layers have begun, on the first board:

* **Board checks: Verified on hardware**, by hand: the self-test image, the flash, the RF module's clock and configuration, the SDRAM memory test, the STM32 link's counters and the position engine on the STM32, in steps 1 to 10 of [the bring-up record](../CARRIER_BRINGUP.md). The script `board_selftest.py` is **Not yet tested** there: nothing records a run of it.
* **On-air checks: Verified on hardware**, in part. Real satellites were tracked and their data decoded, and a 64-hour run with the antenna indoors by a window and its height held gave a position fix in 86 % of the seconds: [Status](../STATUS.md) has the figures. **Not yet tested**: a fix under an open sky, a fix without a held height, the time to a first fix, and the PPS edges against a real clock (the PPS logic is tested in simulation).

### The carrier's tests

These run in the default tier unless marked slow, and none needs a board. Each skips, with a report at the end of the run, if its tool is missing.

| File | What it checks |
|---|---|
| [test_boards.py](../../tests/test_boards.py), [test_carrier_soc.py](../../tests/test_carrier_soc.py), [test_carrier_lpf.py](../../tests/test_carrier_lpf.py) | the board profile (clocks, flash map, pins), what the carrier SoC generator emits, the constraint file generated from the pin table |
| [test_carrier_boot.py](../../tests/test_carrier_boot.py), [test_carrier_cpu.py](../../tests/test_carrier_cpu.py), [test_carrier_led.py](../../tests/test_carrier_led.py) | the receiver images boot to NMEA in a RISC-V model of the SoC, as the carrier's BIOS hands over (7 slow); the CPU budget and channel cap; the single status LED |
| [test_xip.py](../../tests/test_xip.py), [test_soc_build.py](../../tests/test_soc_build.py) | the flash map, the firmware slot's format and the built images; a build that failed its clock or timing rules is refused, and so is a firmware built for another SoC |
| [test_carrier_load.py](../../tests/test_carrier_load.py), [test_ecp5_jtag.py](../../tests/test_ecp5_jtag.py) | `carrier_load.py` against a stubbed subprocess: every command line and every refusal; its `--backend segger` path against a bit-level model of the FPGA's JTAG port and its flash |
| [test_carrier_update.py](../../tests/test_carrier_update.py) | [updating over USB](../guides/updating-the-receiver.md): the firmware's update service and the PC tool together, with every refusal, a lost connection and the recovery through the BIOS |
| [test_mcu_link.py](../../tests/test_mcu_link.py), [test_mculink_gateware.py](../../tests/test_mculink_gateware.py) | the FPGA to STM32 link: the frame model, then the gateware against it (1 slow) |
| [test_stm32_link.py](../../tests/test_stm32_link.py), [test_stm32_clock.py](../../tests/test_stm32_clock.py), [test_stm32_build.py](../../tests/test_stm32_build.py), [test_stm32_cosim.py](../../tests/test_stm32_cosim.py) | the STM32 firmware on the host: its link module and clock plan, the cross-build, and a co-simulation with the gateware (1 slow) |
| [test_engine_msg.py](../../tests/test_engine_msg.py), [test_engine_cosim.py](../../tests/test_engine_cosim.py), [test_stm32_merge.py](../../tests/test_stm32_merge.py), [test_stm32_display.py](../../tests/test_stm32_display.py) | the position engine on the STM32: its messages; the receiver firmware and the STM32's engine run together on the PC and compared with the engine inside the receiver (2 slow); how the STM32 merges its sentences into the USB stream; the e-ink status screen, drawn on the PC |
| [test_stm32_settings.py](../../tests/test_stm32_settings.py), [test_stm32_battery.py](../../tests/test_stm32_battery.py) | the settings the STM32 keeps in its flash, also when the power goes in the middle of a write; the battery gauge's code against a model of the gauge |

### The on-board self-test

Two checks run on the carrier itself:

1. **The self-test image**, `gateware/litex/carrier_selftest.py`. It has no CPU and needs no flash content or RF module. You load it over JTAG with `carrier_load.py sram`, and it blinks the LED from the FPGA's own oscillator, and blinks differently once the RF module's clock reaches the FPGA. It is for the first power-up only. **Verified on hardware** on the first board: one flash per period without the module and a double flash with it, 2.358 kHz on TP6 and 18.74 kHz on TP7 ([steps 4 to 6 of the bring-up record](../CARRIER_BRINGUP.md#4-sram-load-of-the-self-test-no-rf-module)).
2. **The register self-test**, `scripts/board_selftest.py`. With the receiver running it reads registers the firmware already serves and prints one verdict per block (host link and CPU, front-end configuration, clock input, sample clock, correlator, health, margins, time and PPS, held position, satellite search). It writes nothing to the board. **Not yet tested** on the first board. Registers it reads have been read there by other means: BOOT_FLAGS came back `0x79`, the value with every start-up check of a live build passed ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)).

## Test tiers

`pytest` runs the **default tier**. The long end-to-end tests carry the `slow` marker and are left out.

| Tier | Command | Tests | Time on 2026-12-22 |
|---|---|---|---|
| default | `.venv/Scripts/python -m pytest` | 1,536 | 78 min |
| slow only | `.venv/Scripts/python -m pytest -m slow` | 57 | 5 h 27 min |
| both | `GLONASS_SLOW=1 .venv/Scripts/python -m pytest` | all | |

All of them passed. 268 of the default tier are the checks of this documentation, a set per page, so that count moves when a page is added. Other steps ran on the same PC at the time; alone, a tier is faster. (`.venv/bin/python` on Linux.) The marker and the default come from `pyproject.toml` (`addopts = "-q -m 'not slow'"`), and `GLONASS_SLOW=1` is handled in [conftest.py](../../conftest.py). A `-m` you type yourself replaces the default.

These environment variables change what runs:

| Variable | Effect |
|---|---|
| `GLONASS_SLOW=1` | run both tiers |
| `GLONASS_STRICT_SKIPS=1` | a test skipped for a missing tool or build output fails instead (use it on the machine that should have everything) |
| `GLONASS_GNSS_BUILD` | the directory whose `host/` subdirectory holds the host firmware DLLs (default `<build-root>/gnss`); use a private one so two runs never compile the same file |
| `GLONASS_BUILD_ROOT` | the build root; see [the software overview](../software/README.md) |
| `MINGW_GCC_DIR`, `RISCV_GCC_DIR`, `OSS_CAD_SUITE`, `LITEX_ENV`, `ARM_GCC_DIR` | where the toolchains are |
| `GLONASS_FAULT_JOBS` | worker processes for the fault catalogue test |

### Skipped tests are reported

A PC without a toolchain skips whole layers. That is never silent: the end of every run lists the coverage you lost. With the mingw gcc missing:

```bash
MINGW_GCC_DIR=C:/nonexistent/mingw .venv/Scripts/python -m pytest tests/test_fw_nmea.py tests/test_code.py
```

```
sssssssssssss..............                                              [100%]
============= coverage lost to missing toolchains / build outputs =============
  13 skipped: mingw-w64 gcc not installed (MINGW_GCC_DIR)
(GLONASS_STRICT_SKIPS=1 makes these failures)
14 passed, 13 skipped in 0.27s
```

With `GLONASS_STRICT_SKIPS=1` the thirteen skipped tests become errors, each saying `GLONASS_STRICT_SKIPS=1: coverage lost: mingw-w64 gcc not installed (MINGW_GCC_DIR)`, and the run ends `14 passed, 13 errors`.

## Run everything: verify_all.py

[scripts/verify_all.py](../../scripts/verify_all.py) runs every layer and writes one report. Run it from the repository root:

```bash
.venv/Scripts/python scripts/verify_all.py                # default tier + firmware image builds
.venv/Scripts/python scripts/verify_all.py --full         # + slow tier, RTL, fault matrix
.venv/Scripts/python scripts/verify_all.py --only rtl     # one step: pytest, slow, rtl, fw, faults
.venv/Scripts/python scripts/verify_all.py --full --strict
```

| Step | What it runs | The run of 2026-12-22 |
|---|---|---|
| `pytest` | the default tier | 1,536 passed, 78 min |
| `fw` | builds the receiver firmware for each SoC build it finds, into a scratch directory, then checks that no flash call runs from block RAM and that the worst-case stack headroom is at least `--min-stack` (512 B). See the note below | 5 images, 76 s |
| `slow` | `pytest -m slow` | 57 passed, 5 h 27 min |
| `rtl` | `gateware/sim/run_all.sh`: every `tb_*.v` testbench in `gateware/sim`, 2 negative checks, 2 bit-exact regressions | 16 passed, 13 min |
| `faults` | `scripts/fault_matrix.py`, the whole catalogue | 89 of 89 passed, 1 h 52 min |

Without `--full` it runs `pytest` and `fw`. With it, the steps run one after another: start it in the evening. For the run in the table each step was started by itself (`--only`), several at a time on one 16-thread PC. That takes less time in total, but each step takes longer than it does alone.

> **Note:** The `fw` step looks for SoC builds by directory name, from a list in the script (`FW_SOCS` in [verify_all.py](../../scripts/verify_all.py)): `carrier_live48_sdram_mcu`, `carrier_live48_sdram`, `carrier_live_sdram`, `carrier_live48` and `carrier_harness48_sdram`. It builds each firmware with that image's own options, so `carrier_live48_sdram_mcu` gets `ENGINE=mcu`, as the primary image does. A build that isn't there is passed over, and with none of them the step reports `SKIP`.

### Reading the report

The report is printed at the end and saved as `<build-root>/verify/latest.md` (and under `<build-root>/verify/<stamp>/` with one log per step). A step run with `--only` gives a report with its one row. These are the five rows of the run of 2026-12-22:

```
| step | result | time | detail |
|---|---|---|---|
| pytest | PASS | 4680 s | 1536 passed, 57 deselected, 1 warning in 4678.62s (1:17:58) (pytest.log) |
| fw | PASS | 76 s | carrier_live48_sdram_mcu: stack headroom 7200 B; carrier_live48_sdram: stack headroom 5368 B; carrier_live_sdram: stack headroom 1272 B; carrier_live48: stack headroom 2112 B; carrier_harness48_sdram: stack headroom 888 B |
| slow | PASS | 19608 s | 57 passed, 1536 deselected in 19606.21s (5:26:46) (pytest_slow.log) |
| rtl | PASS | 758 s |   PASS  corr_bitexact  (260 s, verilator, 0.05 s): corr_top.v and corr_wb.v == correlator_model.py (4 variants) | run_all.sh: 16 passed, 0 failed (rtl.log) |
| faults | PASS | 6697 s | [  6583 s] bg_epochs_realistic      PASS  fixes 20, max err 13.64 m, recovery None s, health 0x0, wall 728.9 s | 89 / 89 pass, 0 known weakness(es), 0 fail; report <build-root>/fault_reports/latest.md (faults.log) |
```

The build-root path in the last row is shortened to `<build-root>`. A report starts with `# verify_all` and the time, and ends with a `RESULT:` line and the folder of the logs.

* **result** is `PASS`, `FAIL` or `SKIP` (the `fw` step skips when no receiver SoC build exists). The last line is `RESULT: FAIL: <steps>` and the exit status is 1 when any step failed.
* **detail** is the last line or two of that step's log. Open the log named in brackets for the rest.
* The `fw` row lists the stack headroom of each firmware image in bytes. A headroom under 512 B fails the step.

## Run one test

Name the file, the test, or a keyword:

```bash
.venv/Scripts/python -m pytest tests/test_code.py                              # one file
.venv/Scripts/python -m pytest tests/test_code.py::test_balance                # one test
.venv/Scripts/python -m pytest tests/test_code.py -k "autocorrelation or length"
```

```
..                                                                       [100%]
2 passed, 12 deselected in 0.15s
```

Add `-x` to stop at the first failure and `-s` to see printed output. A test marked `slow` needs `-m slow` or `GLONASS_SLOW=1` even when you name it. Firmware tests build a DLL on first use; set `GLONASS_GNSS_BUILD` to a private directory if another run may be building at the same time.

One testbench, without pytest: `bash gateware/sim/run_all.sh tb_async_fifo`. It prints `PASS  tb_async_fifo  (3 s): PASS tb_async_fifo` and `run_all.sh: 1 passed, 0 failed`. With no argument `run_all.sh` also runs the two bit-exact regressions (front end and correlator); `RUN_ALL_VECTORS=0` skips them.

## Add a test

1. **Pick the layer.** A new Python module gets `tests/test_<module>.py`. A C change gets a test in the matching `tests/test_fw_*.py`, comparing the C result with the Python reference. A Verilog block gets a `gateware/sim/tb_<block>.v` testbench: `run_all.sh` picks up every `tb_*.v`, and the test passes when the output contains `PASS` and no `FAIL`.
2. **Write the test.** Plain `assert` functions, seeded random numbers, no clock and no network:

   ```python
   from glonass.code import CODE_BITS

   def test_balance():
       """An m-sequence of degree n has 2^(n-1) ones and 2^(n-1) - 1 zeros."""
       assert int(CODE_BITS.sum()) == 256
       assert int((1 - CODE_BITS).sum()) == 255
   ```

3. **Mark the cost.** A test that takes more than about a minute gets `@pytest.mark.slow`. A test that builds C code takes the `mingw_gcc` fixture, so a PC without the compiler skips it and says so in the end-of-run report.
4. **Document it if it is a tool.** A new script goes into [the tools page](../software/tools.md), a new module into [glonass/README.md](../../glonass/README.md), a new test file into [tests/README.md](../../tests/README.md). `tests/test_docs.py` fails until the first two are done.
5. **A fault?** Add a case to the catalogue instead; see [Fault injection](fault-injection.md).

## If it doesn't work

| You see | Cause | Fix |
|---|---|---|
| Many `s` in the dots and a "coverage lost" list | A toolchain is missing or not found (for the mingw gcc: the xPack build, in the expected place) | Install it, or set its variable (table above), pointing at the directory with `bin/`; `python -m glonass.devpaths` shows what is found |
| A firmware test fails to compile or load the DLL | Two runs compiled into the same directory, or a stale build | Set `GLONASS_GNSS_BUILD` to a new empty directory |
| `run_all.sh: iverilog not found` | The OSS CAD Suite is not installed or not found | Set `OSS_CAD_SUITE`, or put its `bin` on `PATH` |

## Next

* [Fault injection](fault-injection.md): the framework that breaks things on purpose
* [tests/README.md](../../tests/README.md): every test file
* [Host tools](../software/tools.md): `verify_all.py`, `fault_matrix.py` and the other scripts
* [Simulation of the FPGA](../fpga/simulation.md): the RTL testbenches in detail

Full detail: [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) (the procedure on the board).

Source of truth: `pyproject.toml` and `conftest.py` (tiers, markers, strict skips), `scripts/verify_all.py` (steps, report), `gateware/sim/run_all.sh` (RTL checks), the reports of the runs named above (timings; they are kept under the build root, not in the repository), `pytest --collect-only` (counts), `docs/CARRIER_BRINGUP.md` (what was done on the first board).
