# Simulate the gateware

Run the testbenches and the bit-exact regressions that check the Verilog against the Python models, and add a testbench of your own.
No board is needed.

Everything here is **Simulation only** by nature. A passing simulation does not tell you what a real chip, a real clock or a real antenna
does: each [block page](blocks.md) says what the first carrier board has shown and what is still **Not yet tested** on hardware.

## You'll need

* The OSS CAD Suite on `PATH` (Icarus Verilog for every testbench, Verilator for the long correlator run). `. gateware/env.sh` puts it there; `run_all.sh`
  also finds it on its own. Versions used here: Icarus Verilog 14.0, Verilator 5.051.
* The repository's Python venv for the vector generators (`.venv/Scripts/python`; `.venv/bin/python` on Linux).
* Only for the Migen-level simulations below: the LiteX venv ([build](build.md)).

## Run every testbench

```bash
bash gateware/sim/run_all.sh
```

Each `gateware/sim/tb_*.v` is compiled with `iverilog -g2005 -Wall -Wno-timescale -DSIMULATION`, RTL looked up by file name in
`gateware/rtl/` and vendor-primitive stand-ins in `gateware/sim/models/`, and run with `vvp` from the repository root (so a testbench can
open vector files by repo-relative path). A testbench **fails** if the compiler or `vvp` exits non-zero, if its output contains `FAIL`,
or if it never prints a line containing `PASS`. After the testbenches the script runs the two bit-exact regressions below.

You should see this (real output, about 6 minutes; `tb_corr_wb_async` and the two regressions take most of it):

```text
  PASS  tb_adc_capture  (5 s): PASS tb_adc_capture
  PASS  tb_adc_capture_neg (SAMPLE_ON_FALLING=0 correctly FAILS): FAIL t=811000: pins changed only 4.00 ns after the DUT sampled (hold m
  PASS  tb_async_fifo  (1 s): PASS tb_async_fifo
  PASS  tb_capture_stream  (0 s): PASS: tb_capture_stream (T1..T6)
  PASS  tb_corr_wb  (5 s): PASS: tb_corr_wb (bridge, CDC order/spacing, record + irq, reset, clk96-loss timeout)
  PASS  tb_corr_wb_async  (67 s): PASS: tb_corr_wb_async (live clocking: clk96 = 5 x clk_adc async to sys; 100000 accesses, 280091 samples, 0 drops)
  PASS  tb_corr_wb_async_neg (clk_adc 5000 ppm off clk96/5 correctly FAILS): FAIL: cdc_drops 28 live_drops 0 bridge timeouts 0
  PASS  tb_glonass_code  (0 s): PASS tb_glonass_code: 4099 checks, 2081 chips bit-exact vs gateware/sim/glonass_code_vector.hex, 4 epochs
  PASS  tb_max2769b_spi  (0 s): PASS tb_max2769b_spi: 40 frames matched max2769b_regs.vh, all Table 4 timings met
  PASS  tb_max2769b_wdog  (28 s): PASS tb_max2769b_wdog: 7 scenarios (healthy, lost registers, stuck until CHIPEN cycle, dead TCXO, runtime loss, firmware starts, firmware CHIPEN cycle)
  PASS  tb_pps_chain  (1 s): PASS: tb_pps_chain (write index == g sample for sample incl. stop / restart and a run glitch; PPS edge on the write of sample target)
  PASS  tb_pps_gen  (1 s): PASS: tb_pps_gen (edge on target + width, LATE incl. 2^47 boundary, re-arm, period, OUTPUT_EN / INVERT / async clear, CSR crossing, 32-bit carry, 2^48 wrap, RUNNING, harness)
  PASS  tb_sample_hub  (0 s): PASS: tb_sample_hub (pattern / VFE / live conj / clear / no-CLKOUT; capture start_index exact)
  PASS  tb_vfe_wb  (0 s): PASS: tb_vfe_wb (ID, CTRL, SAMPLE_CNT == hub count 1000, REC_PUSH, 3-cycle acks)
  PASS  vfe_bitexact  (144 s): sim_frontend.v == frontend_sim.py (M=2 x2 timings, M=1)
  PASS  corr_bitexact  (92 s, verilator, 0.05 s): corr_top.v and corr_wb.v == correlator_model.py (4 variants)
run_all.sh: 16 passed, 0 failed
```

**What's happening.** The two lines ending `_neg` are *negative checks*: the script runs a testbench with a deliberate fault (the sampling
edge flipped, a clock 5000 ppm off) and requires it to fail. A test that cannot fail proves nothing.

To run a few, name them (real output):

```bash
bash gateware/sim/run_all.sh tb_pps_gen tb_async_fifo tb_sample_hub
```

```text
  PASS  tb_pps_gen  (0 s): PASS: tb_pps_gen (edge on target + width, LATE incl. 2^47 boundary, re-arm, period, OUTPUT_EN / INVERT / async clear, CSR crossing, 32-bit carry, 2^48 wrap, RUNNING, harness)
  PASS  tb_async_fifo  (1 s): PASS tb_async_fifo
  PASS  tb_sample_hub  (0 s): PASS: tb_sample_hub (pattern / VFE / live conj / clear / no-CLKOUT; capture start_index exact)
run_all.sh: 3 passed, 0 failed
```

| Setting | Effect |
|---|---|
| `GLONASS_GATEWARE_BUILD=<dir>` | the testbench outputs go to `<dir>/sim` (default `<build-root>/gateware/sim`) |
| `RUN_ALL_VECTOR_OUT=<dir>` | where the regressions' vectors go (default `<build-root>/gateware/vectors`) |
| `RUN_ALL_VECTORS=0` | skip the two regressions |
| `RUN_ALL_CORR_SECONDS`, `RUN_ALL_VFE_NSAMP` | length of the regressions inside `run_all.sh` (0.05 s and 120,000 samples) |

`python gateware/build.py --sim [file.v]` is an alternative runner. It applies the same rule, except that a missing `PASS` is only a
warning.

## The bit-exact regressions

A testbench with hand-written expectations can share the author's misunderstanding. These two compare the RTL with an independent Python
model, sample by sample.

| Command | What it proves |
|---|---|
| `bash gateware/sim/corr/run_corr.sh` | `corr_top.v`, and `corr_wb.v` with its Wishbone and clock crossing, produce the same records and snapshots as `glonass/correlator_model.py`, for two sample timings |
| `bash gateware/sim/vfe/run_vfe.sh` | `sim_frontend.v` produces the same samples as `glonass/frontend_sim.py`, for three configurations |

By default `run_corr.sh` simulates 2.0 s of samples (38,400,000) with Verilator: about 18 minutes in the run shown, including generating the
vectors. `SECONDS_SIM=0.1` is quicker; `SIM=iverilog` works without Verilator, with `SECONDS_SIM=0.01`. The inside of `run_all.sh` uses 0.05 s.
Real output of the full-length run (the last lines):

```text
records=12667 snapshots=2 samples=38400000
PASS (bus-level checks); compare got vs expected
==> GAP_MODE=0 PASS (12667 records, 18 snapshot lines bit-exact)
records=12667 snapshots=2 samples=38400000
PASS (bus-level checks); compare got vs expected
==> GAP_MODE=1 PASS (12667 records, 18 snapshot lines bit-exact)
records=12667 snapshots=2 samples=38400000
PASS (bus-level checks); compare got vs expected
==> corr_wb (2 engines) GAP_MODE=0 PASS (12667 records, 18 snapshot lines bit-exact)
records=12667 snapshots=2 samples=38400000
PASS (bus-level checks); compare got vs expected
==> corr_wb (2 engines) GAP_MODE=1 PASS (12667 records, 18 snapshot lines bit-exact)
run_corr.sh: ALL PASS
```

> **Note:** The regressions lock their vector directory. A second run against the same output directory exits with 2 instead of rewriting
> samples under a running simulation. Remove a stale lock by hand.

The same checks run from pytest: `tests/test_corr_rtl.py` and `tests/test_frontend_sim.py` (full length in the slow tier),
`tests/test_rtl_testbenches.py` (every testbench, in a fast and a slow tier), and `tests/test_litex_cores.py`. See the
[testing section](../testing/README.md).

## Generated files

Several generated files are committed. The three generators below have `--check`, and a test fails if the committed file differs
by a byte:

```bash
.venv/Scripts/python gateware/tools/gen_max2769b_rom.py --check
.venv/Scripts/python gateware/tools/gen_code_vector.py --check
.venv/Scripts/python gateware/tools/gen_carrier_lpf.py --check
```

```text
<repo>\gateware\rtl\max2769b_regs.vh: up to date
OK      <repo>\gateware\sim\glonass_code_vector.hex (511 chips)
OK: <repo>\gateware\boards\carrier.lpf is up to date
```

(`<repo>` stands for the checkout's path.) `gateware/rtl/corr_code_rom.vh` is checked by `run_corr.sh` itself, and
`sim_frontend_tables.vh` and `sim_frontend_trig.vh` (written by `glonass/frontend_sim.py`) by `tests/test_frontend_sim.py`.

## Simulations of the SoC glue (LiteX venv)

The LiteX wrappers are Python, so they are simulated with Migen. Run each with the LiteX venv's Python from the repository root:

| Script | Checks |
|---|---|
| `gateware/litex/sim_capture_rtl.py` | the capture engine with the real `capture_stream.v`: restarts, stalls, a bad base address |
| `gateware/litex/sim_stream_checker.py` | the pattern checker against the host's rule |
| `gateware/litex/sim_sdram.py` | the carrier's SDRAM controller timings and refresh |
| `gateware/litex/sim_mculink.py` | the STM32 link, both channels, against its reference model (eight scenarios; 9 minutes in the run shown on the block page) |

Each prints `PASS` on its last line; the output of the last two is on [host and memory](blocks-host-memory.md). The tests run them when the
LiteX venv exists and skip them otherwise.

## Add a testbench

1. Create `gateware/sim/tb_<name>.v` with the testbench module **first** in the file. `run_all.sh` takes the first `module` as the top.
2. Reference RTL only by file name: the script's `-y` flags find `gateware/rtl/*.v`, and vendor-primitive models in `gateware/sim/models/`.
   Open data files by repository-relative path; the simulation runs from the repository root.
3. Make it deterministic (a fixed `$random` seed, no wall-clock) and self-checking: count errors, print `PASS: tb_<name> (what was checked)` or
   `FAIL: ...`, then `$finish`. Never print the word `FAIL` except on failure: the script treats any `FAIL` in the output as a failed run.
4. Add it to `tests/test_rtl_testbenches.py`: to `FAST` if it takes seconds, to `SLOW` if it takes minutes, or to `ELSEWHERE` if another test
   module already runs it. `test_every_testbench_runs_from_pytest` fails until you do.
5. If it should be provably able to fail, add a negative check: a parameter you can override with `-P tb_<name>.PARAM=value` that must make it
   fail, as `run_all.sh` does for `tb_adc_capture`.
6. List it in [gateware/sim/README.md](../../gateware/sim/README.md).

A skeleton:

```verilog
`timescale 1ns/1ps
`default_nettype none
module tb_example;
    reg clk = 1'b0;
    always #10.4167 clk = ~clk;          // 48 MHz
    integer errors = 0;
    // instantiate the block under test, drive it, compare against expected values:
    //   if (got !== expected) begin errors = errors + 1; $display("mismatch at %0t", $time); end
    initial begin
        // ...
        if (errors == 0) $display("PASS: tb_example (what was checked)");
        else             $display("FAIL: tb_example (%0d errors)", errors);
        $finish;
    end
endmodule
```

## Source of truth

`gateware/sim/run_all.sh`, `gateware/sim/corr/run_corr.sh`, `gateware/sim/vfe/run_vfe.sh`, `tests/test_rtl_testbenches.py`,
`gateware/build.py` (`--sim`), and the runs shown.

## Next

* [Testing](../testing/README.md): the whole test suite and how to add a test.
* [gateware/sim/README.md](../../gateware/sim/README.md): every testbench with one line.
* [Build](build.md): turn a tested change into an image.
