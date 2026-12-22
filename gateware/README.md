# gateware/

FPGA gateware for the carrier board's Lattice ECP5 LFE5U-25F-6BG256C. Plain Verilog-2005 RTL, a LiteX SoC around it, and the open-source flow
Yosys -> nextpnr-ecp5 -> ecppack, simulated with Icarus Verilog (and Verilator for the long correlator regression).

The explained version, with diagrams, is the [FPGA section of the documentation](../docs/fpga/README.md): what the blocks
do, the clocks, how to build and simulate. This page is the map of the directory.

> **Note:** The first carrier board runs the receiver on this gateware (**Verified on hardware**). The CLKOUT watchdog, the virtual front
> end, the PPS pin and the fallback images are **Not yet tested** on a board. What was seen, block by block:
> [FPGA blocks](../docs/fpga/blocks.md); the overview: [Status](../docs/STATUS.md).

| Path | What |
|---|---|
| `rtl/` | one module per file, every file listed in [rtl/README.md](rtl/README.md). Receiver blocks: `corr_top.v` / `corr_engine.v` (correlator), `sim_frontend.v` + `sf_*.v` (virtual front end), `sample_hub.v`, `corr_wb.v` / `vfe_wb.v` (Wishbone wrappers), `capture_stream.v`, `adc_capture.v`, `max2769b_spi.v` / `max2769b_wdog.v`, `clk_counter.v`, `pps_gen.v` |
| `litex/` | the LiteX SoC (VexRiscv, SDRAM, STM32 link, the GLONASS cores): [litex/README.md](litex/README.md); the Python wrappers: [litex/cores/README.md](litex/cores/README.md) |
| `sim/` | testbenches `tb_*.v`, `run_all.sh`; `corr/` and `vfe/` hold the bit-exact vector regressions against the Python models: [sim/README.md](sim/README.md) |
| `boards/` | `carrier.lpf`, the pin constraints (generated from `hardware/lib`, do not edit): [boards/README.md](boards/README.md) |
| `tools/` | generators with `--check`: `max2769b_regs.vh`, `carrier.lpf`, the code vector, correlator vectors: [tools/README.md](tools/README.md) |
| `build.py` | the FW-9 clock checker (`--fw9-check <dir>`), which `soc.py` runs on every build before it writes a bitstream, and `--sim` (the testbenches from Python) |
| `env.sh`, `env.ps1` | put the OSS CAD Suite on PATH (Git Bash / PowerShell) |

Generated files that are committed (`rtl/max2769b_regs.vh`, `boards/carrier.lpf`,
`sim/glonass_code_vector.hex`, `rtl/corr_code_rom.vh`, `rtl/sim_frontend_tables.vh`, `rtl/sim_frontend_trig.vh`) are checked byte for byte
against their generators by the tests.

## Build and test

```bash
. gateware/env.sh                                   # or: . .\gateware\env.ps1 (build.py also finds the suite itself)
bash gateware/sim/run_all.sh                        # every testbench + the correlator / VFE bit-exact regressions
bash gateware/sim/run_all.sh tb_async_fifo          # one testbench
python gateware/litex/soc.py --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram_mcu
python gateware/build.py --fw9-check <build-root>/carrier_live48_sdram_mcu
```

Outputs go to `<build-root>/gateware/` (`build.py --sim`: `sim/`), never into the repository. The SoC builds are in
[litex/README.md](litex/README.md). Full-length regressions: `bash gateware/sim/corr/run_corr.sh` (2 s of samples, Verilator, about 18
minutes) and `bash gateware/sim/vfe/run_vfe.sh`. `run_all.sh` takes about 6 minutes and ends with `16 passed, 0 failed`.

## The images

| Image | What | Status |
|---|---|---|
| `carrier_live48_sdram_mcu` (primary) | receiver SoC, firmware in SDRAM, the PC link and the position engine's messages through the STM32, PPS on TP6 | **Verified on hardware**: it runs the receiver on the first board, in builds without the CLKOUT watchdog. A build with the watchdog (the default) is **Not yet tested** on the board |
| `carrier_selftest`, `carrier_bram` | no-CPU self-test; ROM-BIOS self-test SoC | **Verified on hardware**: both loaded on the first board, the self-test also from the flash |
| `carrier_live48_sdram`, `carrier_live48` | the receiver with the test-point UART, code in SDRAM; code in flash (XIP fallback) | **Simulation only**: they boot in a simulation model. **Not yet tested** on the board |

The steps that record this are in [docs/CARRIER_BRINGUP.md](../docs/CARRIER_BRINGUP.md); the commands are in [litex/README.md](litex/README.md).

The clock rule every build must pass: [docs/FW9_CLOCK_RULE.md](../docs/FW9_CLOCK_RULE.md) (explained on [clocks](../docs/fpga/clocks.md)). The
correlator specification and RTL report: [docs/reference/CORRELATOR_SPEC.md](../docs/reference/CORRELATOR_SPEC.md),
[docs/reference/CORR_RTL.md](../docs/reference/CORR_RTL.md). The STM32 link contract: [docs/MCU_LINK.md](../docs/MCU_LINK.md).
