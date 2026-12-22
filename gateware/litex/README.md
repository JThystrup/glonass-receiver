# gateware/litex: the LiteX SoC

A VexRiscv (RV32IM, 48 MHz) SoC for the carrier board that runs the receiver firmware. The GLONASS peripherals wrap the plain-Verilog
RTL of `gateware/rtl/` unchanged. The primary image runs the firmware from a 32 MiB SDRAM (the BIOS copies it there from the SPI flash) and talks to the PC through the
STM32's USB; data, the stack and the 1 kHz code are in block RAM.

The explained version is the [FPGA section of the documentation](../../docs/fpga/README.md): [build](../../docs/fpga/build.md) walks through a build with
its real output, [memory map](../../docs/fpga/memory-map.md) is the register overview.

**Status.** **Verified on hardware** on the first carrier board: the primary image runs the receiver from the flash, and the two self-test images
were loaded over JTAG ([CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md), steps 4 to 10). Those builds have no CLKOUT watchdog; `soc.py`
includes it unless you pass `--no-clkout-wdog`, and a build with it is **Not yet tested** on the board. The image with the test-point UART
and the XIP fallback are **Simulation only** (built, timing-checked, booted in a simulation model) and **Not yet tested** on the board.

## Builds (`soc.py`)

The primary image first; [CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md) gives the order for a first bring-up. Run each after `. gateware/litex/env.sh`; `<build-root>` is your build directory.

| Build | Command | Output (`<build-root>/...`) |
|---|---|---|
| **primary**: receiver, live, SDRAM main RAM, the STM32 SPI link as the host link ([MCU_LINK.md](../../docs/MCU_LINK.md)) | `python gateware/litex/soc.py --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram_mcu` | `carrier_live48_sdram_mcu` |
| no-CPU self-test on the on-chip oscillator (no RF module needed) | `python gateware/litex/carrier_selftest.py --build` | `carrier_selftest` |
| ROM-BIOS self-test SoC (needs nothing in the flash; SRAM load) | `python gateware/litex/soc.py --main-ram bram --capture-ram bram --build --output-dir <build-root>/carrier_bram` | `carrier_bram` |
| receiver, live, SDRAM, with the test-point UART as a console | `python gateware/litex/soc.py --target live --main-ram sdram --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram` | `carrier_live48_sdram` |
| receiver, live, execute in place from the flash (the fallback) | `python gateware/litex/soc.py --target live --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48` | `carrier_live48` |

`--target harness` replaces the RF module's samples with the virtual front end and takes the same options; it is not among the images above. Every receiver build carries the
PPS output (`cores/pps.py`, CSR page `pps` at `0xF000_6000`) on TP6 (ball D5) in `--host-link mcu_spi` builds only; `--pps-pin none` leaves it out. Its edge-to-pin delay and accuracy are
**Not yet tested**. Every carrier build clocks the MAX2769B configuration from the FPGA's on-chip oscillator, with a CLKOUT watchdog
(`gateware/rtl/max2769b_wdog.v`); `--no-clkout-wdog` builds it on `sys` without the watchdog. The ROM-BIOS SoC takes `--host-link mcu_spi` too
(output `carrier_bram_mcu`): its console is then on the STM32's USB port instead of the test points.

`soc.py` runs the FW-9 clock check and the post-route timing check before `ecppack` and refuses to write a bitstream when either fails. A build takes about 6 minutes.
Rebuild the firmware after every SoC rebuild (the SoC identifier is compiled into it and checked by `scripts/carrier_load.py`). Build options, outputs and how to read the
report: [build](../../docs/fpga/build.md).

```bash
SOC_EXTRA="--main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000" bash gateware/litex/seed_sweep.sh live "1 2 3"   # parallel nextpnr seeds -> <build-root>/sweep/
python gateware/litex/build_report.py --md <build dir> ...   # resources, post-route Fmax, FW-9 per build
python gateware/build.py --fw9-check <build dir>
```

Output directories must not contain spaces (LiteX cannot build there); the repository path may
have one, which is why every output goes to `<build-root>`.

The board profile (`glonass/boards.py`) holds the flash map, clock plan, pins and LED. Images are programmed over JTAG with `scripts/carrier_load.py`. The procedure:
[docs/CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md).

## Toolchain

| | Default location (override) |
|---|---|
| LiteX venv (Python 3.13, LiteX 2026.08; commits frozen in `litex_repos_frozen.py`) | `~/litex-env` (`LITEX_ENV`) |
| LiteX checkouts, with `patches/litex-2026.08-windows.patch` applied | `~/litex` (`LITEX_SRC_ROOT`; `LITEX_SRC` = the `litex` checkout itself) |
| riscv-none-elf-gcc 15.2 (xPack) | `RISCV_GCC_DIR` |
| GNU make 4.4.1 + busybox (xPack build tools) | `XPACK_BUILD_TOOLS_DIR` |
| OSS CAD Suite | `OSS_CAD_SUITE` |

`. gateware/litex/env.sh` (Git Bash) or `. .\gateware\litex\env.ps1` (PowerShell) puts them on
PATH in the order that matters (venv, OSS CAD Suite bin and lib, gcc, make: gcc's own
`libstdc++` ahead of the OSS lib makes yosys fail silently) and exports `GLONASS_BUILD_ROOT`.
`bash gateware/litex/setup_toolchain.sh` reinstalls from scratch (only syntax-checked).

## Key files

| File | What |
|---|---|
| `soc.py` | SoC definition and build driver |
| `memmap.py` | the one Python place for the memory map, clock plan, flash layout and build targets; writes `glonass_memmap.h` |
| `cores/` | the Python wrappers of the RTL, with their own [README](cores/README.md): `glonass.py` (MAX2769B config, clock monitor, capture, sample hub, correlator bank, virtual front end), `crg.py` (the carrier's clock and reset generator), `pps.py`, `mculink.py`, `sdram.py` |
| `platforms/carrier.py` | the carrier's LiteX platform, parsed from `gateware/boards/carrier.lpf` (+ the W25Q16RV litespi module) |
| `carrier_selftest.py` | the carrier's no-CPU bring-up image (OSCG blink, CLKOUT / 1024 on TP7) |
| [glonass_map.md](glonass_map.md) | **the firmware contract**: memory regions, CSR pages, IRQs, correlator and VFE register maps, start-up sequence |
| `build_report.py`, `seed_sweep.sh` | build tables; seed sweeps |
| `bios_console.py` | runs commands on the LiteX BIOS prompt over the serial port, one step at a time, and logs the replies |
| `setup_toolchain.sh`, `litex_repos_frozen.py`, `patches/` | reinstalls the toolchain; the frozen LiteX commits; the Windows patch |
| `sim_capture_rtl.py`, `sim_stream_checker.py` | the capture engine and its pattern checker against the real RTL (LiteX venv) |
| `sim_sdram.py`, `sim_mculink.py` | the carrier's SDRAM path (data, LiteDRAM's DFI timing checker, refresh, refill cost) and the STM32 link against `glonass/mcu_link.py` |
| `sim_xip_flash.py` | the flash read path of the XIP fallback (1-1-2 reads at 24 MHz): the data, and the cost of one cache-line refill |

Tests: `tests/test_litex_soc.py`, `test_litex_cores.py`, `test_pps_gateware.py`, `test_boards.py`, `test_carrier_soc.py`, `test_carrier_boot.py`,
`test_carrier_cpu.py`, `test_xip.py`, `test_bios_console.py`, `test_mcu_link.py`, `test_mculink_gateware.py` (the parts that need the LiteX venv skip without it).
