# FPGA

What is inside the carrier board's FPGA, which image to load and in what order, and where to read next.

> **Note:** The first carrier board runs the receiver from the primary image. Its clocks, its boot from the flash, the SDRAM, the
> STM32 link and the correlator are **Verified on hardware** there ([carrier bring-up](../CARRIER_BRINGUP.md), steps 4 to 10). The
> CLKOUT watchdog, the test-point UART, the PPS pin and the fallback images are not: each block page says what was seen on the board,
> what is **Simulation only** and what is **Not yet tested**. All of it comes from one board. [Status](../STATUS.md) has the overview.

## What the FPGA does

The receiver's FPGA is a Lattice ECP5 (`LFE5U-25F`, 24,288 look-up tables) on the [carrier board](../hardware/carrier.md). It holds two things:

* **A small computer.** A RISC-V soft CPU (VexRiscv, 48 MHz) built with LiteX runs the receiver
  [firmware](../firmware/README.md): it decides which satellites to look for, closes the tracking loops,
  decodes the navigation message and forms the measurements. With the primary image the board's STM32 solves the position from
  them; the images without the STM32 link solve it on this CPU. Its code sits in an external SDRAM; its PC link is the
  STM32's USB port.
* **The hardware that touches every sample.** The [RF module](../hardware/rf-module.md) delivers 19.2
  million samples per second, and a 48 MHz CPU has 2.5 clock cycles per sample. So hardware multiplies each
  sample by every satellite's replica signal and adds the results up. The CPU reads one small *record* per
  satellite per millisecond instead of 19,200 samples.

[How it works](../how-it-works.md) explains GLONASS and the path from the antenna to a position. Terms such as correlator,
CSR and XIP are in the [glossary](../glossary.md).

![The blocks inside the FPGA](../img/fpga-blocks.svg)

Everything is plain Verilog-2005 (`gateware/rtl/`), wrapped in Python (LiteX and Migen) to make the SoC, and built
with the open-source flow Yosys, nextpnr and ecppack. No Lattice tool is needed to build it.

## Where each block lives

| Block | What it does | Files | Page |
|---|---|---|---|
| MAX2769B configuration | writes the RF chip's registers over its 3-wire bus. It runs from the FPGA's own oscillator, and a watchdog writes them again while CLKOUT is missing | `max2769b_spi.v`, `max2769b_wdog.v` | [blocks](blocks.md) |
| Clock monitor | counts CLKOUT and the correlator clock, reports whether the RF module's clock is present | `clk_counter.v` | [blocks](blocks.md) |
| Sample hub | the one sample stream and the one sample counter | `sample_hub.v` | [blocks](blocks.md) |
| Capture | stores a burst of samples for the firmware's satellite search | `capture_stream.v` | [blocks](blocks.md) |
| Correlator bank | 10 tracking channels on a 96 MHz clock (the firmware uses at most 8 of them at once) | `corr_top.v`, `corr_engine.v`, `corr_wb.v` | [processing blocks](blocks-processing.md) |
| Virtual front end | 10 simulated satellites, for tests with a known signal | `sim_frontend.v` and friends | [processing blocks](blocks-processing.md) |
| PPS generator | a pulse that starts on a chosen sample | `pps_gen.v` | [processing blocks](blocks-processing.md) |
| STM32 link, SDRAM, CPU, SPI flash, UART | how the SoC talks to the PC and to the STM32's position engine, and keeps its code and data | LiteX cores in `gateware/litex/cores/` | [host and memory](blocks-host-memory.md) |

Every file is listed with one line in [gateware/rtl/README.md](../../gateware/rtl/README.md).

## The images

An *image* is one bitstream: one SoC configuration built from one command. The build directory name is
what the tools and the firmware makefile know it by. All of them are made by
[soc.py](../../gateware/litex/soc.py) and [carrier_selftest.py](../../gateware/litex/carrier_selftest.py); [build](build.md) shows how.

The primary image first, then the bring-up and fallback images. `<build-root>` is your build directory ([build](build.md)).

| Image | What is in it | Command | Status |
|---|---|---|---|
| **`carrier_live48_sdram_mcu`** (primary) | the live receiver: 10 correlator channels (its firmware tracks at most 8 at once), firmware in SDRAM, the PC link and the position engine's messages through the STM32, PPS on TP6 | `python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram_mcu` | **Verified on hardware**: it runs the receiver on the first board ([steps 9 and 10](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state)), in builds without the CLKOUT watchdog (the arrangement `--no-clkout-wdog` selects). This command builds it with the watchdog, which is **Not yet tested** on the board |
| `carrier_selftest` | no CPU: an LED blink and a clock test, with or without the RF module | `python gateware/litex/carrier_selftest.py --build` | **Verified on hardware**: loaded over JTAG and booted from the flash, with its blink codes and both test-point outputs seen ([steps 4 to 6](../CARRIER_BRINGUP.md#4-sram-load-of-the-self-test-no-rf-module)) |
| `carrier_bram` | a ROM-BIOS self-test SoC that needs nothing in the flash; loaded straight into the FPGA | `python gateware/litex/soc.py --board carrier --main-ram bram --capture-ram bram --build --output-dir <build-root>/carrier_bram` | **Verified on hardware**: loaded on the first board, it configured the MAX2769B; built with `--host-link mcu_spi` as well, its console passed every register check on the STM32's USB port ([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)). Its console on the test points is **Not yet tested** |
| `carrier_live48_sdram` | the primary image with the test-point UART in place of the STM32 link: a console | `python gateware/litex/soc.py --board carrier --target live --main-ram sdram --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48_sdram` | **Simulation only**: it boots in a model of the SoC. **Not yet tested** on the board: no USB-serial adapter has been connected to the test points |
| `carrier_live48` | the live receiver with its code in the flash (the fallback if the SDRAM fails) | `python gateware/litex/soc.py --board carrier --target live --xip-sram-size 0xC000 --seed 1 --build --output-dir <build-root>/carrier_live48` | **Simulation only**; **Not yet tested** on the board |

A `--target harness` image (the [virtual front end](blocks-processing.md#virtual-front-end) instead of the RF module's samples) takes the same options.
It is not among the images above. Its firmware starts a scenario in the model of the SoC, but the image fills 94 % of the FPGA's logic and is not expected to meet its clocks, so there is no bitstream of it (**Not yet tested**).

With the primary image the first board tracks real satellites and gives position fixes, so far with the antenna indoors by a window and a held height: see [Status](../STATUS.md).

## Which image to use

Follow [the carrier bring-up](../CARRIER_BRINGUP.md). The order it gives, and what the first board needed:

1. `carrier_selftest`: proves that a bitstream loads over JTAG and from the flash, and that the user I/O and the RF module's clock reach the FPGA.
2. `carrier_bram`: proves the CPU, the BIOS console, the MAX2769B configuration and the memory-mapped flash. Built with `--host-link mcu_spi`
   its console is on the STM32's USB port, with no USB-serial adapter: that is how the first board was checked.
3. `carrier_live48_sdram`: the receiver with a console on TP6 and TP7, for a board whose STM32 link doesn't work yet. The first board never needed it.
4. `carrier_live48_sdram_mcu`: the primary image. Its BIOS tests the SDRAM at every boot, so its first boot is also the SDRAM's first test.
5. `carrier_live48`: only if the SDRAM does not work. Its firmware reads code from the flash, which leaves less CPU time.

Images are written with `scripts/carrier_load.py` (`--help` for its options), which checks that the bitstream is a carrier build and that the firmware matches it.
On the first board it ran with `--backend segger`. See [carrier](../hardware/carrier.md) for the wiring of the J-Link.

## Pages in this section

| Page | What it covers |
|---|---|
| [build](build.md) | install the toolchain, build an image, read the timing and resource report |
| [clocks](clocks.md) | every clock, how the board makes them, the harmonic rule |
| [blocks](blocks.md) | the front-end blocks: MAX2769B configuration, clock monitor, sample hub, capture |
| [processing blocks](blocks-processing.md) | the correlator, the virtual front end, the PPS generator |
| [host and memory](blocks-host-memory.md) | CPU, SPI flash, SDRAM, STM32 link, UART |
| [memory map](memory-map.md) | regions, CSR pages, interrupts, flash layout, for firmware authors |
| [simulation](simulation.md) | run the testbenches and the bit-exact regressions, add a new testbench |

Next to the code: [gateware/README.md](../../gateware/README.md), [gateware/litex/README.md](../../gateware/litex/README.md),
[gateware/sim/README.md](../../gateware/sim/README.md).

## Source of truth

`gateware/litex/soc.py`, `gateware/litex/memmap.py`, `gateware/litex/cores/*.py`, `glonass/boards.py`,
`gateware/rtl/*.v`, `docs/CARRIER_BRINGUP.md`, and the build of `carrier_live48_sdram_mcu` made for these pages (its `csr.csv`, `mem.h`, `soc.h`, build log).

## Next

* Build an image: [build](build.md).
* Understand the clocks before you change anything: [clocks](clocks.md).
* Write firmware against the registers: [memory map](memory-map.md).
