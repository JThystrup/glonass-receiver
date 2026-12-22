# Build and install the firmware

This page covers the toolchain, the `make` variables, the carrier's image variants, how an image is laid out in the flash, SDRAM and block RAM, and how to read the memory and CPU budgets.

> **Note:** **Verified on hardware** on the first board: the primary image, built and installed as this page says, runs the receiver there ([carrier bring-up](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state), steps 8 to 10). The two fallback images build and boot in a model of the carrier's SoC, but have not run on the board: **Not yet tested**. The CPU figures under "Read the budgets" are **Simulation only**.

The firmware is built against a finished SoC build: it needs the SoC's generated headers (CSR addresses, memory map, linker fragments). Build the SoC first ([FPGA build](../fpga/build.md)).

## You'll need

* The RISC-V toolchain and GNU make that `gateware/litex/env.sh` puts on `PATH`: xPack `riscv-none-elf-gcc` 15.2.0 and the xPack Windows build tools 4.4.1 (make and busybox). Source it, do not run it:

```bash
. gateware/litex/env.sh
```

* A carrier SoC build directory from `gateware/litex/soc.py`, for example `carrier_live48_sdram_mcu`.
* Python on `PATH` (the Makefile runs `check_ramtext.py` after linking).

All outputs go under `<build-root>`: `GLONASS_BUILD_ROOT` (or the older `GLONASS_BUILD`), by default `~/glonass-build`. The path must not contain a space. The repository path does, so always run `make -C firmware/gnss` and pass `BUILD_DIR` and `OUT` without spaces.

## Build

The primary pair: the SoC `carrier_live48_sdram_mcu` and its firmware `carrier_gnss_live48_sdram_mcu`.

```bash
make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu OUT=<build-root>/carrier_gnss_live48_sdram_mcu
```

You should see the compile lines, a size summary and `gnss.bin`, `gnss.bin.soc`, `gnss.sizes.txt`, `gnss.elf` and `gnss.elf.map` in `OUT`. It takes about 15 s.

`ENGINE=mcu` leaves the position engine out of this image: the STM32 runs it, so the primary image needs the [STM32 firmware](stm32.md) installed as well.

### Make variables

| Variable | Default | Meaning |
|---|---|---|
| `BUILD_DIR` | `<build-root>/carrier_live48_sdram_mcu` | the SoC build to compile against. Rebuild the firmware after **every** SoC rebuild |
| `OUT` | `<build-root>/gnss/live`, or `gnss/harness` with `HARNESS=1` | where objects and `gnss.bin` go |
| `HARNESS` | `0` | `0` the live build (MAX2769B), `1` the harness build (virtual front end and scenario player) |
| `ENGINE` | `local` | where the position engine runs (`GNSS_ENGINE`): `local` on the FPGA, `mcu` on the carrier's STM32, `shadow` both with the results compared. `mcu` and `shadow` need a `--host-link mcu_spi` SoC with the engine channel; recorded in `gnss.bin.soc` as `engine=` |
| `TRACK_MAX` | `8` with `ENGINE=mcu` on an SDRAM SoC, else `6` | channels active at once (`GNSS_TRACK_MAX`); 1 to 8 on SDRAM images, 1 to 7 on XIP images |
| `UART_BAUD` | `GNSS_UART_BAUD`, 115200 | the baud of the serial port after boot; leave it on the carrier. Recorded in `gnss.bin.soc` as `uart_baud=` |
| `SRAM_OVERRIDE` | none | link as if block RAM were this large. Never install such an image on a SoC with less |
| `PYTHON` | `python` | interpreter for `check_ramtext.py` |
| `GLONASS_BUILD_ROOT` | `~/glonass-build` | the build root |

The Makefile picks the linker script and the kind of image from the SoC build: if it has `generated/glonass_sdram.ld` the firmware links with `linker_sdram.ld` and runs from SDRAM (`xip=0`, `GNSS_CODE_IN_SDRAM`), otherwise with `linker.ld` and runs in place from the SPI flash (`xip=1`). It also fixes `GNSS_MAX_CH=10`. Every other option in [configuration](configuration.md) is a `-D` define: edit [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h) or add it to the `CFLAGS +=` line of the Makefile.

### Image variants

All three are real builds of the current source. The primary image runs on the first board (**Verified on hardware**); the two fallbacks are **Not yet tested** there.

| Variant | SoC build | Firmware (`OUT`) | PC link | Code runs from | Tracks | Looks for new satellites while tracking |
|---|---|---|---|---|---|---|
| **Primary** | `carrier_live48_sdram_mcu` | `carrier_gnss_live48_sdram_mcu` (`ENGINE=mcu`) | the STM32's USB (J4), through the SPI link | SDRAM | 8 (limit 8) | background search; the position engine on the STM32 |
| Fallback 1 | `carrier_live48_sdram` | `carrier_gnss_live48_sdram` | UART on test points TP6 / TP7, 115,200 baud | SDRAM | 6 (limit 8) | background search; the position engine in this image |
| Fallback 2 | `carrier_live48` | `carrier_gnss_live48_t5` (`TRACK_MAX=5`) | UART on test points TP6 / TP7 | the SPI flash, in place (1-1-2 reads, 24 MHz) | 5 (limit 7) | re-search rules, with re-hand-off; the position engine in this image |

The primary image's ID string is `GLONASS-L1 carrier fw v3.0 GNSS live`. The PPS core is in the primary SoC only, and its pin is test point TP6, which is the test-point UART's TX in the other builds ([timing](timing.md)). Fallback 2 exists for the case that the SDRAM fails: a 5-channel XIP image needs nothing but the flash path ([CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md)); the model says it still needs more than a second per fix. On the first board the SDRAM passed its memory test at the default clock phase and the STM32 link works, so neither fallback has been needed.

Sizes of the three, built from the current source. They move with every firmware change:

| Variant | `gnss.bin` | Code slot | Block RAM used of 48 KiB | Stack left | Worst-case stack | SDRAM beyond the image |
|---|---|---|---|---|---|---|
| Primary | 93,608 B | 262,136 B | 39,632 B | 9,520 B | 2,320 B | 44,024 B |
| Fallback 1 | 160,296 B | 262,136 B | 36,424 B | 12,728 B | 7,360 B | 44,024 B |
| Fallback 2 | 155,504 B | 262,136 B | 39,712 B | 9,440 B | 7,328 B | none |

The primary image is the smallest because the solver, with its soft-float and maths library, is not in it. It uses more block RAM than Fallback 1 because it queues the engine's messages there.

## Install

Write the SoC bitstream, the BIOS and `gnss.bin` over JTAG with a J-Link on header J2:

```bash
.venv/Scripts/python scripts/carrier_load.py flash --soc <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin
```

The script checks that the firmware was built for that SoC (the `gnss.bin.soc` sidecar names the SoC identifier and whether the image is XIP or SDRAM), that the SoC is a carrier build and passed its checks, refuses a mismatch, verifies every region by read-back, and records what it wrote in `carrier_flashed.json`. On the first board, with `--backend segger` for its J-Link, the three regions were written and verified in 21 s and NMEA came out of the STM32's port seconds later (**Verified on hardware**). The firmware checks the same thing at start-up and hands control back to the BIOS if the SoC is not the one it was built for. The steps, the expected BIOS and NMEA output and what to do if it fails: [first fix](../getting-started/first-fix.md) and [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md); the STM32 side is [STM32 firmware](stm32.md); tools in [tools](../software/tools.md). Use `--dry-run` first to see the exact commands.

> **Warning:** Never write a bitstream built for another board to the carrier. The loader refuses it, but a hand-made flash write does not.

## How the image is laid out

**In the flash** (2 MiB): bitstream at `0x000000` (768 KiB), BIOS at `0x0C0000` (64 KiB), firmware at `0x0D0000` (256 KiB), scenario at `0x110000` (960 KiB, for a harness build). The firmware image is `<u32 length><u32 CRC-32><gnss.bin>`. On an SDRAM SoC the BIOS memtests the SDRAM at every boot, checks the CRC, copies the image to `0x40000000` and jumps to it; on the XIP SoC it jumps into the flash.

**In SDRAM** ([linker_sdram.ld](../../firmware/gnss/linker_sdram.ld)): code and read-only data in the first 262,136 bytes, run through the 4 KiB instruction cache and the SoC's 8 KiB L2 cache. Behind that, at `0x40040000`, the background search's scratch and the nav cache (`.sdram_bss`, 44,024 B). That scratch is not cleared at boot: it is written before it is read.

**In block RAM** ([linker.ld](../../firmware/gnss/linker.ld) and `linker_sdram.ld` place the same sections):

| Section | Content (primary image) |
|---|---|
| `.ramtext` | code the interrupts run, copied from the image at boot: the tracking hot path first (3,440 B), the per-record service behind it (4,424 B together, must stay under 4,480 B: the 4 KiB I-cache), then rare tracking work, the tick, the meas fit. 12,968 B in all |
| `.data` | initialised variables (56 B) |
| `.bss` | the tracking state, the UART rings, the queue of engine messages and the rest: 26,608 B. Fallback 1 has no such queue and uses 23,304 B. On an XIP image `.bss` also holds the search scratch (the *sram union*), which is why Fallback 2 uses 26,592 B |
| stack | the rest, at least 8 KiB (checked at link time) |

Everything else (search, string decoding, ephemeris, the measurements, the engine's messages, the `$PGLNS` lines) runs from SDRAM. The fallback images also hold the position solver with its soft-float and maths library there, or in the flash on the XIP image. `check_ramtext.py` fails the build if code in block RAM calls code outside it, because each such call is a cache refill on the 1 kHz tick.

## Read the budgets

```bash
.venv/Scripts/python firmware/gnss/host/gnss_map.py <build-root>/carrier_gnss_live48_sdram_mcu/gnss.elf
```

You should see the file's path, these three lines (primary image, real output), and the two deepest call chains:

```
  sram 49152 B: .ramtext 12968 (trk_hot 3440 + per-record service 984 = 4424 per record; trk_cold 4860; tick and rest 3684) + .data 56 + .bss 26608 = 39632 B; stack 9520 B
  flash image 93608 B (.text 70416, .rodata 10168, .data image 13024) of the 262136 B XIP slot
  worst stack: main 1664 B + interrupt 656 B = 2320 B -> headroom 7200 B
```

The second line says "XIP slot" for every image; for an SDRAM image 262,136 B is the code slot in SDRAM and in the flash.

* **Code slot:** the image must fit; the linker asserts it. The primary image uses 36 %, the fallbacks 59 to 61 %.
* **Block RAM:** `.ramtext + .data + .bss` plus 8 KiB of stack must fit in 48 KiB. The primary image has 9,520 B of stack against a static worst case of 2,320 B: its deepest path is the sending of an engine message. On the fallback images the PVT solver and libm are the deepest path: 7,360 B of 12,728 B on Fallback 1, and 7,328 B of 9,440 B on Fallback 2. Register `0x52` STACK_PEAK shows the deepest use measured at run time against `0x53` STACK_SIZE.
* **CPU:** register `0x43` CPU_PERMILLE, and `0x6F` BG_CPU_PERMILLE for the background search, which is not counted in it. From the calibrated model of the carrier SoC ([CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md), "CPU budget"): the primary image at **8 channels uses 59 to 61 %** of the CPU, and at 9 the 1 kHz tick passes 1 ms and correlator records are lost. With the solver in the image, Fallback 1 uses **55 to 59 % at 6 channels** in a fix second and 72 to 77 % at 8. The XIP fallback at 5 channels needs more than a second per fix. All of it is **Simulation only**. The first board has read about 12 % with one satellite tracked and a median of 18 % over a 16-hour run by a window ([Status](../STATUS.md)); with 6 or 8 satellites tracked, `CPU_PERMILLE`, `ISR_MAX_US` (`0x4A`) and `HEALTH` (`0x44`) are still to be read. The firmware's own tick model is `.venv/Scripts/python firmware/gnss/host/gnss_cycles.py`.

Each build also writes `gnss.sizes.txt` (every symbol, sorted by size) and the linker map `gnss.elf.map`.

## If it doesn't work

| You see | Cause and fix |
|---|---|
| `make` stops at the `include` of `variables.mak` | `BUILD_DIR` is not a finished SoC build; build the SoC first |
| `carrier_load.py` refuses and names a SoC identifier or kind mismatch, or the BIOS prompt comes back after boot | the firmware was built for another SoC build; rebuild with the right `BUILD_DIR` |
| `carrier_load.py` refuses: the sidecar says `engine=mcu` but the SoC has no engine channel | an `ENGINE=mcu` or `shadow` firmware needs a `--host-link mcu_spi` SoC built from this tree; rebuild the SoC, or build the firmware `ENGINE=local` |
| The primary image tracks satellites but never prints GGA or RMC, and register `0x73` ENGINE counts unanswered epochs in bits 8 to 15 | the STM32 runs a firmware without the position engine: flash the current one ([STM32 firmware](stm32.md)) |
| link error `sram: .ramtext + .data + .bss leave less than 8 KiB of stack` | an option or a change grew `.bss`; check `gnss.sizes.txt` |
| `check_ramtext.py` fails | interrupt-path code calls out of block RAM: see its message for the symbol |
| `GNSS_TRACK_MAX must be 1..GNSS_TRACK_MAX_LIMIT` | more channels than the CPU budget allows (7 XIP, 8 SDRAM) |

## Next

* [Configuration](configuration.md): every option
* [STM32 firmware](stm32.md): the PC link
* [Receiver flow](receiver-flow.md)
* [FPGA build](../fpga/build.md) and [memory map](../fpga/memory-map.md)
* [Troubleshooting](../troubleshooting.md)

Source of truth: [Makefile](../../firmware/gnss/Makefile), [linker.ld](../../firmware/gnss/linker.ld), [linker_sdram.ld](../../firmware/gnss/linker_sdram.ld), [check_ramtext.py](../../firmware/gnss/check_ramtext.py), [gnss_map.py](../../firmware/gnss/host/gnss_map.py), `scripts/carrier_load.py --help`, and builds of the three carrier images' firmware from the current source (the sizes above).
