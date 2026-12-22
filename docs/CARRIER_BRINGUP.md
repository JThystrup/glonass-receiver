# Carrier bring-up (Rev D)

How to take a freshly assembled GLONASS carrier from first power to the receiver, with the images, the
commands and what each step must show. The board facts come from `hardware/`; the gateware and firmware facts
from `glonass/boards.py` (the board profile), which every build and tool below reads.

> **Note:** **Verified on hardware:** steps 1 to 10 were carried out on the first Rev D board, and what was seen is in
> each step's "Verified on hardware" paragraph. Every other "expect" still comes from the schematic, the PCB netlist,
> the gateware, simulations and a model of the SoC: treat it as the value to check, and write down what you see.
> **Not yet tested** on any board: a USB-UART on the test points and the console image `carrier_live48_sdram` (steps 7
> and 8 were done through the STM32's USB port instead), the SDRAM phase-sweep images (8b), the XIP fall-back (8c) and
> the 36 MHz flash image, the PPS pulse on TP6, the FW-9 bench check of step 9 (the 1603.2 MHz harmonic), the CLKOUT
> watchdog and the CHIPEN cycle, and a fix under an open sky. The board's position fixes, with the antenna by a
> window and the height held, are in [Status](STATUS.md).

Conventions: `<build-root>` is the build output directory (`GLONASS_BUILD_ROOT`, default `~/glonass-build`).
Commands run from the repository root. `.venv/Scripts/python` is the Windows venv; use `.venv/bin/python` on Linux
or macOS. The LiteX builds use the LiteX environment (`. gateware/litex/env.sh` first), where a bare `python` is
the LiteX one. "First-article check N" is number N in the
[list of checks for a fresh board](../hardware/carrier/FIRST_ARTICLE.md). `--port` names the serial port of the link you use (`COMx` or
`/dev/ttyACMn`): the STM32's CDC port, or the UART dongle's. `--port auto`, in the tools that have it, looks for the STM32's
(USB `1209:0001`).

| | |
|---|---|
| Board profile | `glonass/boards.py` `CARRIER` (flash map, clocks, pins, LED, programmer, PPS) |
| SoC | `gateware/litex/soc.py --board carrier` (platform `gateware/litex/platforms/carrier.py`, clocks `cores/crg.py` `CarrierCRG`, SDRAM `cores/sdram.py`, STM32 link `cores/mculink.py`) |
| Self-test image | `gateware/litex/carrier_selftest.py` (no CPU, no flash content, no RF module needed) |
| Programming | `scripts/carrier_load.py` (SEGGER J-Link on J2 + openFPGALoader v1.1.1) |
| Simulations | `gateware/litex/sim_sdram.py` (SDRAM path), `gateware/litex/sim_mculink.py` (STM32 link against `glonass/mcu_link.py`), `firmware/gnss/host/gnss_soc_sim.py carrier` (the firmware images booting and running on a model of the SoC: "CPU budget") |
| Tests | `tests/test_boards.py`, `tests/test_carrier_soc.py`, `tests/test_carrier_led.py`, `tests/test_carrier_load.py`, `tests/test_mcu_link.py`, `tests/test_mculink_gateware.py`, `tests/test_carrier_boot.py`, `tests/test_carrier_cpu.py` |

## What's unusual about this board

* **No oscillator.** The FPGA's only clock is the RF module's `CLKOUT_19M2` on ball A7 (the MAX2769B
  drives it from its power-up: PLLCONF REFOUTEN = 1 is the default, no SPI write needed). One EHXPLLL
  makes sys 48 MHz and clk96 96 MHz from it (VCO 576 = 19.2 x 30, the plan of `pll_96.v`). **Without
  the RF module a configured FPGA does nothing** -- not even the LED heartbeat -- except the OSCG
  self-test image. `FT_CLK60` exists only while a host keeps the FT2232H in 245 synchronous FIFO mode;
  the receiver SoCs do not use it.
* **Self-referenced clock monitor.** The clock monitor counts CLKOUT against sys, which is made from
  CLKOUT: `clkmon_clkout_freq` reads exactly 19,200,000 once locked and proves nothing about the TCXO.
  Measure CLKOUT on TP7 with the self-test image (18.750 kHz = 19.2 MHz / 1024) instead.
* **2 MiB flash, x1 / x2 only (FW-14).** W25Q16RV, read 1-1-2 (3Bh) at sys/2 = 24 MHz by the XIP SoC.
  Map: bitstream `0x000000` (768 KiB), BIOS `0x0C0000` (64 KiB), firmware `0x0D0000` (256 KiB),
  scenario `0x110000` (960 KiB). SYSCONFIG `MCCLK_FREQ=38.8` (the FPGA loads in ~0.15 s instead of
  ~2.3 s) and `CONFIG_IOVOLTAGE=3.3`.
* **SDRAM main RAM** (W9825G6KB-6, 32 MiB): `soc.py --main-ram sdram` -- LiteDRAM at sys = 48 MHz, CAS
  latency 2, FW-12's start-up and constants, SDRAM clock at 90 degrees. Its BIOS still runs from the flash,
  memtests the SDRAM at every boot and copies the firmware into it: the firmware's code then runs from SDRAM
  through the L2 cache instead of from the 1-1-2 flash (the CPU budget below). Same flash map.
* **Two host links, one image each.** The *console image* (steps 7 and 8) puts the SoC's UART on test points
  TP6 (`FPGA_TP1`, ball D5, FPGA TX) and TP7 (`FPGA_TP2`, ball E5, FPGA RX, pull-up in the SoC): 115200 8N1 for the
  BIOS and the receiver alike (no baud switch), through any 3.3 V USB-UART dongle. The *STM32 link image*
  (step 9, `soc.py --host-link mcu_spi`) is the end state: the SoC's UART is the FPGA <-> STM32 SPI link
  (`docs/MCU_LINK.md`) and the PC talks to the STM32's USB serial port on J4. **TP6 is shared:** it is the UART's
  TX in the bring-up image and the PPS output in the STM32 link image, so the two never run together.
* **A PPS output** (STM32 link image only): ball D5 on TP6, 3.3 V logic, 8 mA, slow edge, no pull. It is
  driven only while the receiver has valid time ([timing](firmware/timing.md)); the pulse is 100 ms wide. Ground: J2 pin 6 or a GND pin of
  J6 (`glonass/boards.py`, `pps`). **Not yet tested:** nothing has been measured on it.
* **Power comes through J1.** Every rail but `+3V3_FT` exists only while the FT2232H on J1 is enumerated and
  configured by a host, or with R8 shorted (HW-5) -- also when the data go through J4 (the STM32's USB). A host
  that suspends J1's port powers the receiver down: disable USB selective suspend for it, or short R8.
* **One LED** (green DS1, ball B5): blink codes instead of colours (below). SW1 resets the PLL and the
  CPU. SW2 (PROGRAMN) reloads the FPGA from the flash. DS2 is the DONE LED.
* **Programming over JTAG** (header J2, a SEGGER J-Link). `scripts/carrier_load.py` refuses a bitstream or a
  firmware that was not built for this board, and a firmware that was not built against the SoC being written.

## The images

Build (`. gateware/litex/env.sh` first; every output goes to `<build-root>/carrier_*`):

```
python gateware/litex/carrier_selftest.py --build                       # -> carrier_selftest/gateware/carrier_selftest.bit
python gateware/litex/soc.py --board carrier --main-ram bram --capture-ram bram --build \
       --output-dir <build-root>/carrier_bram         # ROM-BIOS self-test SoC
python gateware/litex/soc.py --board carrier --target live --main-ram sdram --build --seed 1 \
       --xip-sram-size 0xC000 --output-dir <build-root>/carrier_live48_sdram   # receiver, SDRAM
make -C firmware/gnss HARNESS=0 BUILD_DIR=<build-root>/carrier_live48_sdram \
       OUT=<build-root>/carrier_gnss_live48_sdram     # its firmware (linker_sdram.ld, xip=0)
python gateware/litex/soc.py --board carrier --target live --build --seed 1 --xip-sram-size 0xC000 \
       --output-dir <build-root>/carrier_live48       # receiver, XIP (the fallback)
make -C firmware/gnss HARNESS=0 TRACK_MAX=5 BUILD_DIR=<build-root>/carrier_live48 \
       OUT=<build-root>/carrier_gnss_live48_t5        # its firmware, 5 channels (XIP budget)
python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --build --seed 1 \
       --xip-sram-size 0xC000 --output-dir <build-root>/carrier_live48_sdram_mcu   # receiver, STM32 link (step 9)
make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu \
       OUT=<build-root>/carrier_gnss_live48_sdram_mcu   # its firmware: the position engine on the STM32 (step 10)
```

The firmware Makefile picks the linker script from the SoC build (`generated/glonass_sdram.ld`: the SDRAM
SoC, `linker_sdram.ld`; else `linker.ld`, XIP) and records `xip=1` / `xip=0` in `gnss.bin.soc`;
`carrier_load.py` refuses the other kind. SDRAM clock-phase sweep images (step 8): add `--sdram-phase 45`
or `135` (`CONFIG_IDENTIFIER` then says `ph45` / `ph135`). STM32 link images: add `--host-link mcu_spi`
(outputs `..._mcu`). Every firmware build records the SoC build it was made against in its `gnss.bin.soc`, and
`carrier_load.py` refuses a pair that does not match.

Results of a build of each image (nextpnr-ecp5 0.11.1, seed 1 unless noted; the target of each clock in brackets):

| Image | Bitstream | Timing (post-route, MHz) | Use | FW-9 |
|---|---|---|---|---|
| `carrier_selftest` | 582,369 B | OSCG 235 MHz (needs 2.42), CLKOUT 375 (19.2) | 53 FF, 96 LUT, 15 I/O | the OSCG is accepted only for this image (pseudo-board `carrier_selftest`) |
| `carrier_bram` | 709,859 B | sys 67.9 MHz (48), clk96 273 (96), CLKOUT 143 (19.2) | BRAM 55/56, LUT 32 %, BIOS 33,476 B in ROM | PASS: VCO 576, 48 / 96 / 96 MHz, flash 12 MHz (boot-time only) |
| `carrier_live48` | 702,905 B | sys 58.1, clk96 103.6, CLKOUT 147 | BRAM 52/56, LUT 63 %, FF 40 %, MULT 4/28, 1 of 2 PLLs; BIOS 24,124 B in the flash | PASS: as above, XIP flash 24 MHz (x67 = 1608.0 MHz, 2.11 MHz clear of the channels) |
| `carrier_live48_f36_s3` (`--xip-flash-36mhz`, seed 3) | 702,905 B | sys 61.2, clk96 97.4, flash PHY 87.7 (72), CLKOUT 135 | BRAM 52/56, LUT 66 %, FF 42 % | PASS: flash 36 MHz, no harmonic in the window |
| **`carrier_live48_sdram`** (`--main-ram sdram`) | 702,905 B | sys 64.9, clk96 106.9, CLKOUT 151 | BRAM 52/56, LUT 78 % (19,047), FF 44 % (10,735), MULT 4/28; BIOS 35,764 B in the flash | PASS: VCO 576, 48 / 96 / 96 MHz + the SDRAM clock 48 MHz (CLKOS2), flash 24 MHz at boot and while an update is written |
| `carrier_live_sdram` (44 KiB of block RAM for the firmware) | 698,269 B | sys 66.8, clk96 98.3, CLKOUT 146 | BRAM 50/56, LUT 79 % | PASS |
| `carrier_live48_sdram_p45` / `_p135` (`--sdram-phase 45` / `135`: the sweep images of step 8b) | 702,905 B | sys 64.7 / 57.0, clk96 97.8 / 103.7, CLKOUT 147 / 146 | BRAM 52/56, LUT 78 % | PASS |
| **`carrier_live48_sdram_mcu`** (`--host-link mcu_spi`, with the PPS output) | 702,905 B | sys 72.7, clk96 109.5, CLKOUT 88 | BRAM 52/56, LUT 87 % (21,247), FF 49 % (11,905); BIOS 35,748 B | PASS: as the SDRAM image + the MCU link SCK 12 MHz (x133 = 1596.0, x134 = 1608.0 MHz) |

The seed decides whether the 96 MHz clock makes it. `carrier_live48_sdram` also closes with seed 3 (102.4 MHz) but not with seed 2
(92.5 MHz), and then `soc.py` writes no bitstream.

The receiver firmware (sizes from `gnss.bin` and `firmware/gnss/host/gnss_map.py`; they move with every firmware change):

| Firmware | Against | `gnss.bin` (slot 262,136 B) | Block RAM 48 KiB: .ramtext + .data + .bss, stack | Worst-case stack, headroom |
|---|---|---|---|---|
| `carrier_gnss_live48_sdram` (linker_sdram.ld, xip=0) | `carrier_live48_sdram` | 160,296 B | 12,984 + 136 + 23,304 B, stack 12,728 B | 7,360 B, 5,368 B |
| `carrier_gnss_live48_sdram_mcu` (`ENGINE=mcu`: the solver is the STM32's) | `carrier_live48_sdram_mcu` | 93,608 B | 12,968 + 56 + 26,608 B, stack 9,520 B | 2,320 B, 7,200 B |
| `carrier_gnss_live48` (linker.ld, xip=1, 6 channels) | `carrier_live48` | 155,512 B | 12,984 + 136 + 26,592 B, stack 9,440 B | 7,328 B, 2,112 B |
| `carrier_gnss_live48_t5` (`TRACK_MAX=5`) | `carrier_live48` | 155,504 B | as above | 7,328 B, 2,112 B |

The SDRAM image keeps exactly the XIP image's block-RAM layout (the interrupt path, data and stack); only its
code and read-only data move from the flash to the SDRAM. ID reply `GLONASS-L1 carrier fw v3.0 GNSS live`.
The flash BIOS is 35,764 B in the SDRAM SoC (55 % of its 64 KiB region; 24,124 B in the XIP SoC).
The image's own check is `scripts/board_selftest.py --port COMx --board carrier` (step 8).

## Before the first power

1. Visual: U8 / U10 ball A1, pin 1 of U3 / U4 (bottom side) / U7 / U9 / U11, the LEDs DS1 / DS2, the
   SOT-23s (first-article check 8). If D2 / D3 were hand-fitted: their orientation and
   the J1 / J4 continuity checks of check 14 **before** power.
2. Ohmmeter, board unpowered: `+5V_VBUS_F` (TP1), `+3V3_DIG` (TP2), `+1V1_CORE` (TP4), `+2V5_AUX`
   (TP3) to GND -- no short (expect tens of ohms or more on the 1.1 V rail, more on the others).
3. **Leave the RF module off** for steps 1 to 5 below (INITN at TP12 and the STM32's BOOT0 strap TP11 sit
   under it; the self-test runs without it).

## Procedure

### 1. Power (no RF module)

Plug J1 (the FT2232H's USB-C) into a PC through a USB power meter, or feed VBUS from a 5 V bench
supply with a current limit of about 0.5 A. Nothing on the board limits at 500 mA (F1 holds 1.1 A).

| Check | Expect | Source |
|---|---|---|
| Before enumeration (charger, no PC) | +3V3_FT at TP13 = 3.3 V, +1V8_FT at TP17 = 1.8 V, FT_PWREN_N at TP14 high, +3V3_DIG at TP2 off (a few hundred mV from R22 - R25 leakage: record it) | first-article check 1 |
| After the PC enumerates the FT2232H | FT_PWREN_N low; +3V3_DIG 3.3 V (TP2); PG_3V3 (TP5) high 120 - 350 ms later; +2V5_AUX (TP3), +1V1_CORE (TP4), +2V5_FLT (TP15, bottom), +2V5_IO7 (TP16, bottom) | first-article check 2 |
| Current at 5 V, FPGA unconfigured, no RF module | roughly 0.15 - 0.25 A (FT2232H up to 130 mA + the bucks; an estimate -- record the real figure). The design's worst-case allocation with everything running is 451 mA (`hardware/DESIGN.md`, "Carrier power tree and VBUS budget"). Stop above ~0.35 A. | |
| DONE (TP8), DS2 | low / off: the flash is blank (sheet FPGA_CONFIG: "INITN and DONE stay low (MSPI time-out)") | |
| STM32 boot check (optional; TP11 is under the RF module, so do it now) | plug J4 as well, strap TP11 high, power up: the PC shows a USB device 0483:DF11 "STM32 BOOTLOADER": the STM32, its supply, J4 and the USB lines work. Remove the strap. | `firmware/stm32/README.md`, bring-up check 1 |

No PC handy, or the FT2232H does not enumerate: shorting R8 (gate of Q2 to GND) forces +5V_SW on
(HW-5). Inrush, load step, suspend current: first-article checks 3 - 5.

### 2. J-Link on J2

J2 is a 1x6 2.54 mm header (pin 1 = square pad). Wire it to the J-Link's 20-pin connector:

| J2 | Signal | J-Link 20-pin | J-Link 10-pin (Cortex, 1.27 mm) |
|---|---|---|---|
| 1 | +3V3_DIG (target reference) | 1 VTref -- the probe senses the voltage, it never powers the board | 1 VTref |
| 2 | TDO | 13 TDO | 6 SWO/TDO |
| 3 | TDI | 5 TDI | 8 TDI |
| 4 | TMS | 7 TMS | 2 SWDIO/TMS |
| 5 | TCK (R32 pull-down on the board, HW-7) | 9 TCK | 4 SWCLK/TCK |
| 6 | GND | 4 (or any even pin 4 - 20) | 3 (or 5) |

Leave the 10-pin connector's nRESET (10) unconnected: J2 has no reset. **Verified on hardware** with a J-Link BASE
Compact on its 10-pin connector: the IDCODE read and an SRAM load of the self-test.

+3V3_DIG must be up (step 1). openFPGALoader talks to the probe through libusb: on Windows the J-Link
must use the **WinUSB** driver (SEGGER J-Link Configurator, or J-Link Commander `WinUSBEnable`, then
re-plug the probe); with SEGGER's legacy driver openFPGALoader finds no probe. It enumerates as
1366:0105 (`--cable jlink`, the default) or 1366:0101 (`--cable jlink_base`).

Newer J-Links enumerate with other IDs: the bring-up J-Link BASE Compact is 1366:1020 on WinUSB, which
openFPGALoader v1.1.1 finds and then refuses ("JTAG init failed with: can't find compatible device", also with
`--vid 0x1366 --pid 0x1020`). Add `--backend segger` to every `carrier_load.py` command below: it drives the
J-Link through SEGGER's own J-Link library (J-Link Software installed) with the same checks and flash map.
SEGGER's JTAGLoad also plays the `.svf` every build writes next to its `.bit`, for an SRAM load:
`JTAGLoad.exe -USB <serial> <build>/gateware/<name>.svf`. That's how the self-test was first loaded.
If even SEGGER's J-Link Commander can't talk to the probe ("Communication timed out"), re-plug it into another
USB port: that cured it on the bring-up PC.

### 3. JTAG detect

```
.venv/Scripts/python scripts/carrier_load.py detect --flash      # = openFPGALoader -c jlink --freq 2000000 --detect -f
```

Expect `idcode 0x41111043`, Lattice ECP5 LFE5U-25 (the FPGA answers JTAG configured or not), and with
`--flash` the W25Q16RV's JEDEC ID `EF 40 15`. Every carrier_load command prints the exact
openFPGALoader command line; `--dry-run` prints it without running anything.

### 4. SRAM load of the self-test (no RF module)

```
.venv/Scripts/python scripts/carrier_load.py sram --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit
```

| Check | Expect |
|---|---|
| DS2 (DONE) | on |
| DS1 | one 0.22 s flash every ~1.7 s (the OSCG, 2.42 MHz nominal, wide tolerance) |
| SW1 held | DS1 blinks fast (~4.6 Hz) |
| TP6 | square wave OSCG / 1024, ~2.4 kHz: note the frequency (the OSCG's real rate) |
| TP7 | static (no CLKOUT yet) |
| INITN at TP12 | low while the flash is empty: the failed boot from the flash at power-up leaves INITN low as its error flag, and a JTAG load doesn't clear it (status bit 21 set). High after a boot from the flash (step 5). Probe it now and again in step 5: TP12 is under the RF module. |

DS1 dark while DONE is on: check B5 / R30 / DS1. If DS1 shows a 1.5 s **dark** gap per period instead
of a flash, the LED is active-low (the profile says active-high, from the netlist: B5 -> R30 330 R ->
DS1 anode, cathode GND) -- see "LED polarity" below.

### 5. The flash path

```
.venv/Scripts/python scripts/carrier_load.py flash --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit
```

writes the self-test into the bitstream region (0x000000, `--verify` reads it back) and reconfigures
the FPGA from the flash. Then unplug and replug USB: after enumeration and PG_3V3 the FPGA must load by
itself (DONE on, DS1 flashing) -- that proves the MSPI boot (CFGMDN straps 010 with R43 / R44 / R45,
the flash wiring, MCCLK 38.8 MHz). Measure DONE (TP8) against +3V3_DIG (TP2): the rail delay
(120 - 350 ms) plus ~0.12 s of configuration; record it for FW-11's host wait (first-article check 9).
SW2 (PROGRAMN) must give one reconfiguration per press.

**Verified on hardware**, steps 3 to 5, with `--backend segger` and the J-Link BASE Compact on the first board:

* IDCODE `0x41111043` and VTref 3.34 V.
* The self-test SRAM load took 2.9 s, with DONE set. DS1 gave one short flash per period, and fast blinking with SW1 held.
* TP6 read 2.358 kHz, so the OSCG runs at 2.415 MHz.
* TP12 read 0 V after the JTAG load from an empty flash, and 3.3 V after a boot from the flash.
* The flash read JEDEC `EF 40 15`, status registers `00 06 40`.
* The self-test wrote to the flash in 8.0 s (2,275 pages) and verified in 2.6 s.
* After the refresh and after a J1 power cycle, the FPGA loaded itself from the flash. SW2 reloads it.

### 6. RF module and CLKOUT on A7

Fit the RF module (first-article check 13: shim the standoffs to the measured gap, trial-mate first)
and power up with the self-test still in the flash.

| Check | Expect |
|---|---|
| DS1 | a **double** flash per period: CLKOUT_19M2 toggles on A7 |
| TP7 | 18.750 kHz exactly (CLKOUT / 1024): with a frequency counter, 18,750 Hz +- 2 ppm (the bench module's TCXO read -1.7 ppm) |
| current | about 0.1 A more (the module) |

No double flash: CLKOUT missing (module seated on J3? +3V3_J1 behind FB5 / R47 -- no test point, and FB5 is under the
module, so measure at J3 pins 1 and 3 with the module off; the TCXO). TP7 off-frequency by more than a few ppm: the TCXO or the MAX2769B REFDIV default.

The module's header is much lower than the socket: that is normal. Its pins stick out only 1.9 mm, so a module that is
not pressed fully home, or that tilts, loses every contact at once. Only one orientation lines the module's four holes
up with HM1-HM4 (J3 sits off-centre), and in that one every pin meets its own number. Unconfigured, the MAX2769B already
drives CLKOUT, but PLL_LD stays low: its power-on dividers are for a 16.368 MHz reference.

**Verified on hardware** on the first board:

* The first fittings gave no clock at all, and once a clock that stopped later. After the module was re-seated and
  screwed down on its standoffs, and everything was re-plugged, DS1 gave the double flash and TP7 read 18.74 kHz.
* CLKOUT ran for 5 minutes without a dropout, counted against the OSCG over JTAG by a diagnostic image (not in the
  repository): 19.21 MHz with the OSCG at 2.415 MHz.
* The double flash came back after each of three J1 power cycles.

### 7. The ROM-BIOS self-test SoC (UART, MAX2769B configuration)

Connect the USB-UART dongle (3.3 V logic only; never its VCC / 5 V pin): dongle **RX <- TP6** (FPGA TX) and
dongle **GND -> J2 pin 6** (or a GND pin of J6). **Leave the dongle's TX off for now:** the self-test image still in the
flash drives TP7 as an output, and the two would fight. Connect dongle **TX -> TP7** (FPGA RX) only after the command
below has loaded the new image. TP6 / TP7 sit in one row with TP2 (+3V3_DIG) and TP4 (+1V1_CORE) at 4 mm pitch -- keep
clips off those two. Open a terminal at 115200 8N1, then:

```
.venv/Scripts/python scripts/carrier_load.py sram --bit <build-root>/carrier_bram/gateware/glonass_soc.bit
```

| Check | Expect |
|---|---|
| UART | the LiteX BIOS banner (`BIOS built on ...`, `GLONASS-L1 LiteX SoC on carrier`), SPI flash init, then the `litex>` prompt (this SoC boots nothing from the flash) |
| DS1 | the gateware heartbeat, 1.43 Hz (the firmware does not drive the LED here) |
| `mem_read 0xf0003808` | `max2769b_writes_done` = 8 (FW-10: eight registers written 10 ms after configuration) |
| `mem_read 0xf0003804` | `max2769b_status` bit 1 (done) set, bit 0 (busy) clear |
| `mem_read 0xf000380c 20` | CONF1 `0x0A29B80D`, CONF2 `0x0855028C`, PLLCONF `0x09EC0000`, DIV `0x000A6008`, FDIV `0x07000070` (glonass/max2769b.py) |
| `mem_write 0xf0003800 1`, then `mem_read 0xf0003808` | 16 (one re-send: first-article check 10) |
| `mem_read 0xf0002800` | `clkmon_status`: bit 0 CLKOUT present, bit 1 PLL locked, bit 2 clk96 present, **bit 3 PLL_LD** (the MAX2769B's own synthesiser locked with the written configuration) |
| `mem_read 0xf0002804` | 19,200,000 (0x0124F800) -- self-referenced, see above |
| `mem_read 0x02000000 32` | the start of the flash (the self-test bitstream from step 5): the memory-mapped flash reads |
| SW1 | the BIOS starts again (PLL and CPU reset) |

Garbled BIOS text: the dongle's baud, its logic level, or sys not at 48 MHz (CLKOUT not 19.2 MHz).

**Verified on hardware**, the MAX2769B part only (no UART yet): the MAX2769B keeps its registers while the module has
power, so this image was loaded to write them, then the diagnostic image of step 6 read the J3 lines over JTAG.
PLL_LD went from low (power-on dividers) to high, and ADC_I1, I0, Q1 and Q0 went from static to toggling. So the
three SPI lines reach the module, the writes take (the Q outputs need `IQEN` and `PGAQEN`), and all four data lines
reach the FPGA. With an active antenna on the SMA, ANTFLAG read high: the bias switch feeds the antenna, it draws over
1.1 mA, and the flag reaches the FPGA.

**Without a USB-UART dongle**, the same SoC can put its console on the STM32's USB port instead: flash the STM32 first
(step 9b), then build and load

```
python gateware/litex/soc.py --board carrier --main-ram bram --capture-ram bram --host-link mcu_spi --build \
       --output-dir <build-root>/carrier_bram_mcu
.venv/Scripts/python scripts/carrier_load.py sram --bit <build-root>/carrier_bram_mcu/gateware/glonass_soc.bit
```

and open the STM32's CDC port. **Verified on hardware** this way: every row of the table above read as expected
(8 writes, done, the five register words, 16 after the re-send, `clkmon_status` `0x1F` with PLL_LD, 19,200,000 and
96,000,000, the flash header `Part: LFE5U-25F-6CABGA256`). SW1 with the port open printed the whole banner: VexRiscv at
48 MHz, the 16 KiB memtest OK, the W25Q16 initialised, no boot medium, the prompt. The link ran about 1,200 frames a
second each way with no CRC errors or sequence gaps; it counts 2 bad-magic frames at every start, then none.

**Bug found here: the BIOS `reboot` (and the firmware's `0x1F REBOOT`) froze the SoC** until the FPGA was reloaded. The
soft reset also reset the sys PLL (`cores/crg.py`), but the reset pulse is a register clocked by that PLL's output: the
clock stopped while the pulse was high, so the pulse never ended and the PLL never restarted. The STM32 port stayed up
(its clock is a copy of CLKOUT) and nothing answered. SW1 was not affected: it is a button, and the PLL restarts when it
is released. **Fixed** on 2026-11-04: SW1 alone resets the PLL, and the soft reset resets the logic only
(`tests/test_carrier_soc.py` checks the PLL's RST net). Images built before that have the bug (the SDRAM phase-sweep
images of step 8b were not rebuilt). **Verified on hardware** with the rebuilt images: the BIOS `reboot` printed the
banner and returned to the prompt (clocks, MAX2769B and link all still fine), and on the receiver the firmware's
`0x1F REBOOT` came back through the BIOS, the memtest and `Liftoff!` to NMEA within 12 s.

### 8. The receiver: the SDRAM image first

Which image: the **SDRAM** receiver (`carrier_live48_sdram`) first. Its BIOS memtests the SDRAM at every
boot before it starts anything, so the first boot is also the SDRAM's first-article test, and only this
image has the CPU headroom for 6 channels at 1 Hz (CPU budget below). If the SDRAM fails and no clock phase
helps (8b), the **XIP** image with the 5-channel firmware (`carrier_live48` + `carrier_gnss_live48_t5`, 8c)
is the fallback: it needs nothing but the flash path that steps 5 and 7 proved.

```
.venv/Scripts/python scripts/carrier_load.py flash --soc <build-root>/carrier_live48_sdram \
       --fw <build-root>/carrier_gnss_live48_sdram/gnss.bin
```

writes bitstream, BIOS and firmware (each verified; the last write reconfigures the FPGA) after checking
that all three belong together (carrier build, FW-9 and timing passed, the build's flash layout is the
carrier map, the firmware's sidecar names this SoC build and says xip=0). `<build>/carrier_flashed.json`
records what was installed. `flash --soc ... --fw ... --regions firmware` rewrites only the firmware.

| Check | Expect |
|---|---|
| UART, SDRAM start-up | the BIOS banner, then `Initializing SDRAM @0x40000000...`, `Switching SDRAM to software control.`, `Switching SDRAM to hardware control.` (FW-12's sequence runs in between: CKE high and 20,000 NOP loops with DQM high, PRECHARGE ALL, 8 x AUTO REFRESH, MODE REGISTER SET 0x020) |
| UART, memtest | `Memtest at 0x40000000 (2.0MiB)...`, `  Write: 0x40000000-0x40200000 2.0MiB`, `   Read: 0x40000000-0x40200000 2.0MiB`, **`Memtest OK`**, then `Memspeed at 0x40000000 (Sequential, 2.0MiB)...` with a write and a read speed (record both: first-article check 11) |
| UART, boot | `Booting from flash...`, `Copying 0x020d0000 to 0x40000000 (<n> bytes)...` (`<n>` is the length of gnss.bin), a progress bar, `Executing booted program at 0x40000000`, `Liftoff!`, then NMEA (`$GNGGA`, `$GLGSV`, `$PGLNS,S,...`) at 115200 |
| DS1 | the boot lamp test (on 1.5 s, off 0.5 s), on while the clocks are checked, then the searching blink |
| `.venv/Scripts/python scripts/regread.py COMx 0x00` | register 0x00 ID reads `0x474C0300` |
| `.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier` | read-only, one verdict per block. "host link / CPU" shows the ID `GLONASS-L1 carrier fw v3.0 GNSS live` and an advancing uptime; "MAX2769B config" matches the design words; "CLKOUT input" only proves the sample counter runs (sys is made from CLKOUT) |
| register 0x4F BOOT_FLAGS (`.venv/Scripts/python scripts/regread.py COMx 0x4F`) | MAX2769 OK and CLKOUT OK set |
| register 0x43 CPU_PERMILLE (`.venv/Scripts/python scripts/regread.py COMx 0x43`), with 6 channels tracking | about 460 tracking only; 570 - 610 with a fix every second (up to ~780 over the first fixes); the XIP image is above 1000 (CPU budget below) |
| with the antenna under the sky | tracking, then a fix every second (**Not yet tested** on this board) |

A memtest failure prints `bus errors: n/256`, `addr errors: n/8192`, `data errors: n/524288`, `Memtest KO`,
`Memory initialization failed`, and the BIOS stays at `litex>` without booting (nothing else runs).

**Verified on hardware** on the first board, with the step 9 image (the same SDRAM SoC, its console on the STM32's
USB port; no USB-UART yet): `SDRAM: 32.0MiB 16-bit @ 48MT/s (CL-2 CWL-2)`, `Memtest OK` over 2 MiB at the default
90-degree phase (no sweep needed), memspeed 14.6 MiB/s write and 21.3 MiB/s read, the firmware copied from the flash
(153,712 bytes), `Liftoff!`, then NMEA once a second. With the antenna by a window it tracked k = +3 at 40 - 43 dB-Hz
about 8 s after start. Over the next 30 minutes it tracked k = +2 (38 - 49 dB-Hz), -2 and +3 and decoded the ephemeris of
all three (flags `EAS`), but never had more than three at once, so no fix: the window's view, not the board. BOOT_FLAGS
read `0x79` (correlator, MAX2769B words, CLKOUT 19.18 - 19.22 MHz, sample clock within 0.1 %, check finished) and
CPU_PERMILLE 119 with one channel tracking. Still open: a fix under the open sky.

**8b. SDRAM clock-phase sweep** (memtest KO). The SDRAM clock leaves the FPGA at 90 degrees after sys (5.2 ns:
the middle of the window `cores/sdram.py` derives; the FPGA's own I/O delays are not in the repository, so the
window edges are estimates). The flash BIOS of the default image runs on any phase variant (the CSR map is the
same), so SRAM-load the sweep images and watch the memtest:

```
.venv/Scripts/python scripts/carrier_load.py sram --bit <build-root>/carrier_live48_sdram_p45/gateware/glonass_soc.bit
.venv/Scripts/python scripts/carrier_load.py sram --bit <build-root>/carrier_live48_sdram_p135/gateware/glonass_soc.bit
```

The firmware in the flash belongs to the 90-degree build, so after a passing memtest it hands control back
to the BIOS (another CONFIG_IDENTIFIER): the banner repeats, which is expected. A phase that passes: build its
firmware and flash that pair (`flash --soc <phase build> --fw <its gnss.bin>`), and record the phase in
`glonass/boards.py` (`Sdram.phase_deg`) as the board's default. Bus errors at every phase: the DQ / address
wiring or U10's solder joints (first-article check 11, the byte-mask test: DQML = ball T4 = the low byte, DQMH
= M5 = the high byte). Data errors only at one end of the sweep: the window is narrower than estimated --
try the steps between (`--sdram-phase` takes any multiple of 3.75 degrees).

**8c. The XIP fallback** (no SDRAM):

```
.venv/Scripts/python scripts/carrier_load.py flash --soc <build-root>/carrier_live48 \
       --fw <build-root>/carrier_gnss_live48_t5/gnss.bin
```

Expect the same as above without the SDRAM lines: `Executing booted program at 0x020d0008` (the firmware runs
in place from the flash), at most 5 channels tracked (the 1-1-2 flash leaves no room for 6 at 1 Hz; even with 5 a fix comes about every
1.2 s in the calibrated model), CPU_PERMILLE
near 1000 while fixing. The 6-channel XIP firmware (`carrier_gnss_live48`) and the 36 MHz XIP image are in the
CPU budget section.

### 9. The STM32 link image (the end state)

The receiver over the STM32's USB (J4) instead of the test points, with the PPS output on TP6: the same SoC
with `--host-link mcu_spi` (`carrier_live48_sdram_mcu`, `docs/MCU_LINK.md`). Its "uart" is the FPGA <-> STM32 SPI
link, so the BIOS console (banner, memtest) and the receiver's NMEA and protocol stream reach the PC through
the STM32's CDC port. The test-point UART is not in that image, and TP6 is the PPS output instead of the UART's
TX. Do steps 1 to 8 first: this step needs J1 enumerated, the RF module fitted and the SDRAM memtest passing.

**9a. Build** the SoC, its firmware and the STM32 firmware (the SoC and firmware lines are in "The images"):

```
python gateware/litex/soc.py --board carrier --target live --main-ram sdram --host-link mcu_spi --build --seed 1 \
       --xip-sram-size 0xC000 --output-dir <build-root>/carrier_live48_sdram_mcu
make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu \
       OUT=<build-root>/carrier_gnss_live48_sdram_mcu
.venv/Scripts/python scripts/fetch_stm32_deps.py      # checks the pinned ARM toolchain and libraries
make -C firmware/stm32 MCU=G473                      # -> <build-root>/stm32/fw_G473/stm32_bridge.hex; MCU=G474 if U11 is a G474
```

**9b. Flash the STM32** over SWD. Move the J-Link from J2 to J5 (the 10-pin 1.27 mm connector needs the
J-Link's Cortex-M adapter), with J1 plugged in:

```
make -C firmware/stm32 MCU=G473 flash   # the MCU= of the build; JLINK=<path> if J-Link isn't the Makefile's default version
make -C firmware/stm32 status
```

With the module fitted and the console image from step 8 running, expect `status` to show clock state 4, sysclk 144 MHz
and usb_state 1 with J4 unplugged. The STM32 has no clock source of its own: with the module off, or with no image in the
FPGA, it stays in clock state 1 ("waiting for the HSE") at 16 MHz, and its USB appears only after the FPGA drives
MCU_CLK_19M2.

**Verified on hardware** on the first board (9b only, with the self-test image driving MCU_CLK_19M2 and no UART yet):

* U11 is an STM32G473: device ID `0x469`, 512 KB of flash, blank, factory option bytes `FFEFF8AA`. `make MCU=G473 flash`
  programmed and verified it in 0.5 s.
* With the FPGA's clock on PF0 and J4 plugged in, the PC showed USB `1209:0001` with the chip's unique ID as its serial
  number, as a serial port. The firmware's clock state in RAM read 4 (running on the PLL).
* **`make status` stopped the STM32. Fixed** on 2026-11-05 and verified on the board, two firmware bugs:
  * The J-Link could not attach while the firmware ran ("Failed to initialize DAP"), so it connected under reset and
    left the core halted. Cause: `clock_init()` wrote `FLASH_ACR` whole and cleared its `DBG_SWEN` bit (reset value
    1), which turns the SWD port off. Measured: the port answered while NRST was held and for 2 ms after, and was
    gone 10 ms after release; run to a breakpoint, it was alive just before `clock_init()` and dead after it. The
    clock plan now keeps the bit (`tests/test_stm32_clock.py`).
  * The J-Link clears `DEMCR.TRCENA` when it disconnects (after `make flash` or `make status`). That stopped the
    DWT cycle counter the firmware timed everything with: the uptime froze, and so would every timeout (the 2 ms
    HSE settle, the PLL lock, the VBUS debounce) until the next reset. The firmware now counts with TIM2 at HCLK.
  * With both fixes, `make flash` and `make status` attach without a reset and the core keeps running (DHCSR
    S_HALT 0 before and after). The uptime counted on through two `make status` runs (3.2 s, 7.3 s, 10.8 s).
    `make status` reads 31 words (J-Link's count is hex: `1F`).

**9c. Install the FPGA image** (J-Link back on J2). The pair is checked first (the firmware's `gnss.bin.soc`
names this SoC build):

```
.venv/Scripts/python scripts/carrier_load.py flash --soc <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin
```

**9d. Plug in J1 and J4** (the STM32 and the rails still come from J1; J4 carries the data). Checks:

| Check | Expect |
|---|---|
| `make -C firmware/stm32 status` | clock_state 4 (running), sysclk 144000000 in the default clock plan, css_events 0 |
| PC | the STM32's CDC port (by default USB 1209:0001, product "GLONASS L1 receiver"); a terminal at 115200 shows NMEA. The STM32 drops the stream until a host opens the port, so the BIOS banner and memtest have gone by then: keep the terminal open and press SW1 to see them |
| scope MCU_SPI_SCK (E4 / the STM32's PA5) and NSS (D4 / PA4) | 12 MHz bursts of 512 clocks (42.7 us) with NSS low, at least every 1 ms, NSS high >= 20 us between them |
| `status` with a terminal open on the port | link_running 1, frames_rx counting about 1000 per second when idle, bad_magic / bad_crc / short_frames 0, isr_max_cyc below 1,440 (10 us), late_rearm 0, usb_state 4 |
| BIOS `mem_read` of the link counters, at the prompt (terminal open, press SW1, then Q or ESC within the 250 ms serial-boot window) (`uart_frames_tx` ... `uart_status` in the build's `csr.csv`) | frames_rx counting with frames_tx, bad_magic / bad_crc / seq_gaps 0, link_up = 1 and peer_usb_up = 1 while a terminal has the port open |
| port closed | the STM32's rx_dropped_closed grows, the FPGA's tx_nolink stays 0 and nothing stalls |
| FPGA reloaded with `carrier_load.py sram` | css_events + 1; the port disappears and comes back |
| `.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier`, block "time / PPS" | once the receiver has time: output on, edges counting |
| PPS: scope TP6 against J2 pin 6 | a 100 ms pulse once per second. The pulse and its edge are **Not yet tested** |
| FW-9 on the bench | per-channel C/N0 with the STM32 running against the STM32 held in reset (NRST low), in particular k = +2 (the 1603.2 MHz line) and k = -4 / -3 |

**Verified on hardware** on the first board: `flash --soc carrier_live48_sdram_mcu --fw .../gnss.bin` wrote and
verified the three regions in 21 s, and after the refresh NMEA came out of the STM32's port within seconds. SW1 with
the port open showed the whole banner and the memtest (step 8). The STM32 status rows, 2026-11-05 with the fixed
STM32 firmware (9b), 2.5 minutes after a J1 power cycle: clock_state 4, sysclk 144000000, css_events 0,
pll_timeouts 0, reset flags BOR + pin, fault_pc 0. Port closed: usb_state 3, link_running / link_up 1, about 1,020
frames per second each way, bad_magic / bad_crc / seq_gaps / short_frames / late_rearm 0, isr_max_cyc 1,256.
Port open (NMEA flowing): usb_state 4, the same zeros, isr_max_cyc **1,463** (10.2 us), just over the 1,440 in the
table: inside the 20 us NSS gap, but not inside the margin the table asks for.

bad_magic counting with every frame: no MCU firmware, or it does not answer with 0x5A (MISO reads 0xFF through
the FPGA's pull-up when nothing drives it). bad_crc: signal integrity at 12 MHz (R52 - R55) or a slave that
shifts late. Step back to the test-point image (`carrier_live48_sdram`) for a console.

When these pass, leave this image in the flash. It is the one that gives the PC a USB serial port and the PPS
output. The remaining decision is to make it the board profile's default host link ("Open decisions").

### 10. The position engine on the STM32

The receiver's position engine (`firmware/lib/engine`) runs on the STM32 instead of the FPGA's CPU: the FPGA forms
the measurements and runs the clock filter, the STM32 solves and writes the position sentences
([MCU_LINK.md](MCU_LINK.md#two-channels), "Two channels"). It needs the link's engine channel, so the SoC is rebuilt from this tree (step 9's
build command; the loader refuses an engine firmware on a SoC without the channel), and the receiver is built with
`ENGINE=shadow` (both engines, compared: the check) or `ENGINE=mcu` (the STM32's only: the end state).

```
make -C firmware/stm32 MCU=G473 flash                                   # J-Link on J5: the bridge with the engine
make -C firmware/gnss HARNESS=0 ENGINE=shadow BUILD_DIR=<build-root>/carrier_live48_sdram_mcu OUT=<build-root>/carrier_gnss_shadow
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --soc <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_shadow/gnss.bin
```

| Check | Expect |
|---|---|
| register `0x73` ENGINE | bit 0 set (the STM32's engine said HELLO), bits 8 to 15 (epochs it did not answer) 0, bits 16 to 31 counting by 2 per epoch |
| register `0x74` ENGINE_SHADOW (`ENGINE=shadow`) | bits 0 to 15 counting by 1 per epoch, bits 16 to 31 (results that differed) 0 |
| the STM32's USB port (`ENGINE=mcu`) | GGA / RMC / GSA / GSV / VTG / ZDA from the STM32, `$PGLNS,T` / `S` from the FPGA; their order inside an epoch may change |

**Verified on hardware** on the first board (2026-11-05), the STM32 with the engine and the FPGA with the engine
channel and `ENGINE=shadow`: the engine's HELLO seen, two messages per epoch, no epoch lost, and the first 800 epochs
compared without a difference -- all of them without a fix (two satellites by the window), so only the no-fix path
so far (2,146 epochs by the time it was replaced). Then `ENGINE=mcu`: the engine answered every epoch, the position
sentences came from the STM32 (GGA / RMC / GSA / GSV / VTG every second, cleanly between the FPGA's `$PGLNS` lines),
and the FPGA's epoch took under 1 ms with no solver time (`$PGLNS,P`); the CPU read about 20 % while tracking
(CPU_PERMILLE near 200) and about 98 % while searching, as before (the search takes whatever is left). Without the solver, the receiver's image is about 66 KB smaller.
The solver itself runs bit-identical to the host build on the STM32 (firmware/stm32 `make bench`: a cold
fix in 49 ms, the 1 Hz fix in 18 ms), and the host co-simulation of both firmwares (tests/test_engine_cosim.py)
gives the receiver's fixes, time-only epochs and PPS edges unchanged.

### LED codes (receiver firmware)

| DS1 | Meaning |
|---|---|
| on 1.5 s, off 0.5 s (once) | boot lamp test |
| on | booting (waiting for the sample clocks, normally < 1 s on the carrier) |
| even 1 Hz blink | searching for satellites |
| 100 ms flash once a second | tracking, no fix yet |
| on, with a 150 ms dark blink per new fix | a position fix, 3D or height-aided (the blinks show fixes are still arriving) |
| 2 s on / 2 s off | stopped (harness scenario finished) |
| fast 4 Hz blink | fault (the correlator probe failed; or, in a harness build, no valid scenario) |
| dark | the main loop has not run for 5 s (hang) |
| inverted for 100 ms every 4 s, on top of any code | a health warning is latched (`$PGLNS,S` health field) |
| 1.43 Hz heartbeat | the firmware is not driving the LED (BIOS, parked CPU, reboot) |
| ~60 ms flashes, irregular and slowing down (0.1 s apart, then up to 3.5 s), DONE on | no CLKOUT: the gateware's CLKOUT watchdog is writing the MAX2769B again, one flash per attempt (images with the watchdog; the firmware is not running) |

### LED polarity

The netlist says active-high, and the first board agrees (**Verified on hardware**, step 4: the self-test gave a
short flash per period, not a dark gap). On another board the boot lamp test shows it: on for 1.5 s then
off for 0.5 s is right; the opposite means active-low. To test it explicitly, hold the LED through
register 0x54 (`LED_HOLD_MAGIC 0x4C54 << 16 | op << 8 | value`, firmware/gnss/led_status.h):

```
.venv/Scripts/python -c "import serial,time; from glonass import host_proto as P; s=serial.Serial('COMx',115200); \
s.write(P.encode_reg_write(0x54,0x4C540201)); time.sleep(3); s.write(P.encode_reg_write(0x54,0x4C540203))"
```

0x...0201 holds the raw value 0x1 (override, LED bit clear: must be dark), 0x...0203 the value 0x3
(LED bit set: must be lit). `glonass/status_led.py` `single_infer` / `single_diagnosis` turn the two
answers into the change: if it is active-low, set the carrier LED's `active_high=False, measured=True`
in `glonass/boards.py` and rebuild the gateware -- the gateware applies the polarity, the firmware
does not change.

## Failure table

| Symptom | Likely cause | Action |
|---|---|---|
| PC does not enumerate the FT2232H, VBUS current ~0 | J1 / F1 / D1 / D2-D3 orientation | first-article check 14; scope VBUS at TP1 |
| Enumerated but +3V3_DIG off | FT_PWREN_N stays high (EEPROM not programmed is fine for this; host not configuring), Q1-Q3 | TP14; short R8 (HW-5) |
| PG_3V3 never rises / 1.1 V and 2.5 V missing | U1; U4 pins 5-6 bridged | first-article check 7 |
| `carrier_load.py detect`: no probe found | J-Link on SEGGER's driver; wrong cable name | WinUSB driver; `--cable jlink_base`; `openFPGALoader --scan-usb` |
| Probe found, IDCODE 0x00000000 / 0xFFFFFFFF | VTref 0 V (+3V3_DIG off), TDI/TDO swapped, GND missing, TCK floating | wiring table above; `--freq 500000` |
| SRAM load fails, DONE stays low | not an LFE5U-25F bitstream; INITN (TP12) low = configuration error | rebuild for the carrier; check INITN |
| DONE on, DS1 dark | LED polarity or B5 / R30 / DS1 | lamp-test / register 0x54 check above |
| Flash write or `--verify` fails | flash wiring (MCLK via R36 33 R, CS# R37, R38 / R39), a protected flash | `detect --flash` must show EF 40 15; `dump --region bitstream --out x.bin` and compare |
| SRAM load works, boot from flash does not | CFGMDN straps (HW-6: R43 / R45 100 R, R44 4.7 k), the bitstream region, MCCLK 38.8 MHz too fast for the board | `dump` and compare; rebuild with a slower `MCCLK_FREQ` in `glonass/boards.py` `sysconfig` (19.4) |
| No double flash with the RF module on | no CLKOUT on A7 | module seating; +3V3_J1 at J3 pins 1 and 3 with the module off; the TCXO |
| Receiver image: DONE on, DS1 dark, no USB serial port, after J4 was plugged in before J1 (seen on the first board; the cause isn't confirmed) | the board came up without CLKOUT | unplug both, plug J1, then J4 |
| Receiver image: DONE on, DS1 dark, STM32 on HSI16 (no CLKOUT after a power-up; seen after a host-side power-off that back-feeds +3V3_DIG, and with a breakout on J6) | the MAX2769B did not come out of power-on reset cleanly | with the CLKOUT watchdog in the image ([blocks](fpga/blocks.md#the-carrier-the-master-on-the-fpgas-own-oscillator-with-a-clkout-watchdog)) wait 10 s: it writes the chip again every 0.1 - 3.5 s. Still dark: J1 replug. Once the board is back, `max2769b_wdog_events` / `_status` (register `0x78` FE_WDOG) say how many attempts it took (odd: plain re-write, even: CHIPEN cycle) |
| Receiver image: CLKOUT fine, channels "track" at 50 - 100 dB-Hz but no ephemeris and no fix (seen once, 2026-11-15: CW tones for 18 h after a power-up) | the MAX2769B came up in a bad state that re-writing its registers does not clear | the no-signal rule writes the chip again after 5 min and cycles CHIPEN after 10 min (the CPU restarts then; register `0x77` FE_CYCLES counts the cycles). By hand: write `0x43484950` to `0x77`. Still tones: a power cycle (it cleared the 2026-11-15 case) |
| BIOS text garbled | dongle baud / level; sys not 48 MHz (CLKOUT not 19.2 MHz) | TP7 frequency (self-test) |
| No BIOS text at all with the receiver flashed | XIP BIOS region empty or from another build; the flash read path | step 7 works? then reflash all three regions |
| BIOS runs, `Error: Invalid image length` or CRC error, no `Executing booted program` | firmware region empty / from another build | reflash with `--regions firmware` (carrier_load refuses a mismatched firmware) |
| Firmware returns to the BIOS right after `Liftoff!` | firmware built against another SoC build (CONFIG_IDENTIFIER) | rebuild the firmware against the flashed SoC |
| `max2769b_writes_done` != 8 or wrong readback | MAX2769B SPI lines (bank 7 = +2V5_IO7 at TP16), R48 | scope SPI_CS_N / SCLK / SDATA at J3 |
| PLL_LD (clkmon_status bit 3) low | the MAX2769B synthesiser not locked: configuration (FW-1 / FW-3) or reference | readback words above; TCXO |
| Receiver: fast 4 Hz blink (fault) | correlator probe failed (bridge timeouts: clk96) | `clkmon_status` bits 1-2; build log timing |
| SDRAM image: `Memtest KO`, BIOS stays at the prompt | the SDRAM clock phase, U10 joints, DQ / address wiring | step 8b (phase sweep); bus errors at every phase: wiring / U10 |
| SDRAM image: memtest OK, `Error: invalid image length` or CRC failed | firmware region empty or from another build | flash the pair again (`--soc ... --fw ...`) |
| SDRAM image: `Executing booted program at 0x40000000`, then silence or a return to the BIOS | firmware not built against this SoC (an XIP firmware: carrier_load refuses it), or SDRAM errors the 2 MiB memtest missed | rebuild against the flashed SoC; `mem_test 0x40000000 0x2000000` at the prompt (all 32 MiB) |
| Fixes lag (fewer than 1 per second), CPU_PERMILLE (0x43) near 1000 | the XIP image: the refill cost of 1-1-2 reads, see "CPU budget" | the SDRAM image; else the 5-channel XIP firmware or the `--xip-flash-36mhz` image |
| mcu_spi image: no CDC port on the PC | firmware/stm32 not running, J4 / VBUS sense | the test-point image for a console |
| mcu_spi image: no pulse on TP6 | the receiver has no valid time yet (`board_selftest.py`, block "time / PPS"), the output is off, or the bring-up image is loaded (TP6 is the UART's TX there) | wait for a fix; check the block's "output on" and "edges"; load the STM32-link image |

## CPU budget, the main risk, and why the SDRAM image comes first

The 1 kHz tick (correlator service of every channel, the measurement fit, the UART drain) runs from block
RAM in every image; the 1 Hz fix and everything else in the main loop run from where the code lives. The
carrier's XIP image reads its flash 1-1-2 at 24 MHz: 168 flash clocks per 32-byte refill, ~377 sys cycles. The
SDRAM image fetches code through the 8 KiB L2 cache: `gateware/litex/sim_sdram.py` measures a 32-byte refill at
16 cycles on an L2 hit, 50 on an L2 miss in an open row and 53 with a row change, plus ~13 cycles of CPU-side
bus (a block-RAM refill: 29 cycles, measured on an earlier development board) -- 29 to 66 cycles.

**Measured on a model of the carrier SoC.** The real images run in `firmware/gnss/host/gnss_soc_sim.py carrier`:
an RV32IM model of the SoC (`rv32sim.py`'s cycle model -- 1 cycle per instruction, +3 per taken branch, +1
load-use, +1 MUL, +33 DIV -- 4 KiB direct-mapped I- and D-caches, every CSR from the build's `csr.csv`) that
starts each image where the carrier BIOS leaves it (`bios_handoff`: boot.c's image check, the copy to
0x40000000 and `boot()`'s state, or the XIP jump). Code and read-only data come from the SDRAM through a model
of the L2 (`SdramL2`: direct mapped, 16-byte lines, write-back, the open row per bank, every refresh closing
the rows; `sim_sdram.py`'s 16 / 50 / 53 cycles, tested against the simulation), or from the flash at 377 cycles
per refill; `.ramtext`, data and stack come from block RAM as `linker_sdram.ld` places them. The loop is
closed: a scenario with 10 satellites on 10 different k (Wettzell, GLONASS day 2026-09-20, 3 degree mask,
45-47 dB-Hz) is played as the live ADC stream (`FastFrontendSim`, bit-exact with `sim_frontend.v`) into a
register-level corr_top with one bit-exact `correlator_model.Channel` per LOADed channel, so each image
cold-searches, hands off, tracks, decodes its strings and fixes by itself. The figures are the firmware's own
CPU field (`$PGLNS,S`, = CPU_PERMILLE: interrupts + busy main-loop ticks per second), every interrupt the model
logged (trap entry to `mret`), and `fix_step` / `nmea_out_epoch` timed by PC (wall time and the interrupt time
inside it). The measured images are built with `TRACK_MAX=<n> -DGNSS_BG_SEARCH=0 -DGNSS_ACQ_SNAPSHOTS=1
-DGNSS_ACQ_FD_MAX_HZ=6000` (no background search, a shorter cold search so a run reaches its fixes in ~40 s of
simulated time; tracking, measurement, PVT and NMEA code unchanged). Steady state, six or more fix epochs after
the first fixes:

| Image | Ch | Tick (ISR) share | Longest tick | CPU, tracking only | CPU with the 1 Hz fix | `fix_step` wall / main-loop CPU | Records lost | Verdict |
|---|---|---|---|---|---|---|---|---|
| **carrier SDRAM** | 6 | 48.3 % | 34.8 k cycles (0.73 ms) | 46 % | **57 - 61 %** (68 - 78 % over the first fixes) | **207 ms** / 106 ms; 264 / 135 ms with a 3rd iteration; + NMEA 5 ms | none | 1 Hz, ~40 % free |
| **carrier SDRAM** | 8 | 61.3 % | 42.0 k (0.87 ms) | 59 % | **74 - 79 %** | **363 - 368 ms** / 139 ms; 465 - 471 / 178 ms; + NMEA 7.5 ms | none | 1 Hz, ~23 % free |
| carrier SDRAM | 10 | 73.2 % | 55 k (1.15 ms) tracking only, **97 k (2.0 ms) in fix epochs** | 70 % | 85 - 122 % | 529 - 636 ms / 140 - 168 ms | **634 overruns, seq gaps (HEALTH bit 2)**, a fix dropped, 7 - 9 of 10 used | does not fit |
| carrier XIP, 1-1-2 24 MHz | 5 | 39.6 % | 38 k | 38 % | > 100 % | 1,440 - 1,456 ms / 871 - 879 ms (1.84 s max) | a seq gap at the hand-off, 756 late commits | a fix every ~1.5 s |
| **carrier SDRAM, the solve on the STM32** (`ENGINE=mcu`) | 8 | 61.7 % | 40.5 k (0.84 ms) | 60 % | **59 - 61 %** | measurements 20 - 21 ms; the rest ~4 ms | none | 1 Hz, ~39 % free: **the primary image's default** |
| carrier SDRAM, the solve on the STM32 | 9 | 67.6 % | 46 k in fix epochs, **93 k (1.9 ms)** tracking | 66 % | 65 - 67 % | 26 - 27 ms; ~4 ms | 2 overruns, 9 late commits | at the edge |
| carrier SDRAM, the solve on the STM32 | 10 | 74.2 % | 84 - 119 k (1.8 - 2.5 ms) | 72 % | 71 - 73 % | 32 - 39 ms; ~6 ms | **23 overruns, seq gaps (HEALTH bit 2)**, 9 of 10 used | does not fit |

7 channels (not run) interpolate to a 54.8 % tick and ~66 - 70 % with the fix. The tick-only bench of the
same tree (`gnss_cycles.py --channels 6,7,8,10`: the harness build with its scenario player, records replayed
from a host run, commits bit-exact, caches flushed every millisecond -- pessimistic) gives 25.9 / 29.1 / 32.3 /
38.8 k cycles per ms (54.0 / 60.6 / 67.3 / 80.8 %), p99 34.2 / 38.3 / 40.9 / 56.9 k, max 41.9 / 47.7 / 53.6 /
75.0 k: the same picture, the 10-channel tick already over 1 ms at its p99. The nav library's own cycle bench
on the current code (`firmware/host_tests/cycle_estimate.py`, 8 satellites) is 52 ms of core cycles + 63,400
refills: 92 - 141 ms per fix from SDRAM -- the firmware's `fix_step` (its measurement formation, RAIM, the clock
filter) measures 106 - 178 ms on SDRAM.

**The solve on the STM32** (2026-11-05, the last three rows: the same scenario and build flags, the firmware built
`ENGINE=mcu`; `gnss_soc_sim.py` runs the STM32's engine, its host build, on the link's engine channel, answering at
once): the fix epoch costs the FPGA its measurements (20 - 39 ms) and a few ms of messages, so the CPU with the fix
equals the CPU while tracking, and 8 channels use 59 - 61 % -- the margin 6 channels had with the solve here. The
tick does the same work as before, so the cap does not move: at 9 channels a tick reaches 1.9 ms while tracking and
records are lost; at 10, 23 overruns and HEALTH bit 2. These runs also found the engine channel losing ephemerides
when its send queue filled (every channel decodes its frame at the same string boundary): fixed before the figures
above (docs/MCU_LINK.md 'Two channels').

What the table says: at 6 channels the SDRAM fix epoch is 0.21 s (0.27 s with a third iteration) and the CPU
at 1 Hz is 57 - 61 % in steady state. 8 channels fit with margin. 10 do not: the 10-channel tick needs 73 % of
the CPU and its longest runs exceed 1 ms already while only tracking; in a fix epoch they reach 2 ms, a
channel's second record lands before the first is serviced, records are lost and fixes drop.

**Calibration.** The model was calibrated against measurements from an earlier development board: the tick
(block RAM) is modelled within ~4 % (factor 0.96 on the tick), and code run from flash reads ~25 % slow in the
model (factor 0.80 on the main-loop part: the real flash controller continues sequential reads, while the model
charges every refill the full cost). The SDRAM figures above take only the tick factor (their refills come from
`sim_sdram.py`): 6 channels ~55 - 59 %, 8 channels ~72 - 77 % with the fix; the 10-channel tick still passes 1 ms
(~1.1 ms tracking, ~1.9 ms in fix epochs); the carrier XIP image at 5 channels still needs ~1.1 - 1.2 s per fix.
These are model figures (**Simulation only**): on the carrier read CPU_PERMILLE (0x43), ISR_MAX_US
(0x4A) and HEALTH (0x44) with 6 and 8 channels.

**Channel cap.** `firmware/gnss/gnss_cfg.h` `GNSS_TRACK_MAX_LIMIT`: **8 for SDRAM images** (the Makefile passes
`GNSS_CODE_IN_SDRAM=1` for linker_sdram.ld builds), 7 for every XIP image. The default (`GNSS_TRACK_MAX`, the
Makefile's `TRACK_MAX`) is **8 for the primary image** (`ENGINE=mcu`: the solve on the STM32, 2026-11-05) and 6 for
every other image. CPU left for a background satellite search: **~39 % at 8 channels with the solve on the STM32**
(none of it blocked by a fix epoch); with the solve here, **~40 % at 6 channels** (~0.4 s of CPU per second),
**~21 - 26 % at 8** (~0.2 - 0.25 s), all of it
outside the fix epoch (0.21 - 0.27 s at 6 channels, 0.37 - 0.48 s at 8) and in the tick's shadow (it takes
48 / 61 % of every millisecond). At 8 channels the longest tick is 0.87 ms: a search step must not hold
interrupts off for more than ~0.1 ms.

Without the SDRAM, in order:

1. The XIP image with `make -C firmware/gnss TRACK_MAX=5` (`carrier_gnss_live48_t5`): no 1 Hz -- a fix epoch
   of ~1.45 s in the model above (a fix every ~1.5 s; the model reads flash-bound code up to ~25 % slow, so
   ~1.1 s at best). Enough for the bring-up; for 1 Hz it needs fewer channels or option 2.
2. `soc.py --board carrier ... --xip-flash-36mhz`: the flash PHY on the PLL's CLKOS2 output (VCO 576 / 8 =
   72 MHz) behind LiteSPI's async FIFOs, flash clock 72 / 2 = **36 MHz** (36 x 44 = 1584, x 45 = 1620: no
   harmonic in the FW-9 window at all, unlike 24 MHz's x67 = 1608), the read data sampled one PHY cycle later
   (`extra_latency=1`): 3 x 13.9 ns = 41.7 ns after SCK rises, the same instant as the 24 MHz PHY's
   2 x 20.8 ns. (The PHY on clk96 for 48 MHz does not close timing: 86 - 95 MHz over four seeds.)
   Built and timing-closed with `--seed 3` (`carrier_live48_f36_s3`; seeds 1 and 2 miss the 96 MHz clock), **not yet tried
   on a board**. A wrong sampling point
   shows as no BIOS output at all (the BIOS itself runs from the flash) or as a CRC error at boot, so SRAM-load
   it (`carrier_load.py sram`) with the 24 MHz image in the flash: recovery is then a power cycle. The 24 MHz
   build's XIP BIOS then runs on it (same CSR map), checks the firmware image's CRC -- read at 36 MHz -- and
   starts it; the firmware, built for the other SoC, jumps back into the BIOS, so the banner and `Executing
   booted program at 0x020d0008` repeat without a CRC error: that proves the 36 MHz reads. Only then write its
   own BIOS and firmware (its CONFIG_IDENTIFIER says `flash36`): `flash --soc <it> --fw <its gnss.bin>`.
   CLKOS2 is the SDRAM clock in the SDRAM image, so the two options never meet.

## SDRAM: what the image does, and the 96 MHz option

* **Controller** (`gateware/litex/cores/sdram.py`): LiteDRAM's generic SDR PHY at sys = 48 MHz (1:1), CAS
  latency 2, a local module class with Winbond's figures (FW-12): at 48 MHz tRCD 1, tRP 1, tRC = tRFC 3,
  tRAS 3, tWR 2, tRRD 2 clocks, one AUTO REFRESH every 375 clocks = 7.8125 us (8192 per 64 ms). At 96 MHz the
  same class gives exactly FW-12's "constants in clocks at 96 MHz" (tests/test_carrier_soc.py checks both).
* **Start-up** (FW-12 steps 1-4): the DFII starts in software control with CKE low (LiteDRAM's default would
  let its refresher send commands from configuration on), DQML / DQMH are held high until the BIOS hands the
  SDRAM to the controller, and the BIOS runs FW-12's sequence: CKE high + 20,000 NOP loops (>= 200 us), PRECHARGE
  ALL, 8 x AUTO REFRESH, MODE REGISTER SET 0x020 (A8 = 0; LiteDRAM's stock SDR start-up writes A8 and refreshes
  twice).
* **Clock**: the PLL's CLKOS2 (576 / 12 = 48 MHz) at 90 degrees, through an output DDR register on R5 (R49 33 R
  on the board). Why 90 degrees and not 180: GENSDRPHY samples read data CL sys clocks
  after it launches the command; with the SDRAM clock d after sys, the command set-up needs d >= ~2.5 ns and the
  read set-up d <= 13.6 ns - (FPGA clock-to-pad + input set-up) = ~7 - 10 ns. 180 degrees (10.4 ns) would sample
  before the data are valid; 180 is right for a 96 MHz controller that captures one clock later.
* **Memory map**: main RAM 0x40000000 - 0x41FFFFFF; the firmware at 0x40000000 (copied there by the BIOS from
  the flash firmware slot, at most 256 KiB - 8), the capture buffer from 0x40400000 (28 MiB, LiteDRAM DMA; the
  firmware flushes the L2 cache before reading a snapshot). Block RAM keeps the firmware's .ramtext (the
  per-record interrupt path, the tick), data and stack, exactly as in the XIP image.
* **96 MHz (FW-12's clock), documented, not built.** It needs LiteDRAM's half-rate PHY on the CRG's clk96 (as
  sys2x, phase-locked to sys), the SDRAM clock from CLKOS2 at divider 6, and a PHY that captures read data one
  clock later than GENSDRPHY: at 96 MHz the read data are valid from 6.0 ns + clock-to-pad + flight after the
  SDRAM's clock edge, later than the second clk96 edge for every phase that still meets the command set-up. The
  refill would drop from ~50 to ~35 cycles (one fix: ~130 -> ~120 ms) -- not worth a custom PHY while 48 MHz
  leaves a third of the CPU free.

## Design notes

**The FT2232H's synchronous FIFO isn't used.** The PC link is the STM32's USB ([MCU_LINK.md](MCU_LINK.md)). The platform
keeps the `ft245` resource and no SoC requests it, so the FIFO's lines stay tristated. FT_CLK60 would be the only accurate
clock on the board that doesn't come from the RF module: a counter of CLKOUT in its domain would make the clock monitor
absolute, and a second PLL on it would be a clock for a carrier without a module. Both need a host that puts the FT2232H in
its synchronous mode.

## Open decisions

* **Default host link**: step 9 passed on the first board, and the primary image is built with
  `--host-link mcu_spi`. `glonass/boards.py` still names the test-point UART as the carrier's default (`host_link`),
  so a build without `--host-link` gets the test-point UART. Still open: make `mcu_spi` the default (one line in
  `glonass/boards.py`: swap `host_link` and `alt_host_links`). The link spec is in
  `docs/MCU_LINK.md` (SCK 12 MHz for FW-9, RXRDY = room for 118 bytes, the link-down rule, the MCU keeping
  RXRDY while no host is attached).
* **SDRAM clock phase**: settled at 90 degrees, the value in `glonass/boards.py` (`Sdram.phase_deg`). The first
  board's memtest passed at it, so no sweep was needed (step 8); the sweep images of step 8b are **Not yet tested**.
  One board is the evidence.
* **SDRAM at 96 MHz**, the figure on the schematic's SDRAM sheet: not needed for the CPU budget at 48 MHz, and it needs a
  custom PHY (above). Both frequencies keep FW-9.
* **STM32 clock plan**: the firmware's default is 144 MHz with USB from the PLL. The schematic's clock note asks for 168
  MHz, which can't give USB its 48 MHz as well (`CLOCK_PLAN=168` builds it, with USB from another oscillator:
  [FW-8](../hardware/FIRMWARE_REQUIRED.md)). Either way the
  STM32's PLL has a 9.6 MHz node whose 167th harmonic is 1603.2 MHz, 75 kHz from channel k = +2: measure it
  (step 9, FW-9 on the bench).
* **STM32 USB identity**: the default is the pid.codes test ID 1209:0001, for development only.
* **MCU clock**: MCU_CLK_19M2 (A3) is driven whenever CLKOUT runs (FW-8); its x83 = 1593.6 MHz line is
  the allowlisted reference frequency. A CSR to stop it when the STM32 is not used would be cheap.
* **OSCG policy**: the self-test image uses the on-chip oscillator (in-band lines, drift); it must
  never be the image left in the flash for operation. A receiver image may use it in one place only: the
  CLKOUT watchdog's clock, gated so that it stands still while the receiver runs (the FW-9 gate accepts
  those two nets on board `carrier` and refuses any other use: `gateware/build.py`, `FW9_GATED_OSC_NETS`).

## STM32 firmware (firmware/stm32)

The USB bridge of step 9 (J4 CDC port <-> the SPI link) and the position engine of step 10 are `firmware/stm32/`.
**Verified on hardware** on the first board, whose U11 is an STM32G473 (`MCU=G473`): SWD flashing with the J-Link on
J5 (`make -C firmware/stm32 flash`), the status block (`make -C firmware/stm32 status`), the USB serial port and the
link (steps 9b and 9d) and the engine (step 10). **Not yet tested**: the FW-9 bench check of step 9, and nothing is
recorded for ROM DFU via TP11. The build, its own bring-up checks and the open decisions it raises (clock plan, USB
VID:PID) are in `firmware/stm32/README.md` ([STM32 firmware](firmware/stm32.md)). Note for steps 1 to 5: in its
default clock plan the STM32 enumerates on J4 only once the FPGA drives MCU_CLK_19M2, i.e. with the RF module
fitted (CLKOUT) and an image loaded.
