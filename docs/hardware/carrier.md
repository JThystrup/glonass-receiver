# Carrier board, Rev D

The project's own receiver board: an ECP5 FPGA, an STM32G4 microcontroller, SDRAM and USB around a socket for the RF module.

**Status: Verified on hardware.** The first board powers up, loads its FPGA from the flash, passes the SDRAM memory
test, talks to a PC through the STM32's USB port and runs the receiver. It has tracked real satellites and given
position fixes, with the antenna by a window and a held height. [STATUS.md](../STATUS.md) lists what is verified and
what is open, and the [bring-up record](../CARRIER_BRINGUP.md) says what was seen at each step. All of it comes from
one board. What has not been tried is under [Not yet tested](#not-yet-tested).

![3D render of the carrier, top side](../img/carrier-render-top.png)

![3D render of the carrier, bottom side](../img/carrier-render-bottom.png)

*These are 3D renders made from the design files, not photographs.*

## Overview

The carrier is the receiver platform. The FPGA holds a system-on-chip (a small RISC-V CPU next to the receiver's
hardware blocks), and the receiver firmware on that CPU searches for the satellites, tracks them and measures
them. The STM32 works out the position from those measurements and passes everything to a PC through its USB
serial port. The board has **no oscillator**: the FPGA's only clock is the RF module's 19.2 MHz CLKOUT, so nothing
runs until the module is fitted. The RF module plugs into socket J3 on four M2 standoffs. With the USB-C ports at
the right, it sits over the left part of the board, SMA end toward the top edge.

![To-scale top view with the connectors, buttons, LEDs and test points](../img/carrier-layout.svg)

![Block diagram: the FPGA, flash, SDRAM, STM32, RF module, debug and power](../img/carrier-block.svg)

## Tech specs

| Item | Value |
|---|---|
| Board | 68 x 62 mm, 8 layers, 1.6 mm. Four M2.5 corner holes. |
| FPGA | U8, Lattice ECP5 LFE5U-25F-6BG256C: 24K LUTs, 56 block RAMs, 2 PLLs. |
| Clock | **None on the board.** CLKOUT_19M2 from the RF module enters ball `A7` (a primary-clock pad). Without the module no receiver image runs: no CPU and no USB port. |
| Flash | U9, W25Q16RV, 2 MiB, read at x1 or x2. Bitstream 768 KiB, BIOS 64 KiB, firmware 256 KiB, scenario 960 KiB. |
| SDRAM | U10, W9825G6KB-6, 32 MiB, 16-bit, run by the gateware at 48 MHz. On the first board the boot memory test (the first 2 MiB) passes at the default clock phase, 90 degrees, and the firmware runs from it. |
| Microcontroller | U11. The schematic names the STM32G474CEU6. The manufacturing BOM orders the pin-compatible STM32G473CEU6 (no high-resolution timer, which the board doesn't use), and that is the part on the first board: build its firmware with `MCU=G473`. It gets its clock from the FPGA (ball `A3`) and is the SPI slave of the FPGA. |
| USB | J1 (FT2232H U7): power in and the board's power-on switch. J4 (STM32): the serial port to the PC. |
| RF module socket | J3, Samtec FLE-110-01-G-DV. The SPI outputs are on bank 7 at 2.5 V. The seven module outputs are on bank 0 at 3.3 V. |
| Host links | The STM32's USB serial port on J4 (the primary image), or a UART on test points TP6 and TP7 (the console image). Table below. |
| PPS output | TP6 (ball `D5`) in the primary image. Table below. |
| Programming | FPGA: J2 (JTAG) with a SEGGER J-Link. STM32: J5 (SWD) with the same J-Link, or USB DFU (BOOT0 on TP11). |
| User controls | SW1 reset (PLL and CPU), SW2 PROGRAMN (reload the FPGA from flash), DS1 green user LED on `B5`, DS2 green DONE LED. |

> **Warning:** Only load bitstreams built for this board, by `soc.py` or `carrier_selftest.py`. A bitstream built for another board
> puts different signals on the same balls, and a ball that is an output there can be driven against an output
> here. The loader (`scripts/carrier_load.py`) refuses builds that are not for this board.

## How the receiver reaches the host

Two links can carry the receiver's serial stream, one per FPGA image. The PPS output shares a test point with one
of them.

| Link | Image | Where | Notes |
|---|---|---|---|
| STM32 USB serial | the primary image, `carrier_live48_sdram_mcu` (built with `--host-link mcu_spi`) | J4, USB-C | The STM32 passes the stream between the FPGA (an SPI link at 12 MHz) and its USB serial port, USB ID `1209:0001`. Plug in J1, then J4. The port exists only once the FPGA drives the STM32's clock. **Verified on hardware**: [bring-up step 9](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state). |
| Test-point UART | the console image, `carrier_live48_sdram` | TP6 is the FPGA's TX (`D5`), TP7 its RX (`E5`). Ground: J2 pin 6 or a GND pin of J6. | A 3.3 V USB-serial adapter, 115200 8N1, for the BIOS console and the receiver alike. **Not yet tested**: no adapter has been connected to a board. |
| PPS output | the primary image only | TP6 (`D5`). Ground: J2 pin 6 or a GND pin of J6. | One pulse per second, 3.3 V logic, 8 mA, slow edge, no pull. The pin is driven only while the receiver has valid time ([timing](../firmware/timing.md)). **Not yet tested**: the pulse has never been measured. |

**TP6 is shared.** It is the UART's TX in the console image and the PPS output in the primary image, so the two never
run together. A host tool's `--port auto` looks for the STM32's port (USB `1209:0001`): on the test-point UART, pass
`--port COMx`. The board profile in `glonass/boards.py` names the test-point UART as the default host link, so a `soc.py`
build has the test-point UART unless you pass `--host-link mcu_spi`. Details of the link: [MCU_LINK.md](../MCU_LINK.md).

## Connectors and test points

| Ref | What | Notes |
|---|---|---|
| J1 | USB-C to the FT2232H | Power in. A host enumerating the FT2232H switches the rest of the board on. |
| J2 | JTAG, 1 x 6, 2.54 mm | Pin 1 +3V3_DIG (sense only), 2 TDO, 3 TDI, 4 TMS, 5 TCK, 6 GND. |
| J3 | RF-module socket, 2 x 10, 1.27 mm | The same pin map as the module's [J401](rf-module.md). Press the module fully home and screw it down: [Known issues](#known-issues). |
| J4 | USB-C to the STM32 | Data only: VBUS is sensed, never used as supply. Plug J1 first. |
| J5 | SWD, 2 x 5, 1.27 mm | Pin 1 +3V3_DIG, 2 SWDIO, 4 SWCLK, 6 SWO, 10 NRST, 3, 5, 9 GND. |
| J6 | Expansion, 2 x 20, 2.54 mm | 22 FPGA balls, 10 STM32 pins, 3.3 V, 5 V, ground (pins 11, 21, 28, 37, 39). Pinout below. |
| TP6, TP7 | The console image's UART. In the primary image TP6 is the PPS output. | TP6 is the FPGA's TX (`D5`), TP7 its RX (`E5`). |
| TP2, TP4 | +3V3_DIG, +1V1_CORE | Next to TP6 and TP7: keep clips off them. |
| TP1, TP3, TP5 | +5V_VBUS_F, +2V5_AUX, PG_3V3 | |
| TP8, TP12 | DONE, INITN | TP12 is under the RF module: probe it before fitting the module. |
| TP11 | STM32 BOOT0 | Under the RF module as well. Strap it before the module is fitted. |
| TP13 to TP17 | +3V3_FT, FT_PWREN_N, +2V5_FLT, +2V5_IO7, +1V8_FT | TP15 and TP16 are on the bottom side. |
| TP10 | J4's VBUS (sense divider) | |

![J2 and J5 pinouts and the three UART wires](../img/carrier-debug.svg)

![J6 expansion header](../img/carrier-j6.svg)

The J6 FPGA balls are not constrained by any current gateware (they are not in `carrier.lpf`). They are 3.3 V
logic, not 5 V tolerant, and not hot-pluggable: power an add-on board from J6 and never drive the pins while the
carrier is off.

The STM32 firmware drives an e-ink status display on J6 pins 27 to 38: an Adafruit eInk Breakout Friend with a 2.9"
296 x 128 panel, which shows the position and the receiver's state. **Verified on hardware**: the panel refreshes and
shows the receiver's state on the first board. [Add an e-ink status display](../guides/status-display.md) has the
wiring, and the [battery and display board](top-board.md) is a board of the carrier's size that plugs onto J6. Its
display works on the first board, and its battery side is **Not yet tested**.

## Power

![Power tree: USB 5 V, the FT2232H, the load switch, the 3.3 V, 2.5 V and 1.1 V rails](../img/carrier-power-tree.svg)

5 V comes in on J1 only. An always-on 3.3 V regulator feeds the FT2232H. When a host enumerates it, the
FT2232H's FT_PWREN_N pin goes low, a load switch turns on +5V_SW, and a buck makes +3V3_DIG. A supervisor
releases +2V5_AUX and +1V1_CORE about 200 ms later, so the 3.3 V I/O banks are up before the FPGA core. On the first
board +3V3_DIG read 3.34 V (the J-Link's reading on J2 pin 1).

* **Power comes through J1.** The STM32 is powered the same way, so the USB link needs J1 **and** J4. Plug J1 first,
  then J4.
* **A host that suspends J1's port powers the receiver down.** Disable USB selective suspend for that port, or short
  R8 to force +5V_SW on.
* J6 pin 2 (+5V_SW) is an output. Keep the load under about 0.2 A. The design allocation leaves 49 mA for all
  J6 loads on a 500 mA port.

## Status LED

DS1 is one green LED, so the firmware uses blink codes. It is active-high, as the netlist says:
**Verified on hardware** ([bring-up step 4](../CARRIER_BRINGUP.md#4-sram-load-of-the-self-test-no-rf-module)). The
lamp test and the searching blink are among the codes seen on the first board.

| DS1 | Meaning |
|---|---|
| on 1.5 s, off 0.5 s (once) | Lamp test. |
| on | Booting. |
| blinking at 1 Hz | Searching for satellites. |
| 100 ms flash once per second | Tracking, no fix yet. |
| on, with a 150 ms dark blink per new fix | A position fix, 3D or height-aided. |
| 2 s on, 2 s off | Stopped. |
| blinking at 4 Hz | Fault. |
| dark | The firmware is hung, or the board has no clock ([Known issues](#known-issues)). |
| inverted for 100 ms every 4 s, over any code | A health warning is latched. |
| 1.43 Hz heartbeat | The firmware is not driving the LED (BIOS, parked CPU). |
| short flashes, 0.1 s apart at first, then one every 3.5 s | No clock, in an image with the CLKOUT watchdog: one flash each time it writes the MAX2769B's registers again. **Simulation only.** |

DS2 is the DONE LED: lit means the FPGA is configured. The self-test image has its own codes:
[bring-up step 4](../CARRIER_BRINGUP.md#4-sram-load-of-the-self-test-no-rf-module).

## Programming

Plug in J1 first: the J-Link senses the board's 3.3 V on pin 1 and never powers it. Wire the J-Link to J2
([figure above](#connectors-and-test-points)). On Linux or macOS use `.venv/bin/python`.

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger detect --flash
.venv/Scripts/python scripts/carrier_load.py --backend segger sram --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --soc <build-root>/carrier_live48_sdram_mcu --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin
make -C firmware/stm32 MCU=G473 flash
```

`detect` reports the ECP5's IDCODE, 0x41111043, and with `--flash` the flash's JEDEC ID, EF 40 15. `sram` loads a
bitstream that is lost at power-off. `flash` checks that the bitstream, BIOS and firmware belong together, asks before
it writes (`--yes` skips the question), writes and verifies each one at the carrier's flash map, and reloads the FPGA
from the flash. The last line programs the STM32 over SWD, with the J-Link moved to J5; `MCU=G473` is for the part on
the first board. [Your first fix](../getting-started/first-fix.md) walks through all of it, and
[CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) has every image, check and failure. The STM32's side is in
[STM32 firmware](../firmware/stm32.md).

**When you need `--backend segger`.** `carrier_load.py` can drive the J-Link in two ways. The option goes before the
command.

| Backend | J-Links it opens | Needs | Status |
|---|---|---|---|
| `--backend segger` | Any that SEGGER's own software opens, including the J-Link BASE Compact used on the first board (USB ID 1366:1020) | SEGGER's J-Link software, installed | **Verified on hardware**: [bring-up steps 3 to 5](../CARRIER_BRINGUP.md#5-the-flash-path) |
| openFPGALoader (the default) | Those that enumerate as USB 1366:0105 (`--cable jlink`) or 1366:0101 (`--cable jlink_base`). It finds a 1366:1020 probe and then stops with "can't find compatible device". | On Windows, the J-Link on the WinUSB driver | **Not yet tested** on a board |

## Known issues

Each of these was seen on the first board. The [bring-up failure table](../CARRIER_BRINGUP.md#failure-table) has
more on the clock and tone cases.

> **Warning:** **A power-up can leave the board without its clock.** DS2 is lit, DS1 stays dark and no USB serial port
> appears: the RF module's CLKOUT did not start, and every clock on the board is made from it. After a host-side
> power-off that leaves 5 V on the cable (USB suspend, a host reboot), only 8 of 22 power-ups came back. It has also
> happened with a breakout board on J6: in 4 of 6 power-ups with the breakout powered from the start, and once with
> it held off. Unplug J1 for a few seconds and plug it in again, and repeat that if DS1 stays dark: a plain replug of
> J1 on the bare board has nearly always worked.

> **Warning:** **Plug J1 before J4.** With J4 plugged first, DS2 lit, DS1 stayed dark and no USB port appeared. J1
> first, then J4, works. The cause isn't confirmed.

> **Warning:** **Press the RF module fully home and screw it down.** Its header pins stick out only 1.9 mm, so a
> module that sits high or tilts loses every contact at once. The first fittings gave no clock at all, until the module
> was re-seated and screwed onto its four standoffs.

> **Warning:** **The radio can come up putting out tones.** Seen once: the clock was fine and channels "tracked" at
> 50 to 100 dB-Hz, but no navigation data arrived for 18 hours. Sending the MAX2769B's registers again didn't clear
> it. A power cycle did.

Also: a host that suspends J1's port switches the board off ([Power](#power)). And keep an add-on board on J6
unpowered until the carrier's clock runs, as the STM32 firmware does for the e-ink breakout through J6 pin 32.

## Not yet tested

* **The PPS pulse on TP6.** It has never been wired or measured: [Check the PPS output](../guides/pps-timing.md).
* **Every image but the primary one:** the console image on the test-point UART, the image that runs from the flash
  without the SDRAM, the SDRAM clock-phase sweep images and the 36 MHz flash image.
* **The recovery rules for the clock and tone cases above.** This tree's gateware has a CLKOUT watchdog that writes the
  MAX2769B's registers again ([front-end blocks](../fpga/blocks.md)), and its firmware can cycle the chip's CHIPEN bit
  ([the life of a fix](../firmware/receiver-flow.md)). Both are **Simulation only**: neither has run on a board.
* **A harmonic at 1603.2 MHz.** The STM32's PLL has a 9.6 MHz internal node, and its 167th harmonic lands 75 kHz from
  GLONASS channel k = +2. No legal divider of a 19.2 MHz clock avoids it, so it needs a measurement.
* **A fix under an open sky**, and a 3D fix without the held height.
* **Two programming paths:** openFPGALoader as the J-Link's driver, and the STM32's USB DFU (BOOT0 on TP11).

## Design files

| File | What |
|---|---|
| [glonass_carrier_schematic_revD.pdf](../../hardware/carrier/glonass_carrier_schematic_revD.pdf) | The schematic, Rev D |
| [hardware/carrier/](../../hardware/carrier) | The KiCad project: `glonass_carrier.kicad_pro`, the schematic sheets and the board, `glonass_carrier.kicad_pcb` |
| [hardware/carrier/fab_revD/](../../hardware/carrier/fab_revD) | The manufacturing files: Gerbers and drill files, the assembly BOM and placement files, drawings of both sides |
| [ORDER_JLCPCB.md](../../hardware/carrier/fab_revD/ORDER_JLCPCB.md) | The order notes: what to upload, and what to check before you place the order |
| [carrier.lpf](../../gateware/boards/carrier.lpf) | The FPGA's pin constraints: balls for the RF module, FIFO, SDRAM, LED, button and STM32 link |
| [boards.py](../../glonass/boards.py) | The board profile every build and tool reads: flash map, clocks, LED, programmer, host links, PPS |

Checked against: the PCB netlist for every connector pin on this page, `carrier.lpf` for every ball, the schematic's
notes, and the bring-up record for what was seen on the first board.

## Next

* [Your first fix](../getting-started/first-fix.md): from a box of parts to a position on a map
* [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md): the full first-power procedure, what was seen, and the failure table
* [RF module](rf-module.md), [antenna](antenna.md) and [battery and display board](top-board.md)
* [STM32 firmware](../firmware/stm32.md)
* [Hardware overview](README.md)
