# Hardware

The four boards of the receiver, how they connect, and where each one is documented.

![Antenna, RF module, carrier board and the host PC or Raspberry Pi](../img/system-overview.svg)

A receiver here is a chain. An **antenna** picks up the satellite signal and amplifies it. An **RF module** (a "front
end") turns that signal into a stream of 2-bit numbers. The **carrier board** correlates those numbers, works out a
position, and sends it to a PC or a Raspberry Pi as NMEA text over USB. An optional **battery and display board** stacks
on top and makes the receiver portable. [How it works](../how-it-works.md) explains the chain, and the
[glossary](../glossary.md) explains FPGA, NMEA and the other terms.

## The boards

| Board | What it is | Status | Page |
|---|---|---|---|
| Active antenna, rev A | An 80 x 80 mm patch antenna with its amplifier bolted to the back. Powered through the coax cable. A bought active antenna that covers GLONASS works too. | **Not yet tested**: boards made, not yet assembled or measured | [antenna.md](antenna.md) |
| RF module | A 40 x 40 mm front end with a MAX2769B chip and an SMA antenna input. One 20-pin header carries everything to the carrier. | **Verified on hardware** in the carrier's socket | [rf-module.md](rf-module.md) |
| Carrier, Rev D | A 68 x 62 mm board with an ECP5 FPGA, an STM32, SDRAM, two USB-C ports and a socket (J3) for the RF module. | **Verified on hardware**: it runs the receiver | [carrier.md](carrier.md) |
| Battery and display board, rev A | The carrier's outline again: a single LiPo cell, USB-C charging, a 5 V supply for the carrier and a 2.7" e-paper display. It plugs onto the carrier's J6 header. | **Not yet tested** from a cell. The first one sits on the first carrier, where its display works. | [top-board.md](top-board.md) |

The minimum receiver is an antenna, the RF module and the carrier. What to buy: [What you need](../getting-started/what-you-need.md).

## How they fit together

![Exploded view: the carrier board at the bottom, the RF module face down above it, and the battery and display board with its e-paper screen on top](../img/receiver-stack.png)

*A render from the design files: carrier board, RF module, battery and display board. The position on the screen is an
example.*

* **Antenna to RF module:** a coax cable to the module's SMA connector. The module also powers the antenna through that
  cable, at about 2.8 V.
* **RF module to carrier:** the module plugs into the carrier's socket J3, component side down, on four M2 standoffs.
  Its one header carries 3.3 V, ground and ten signals: the 19.2 MHz sample clock, four sample bits, three
  configuration lines, a PLL lock flag and an antenna flag. The contract is [INTERFACE.md](../../hardware/INTERFACE.md).
* **The carrier has no oscillator.** Its FPGA and its STM32 both run from the module's 19.2 MHz clock, so nothing runs
  without the module fitted.
* **Carrier to host:** two USB-C cables. J1 powers the board. J4 is the STM32's serial port, which carries the NMEA
  stream and the register protocol. A second image puts a console on two test points instead: it is described on the
  [carrier page](carrier.md) and hasn't been tried on a board.
* **Battery and display board to carrier:** a 2 x 20 socket onto header J6, and standoffs on the carrier's four corner
  holes. It powers the carrier through J6. Without that board, a small [e-ink breakout](../guides/status-display.md)
  can use the same header.
* **Programming:** a SEGGER J-Link on J2 for the FPGA and its flash, and on J5 for the STM32.

How the stack and an enclosure go together mechanically is still a plan:
[MECHANICAL_PLAN.md](../../hardware/MECHANICAL_PLAN.md).

## Which page do you need?

| You want to | Read |
|---|---|
| Know what is on a board, its connectors and pinouts | the board's page, above |
| Bring up a new carrier | [Your first fix](../getting-started/first-fix.md), then [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) for every check |
| Order boards | the *Design files* section at the end of each board's page |
| Build the antenna | [antenna.md](antenna.md), then its [assembly procedure](../../hardware/antenna/ASSEMBLY.md) |
| Fix something that does not work | [Troubleshooting](../troubleshooting.md) |

## Rules for the carrier

> **Warning:** Plug in J1 before J4, and expect nothing to power up until a host enumerates the FT2232H on J1. A host
> that suspends J1's port powers the board down. If the board looks dead with the cable in, check that first.

> **Warning:** Header J6 has 3.3 V logic on the FPGA balls: not 5 V tolerant, not hot-pluggable. Never drive its pins
> while the carrier is off. J6 pin 2 is a 5 V output.

> **Warning:** The J-Link on J2 or J5 senses the board's 3.3 V on pin 1. It never powers the board. Plug in J1 first.

> **Warning:** Press the RF module fully home and fit its four screws. Its header pins are short, and a module that
> tilts loses every contact at once.

## Status words

* **Verified on hardware**: seen working on the first board.
* **Simulation only**: it works in simulation or on a model, and has not run on a board.
* **Not yet tested**: it is designed (and possibly built) but has not been powered, measured or tried.

All hardware results come from one board of each kind. [Status](../STATUS.md) lists what has been verified, the known
problems and what is still open.

## See also

* [Documentation home](../README.md)
* [Carrier bring-up](../CARRIER_BRINGUP.md) and [the FPGA to STM32 link](../MCU_LINK.md)
* [FPGA clocks](../fpga/clocks.md): why the carrier's clocks are chosen as they are
* [STM32 firmware](../firmware/stm32.md)
