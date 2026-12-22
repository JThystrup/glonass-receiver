# GLONASS L1 receiver documentation

A satellite navigation receiver built from scratch: an antenna, a small radio board, an FPGA and a microcontroller, with
firmware you can read. It turns GLONASS signals into a position and a precise time, with no GPS involved.

![Signal chain from the antenna through the RF module, the FPGA and the STM32 to a PC](img/signal-chain.svg)

> **Note:** The receiver runs on its first board: it tracks real satellites and reports position and time. Some parts
> have only been simulated, and some haven't been tested yet. Each page says which, and [Status](STATUS.md) lists it all.

## Start here

| I want to... | Go to |
|---|---|
| understand what this is | [How it works](how-it-works.md) |
| try it now, on a PC, with no hardware | [Try it without hardware](getting-started/without-hardware.md) |
| build one | [What you need](getting-started/what-you-need.md), then [Your first fix](getting-started/first-fix.md) |
| know what works today | [Status](STATUS.md) |
| fix something that isn't working | [Troubleshooting](troubleshooting.md) |
| get a quick answer | [Questions and answers](faq.md) |

## The receiver at a glance

| | |
|---|---|
| Signals | GLONASS L1OF, the open signal in the L1 band (also called G1): 14 frequency channels between 1598 and 1606 MHz |
| Channels | 10 correlator channels in the FPGA. The firmware tracks up to 8 satellites at once. |
| Output | NMEA 0183 on a USB serial port at 115,200 baud, once a second: GGA, RMC, GSA, GSV, VTG and ZDA |
| Time | A pulse-per-second output, and the date and time in ZDA |
| Radio | MAX2769B, 2-bit I and Q samples at 19.2 MSPS |
| Processing | A Lattice ECP5 FPGA with a RISC-V soft CPU tracks the satellites. An STM32 solves the position. |
| Size | The carrier is 68 x 62 mm, with the 40 x 40 mm RF module mounted on it |
| Power | 5 V from USB |

## Hardware

One page per board, with specs, pinouts and design files. Overview: [Hardware](hardware/README.md).

| Board | What it does | Status |
|---|---|---|
| [Active antenna, rev A](hardware/antenna.md) | Receives the satellites and amplifies them | Not yet tested |
| [RF module](hardware/rf-module.md) | The radio: antenna signal in, 2-bit samples and a clock out | Verified on hardware |
| [Carrier board, Rev D](hardware/carrier.md) | The FPGA, memory, STM32 and USB: where the receiver runs | Verified on hardware |
| [Battery and display board, rev A](hardware/top-board.md) | A LiPo cell, a charger and an e-paper display, stacked on the carrier | Display works, battery not yet tested |

## Guides

Step-by-step tasks on a running receiver. All guides: [Guides](guides/README.md).

* [See the receiver on a map](guides/map-viewer.md)
* [Log and monitor it from a Raspberry Pi](guides/raspberry-pi-logger.md)
* [Add an e-ink status display](guides/status-display.md)
* [Keep accurate time with a held position](guides/held-position.md)
* [Check the PPS output](guides/pps-timing.md)
* [Read and write registers](guides/read-registers.md)
* [Example scripts](../examples/README.md)

## Inside the receiver

| Section | What's there |
|---|---|
| [FPGA](fpga/README.md) | [Building it](fpga/build.md), [clocks](fpga/clocks.md), [blocks](fpga/blocks.md), [memory map](fpga/memory-map.md), [simulation](fpga/simulation.md) |
| [Firmware](firmware/README.md) | [The life of a fix](firmware/receiver-flow.md), [building it](firmware/build.md), [options](firmware/configuration.md), [time and PPS](firmware/timing.md), [STM32](firmware/stm32.md) |
| [Software](software/README.md) | [Every tool](software/tools.md), [the Python reference receiver](software/python-package.md) |
| [Testing](testing/README.md) | How it is all tested, [fault injection](testing/fault-injection.md) |

## Reference

| Page | What |
|---|---|
| [NMEA output](firmware/nmea.md) | every sentence, field by field |
| [Registers and binary protocol](firmware/registers.md) | every register |
| [Memory map](fpga/memory-map.md) | where everything is, for firmware authors |
| [Glossary](glossary.md) | every term and abbreviation |
| [Status](STATUS.md) | what is verified, what is simulated, what is open |

## Detailed documents

| Document | What |
|---|---|
| [CARRIER_BRINGUP.md](CARRIER_BRINGUP.md) | the carrier's images, the bring-up procedure with what the first board showed, the failure table and the CPU budget |
| [MCU_LINK.md](MCU_LINK.md) | the FPGA to STM32 SPI link |
| [FW9_CLOCK_RULE.md](FW9_CLOCK_RULE.md) | the clock-harmonic rule |
| [Correlator specification](reference/CORRELATOR_SPEC.md) | the correlator engine |
| [Correlator RTL](reference/CORR_RTL.md) | its Verilog: architecture, verification, resources |
| [Acquisition design](reference/ACQUISITION_DESIGN.md) | the firmware's search |
| [Scenario builder](reference/SCENARIO_E2E.md) | simulated skies from real orbits |

## About these docs

* [Documentation style guide](STYLE.md): how to write a page and what the tests check.
* `<build-root>` means your build output directory: `GLONASS_BUILD_ROOT`, by default `~/glonass-build`.
* `COMx` means your serial port. On Linux it's usually `/dev/ttyACM0`.
