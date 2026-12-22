# GLONASS L1 receiver

A satellite navigation receiver built from scratch, from the antenna to the position. It picks up the GLONASS
satellites' open signal in the L1 band (also called G1) and turns it into a position and a precise time. There's no GPS
module in it: the circuit boards, the FPGA design, the firmware and the PC tools are all in this repository.

![Exploded view of the receiver: the carrier board at the bottom, the RF module face down above it, and the battery and display board with its e-paper screen on top](docs/img/receiver-stack.png)

*Carrier board, RF module, and battery and display board. A render from the design files: the position on the screen is
an example.*

A small MAX2769B radio board, the RF module, turns the antenna's signal into 19.2 million samples a second. An ECP5 FPGA
on the carrier board finds the satellites in them and tracks up to eight at once, with its correlators in hardware and a
RISC-V soft CPU. The STM32 next to it solves for the position once a second and sends standard NMEA over USB, so the
receiver works with ordinary GPS software.

## Status

The first receiver runs. It has seen the sky only through a window so far.

| | |
|---|---|
| **Works on real satellites** | Searching, tracking and reading the satellites. Position and time, with the antenna by a window and a known height: in a 64-hour run it had a fix in 86 % of the seconds, half of them within 18 m and 95 % within 41 m. |
| **Works in simulation** | About 3 m horizontally and 6 m vertically (RMS) under an open sky, on signals built from real orbits. Updating over USB. |
| **Not yet tested** | An open sky, a moving receiver, the PPS output against a reference, running from the battery, and the project's own antenna (boards made, not yet assembled). |

The full list, with the evidence: [docs/STATUS.md](docs/STATUS.md).

## Get started

**No hardware?** Five minutes, with Python 3.11 or newer:

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[dev]"
.venv/Scripts/python scripts/demo_acquire.py
```

On Linux, the path is `.venv/bin/python`. Then follow [Try it without hardware](docs/getting-started/without-hardware.md),
which goes as far as running the real firmware on your PC.

**Building one?** See [What you need](docs/getting-started/what-you-need.md), then
[Your first fix](docs/getting-started/first-fix.md).

## Documentation

**[Start at the documentation home.](docs/README.md)**

| | |
|---|---|
| [How it works](docs/how-it-works.md) | GLONASS and this receiver, in plain language |
| [Getting started](docs/getting-started/README.md) | From nothing to a first result |
| [Guides](docs/guides/README.md) | [Map viewer](docs/guides/map-viewer.md), [Raspberry Pi logger](docs/guides/raspberry-pi-logger.md), [status display](docs/guides/status-display.md), [PPS](docs/guides/pps-timing.md), [held position](docs/guides/held-position.md), [registers](docs/guides/read-registers.md), [updating](docs/guides/updating-the-receiver.md) |
| [Hardware](docs/hardware/README.md) | [Antenna](docs/hardware/antenna.md), [RF module](docs/hardware/rf-module.md), [carrier board](docs/hardware/carrier.md), [battery and display board](docs/hardware/top-board.md), [bring-up](docs/CARRIER_BRINGUP.md) |
| [FPGA](docs/fpga/README.md) | What's inside, and how to build and simulate it |
| [Firmware](docs/firmware/README.md) | How it works, [its output](docs/firmware/nmea.md), [its registers](docs/firmware/registers.md), [its options](docs/firmware/configuration.md), [the STM32](docs/firmware/stm32.md) |
| [Software](docs/software/README.md) | [Every tool](docs/software/tools.md), [the Python reference receiver](docs/software/python-package.md) |
| [Testing](docs/testing/README.md) | How it's all tested |
| [Troubleshooting](docs/troubleshooting.md) | Symptom, cause, fix |
| [Glossary](docs/glossary.md) | Every term |

## What's where

| Path | What |
|---|---|
| [`docs/`](docs/README.md) | The documentation |
| [`examples/`](examples/README.md) | Short programs that talk to the receiver, or run its firmware on your PC |
| [`glonass/`](glonass/README.md) | The Python reference receiver: it defines how every block should behave |
| [`gateware/`](gateware/README.md) | The FPGA: [RTL](gateware/rtl/README.md), [LiteX system](gateware/litex/README.md), [simulations](gateware/sim/README.md), [constraints](gateware/boards/README.md) |
| [`firmware/`](firmware/README.md) | The receiver application, its libraries, and the [STM32 firmware](firmware/stm32/README.md) |
| [`scripts/`](scripts/README.md) | PC and Raspberry Pi tools |
| [`tests/`](tests/README.md) | The test suite |
| [`hardware/`](hardware/README.md) | KiCad projects and manufacturing files: the antenna, the RF module, the carrier board, and the battery and display board |

## Testing it

```bash
.venv/Scripts/python -m pytest                    # the default tier, about an hour
.venv/Scripts/python scripts/verify_all.py --full # everything: the slow tier, RTL and the fault matrix, over 6 hours
```

No test touches hardware. Tests that need a missing toolchain skip, and tell you.
[More about testing](docs/testing/README.md).

## License

* The software, the firmware, the FPGA design and the documentation: [MIT](LICENSE).
* The hardware, which is everything under `hardware/`: [CERN-OHL-P v2](hardware/LICENSE), the permissive version of the
  CERN Open Hardware Licence.

Some of what's in the tree comes from others and keeps its own terms:

| What | From |
|---|---|
| `gateware/litex/patches/` | a diff against [LiteX](https://github.com/enjoy-digital/litex), BSD-2-Clause |
| `firmware/stm32/src/epd_font.c` | drawn from DejaVu Sans Mono, under the Bitstream Vera and DejaVu licenses |
| the table in `firmware/lib/nav/geoid.c` | computed with GeographicLib's GeoidEval from the EGM96 geoid model |
| `tests/data/` | IGS broadcast orbits, cited in [tests/data/README.md](tests/data/README.md) |
| symbols and footprints adapted from KiCad's libraries, and Lattice's pinout table | listed in [hardware/THIRD_PARTY.md](hardware/THIRD_PARTY.md) |

The STM32 build uses TinyUSB and CMSIS, which are downloaded and not included. The map viewer loads Leaflet and
OpenStreetMap tiles from the internet.
