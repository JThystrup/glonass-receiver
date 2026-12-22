# Questions and answers

Short answers to what people ask first, each with a link to the page that has the detail.

## About the receiver

**What does it do?**
It receives GLONASS satellites and reports position and time once a second, as standard NMEA text on a USB serial
port. [How it works](how-it-works.md).

**Does it receive GPS too?**
No. The radio digitises 1592.4 to 1611.6 MHz, the GLONASS L1 band, and GPS L1 is at 1575.42 MHz. Everything after the
radio is built for GLONASS's scheme of one frequency per satellite. [RF module](hardware/rf-module.md).

**Does it need the internet, or help from another receiver?**
No. It starts with no knowledge of the time, its position or the satellites, and learns all three from the signals.
[The life of a fix](firmware/receiver-flow.md).

**How accurate is it?**
On a simulated open sky, about 3 m horizontally and 6 m vertically. On the first board, with the antenna indoors by a
window and one to four satellites in view, half of the fixes in a 64-hour run were within 18 m of the true position and
95 % within 41 m. An open-sky test hasn't been made. [Status](STATUS.md) has the figures.

**How long until the first fix?**
That hasn't been measured. On the first board the first satellite was tracked about 8 seconds after a start. After
that, each satellite needs tens of seconds to send its orbit data, and a fix needs four satellites, or three if the
receiver knows its height. [Your first fix](getting-started/first-fix.md).

**Does it work indoors?**
By a window, sometimes: the first board saw between none and four satellites there, and needed its height set to get
fixes. Outdoors is what it is designed for. [Keep accurate time with a held position](guides/held-position.md) shows
what one satellite is still good for.

**How good is the time output?**
The receiver puts out one pulse per second and predicts its own time error, but nobody has measured the pulse against
a reference yet. [Time and PPS](firmware/timing.md).

## Building one

**Can I buy one?**
No. The design files for every board are in the repository, with notes on how to order each one. Start at
[Hardware](hardware/README.md).

**Will my GPS antenna work?**
Only if it also covers GLONASS, 1598 to 1606 MHz. Antennas sold as "GPS" are often tuned to 1575 MHz and can be weak
up here. It must be an active antenna that runs from about 2.8 V. [What you need](getting-started/what-you-need.md).

**Which tools do I need?**
Python for everything on the PC. To rebuild the FPGA: Yosys, nextpnr and LiteX, all open source. To rebuild the
firmware: GCC for RISC-V and for ARM. To program the boards: a SEGGER J-Link.
[What you need](getting-started/what-you-need.md).

**Can I try it without any hardware?**
Yes. The Python reference receiver finds satellites in a simulated signal, and the real firmware runs on your PC
against a simulated sky. [Try it without hardware](getting-started/without-hardware.md).

## Using it

**Which programs can read its output?**
Anything that reads NMEA 0183 from a serial port at 115,200 baud. The project has its own
[map viewer](guides/map-viewer.md) and a [logger for a Raspberry Pi](guides/raspberry-pi-logger.md).
[NMEA output](firmware/nmea.md) lists every sentence.

**Can I change its settings while it runs?**
Yes, through registers, over the same serial port. [Read and write registers](guides/read-registers.md).

**Something doesn't work. Where do I look?**
[Troubleshooting](troubleshooting.md) first, then the failure table in [CARRIER_BRINGUP.md](CARRIER_BRINGUP.md).

## The project

**What is the license?**
MIT for the software, the firmware, the FPGA design and these docs. The board designs under `hardware/` are under the
CERN Open Hardware Licence Version 2, Permissive. Both let you use, change and sell what you make from them.

**What state is it in?**
It runs on its first board. [Status](STATUS.md) says what has been verified on hardware, what has only been simulated,
and what is still open.

## See also

* [Documentation home](README.md)
* [Glossary](glossary.md)
