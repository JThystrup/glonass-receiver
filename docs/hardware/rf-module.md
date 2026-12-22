# RF module (MAX2769B)

The project's own GLONASS front end: it takes the antenna signal and hands the FPGA board a 19.2 MHz clock and a stream of 2-bit I and Q samples.

**Status: Verified on hardware** in the carrier's socket J3, on the first board: the 19.2 MHz clock, the
configuration writes, the PLL lock, all four data lines and the antenna flag
([bring-up steps 6 and 7](../CARRIER_BRINGUP.md#6-rf-module-and-clkout-on-a7)). With it the receiver has tracked real
satellites at 38 to 49 dB-Hz and given position fixes ([STATUS.md](../STATUS.md)). Its RF figures on this page are
datasheet values or estimates: none has been measured.

![3D render of the RF module's component side: the 20-pin header on the left, the MAX2769B in the middle and the SMA connector on the right edge](../img/rf-module-render.png)

*A 3D render made from the design files, not a photograph. This is the component side, which faces the carrier.*

![The RF module board with its parts numbered, and the 20 pins of header J401](../img/rf-module-connector.svg)

## Overview

The module is a 40 x 40 mm, 6-layer board built around the MAX2769B, a single-chip GNSS receiver. An SMA
connector on one edge takes the antenna. A SAW filter narrows the signal to the GLONASS band, the
MAX2769B mixes it down to zero frequency and digitises it, and a 19.2 MHz temperature-compensated
crystal oscillator (TCXO) sets the timing. The board has one 20-pin header, J401, which plugs into the
[carrier](carrier.md)'s socket J3, component side down, on four M2 standoffs (7.47 mm stack). Nothing on it
needs adjusting for normal use: the FPGA writes the MAX2769B's registers. The carrier takes its only clock from
the module's CLKOUT, so the module must be fitted for anything on the carrier to run.

> **Warning:** Press the module fully home and screw it down on all four standoffs. The header's pins stick out only
> 1.9 mm, so a module that sits high or tilts loses every contact at once. On the first board the first fittings gave
> no clock at all, and once a clock that stopped later, until the module was re-seated and screwed down. The header
> looks much lower than the socket: that is normal. Only one orientation lines the four holes up with the carrier's.

## Tech specs

| Item | Value |
|---|---|
| Receiver chip | MAX2769B (Analog Devices, formerly Maxim), TQFN-28, antenna on its LNA2 input |
| Board | 40 x 40 mm, 6 layers, 1.6 mm, ENIG. The RF track is 50 ohm coplanar. |
| Antenna input | SMA, edge-launch (Amphenol 132289), through an ESD diode and a DC block. For an active antenna: the project's own [antenna](antenna.md), or a bought one that covers 1598 to 1606 MHz. |
| Antenna power | The chip's bias switch feeds the antenna from the module's 3.0 V rail through a 47 nH choke: about 2.8 V at 20 mA, short-circuit limited at 57 mA (datasheet figures, not measured). On the first board it powered an active antenna, and the antenna flag read high. |
| Filter | SAW B39162B8813P810, specified for 1597.55 to 1605.89 MHz, 1.2 dB typical insertion loss |
| Reference | 19.2 MHz TCXO, 0.5 ppm |
| Local oscillator | 1602.000 MHz, fractional-N: 19.2 MHz x 83.4375. Zero intermediate frequency. |
| Baseband filter | 3rd-order low-pass, 9.66 MHz bandwidth |
| Output | 2-bit sign and magnitude, for I and for Q, at 19.2 MSPS. 3.0 V CMOS levels. Sample clock out: 19.2 MHz. |
| Configuration | A 3-wire serial interface (chip select, clock, data), **write-only**. The FPGA writes eight registers. There is no read-back. |
| Supply | 3.3 V on header pins 1 and 3. A 3.0 V regulator (U401, TPS7A2030) makes the chip's supply. Expect about 25 to 35 mA (an estimate, not measured). The carrier's power budget allows the module 100 mA. |
| Header | J401, Samtec FTSH-110-02-L-DV, 2 x 10, 1.27 mm pitch. It mates with the FLE-110-01-G-DV socket at a stack height of 7.47 mm. |
| Mounting | Four M2 holes on a 33 x 33 mm square |

## Connector J401

Pin 1 is at the top left of the component side (the side that faces the carrier), SMA on the right. Odd pins
are the left column. Directions are as seen from the module.

| Pin | Signal | Direction | Pin | Signal | Direction |
|---:|---|---|---:|---|---|
| 1 | +3V3_J1 | in | 2 | GND | |
| 3 | +3V3_J1 | in | 4 | CLKOUT_19M2 | out |
| 5 | GND | | 6 | ADC_I1 (I sign, MSB) | out |
| 7 | GND | | 8 | ADC_I0 (I magnitude, LSB) | out |
| 9 | GND | | 10 | ADC_Q1 (Q sign, MSB) | out |
| 11 | GND | | 12 | ADC_Q0 (Q magnitude, LSB) | out |
| 13 | GND | | 14 | SPI_CS_N | in |
| 15 | GND | | 16 | SPI_SCLK | in |
| 17 | GND | | 18 | SPI_SDATA | in |
| 19 | PLL_LD (PLL lock) | out | 20 | ANTFLAG (antenna draws over 1.1 mA) | out |

The eight ground pins sit beside the fast lines on purpose: every clock and data line has a return next to it.
Series 33 ohm resistors sit on all outputs (R405 to R409) and on the three inputs (R410 to R412).

> **Warning:** Leave R410, R411 and R412 at 33 ohm. They damp overshoot and limit the current into the
> MAX2769B's input clamps. Its absolute maximum on every digital pin is 3.3 V, and a 3.3 V FPGA output is
> already at that limit. Fitting 0 ohm removes the protection. The five output resistors R405 to R409 may be
> changed to 0 ohm if the edges are too slow, all five together.

> **Warning:** With the antenna bias on (the project's configuration), the SMA centre pin carries DC, about
> 3 V unloaded and 2.8 V at 20 mA. Do not connect a source that shorts DC to ground, such as a passive antenna with a DC path or a signal
> generator, without a DC block. The active antenna must work from 2.8 V: a 5 V antenna needs an external
> bias tee. The project's own [antenna](antenna.md) is designed to run from 1.9 to 5.5 V.

## Power

The module has one input, +3V3_J1 on pins 1 and 3. U401 turns it into 3.0 V, which feeds the MAX2769B and the
TCXO through a small filter (C401, L401, C402). The module therefore runs from any 3.3 V rail. The reason for
3.0 V is that the MAX2769B's supply tops out at 3.3 V, so a 3.3 V rail at +5 % would be out of range.

## Frequency plan

![GLONASS channels, the LO and the clock harmonics inside the digitised window](../img/rf-module-frequency-plan.svg)

GLONASS L1OF transmits each satellite on its own frequency, 1602 + 0.5625 k MHz, with k from -7 to +6. The LO
sits at 1602.000 MHz, so the 14 channels land between -3.94 and +3.38 MHz around zero. The module digitises
everything from 1592.4 to 1611.6 MHz (the LO plus and minus 9.6 MHz). A clock whose harmonic falls in that
window leaks into the data. That is why the reference is 19.2 MHz and not the usual 16.368 MHz (whose 98th
harmonic is 1604.064 MHz), and why the clocks on the boards are checked ([clocks](../fpga/clocks.md),
[FW9_CLOCK_RULE.md](../FW9_CLOCK_RULE.md)).

## Configuration: three register defaults that matter

The MAX2769B powers up as a different receiver from the one this design needs. The project's code
([max2769b.py](../../glonass/max2769b.py)) writes the right values. If you write your own driver, these three
fail silently:

* `PLLCONF` bit 3 (integer-N) powers up set, which puts the LO at 1593.6 MHz, 8.4 MHz low. Clear it.
* `CONF1` LNAMODE powers up as "gated by the antenna flag", which can select the unconnected LNA1. Write `01`
  (LNA2).
* `CONF2` IQEN powers up as 0, so the Q outputs are silent. The Q gain amplifier enable (`CONF3` bit 12) must
  also be set, or Q1 and Q0 stay stuck.

The interface is write-only, so the outputs are the only evidence that the part is configured. On the first board
PLL_LD was low before the FPGA wrote the registers and high after, and I1, I0, Q1 and Q0 went from static to toggling
([bring-up step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)). PLL_LD also
asserts in integer-N mode, so a lock alone does not prove the fractional word took.

## Known limits

* The SAW's passband clears the channel plan by only 13 kHz at the bottom and 15 kHz at the top.
* The SAW's datasheet specifies no rejection at the Iridium downlink (1616 to 1626.5 MHz). Expect little.
* The ground planes under the antenna connector's centre pad are solid. By calculation that costs about 1.4 dB of signal.
  Behind an active antenna it adds about 0.01 dB to the noise figure. With a passive antenna you would notice it. A new
  revision should cut the planes away there
  ([DESIGN.md](../../hardware/DESIGN.md#known-weakness-the-sma-connectors-pad)).
* Open checks ([INTERFACE.md](../../hardware/INTERFACE.md)): the SAW's group delay across the band, and the
  antenna-bias voltage into a real antenna.
* The board has two ground test pads (TP402, TP403) and no signal test points. The signals are on the header
  pins; on the carrier they are the pads of socket J3, under the module.

## Design files

| File | What |
|---|---|
| [glonass_rf.pdf](../../hardware/rf_module/glonass_rf.pdf) | The schematic, as a PDF |
| [glonass_rf.kicad_sch](../../hardware/rf_module/glonass_rf.kicad_sch) | The schematic, in KiCad |
| [glonass_rf.kicad_pcb](../../hardware/rf_module/glonass_rf.kicad_pcb) | The board. The pin table above is read from its netlist. |
| [hardware/rf_module/fab/](../../hardware/rf_module/fab) | The manufacturing files: Gerbers, drill files, assembly BOM and placement files, and the order settings in its README |
| [hardware/rf_module/bom/](../../hardware/rf_module/bom) | The bill of materials, for a quote |
| [INTERFACE.md](../../hardware/INTERFACE.md) | The contract between the module and the board it plugs into: the header, levels and supply |
| [DESIGN.md](../../hardware/DESIGN.md) | The design record |
| [max2769b.py](../../glonass/max2769b.py) | The register words: LO at 1602 MHz, 19.2 MHz reference |

Checked against: the PCB netlist for every pin above, the register words in `max2769b.py`, and the bring-up record
for what was seen on the first board.

## Next

* [Antenna](antenna.md)
* [Carrier board](carrier.md) and [its bring-up](../CARRIER_BRINGUP.md)
* [Hardware overview](README.md)
* [How it works](../how-it-works.md)
