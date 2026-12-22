# Carrier layout parameters, Rev D

The rules the carrier's layout follows and what the finished board measures against them: stack-up, net classes, length
matching, decoupling, placement and the expansion header.

Read this before you change the layout. The board file is `glonass_carrier.kicad_pcb`, the design rules are in
`glonass_carrier.kicad_dru`, and the net classes are in `glonass_carrier.kicad_pro`. Coordinates on this page are in mm from
the board's top-left corner, x to the right and y down: KiCad's page coordinates minus 50 mm on both axes.

The board has 212 footprints, 3694 track segments (5.78 m) and 1068 vias. DRC reports no errors, no unconnected items and no
schematic difference. Its 16 warnings are accepted: three short clock escapes under the RF module's front end, twelve
silkscreen items, and one note that R19's footprint differs from the library's.

## Board and stack-up

| Item | Value |
|---|---|
| Outline | 68 x 62 mm, corner radius 2 mm |
| Layers | 8: `Sig-Top` / `GND1` / `Sig-SDRAM` / `PWR` (+3V3_DIG) / `GND2` / `Sig-In5` / `GND3` / `Sig-Bot`. Every signal layer has a solid ground plane next to it, and `Sig-In5` is a stripline between two of them |
| Fabrication stack-up | JLCPCB JLC08161H-2116, 1.6 mm, ENIG. The same values are in the board file (Board Setup, Physical Stackup) |
| Outer prepreg, L1 to L2 and L7 to L8 | 0.1164 mm, Dk 4.16 |
| Inner prepreg, L3 to L4 and L5 to L6 | 0.1528 mm, Dk 3.91 |
| Cores, L2 to L3, L4 to L5 and L6 to L7 | 0.30 mm, Dk 4.41 |
| Copper | 0.035 mm outside, 0.0152 mm inside |
| Smallest track and gap | 0.10 / 0.10 mm, inside the BGA courtyards only |
| Vias | 954 of 0.45 mm pad / 0.20 mm drill for everything, 114 of 0.60 / 0.30 mm for the edge fence and the 5 V path. JLCPCB charges more for a via pad under 0.45 mm |
| Controlled impedance | 90 ohm differential for the two USB pairs. Nothing else needs it |

KiCad shows 1.63 mm in the board file because it adds both solder masks. The order thickness is 1.6 mm.

## Net classes

| Class | Nets | Track | Clearance |
|---|---|---|---|
| Default | everything else | 0.15 mm | 0.10 mm |
| `power` | `+*`, `*VBUS*`, `GND` | 0.30 mm, with 0.15 to 0.25 mm necks at pads | 0.10 mm |
| `usb_diff` | the eight USB data nets | 0.16 mm, gap 0.15 mm (90 ohm) | 0.15 mm |
| `sdram_bus` | `*SDRAM_*`, `FD0` to `FD7`, the FT2232H strobes | 0.13 mm, 0.10 mm inside the BGA courtyards | 0.10 mm |
| `clocks` | CLKOUT_19M2, MCU_CLK_19M2, MCU_HSE, SDRAM_CLK, FT_CLK60, MCLK and the crystal nets | 0.15 mm | 0.15 mm, and 0.18 mm (0.30 mm preferred) to other tracks outside U8, U10 and R49 |

The rule file adds 0.15 mm between pads, 0.25 mm between the outer ground pours and everything else, and a keep-out for
foreign tracks under the crystal on the top layer.

> **Warning:** Write net-class patterns that end in the net name, such as `*USB_DP`. A pattern such as `*USB_*` also matches
> every net on the sheet `USB_FT2232H`, and in KiCad 10.0.4 a pattern that contains `{slash}` matches every net with a slash
> in its name. The nets then get the wrong width, and DRC says nothing.

## Length matching

Lengths are copper plus 0.5 mm per via, measured on the board file.

**SDRAM.** The bus isn't length-matched, and it has no meanders. The 38 address, data and control nets are 8.6 to 53.6 mm
long against 24.9 mm for the clock path (U8 ball `R5`, R49, U10 ball F2), and 20 of them are more than 5 mm away from the
clock's length.

| Net | Against the clock path | Time |
|---|---|---|
| SDRAM_DQ14, the longest | +28.7 mm | about +190 ps |
| SDRAM_A8, the shortest | -16.3 mm | about -108 ps |

The bus closes by timing instead: the worst skew is under 2 % of a 10.4 ns period at 96 MHz, and the gateware runs the bus at
48 MHz. The memory test passes on the first board (**Verified on hardware**, [bring-up
record](../../docs/CARRIER_BRINGUP.md)).

**FT2232H FIFO.** The 14 nets have 22.6 to 50.9 mm of copper, pull-up stubs included, against 19.6 mm for the clock (U7 pin
32, R15, U8 ball `K16`). They are not matched either. From the FT2232H data sheet (16.67 ns period, 1 to 7.15 ns clock to
output, 8 ns set-up, 0 ns hold) and these lengths:

* the FPGA's clock-to-output on the data and strobe pins has to stay under about 8.1 ns;
* the FPGA's inputs see 9.4 ns of set-up and only 1.0 ns of hold at `K16`, so a design that uses the FIFO has to constrain
  its input registers for that.

The receiver doesn't use the FIFO. Its link to a PC is the STM32's USB port.

**USB.** J1 to D2 to U7 is a Hi-Speed pair (480 Mbit/s), so its 90 ohm matter. J4 to D3 to U11 is full-speed.

| Segment | Lengths | Notes |
|---|---|---|
| D2 to U7 | 13.2 and 13.1 mm | On `Sig-Bot`, over `GND3` |
| J1 to D2 | 9.12 mm both | On `Sig-Top`, over `GND1`, no via |

With the plug turned over, the data arrives on J1's second row. That adds 1.69 mm of skew and two more vias on D+ (four in
all). It is a known deviation from the usual USB layout guides (1.27 mm of skew), worth about 11 ps.

Route USB data *through* the pads of D2 and D3 (1 to 6, 3 to 4). The two pins of each line are joined inside the part, and
the board has no track around it: a four-line ESD array of the same size leaves the bus open.

**Everything else**, including the FPGA's SPI link to the STM32, isn't matched and doesn't need it.

## Clocks

| Net | From, to | Length | Notes |
|---|---|---|---|
| CLKOUT_19M2 | J3 pin 4 to U8 ball `A7` | 29.9 mm, 3 vias | The receiver's sample clock and the board's only clock source |
| MCU_CLK_19M2 | U8 ball `A3` to R51 | 21.5 mm, 2 vias | Slow, weak driver in [carrier.lpf](../../gateware/boards/carrier.lpf): `DRIVE=4 SLEWRATE=SLOW` |
| MCU_HSE | R51 to U11 pin 5 | 21.9 mm, 2 vias | |
| SDRAM_CLK_T, SDRAM_CLK | U8 ball `R5` to R49 to U10 ball F2 | 16.7 + 6.2 mm | |
| FT_CLK60 | U7 to R15 to U8 ball `K16` | 2.2 + 16.4 mm | R15 at U7 |
| MCLK | R36 to U9 | 35.8 mm | R36 is 8 mm from ball `N9` (14.8 mm of track), at the package edge. 2.4 MHz while the FPGA loads, 38.8 MHz after the bitstream's header |
| FT_OSCI, FT_OSCO | Y1 to U7 | 6.1 and 4.5 mm | Y1 at (49.85, 2.90), load capacitors beside it |

R51 is far from the ball it terminates, at (36.70, 22.90) on the bottom side. The clock has to stay off the top layer under
the module's antenna input, and no place near `A3` allows both. The driver's slow edge makes the 43 mm line short enough.

> **Warning:** Keep clocks and other fast nets off `Sig-Top` in the rule area `rf_zone` (x 9 to 30, y 5.45 to 29). The RF
> module's antenna input, LNA and SAW filter face down onto it. The 83rd harmonic of 19.2 MHz is 1593.6 MHz, inside the band
> the receiver samples. Two DRC rules watch the area. What is in it now are ball escapes under the FPGA, among them 2.7 mm of
> clock track.

## Planes

* `GND1`, `GND2` and `GND3` are solid. Nothing splits them under the FPGA, the SDRAM bus, the USB pairs or a clock.
* `PWR` is one +3V3_DIG plane, pulled back 2.0 mm from the edge (1.2 mm along the bottom), so that only ground reaches the
  edge.
* The +1V1_CORE rail is three small pours, on `Sig-Bot`, `Sig-SDRAM` and `Sig-In5`, between x 17 and 30.5. The ball escapes
  cut every layer on the way to the core, so the current passes three vias at (17.45, 16.35), (18.90, 16.90) and (20.41,
  16.43), and then **one** via at (21.40, 19.70). The path is estimated at 15 to 22 mohm, which is adequate up to about 0.3
  A. Keep new tracks out of these outlines, and give the core a real corridor if you ever move parts.
* C34 and C35 are the only core capacitors behind that via. They are 4.7 uF X5R 0402 (Murata GRT155R60J475ME13D), because 100
  nF parts there resonate with the bulk capacitors in front of the via (an estimated 570 mohm near 5.9 MHz, against 28 mohm
  with 4.7 uF). **Change both or neither.**
* The other rails are 0.30 mm tracks.
* A fence of 106 ground vias runs 1.0 mm inside the edge at a 2.5 mm pitch.
* Through-hole pins connect to the planes through thermal reliefs (0.25 mm gap, 0.40 mm spokes), so that J2, J6 and the USB
  shells can be soldered by hand. SMD pads and vias connect solidly.

## Decoupling

**FPGA, U8.** The 26 capacitors form a ring on the bottom side, outside the FPGA's outline, because the ball escapes need the
space under it. They are therefore 7 to 12 mm from the balls they serve, much further than usual advice allows. The +3V3_DIG
rail relies on the `PWR` / `GND2` plane pair, and the core on its three pours. The first board configures and runs with this
arrangement. If you suspect rail noise, 0402 capacitors under U8 next to ball `L6` and the core balls are the alternative.

Distance from each supply ball to its two nearest 100 nF capacitors, pad to ball in a straight line:

| Ball | Function | Rail | Nearest | Second |
|---|---|---|---|---|
| `F6` | VCCIO0 | +3V3_DIG | C48, 7.6 mm | C49, 7.9 mm |
| `F7` | VCCIO0 | +3V3_DIG | C50, 8.2 mm | C48, 8.3 mm |
| `F10` | VCCIO1 | +3V3_DIG | C50, 8.6 mm | C82, 9.7 mm |
| `F11` | VCCIO1 | +3V3_DIG | C50, 8.8 mm | C82, 9.9 mm |
| `H11` | VCCIO2 | +3V3_DIG | C50, 10.3 mm | C82, 11.5 mm |
| `J11` | VCCIO2 | +3V3_DIG | C50, 11.1 mm | C51, 11.9 mm |
| `K11` | VCCIO3 | +3V3_DIG | C51, 11.6 mm | C50, 11.9 mm |
| `L11` | VCCIO3 | +3V3_DIG | C51, 11.3 mm | C52, 12.0 mm |
| `J6` | VCCIO6 | +3V3_DIG | C46, 8.0 mm | C52, 8.1 mm |
| `J7` | VCCIO6 | +3V3_DIG | C46, 8.8 mm | C52, 8.9 mm |
| `L6` | VCCIO8 (configuration) | +3V3_DIG | C51, 7.6 mm | C52, 8.0 mm |
| `H6` | VCCIO7 | +2V5_IO7 | C44, 7.6 mm | C83, 9.8 mm |
| `H7` | VCCIO7 | +2V5_IO7 | C44, 8.3 mm | C83, 10.4 mm |
| `G11` | VCCAUX | +2V5_FLT | C39, 8.4 mm | C38, 10.4 mm |
| `L7` | VCCAUX | +2V5_FLT | C38, 7.4 mm | C41, 8.7 mm |
| `G6` | VCC | +1V1_CORE | C32, 7.7 mm | C36, 7.9 mm |
| `G7` | VCC | +1V1_CORE | C32, 7.7 mm | C33, 8.0 mm |
| `G9` | VCC | +1V1_CORE | C33, 7.7 mm | C37, 7.9 mm |
| `L8`, `L9`, `L10` | VCC | +1V1_CORE | about 11 mm | about 11 mm |

C34 and C35 (4.7 uF) are 7.2 and 7.0 mm from `G6`.

**SDRAM, U10.** The rule is one 100 nF within 2 mm of each VDD and VDDQ ball, and 10 uF at the chip. The capacitors are under
U10, on the bottom side.

| Capacitor | C61 | C62 | C63 | C64 | C65 | C66 | C67 | C68 (10 uF) |
|---|---|---|---|---|---|---|---|---|
| Ball | B3 | D3 | A7 | C7 | A9 | E7 | J9 | bulk, J9 |
| Distance, mm | 0.37 | 1.25 | 0.37 | 0.62 | 1.15 | 2.70 | 1.58 | 3.61 |

**STM32, U11.** All on the top side, straight line from pad to pin: C71 3.8 mm and C78 (4.7 uF) 3.4 mm from pin 1, C75 4.3 mm
from pin 23, C77 1.4 mm and C76 3.0 mm from pin 35, C74 2.5 mm from pin 48. On the filtered +3V3_VDDA: C69 3.4 mm and C70 4.5
mm from pin 21, C72 4.3 mm and C79 5.1 mm from pin 20.

**FT2232H, U7.** C29 is 1.8 mm from VCORE pin 37, C22 2.0 mm from VREGOUT pin 49, C19 3.2 mm from VCCIO pin 20 and C25 3.2 mm
from pin 31. The captions on the sheet name C25, C27 and C28 for pins 42, 56 and 50, but these parts stand at pins 20 and 31.
Pins 42, 56 and 50 share C10 (1 uF, the output capacitor of U5, on the bottom side), 2.5 to 5.9 mm away.

**Flash, U9.** C31 is 1.7 mm from pin 8, with its own ground via.

**Regulators.**

| Part | Capacitor | Distance |
|---|---|---|
| U3, 3.3 V buck | C7 at VIN; C1 at the output of L1 | 1.9 mm; 2.2 mm |
| U4, 1.1 V buck | C11 at VIN; C12 at the output of L2 | 1.6 mm; 1.7 mm |
| U5, +3V3_FT | C10 at the output; C5 at the input | 1.5 mm; **9.1 mm** |
| +3V3_DIG | C6, the second output capacitor | **9.8 mm** from L1, on the other side of the board |
| FB5, the filter for J3 | C58 at its input; C59 at J3 pin 1 | 3.1 mm; 5.4 mm |

The two distances in bold are longer than TI's "as close as possible". The first board works with them. Move the two parts if
you touch that corner.

## Placement

| Item | Position | Why |
|---|---|---|
| RF module | Face down on J3 (20.00, 39.50), over x 0 to 40, y 5.4 to 45.5. The SMA connector hangs over the top edge by about 3.6 mm | The module's header is on its component side |
| Height under the module | 1.8 mm at most | The gap between the boards is 7.47 mm, and the module's own parts hang into it |
| HM1 to HM4 | (3.5, 9), (36.5, 9), (3.5, 42), (36.5, 42), plated M2 holes on GND | Nylon standoffs keep J3 the only ground connection between the boards. Metal ones ground the module at four more points |
| H1 to H4 | (3.5, 3.5), (64.5, 3.5), (3.5, 58.5), (64.5, 58.5), M2.5 | Corner holes |
| Bucks U3 and U4 with L1 and L2 | Bottom side, y 8 | Three ground planes lie between the switching nodes and the module's antenna input |
| Crystal Y1 | Top right corner, (49.85, 2.90) | Away from the module |
| Edge connectors | J1 and J4 on the right edge, J2, SW1, SW2 and J5 at y 48 to 49, J6 along the bottom edge | Reachable with the module and an add-on board fitted |
| TP11 (BOOT0) and TP12 (INITN) | (36.54, 36.76) and (28.50, 33.58) | **Both are under the module**: strap or probe them before you fit it |
| TP15 (+2V5_FLT) and TP16 (+2V5_IO7) | (31.00, 35.50) and (15.00, 12.40), bottom side | |
| Fiducials | FID1 to FID3 on top, FID4 (10.35, 14.35) and FID5 (63.50, 50.85) on the bottom | |

The bottom side has 48 assembled parts: the decoupling ring, the SDRAM capacitors, both bucks with their parts, C10, R51 and
R61. The board needs two-sided assembly. R19 is not fitted.

## Expansion header J6

A 2 x 20 pin header, 2.54 mm. Pin 1 is at (9.87, 59.50), the left end of the outer row. Even pins are in the inner row.

| Pin | Net | FPGA pad or STM32 pin | Pin | Net | FPGA pad or STM32 pin |
|---:|---|---|---:|---|---|
| 1 | +3V3_DIG | | 2 | +5V_SW (output) | |
| 3 | EXP_K4 | PL29A, GR_PCLK6_0 | 4 | EXP_K5 | PL29B |
| 5 | EXP_L4 | PL29C, GR_PCLK6_1 | 6 | EXP_L5 | PL29D |
| 7 | EXP_L1 | PL26A, PCLKT6_1 | 8 | EXP_L2 | PL26B, PCLKC6_1 |
| 9 | EXP_M1 | PL26C, PCLKT6_0 | 10 | EXP_M2 | PL26D, PCLKC6_0 |
| 11 | GND | | 12 | EXP_P5 | PL47D, LLC_GPLL0C_IN |
| 13 | EXP_L3 | PL32C | 14 | EXP_M3 | PL32D |
| 15 | EXP_P4 | PL41A | 16 | EXP_R3 | PL41B |
| 17 | EXP_R2 | PL38C | 18 | EXP_T2 | PL38D |
| 19 | EXP_N1 | PL32A | 20 | EXP_P1 | PL35A |
| 21 | GND | | 22 | EXP_T13 | PR44B |
| 23 | EXP_R15 | PR38C | 24 | EXP_T15 | PR38D |
| 25 | EXP_N16 | PR32A | 26 | EXP_P15 | PR32B |
| 27 | +3V3_DIG | | 28 | GND | |
| 29 | EXP_PA0 | PA0 | 30 | EXP_PA1 | PA1 |
| 31 | EXP_PA2 | PA2 | 32 | EXP_PA3 | PA3 |
| 33 | EXP_PB4 | PB4 | 34 | EXP_PB5 | PB5 |
| 35 | EXP_PB6 | PB6 | 36 | EXP_PB7 | PB7 |
| 37 | GND | | 38 | EXP_PB10 | PB10 |
| 39 | GND | | 40 | EXP_PB11 | PB11 |

The part of an FPGA net's name after `EXP_` is its ball. Pads that start with PL are in bank 6, those with PR in bank 3, both
at 3.3 V. The same map, for programs, is in [carrier_pin_allocation.json](../lib/carrier_pin_allocation.json) under
`expansion_header`.

> **Warning:** The FPGA pins are not 5 V tolerant (3.63 V absolute maximum) and not hot-pluggable. Banks 3 and 6 pull a pin
> to ground when it is above their supply, so power an add-on board from J6 and never drive the pins while the carrier is
> off.

> **Warning:** Pins 3/4, 5/6, 7/8, 9/10, 13/14, 15/16, 17/18, 23/24 and 25/26 are the two pads of one pair each. For about
> 200 ms at every power-up, while the I/O supply is up and the core supply isn't, the ECP5 connects the two pads of a pair
> through a low impedance. Never put two outputs on one pair.

* Pin 2 is an output. 5 V fed into it reaches the USB connector through the body diode of Q1.
* Keep the load on pin 2 under about 0.2 A: its track is 127 mm long, about 0.2 ohm from Q1.
* On a 500 mA USB port the power budget leaves 49 mA for everything on J6
  ([DESIGN.md](../DESIGN.md#carrier-power-tree-and-vbus-budget)).

## See also

* [DESIGN.md](../DESIGN.md): why the power tree, the clocks and the FPGA configuration are the way they are
* [FIRST_ARTICLE.md](FIRST_ARTICLE.md): what to measure on a new board
* [ORDER_JLCPCB.md](fab_revD/ORDER_JLCPCB.md): how to order it
* [Carrier board](../../docs/hardware/carrier.md): the product page, with the connectors and the known issues
