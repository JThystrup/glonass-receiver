# Ordering the carrier, Rev D, at JLCPCB

The files and settings to order the carrier with its parts fitted, and what to check before you pay.

The first boards were made from this folder, and the first of them works (**Verified on hardware**: [bring-up
record](../../../docs/CARRIER_BRINGUP.md)). Prices and stock below are from October 2026, so check them again.

## Files

| Upload | File |
|---|---|
| Gerbers and drill files (15 layers, plated and unplated holes, job file) | [glonass_carrier_gerber.zip](glonass_carrier_gerber.zip) |
| Assembly BOM | [assembly/glonass_carrier-BOM-JLCPCB.csv](assembly/glonass_carrier-BOM-JLCPCB.csv) (51 lines, 182 parts) |
| Placement file | [assembly/glonass_carrier-CPL-JLCPCB.csv](assembly/glonass_carrier-CPL-JLCPCB.csv) (182 parts: 134 on top, 48 on the bottom) |

Don't upload the rest: `drawings/` has both sides of the board as PDF, and the two `-kicad.csv` files in `assembly/` are
KiCad's own BOM and position file. The schematic is
[glonass_carrier_schematic_revD.pdf](../glonass_carrier_schematic_revD.pdf).

The board has no design-rule errors and nothing unconnected, and it matches its schematic. KiCad's 16 warnings are known: 12
silkscreen texts partly over pads or past the edge, three clock tracks that leave the FPGA under the RF module, and R19,
whose paste openings were removed on purpose because it isn't fitted.

## Before you order

1. **J3, the socket for the RF module, is the scarce part.** Samtec FLE-110-01-G-DV-TR, LCSC **C5640660**: JLCPCB had 5 left,
   one order's worth. Buy the pieces into "My Parts Lib" first. JLCPCB counts it as a hand-soldered part, for an extra fee.
   If there are none, leave J3 out and solder it yourself (20 leads, 1.27 mm pitch). Don't let it be replaced by another
   socket: [INTERFACE.md](../../INTERFACE.md#the-header-j1) says why.
2. **U11, the STM32.** The BOM orders the **STM32G473CEU6** (C1342773), because the STM32G474CEU6 of the schematic (C1235412)
   wasn't available. The two have the same pins. The G473 has no high-resolution timer, which this board doesn't use. If you
   order the G474, change that one cell. Then build the firmware for the part you get: `MCU=G473` or `MCU=G474`.
3. **D2 and D3, the USB protection,** are Würth 82400152 (C1975325), with the same pins as ST's USBLC6-2P6.
4. **J1 and J4,** the USB-C connectors, are TYPE-C-31-M-12 (C165948). The TYPE-C-31-M-12A (C5337088) has the same drawing and
   pins, if the first runs out.

## PCB options

* **Layers:** 8. **Size:** 68 x 62 mm. **Thickness:** 1.6 mm. **Surface finish:** ENIG.
* **Impedance control: yes, stack-up JLC08161H-2116.** The board's layers and its 90 ohm USB pairs are designed for it.
* **Via covering: epoxy filled and capped,** JLCPCB's default from 6 layers on. Don't choose plain tented or plugged vias:
  some vias sit very close to pads.
* **Smallest features:** a 0.45 / 0.20 mm via, a 0.10 mm track (under the BGAs) and a 0.10 mm gap.
* Leave the rest at its default. The bottom silkscreen has `JLCJLCJLCJLC`, the place where JLCPCB prints its order number.

## Assembly options

* **Standard PCBA, both sides.**
* **Edge rails and fiducials:** added by JLCPCB. The panel is then 78 x 72 mm.
* **Confirm the production file:** yes.
* **J2 and J6** are through-hole headers. JLCPCB solders them by hand, or you leave them out and do it yourself.
* **U8 and U10** are ball grid arrays. JLCPCB X-rays them for a small fee.
* Paste this remark:

  > Two USB-C receptacles (J1, J4) overhang the right board edge (X = 118.0 mm in the Gerber) by about 0.5 mm, at Y = -57.5
  > to -66.5 mm and Y = -85.0 to -94.0 mm in the Gerber (Gerber Y is negative; that is 7.5-16.5 mm and 35.0-44.0 mm below the
  > top edge of the board). Please do not run a V-cut under them: either leave this edge without a rail or attach its rail
  > with mouse-bite tabs outside those two ranges. The board has 1 mm fiducials on both sides (FID1-FID3 top, FID4-FID5
  > bottom); add your own on the rails as usual. C14 and C16 sit less than 1 mm from the top edge: please use mouse-bite
  > tabs, not a V-cut, on that edge too. The small plated holes inside the exposed pads of U11, U2 and U5 are thermal vias:
  > please fill and cap them like the vias if your process allows. Ship with rails attached.

## Check in the placement preview

* **U3 and U4 first** (TLV62569PDRLR, SOT-563, bottom side). Pin 1 is the corner pad nearest R9 and R7 (U3), and nearest R11
  and R10 (U4). The placement file has KiCad's own rotation for the bottom side, and JLCPCB's convention for that side isn't
  documented.
* **Parts whose pads also fit when turned by 180 degrees,** where a wrong turn is a fault: U2 and U5 (input and output swap),
  U6 (supply and ground swap), D1 (reversed, it shorts the USB supply and trips F1), D2 and D3 (pin 1), DS1 and DS2
  (polarity), Q1 to Q3.
* **U8 and U10:** the corner of ball A1. **U7, U9 and U11:** the dot at pin 1.
* **J1, J2, J4 and J6** may look shifted: the file gives the centre of their pads, not the footprint's origin. J2's pins are
  named on the silkscreen: 3V3, TDO, TDI, TMS, TCK, GND.

## What it cost (October 2026)

| | 5 boards | 2 boards |
|---|---|---|
| Parts | about $326 | about $139 |
| Bare boards, ENIG with rails | about $107, or $141 with paid impedance control | |
| Assembly fees | about $183 | |

These are estimates from JLCPCB's price lists, without shipping.

## Not from JLCPCB

The RF module is held by nylon parts, so that the two boards touch only in their connector: four Essentra HTSN-M2-7-5-1
standoffs (7 mm, M2), four 0.5 mm nylon washers (Multicomp Pro MP008054) and eight M2 x 4 mm screws.
[PARTS_TO_BUY.md](../../PARTS_TO_BUY.md) has the sources.

## When the boards arrive

* [FIRST_ARTICLE.md](../FIRST_ARTICLE.md) lists what to measure on a new board.
* [CARRIER_BRINGUP.md](../../../docs/CARRIER_BRINGUP.md) is the procedure, from the first 5 V to the first position.
* The FT2232H's EEPROM needs programming only if you want to use the chip as a FIFO: FW-5 in
  [FIRMWARE_REQUIRED.md](../../FIRMWARE_REQUIRED.md).

## See also

* [Carrier board](../../../docs/hardware/carrier.md): the product page
* [LAYOUT_PARAMS.md](../LAYOUT_PARAMS.md): the stack-up, net classes and lengths
