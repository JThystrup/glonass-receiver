# Mechanical plan

How to house the receiver stack and the antenna: the geometry that fixes the design, a recommended layout, and what to settle
first.

> **Note:** This is a plan. This repository has no enclosure design. The boards run on the bench, on their standoffs.

It covers three things:

* **the receiver stack**: the carrier, the RF module, the battery and e-paper top board, and the battery;
* **the active antenna**: the patch board and the LNA board;
* **the cable** between them.

Coordinates are the carrier's own (KiCad, in mm, y pointing south). The board spans x 50 to 118 and y 50 to 112. Heights z
are above the carrier's top face.

## 1. What has to be housed

| Part | Size | Fixing points | Source |
|---|---|---|---|
| Carrier Rev D | 68 x 62 x 1.63 mm. Parts on both faces; the tallest on the bottom are two 1210 inductors, 2.5 mm | 4 x M2.5, unplated 2.7 mm holes at (53.5, 53.5), (114.5, 53.5), (53.5, 108.5), (114.5, 108.5) | [glonass_carrier.kicad_pcb](carrier/glonass_carrier.kicad_pcb) |
| RF module | 40 x 40 x 1.6 mm, face down on the carrier, its edge SMA (Amphenol 132289) pointing north at x 70 | 4 x M2 nylon standoffs, 7 mm with a 0.5 mm washer, at HM1 to HM4 (x 53.5 and 86.5, y 59.0 and 92.0); header J401 in the carrier's J3 | [ORDER_JLCPCB.md](carrier/fab_revD/ORDER_JLCPCB.md), [BOM.csv](carrier/BOM.csv) |
| Battery and e-paper top board | 68 x 62 x 1.6 mm, all parts on its underside. The 2.7" panel, 70.42 x 45.8 x 1.0 mm, is glued on top and is wider than the board | the carrier's four holes, on 12 mm standoffs (at H1 a round spacer of 3.8 mm or less, or none); socket J2 on the carrier's J6 | [SPEC.md](bms_display/SPEC.md) |
| LiPo cell | one cell, 2000 mAh or more, with a JST PH 2.0 lead to the top board's J3. **Not chosen yet** | its own tray | [ORDER_JLCPCB.md](bms_display/fab_revA/ORDER_JLCPCB.md) |
| Active antenna | two 80 x 80 mm boards back to back (patch, RO4350B, 1.52 mm, on top; LNA, FR4, 1.6 mm, below). Parts and a vertical SMA on the underside | 3 x M3 at three corners. The SMA is at the fourth | [antenna/README.md](antenna/README.md) |
| Antenna cable | 50 ohm coax, SMA. It carries the antenna's supply, 2.8 V | | [antenna/README.md](antenna/README.md) |

## 2. Receiver stack: heights and outline

| z (mm) | Level |
|---|---|
| -1.63 | carrier, bottom face. Parts below it reach -4.1 (the inductors) |
| 0 | carrier, top face. Its tallest parts: J6 and the JTAG header J2 at 8.54, the SWD header J5 at 4.4, the USB-C receptacles J1 and J4 at 3.3 |
| 3.2 to 11.1 | the RF module's SMA (axis at about 7.1). The module's face is at 7.5, its back at 9.1, its screw heads at about 10.7 |
| 12.04 | top board, underside, on 12 mm standoffs. J2 and J6 are then about 1 mm short of fully mated |
| 13.64 | top board, top face. M2.5 screw heads at the corners reach about 15.4 |
| about 15.6 | top of the panel (1 mm of foam tape and 1.0 mm of glass) |

With a 2 mm floor and 4 mm bosses under the carrier, the top of the panel is about 23.5 mm above the outside of the base. A
lid with a display window adds about 3 mm. The box is then **about 27 mm tall without the battery**.

**What sticks out past the 68 x 62 mm outline:**

| Side | Item | Reach | z |
|---|---|---|---|
| North (y 50) | the RF module's SMA barrel, x 66.8 to 73.2 | y 42.8, which is 7.2 mm | axis at about 7.1 |
| North | the top board's USB-C J1 (charging), x 92.5 to 100.5, opening north | y 49.0 | about 8.7 to 12.0 |
| North | the top board's battery connector J3, x 102.6 to 108.6 | y 49.7 | under the top board |
| North | the top board's charge LED D1, shining north, x about 57.4 to 60.6 | the edge | about 11 to 12 |
| East (x 118) | the carrier's USB-C J1 (y 62.0) and J4 (y 89.5) | x 119.0 | about 0 to 3.3 |
| East | the top board's power switch SW1, knob at y 96.5 | x 119.4 | about 10.5 to 12 |
| East | the panel's glass, and its flat cable, which wraps round the edge at y 66 to 90 to J4 underneath | glass to x 119.2, the cable's bend to about x 122.4 (Good Display asks for a bend 1.0 to 1.5 mm past the glass) | 12 to 16 |
| West (x 50) | the panel's glass | x 48.8 | 14.6 to 15.6 |
| South (y 112) | nothing: J2 and J6 stay inside | | |

The panel is 70.42 mm wide, so the space inside has to be about 73 mm in x, more than the board needs.

**With the top board fitted, these parts of the carrier are out of reach:**

* the JTAG header J2 (59.5, 98.7) and the SWD header J5 (91.0, 98.4);
* the buttons SW1, reset (77.5, 98.8), and SW2, PROGRAMN (83.4, 98.8);
* the LEDs DS1 and DS2 (104.8, 89 to 91).

The e-paper replaces the LED's blink codes. To debug, or to reset by hand, you have to lift the top board
([Service](#46-service)).

## 3. Recommended layout: two units and a cable

1. **The receiver unit**: carrier, RF module, top board and battery in one enclosure, with
   * a display window in the lid;
   * USB-C, the power switch and the charge LED on the walls;
   * an SMA bulkhead for the antenna.
2. **The antenna unit**: the two antenna boards under a radome, on a base, mounted where it sees the sky. The SMA comes out
   of the base.
3. **The coax** between them.

Why two:

* **The antenna needs an open sky, the display needs a reader.** The antenna also shouldn't sit right above switching
  supplies, the FPGA and the e-paper's booster.
* **The antenna is 80 mm wide.** On top of the receiver it would hide the display.
* **The cable costs nothing.** The antenna's amplifier has 38 dB of gain, so cable loss hardly matters ([section
  6](#6-cable)).

The alternatives are weaker:

* **One round unit**, antenna on top and receiver below. It has no display, and the receiver's noise sits right under the
  patch. It suits a fixed installation without a display only.
* **The antenna clipped onto the receiver's lid**, for carrying about. Make that an accessory: a bracket that holds the
  antenna unit beside or above the case on a short cable.

## 4. Receiver unit

### 4.1 Holding the boards

Everything screws into the base, and the lid comes off on its own.

1. **Bosses in the base**, at H1 to H4, at least 4 mm tall, with brass heat-set inserts (M2.5; M2 at H1, see below). The
   parts under the carrier reach 2.5 mm. Keep the bosses narrow enough for the parts near the corners: check against a STEP
   export of the carrier.
2. **The carrier on the bosses**, held by **M2.5 x 12 mm male-female hex standoffs** (5 mm across flats) that go through the
   carrier into the inserts. They clamp the carrier and carry the top board, in one part.
3. **The top board on the standoffs and J6 together**, held by M2.5 x 5 mm screws from the top.
4. **H1 is special.** The RF module's edge is 2.0 mm from this hole, so a 5 mm hex doesn't fit. Use an M2 screw through a
   round 12 mm spacer of 3.5 to 3.8 mm diameter into an M2 insert, or leave H1 out. Decide on a trial fit.
5. **The RF module** stays on its own 7 mm nylon standoffs with 0.5 mm washers. Shim them to the measured height of the
   connectors, and never exceed it: [first-article check 13](carrier/FIRST_ARTICLE.md).
6. **The lid** fastens to the base's walls with its own screws or snaps, never through the boards.

The top board's holes are unplated, and it has no copper within 3.3 mm of their centres on either face. Screw heads,
standoffs and washers of up to 6.6 mm therefore sit on bare laminate, and metal standoffs add no ground connection. J2 and J6
carry no load: they are about 1 mm short of fully mated by design.

### 4.2 The antenna connection

Don't let the cable twist the module's SMA. The module hangs on nylon standoffs and a 1.27 mm socket, and the SMA is held by
its solder joints.

* **Inside:** a right-angle SMA plug on the module, a short RG316 cable (10 to 15 cm), and an SMA bulkhead jack in the wall.
  The wall then takes the torque.
* **The north wall is stepped.** Around x 58 to 82 it is further out, to make room for the right-angle plug and the cable:
  the plug reaches to about y 38 from the end of the barrel at y 42.8 (an estimate: check the plug you choose). Elsewhere it
  stays near the board's edge, at about y 47.5, because the charging connector needs that.
* **The bulkhead** goes on the north or the west wall. Keep the cable away from the top board's boost converter (x 96 to 108,
  y 82 to 92) and the e-paper's booster (x 90 to 98, y 64 to 84).

### 4.3 Walls, ports and controls

| Wall | Feature |
|---|---|
| North | **Antenna:** the SMA bulkhead. **Charging USB-C:** an opening of about 13 x 7 mm centred near x 96.5, z 10.4, with the wall thinned or recessed so that a plug seats fully: the receptacle opens at y 49.0. **Charge LED:** a light pipe or a clear window at x 59, z about 11.5 |
| East | **The carrier's USB-C** J1 (y 62) and J4 (y 89.5): openings of about 13 x 7 mm, with the wall about 2.5 mm from the receptacles, or recessed. **The panel's cable:** at least 2 mm between the wall and the bend at y 66 to 90. **Power switch:** the knob ends 2 mm inside a wall at x 121.5, so it needs an extension or a local recess with a slot (y 92 to 101, z about 10.5 to 12). **On is towards the south**, the J2 end; the travel is 1.6 mm. The board's underside is marked ON and OFF; mark the wall the same way |
| West, south | plain, with vents if needed |
| Lid | **Display window** over the panel's active area, x 52.6 to 109.9 and y 62.3 to 100.5 (57.3 x 38.2 mm), with a bezel that covers the edge of the glass, the cable and the corner marks. **Panel:** a soft gasket, or a gap of 0.3 to 0.5 mm. The lid must not press on the panel, which is held only by foam tape |

### 4.4 Battery

Choose the cell first, and get the maker's drawing. Single-cell pouches of 2000 to 3000 mAh are typically 8 to 10 mm thick.

* **Under the carrier (recommended).** A tray in the base, with a shelf between the cell and the parts under the carrier, and
  an air gap for the converters' heat. It adds the cell's thickness plus about 3 mm to the height, and keeps the box small.
* **Beside the stack.** A side bay keeps the box flat and makes it longer.

Either way:

* hold the cell with foam, without clamping it, and keep sharp edges and screw tips away from it;
* run its lead up the inside wall to J3 at the top board's north edge, with strain relief;
* check the plug's polarity against the + and - marks beside J3 (+ is pin 1). The top board cuts off a reversed cell (Q4 to
  Q6), but nothing works until the plug is right.

### 4.5 Heat

The carrier dissipates about 1.3 to 2.1 W. While charging, the top board adds up to about 2 W in U1 and the boost converter.

In a closed printed box, expect the inside to be 10 to 20 °C above the room. That is an estimate: measure it. A cell should
charge only between 0 and 45 °C. The top board's sensor stops charging when the *board* is outside about 0 to 50 °C. So plan
for:

* vents high and low, on the walls away from the antenna cable;
* a cell away from the carrier's converters and from the charger (x 76 to 90, y 50 to 60);
* a temperature check while the receiver runs and charges.

### 4.6 Service

Lifting the top board gives access to JTAG, SWD, the buttons and the LEDs:

1. Take the lid off.
2. Remove the four screws.
3. Pull the top board straight up off J6. The panel's cable stays connected: fold the board over to the east, or unplug the
   cable at J4 first.

If reset or PROGRAMN are needed often, a later top board could bring them out. A hole above the carrier's buttons doesn't
work, because the panel covers them.

**Test points.** TP14 (VSYS) and TP15 (GND), bare 1.5 mm pads on the top strip of the top board (x 88 to 90, y 51 to 55), can
be reached with the lid off. TP1 to TP13 are on its underside: VBUS, VSYS, VBAT, BOOST_OUT, +5V_OUT, BOOST_EN, UV_SENSE, TS,
CC_SUM, EN1, EN2 and GND. The bezel may cover the top strip, which also carries the name, the battery warning and the
serial-number box.

### 4.7 Material and tolerances

* **Material:** PETG indoors, ASA outdoors.
* **Walls:** 2 to 2.5 mm, with 0.5 mm of clearance round the boards.
* **Inserts:** brass, heat-set, M2.5 and M2.
* **First print:** a frame with only the bosses and the port openings. Fit the boards to it.

## 5. Antenna unit

* **Holding the boards.** The base takes the three M3 corner screws of the two boards, longer than the M3 x 8 mm of the bare
  assembly, in inserts. Spacers keep the LNA board's underside clear.
* **Space underneath** for the LNA board's parts and for the SMA, which points straight down at the fourth corner, through a
  hole in the base.
* **The connector.** Either an SMA feed-through in the floor of the base (simple, and it can be replaced), or a short cable
  through a gland. Seal it with an O-ring.
* **The radome:**
  * ASA or polycarbonate, about 2 mm, with an air gap over the patch;
  * it lowers the antenna's frequency a little, so do the final tuning with the radome fitted
    ([antenna/README.md](antenna/README.md));
  * no metal, no metallic paint and no screws over the patch.
* **Mounting.** Screws through the base on a flat surface, magnets for a steel roof or a vehicle, or a clamp for a 25 to 40
  mm mast. The 80 mm board is the ground plane. A larger metal surface below it helps. Mount it level, away from walls that
  hide the low sky.
* **Outdoors:** IP65 or better, a gasket between radome and base, a breather or a drain against condensation, a boot or
  self-amalgamating tape on the SMA, and a drip loop in the cable. On a mast, add a grounded surge arrestor for GNSS where
  the cable enters the building. It has to pass the 2.8 V.

## 6. Cable

* **Connectors:** SMA plug to SMA plug. The antenna and the receiver both have jacks. Any adapter has to pass DC.
* **Loss** hardly matters. Behind 38 dB of gain, even 10 dB of cable loss adds only thousandths of a dB to the receiver's
  noise figure. Choose the cable for handling:
  * up to 3 to 5 m: RG316 or RG174, roughly 1 dB/m at 1.6 GHz;
  * long fixed runs: LMR-200 or similar, roughly 0.3 dB/m.
* **Routing:** strain relief at both ends. Keep the cable away from the corner with the e-paper's booster and the boost
  converter.

## 7. Assembly order of the receiver unit

1. **RF module on the carrier.** Standoffs and washers, J401 into J3 by hand, shimmed to the measured gap.
2. **Antenna cable inside.** Fit the right-angle plug to the module's SMA now. There is no room once the top board is on.
3. **Into the base.** Put the carrier on the bosses, and screw in the 12 mm standoffs (H2 to H4) and the spacer at H1.
4. **Top board.** Glue the panel on first: foam tape inside the corner marks, then its cable round the east edge into J4,
   bent 1.0 to 1.5 mm past the glass and not at it. Then fit the board onto J6 and the standoffs, and screw it down.
5. **Bulkhead.** Fit it to the wall and connect the cable.
6. **Battery.** Check the polarity, plug it into J3, and route the lead.
7. **Lid.** Check the window, the switch and the USB-C openings with real plugs.

## 8. Settle these first

1. **The use:** portable (battery, short antenna cable, magnet), fixed (mast, long cable), or both?
2. **The place:** indoors only, or outdoors too? Outdoors the receiver unit also needs a sealed lid and glands.
3. **The battery:** capacity and exact cell, and with it the tray.
4. **H1:** a narrow spacer with an M2 screw, or three fixing points.
5. **The antenna's mounting** and the cable's length.
6. **The material:** printed, or a bought enclosure machined to suit.

## 9. What the design needs

* **3D models.**
  * Carrier: `kicad-cli pcb export step --subst-models hardware/carrier/glonass_carrier.kicad_pcb`.
  * RF module and antenna boards: the same command on their board files. Look for missing bodies in the log.
  * Top board: `hardware/bms_display/tools/make_fab.py` writes `fab_revA/drawings/glonass_bms.step`. All its parts have
    bodies, some of them plain boxes.
  * Still to draw: the panel and its cable, the cell, the plugs, and the right-angle SMA plug with its cable.
* **Measurements on real parts:**
  * the height of the SMA's flange above the module's back (1.98 mm in the model);
  * how far J2 and J6 engage with 12 mm standoffs;
  * how far the panel's cable reaches past the east edge;
  * the travel of the switch;
  * the plugs of the USB-C cables you will use.
* **A scripted interference check** of the boards' models against the enclosure's, repeated after every change.

## 10. Risks to watch

* **The module's SMA:** its flange is 0.96 mm under the top board (calculated, to be measured), and it mustn't take torque.
* **The panel and its cable** overhang the board. The enclosure mustn't pinch them.
* **J2 and J6 are only partly mated,** so the standoffs have to carry everything.
* **H1,** the corner next to the RF module.
* **Heat** while charging in a closed box.

## See also

* [PARTS_TO_BUY.md](PARTS_TO_BUY.md): standoffs, screws, cables and the battery
* [Battery and display board](../docs/hardware/top-board.md) and [antenna](../docs/hardware/antenna.md): the product pages
* [carrier/FIRST_ARTICLE.md](carrier/FIRST_ARTICLE.md): how to fit the RF module
