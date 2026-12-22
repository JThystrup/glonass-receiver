# Battery and display board: the design

How the top board is built and why: mechanics, display, power, the pins it uses on the carrier, parts, radio noise and
firmware.

**Status: Not yet tested** from a cell. The first board sits on the first carrier and its panel works (**Verified on
hardware**). Everything about the charger, the boost converter, the protection and the fuel gauge comes from the design
files, the data sheets and a circuit simulation.

Reference designators are this board's own. The carrier's are written "carrier J1". Positions are in the carrier's
coordinates, in mm (x 50 to 118, y 50 to 112, y pointing down).

## 1. Mechanics

| Item | Value |
|---|---|
| Outline | 68 x 62 mm with 2 mm corner radii, the same as the carrier |
| Mounting | 4 x M2.5 (2.7 mm holes) at the carrier's H1 to H4: (53.5, 53.5), (114.5, 53.5), (53.5, 108.5), (114.5, 108.5). There is no copper within 3.3 mm of a hole's centre on either outer layer, so a screw head, a washer of up to 6.6 mm or a standoff sits on bare laminate |
| Standoffs | M2.5 x 12 mm, 5 mm hexagon, at H2 to H4. **H1 takes a round spacer of 3.8 mm or less across,** with an M2 screw through the 2.7 mm hole, or nothing. It is 2.0 mm from the RF module's edge, so a 5 mm hexagon hits the module |
| Carrier connector | Carrier J6 is a Würth 61304021121: 2 x 20 pins, 2.54 mm, with 6 mm mating pins. Pin 1 is at (59.87, 109.5) |
| Mating part | J2 is a BOOMELE 2.54-2*20P (C5124634): 2 x 20 socket, 8.5 mm high, on the underside. Its pad n sits on carrier J6 pin n. The holes are 1.1 mm, as in JLCPCB's footprint for the part (J3: 0.85 mm, for the same reason) |
| Stack height | 12.04 mm from the carrier's top face to this board's underside. Fully mated, the connectors would give 11.04 mm. So the pins stop about 1 mm short, with about 5 mm of their 6 mm engaged, and the standoffs carry the load |
| RF module below | x 50 to 90, y 55.5 to 95.5. Its back is 9.1 mm up (7 mm standoff, 0.5 mm washer, 1.6 mm board), which leaves 2.94 mm under this board. Only parts up to 1.0 mm high are placed there. The module's four M2 screw heads reach about 10.7 mm, and no part is within 2.2 mm of them |
| RF module's SMA | Its flange covers x 65.2 to 74.8, y 53.6 to 60.3, and ends 11.08 mm above the carrier. The barrel runs on to y 42.8. The bare board clears the flange by 0.96 mm, and no part is in x 64 to 76, y 50 to 61. The height comes from the 3D model: measure a real module |
| Panel | GDEY027T91, 70.42 x 45.8 x 1.0 mm, held on the top side with foam tape at x 48.79 to 119.21, y 58.5 to 104.3. That is 1.2 mm past each side of the board. The silkscreen marks its corners |
| Panel's cable (FPC) | 24 mm long, with a dog-leg. A 14.4 mm neck leaves the glass at y 75.6 to 90.0, a 24 mm wide middle part spans y 66.0 to 90.0, and only the 12.5 mm tip (y 66.04 to 78.54) plugs into J4. The cable wraps round the right edge. The wide part lies on the underside back to about x 110, and the tip runs on into J4, whose entry is at x 106.35. Two keep-outs (`FPC_TIP`, `FPC_WIDE`) hold the space |
| Top side | Flat under the panel: no part, and no pin of a through-hole part. Those come up only along the top edge (J1's legs and J3, y below 58) and the bottom edge (J2, y above 105). The strip above the panel has the name, the battery warning, + and - beside J3, and two bare probe pads, TP14 (VSYS) and TP15 (GND) |
| Power switch | SW1 (MSK12C02) on the right edge, its knob outside the board. With the knob toward pin 3 the slider joins pins 3 and 2, so **on is toward the J2 end**. ON and OFF are printed on the underside |
| Test points | TP1 to TP13: 1.0 mm bare pads on the underside over the module, each labelled with its net, for work on the bench before stacking |

All surface-mount parts are on the underside, so the board is assembled from one side. J1's legs, J2 and J3 are on the
underside too, and soldered from the top.

**The board has no window for debugging.** The panel has to sit between the two rows of screws, and there it covers the
carrier's JTAG and SWD headers, its two buttons and its LEDs. To reach them, take the board off (four screws).

## 2. Display

The panel is a Good Display GDEY027T91: 264 x 176 pixels, SSD1680 controller, 4-wire SPI (BS1 is tied low), 2.2 to 3.7 V. It
needs a booster for its gate and source voltages, which is Good Display's reference circuit:

* **Switch and sense:** L2 47 uH, Q3 Si1308EDL with a 1 Mohm gate pull-down (R23), and a 2.2 ohm sense resistor (R24).
* **Diodes:** D2, D3 and D4, MBR0530.
* **Capacitors:** C12 and C14, 4.7 uF 25 V. Eight of 1 uF 50 V, at VSH1, VSH2, VDD, VCI, VSL, VGL, VGH and VCOM.

The panel and the booster run from the carrier's +3V3_DIG. They power up with the carrier and can never feed it backwards.

**J4 has contacts on both faces** (BXCONN FC-05B24P21H20, C23398820). The panel's own contacts are on its viewing side. After
the cable has wrapped round the edge they face away from the board, and a connector with bottom contacts only, such as the
Hirose FH12-24S-0.5SH, wouldn't reach them. Pad n of J4 sits where contact n of the cable lands: pin 24 at y 66.54, pin 1 at
y 78.04.

## 3. Power

```
USB-C J1 (5.1k Rd; D5, U7 for ESD) -> U1 BQ24074, power path -> VSYS 3.0 to 4.4 V -> U5 TPS61023 boost, 4.85 V
    -> U6 LM66100 ideal diode -> +5V_OUT -> FB1, C26 filter -> J2 pin 2 (+5V_SW)

J3 (one cell)   + lead -> Q4 AO3401A, reverse-polarity switch driven by Q5 and Q6 -> VBAT -> U1; U4 MAX17048 gauge
                - lead -> Q2 FS8205A with U2 DW01A, protection -> GND
```

### USB-C input

* **Protection against static.** D5, an SMF15A (15 V standoff, 24.4 V clamping at 8.2 A), sits from VBUS to ground right at
  J1. A 15 V part leaves a wrong adapter alone, where a 5 or 6 V part would try to clamp it. U7, a TPD2E2U06 (5.5 V, 1.5 pF),
  protects CC1 and CC2.
* **Keep VBUS below about 9.5 V,** although U1 itself takes 28 V. R5 and R6 (100k) pull EN1 and EN2 up to VBUS. Against U1's
  internal 285k pull-downs, those pins pass their absolute maximum of 7 V when VBUS passes 9.5 V. 220k would move that to
  about 12 V. A USB-C source gives 5 V unless a device asks for more, and this board never asks.
* **How much current the source offers.** R3 and R4 (100k) average CC1 and CC2, and R27 (3.3M from VSYS) adds a small offset.
  C2 (10 nF) filters the 50 kohm node at U3's input.
  * U3B, half of a TLV6700 with a 400 mV reference, pulls EN1 low when the active CC line is above about 0.68 V. That means a
    1.5 A or 3 A source: the default source gives at most 0.61 V, the 1.5 A one at least 0.70 V.
  * Q1 inverts EN1 onto EN2, and the charger then uses its 1.34 A limit.
  * A default source (any A-to-C cable, a laptop's port) leaves EN1 high: 500 mA, with a 4.5 V input-voltage limit.

### Charger

U1 is a BQ24074RGTR with a power path. USB feeds the carrier first, the cell gets what is left, and the cell helps out when
the load exceeds the input limit.

* **VSYS** never exceeds 4.4 V. The boost converter always has 3.0 to 4.4 V at its input, so a plain boost is enough.
* **Input limit:** 1610 / R7 = 1.34 A with 1.2k, 1.43 A at most. 1.1k would give up to 1.56 A, more than a 1.5 A source
  allows.
* **Charge current:** 890 / R8 = 1.0 A with 887 ohm. For a cell under 2000 mAh, use a larger R8: 1.27k gives 0.7 A.
* **Heat:** U1 dissipates up to about 2 W at full input. In a warm case it lowers the charge current by itself, at 125 °C on
  the chip. That is safe.
* **Temperature:** R9, a 10k NTC on the board away from U1 and the converters, allows charging only between about 0 and 50
  °C. It protects a cold cell outdoors. It reads the board's temperature, not the cell's.
* **Timers:** R26 (71.5k) sets 9.5 h for the fast charge and 57 min for the precharge. Charging ends at 10 % of the charge
  current.
* **Charge LED:** D1 runs from VSYS, not from VBUS, because U1's CHG pin takes only 7 V and VBUS rings when a cable is
  plugged in.

### Cell protection

U2 (DW01A) and Q2 (FS8205A) sit in the cell's minus lead: 4.30 V over-charge, 2.50 V over-discharge, 150 mV over-current. The
board's ground is the side of Q2 away from the cell.

U2 senses the current as the voltage across Q2. Its VSS pin therefore has a track of its own to Q2 pin 1, which carries no
cell current. Tapped at J3 pin 2 instead, it would also see the 2.2 mohm of the track from J3 to Q2, about 5 % of the
threshold.

### Reverse-polarity protection

Q4, a P-channel AO3401A, sits in the + lead: drain at J3 pin 1, source at VBAT.

* **Normally on.** R29 (1k) holds Q4's gate at the cell's minus, so Q4 conducts both ways, for charging and discharging. It
  is about 60 mohm: 50 mV and 40 mW at 0.8 A.
* **Off when the cell is reversed.** Q6 (Si1308EDL) watches the connector: its source is at J3 pin 1, its gate at pin 2
  through R31 (1k). A reversed cell turns Q6 on (threshold 1.5 V at most). Q6 pulls Q5's gate down through R32 (10k), Q5 ties
  Q4's gate to its source, and Q4 turns off. Its body diode then blocks the reversed cell. R30 (1M) holds Q5 off otherwise.
* **Why three transistors.** The usual circuit is one P-channel MOSFET with its gate at ground. Here the charger holds VBAT
  at 4.2 V whenever USB is in. That would turn such a MOSFET on, and it would carry the charger's current and the reversed
  cell's together. Q6 sees only the cell's own two pins, so nothing on the board can turn Q4 on against a reversed cell.
* **J3 is live with USB in and no cell.** Q4 is on by default. That lets the charger wake a pack whose own protection has
  tripped.

**A reversed pack plugged into that live connector** is the hard case. It can happen with USB in and no cell, or in a quick
swap of packs. For about a microsecond Q4 is still on, and C3 and C4 discharge into the pack. Then Q6 turns on, and Q5 turns
Q4 off.

* **R29 has to be small.** At 1k, Q4's gate stays at the cell's minus while its source and drain swing. With 1M, the gate
  follows the source and Q4 stays on. In simulation VBAT then sits at -0.8 to -1.5 V for 20 to 670 us, with 1 to 15 A through
  U1's substrate diode (U1 and U4 are rated to -0.3 V). Or Q4 breaks down, and Q5's gate sees -35 V.
* **R32** keeps a fast negative spike at J3 pin 1 off Q5's gate.
* **What the simulation says** (ngspice, with simple MOSFET models built from the data sheets), for cells of 3.0 to 4.2 V and
  0.03 to 1 ohm, leads of 30 to 300 nH, and the corners of the thresholds: VBAT stays above -0.3 V, nothing breaks down, Q5's
  gate-source voltage reaches -8.3 V at worst (rated +/-12 V), and a correct cell behaves as before.
* **What is left open:** the pulse through Q4 peaks at 6 to 36 A and stays above 20 A for about a microsecond. The AO3401A is
  rated for 27 A in repeated pulses, and its data sheet says nothing about a single pulse this short. This is **Simulation
  only**. Step 7 of the [first power-up](fab_revA/ORDER_JLCPCB.md#first-power-up) is the test that proves it.

> **Warning:** Don't plug a bare cell in backwards. A reversed cell below about 1.5 V isn't detected. If it is a dead cell
> without its own protection and USB is in, the charger charges it the wrong way round: at about 100 mA until the 57 min
> timer ends, and at 1 A if the pin passes 3 V. A pack with its own protection blocks that current.

The circuit adds no standby current. R29 draws about 4 mA, from the charger, only while a reversed pack is plugged in with
USB in.

### Fuel gauge

U4 is a MAX17048 on VBAT, at I2C address `0x36`. The STM32 reads it in software (PB6 clock, PB11 data), because no hardware
I2C pair reaches J6. The pull-ups go to +3V3_DIG, which is off when the carrier is off, so nothing is fed backwards.

* **ALRT** goes to PA3 through R28 (1k). The firmware for the separate e-paper breakout drives PA3 as an output, and the 1k
  limits the conflict to 3 mA.
* **The gauge measures behind Q2 and Q4.** It reads about 80 to 100 mV low at 0.8 A of load, and as much too high while
  charging.

### Switch and low-battery cut-off

SW1 connects EN_RAIL to VSYS (on) or to ground (off). U3A, the other half of the TLV6700, releases the boost converter's
enable above 3.59 V on VSYS, and pulls it low below 3.17 V (R17 392k, R18 49.9k, R19 3.3M).

* **Tolerances** put the starting point between about 3.48 and 3.70 V.
* **At the cell** the figures are higher under load. The FS8205A, Q4, U1's switch and the tracks are about 0.2 ohm together.
  At full load, 0.75 to 1 A, the cell is cut off at about 3.3 V.
* **After a cut-off** the rested cell (3.3 to 3.4 V) stays below the starting point. The board stays off until the cell is
  charged or USB is plugged in.
* **Switch SW1 off after a cut-off.** Left on, the board draws about 60 uA and drains the cell to the DW01A's 2.5 V within
  weeks.
* **Off is off:** the TPS61023 disconnects its output from its input. Charging works with SW1 off.

### Boost converter, ideal diode and filter

* **U5, a TPS61023** (1 MHz), makes 4.85 V: 0.595 V x (1 + 715k / 100k), from R21 and R22.
  * L1 is 1 uH (4.78 A saturation). C9 (10 uF) is at U5's input, and C25 (10 uF) at L1's: it keeps the inductor's ripple
    current, about 0.9 A peak to peak, off the long VSYS track. C10 and C11 are 22 uF each.
  * C24 (220 pF) across R21 puts the feed-forward zero at 1 kHz. TI asks for that above 40 uF of output capacitance, which
    the carrier's capacitors add up to.
* **U6, an LM66100** (79 mohm), lets current out and not back in. The TPS61023 needs it: when its output is pulled above 101
  % of the setpoint, it turns its high-side switch fully on. A PC on carrier J1 could then push current back through L1 into
  VSYS and the cell. U6 lets at most 0.5 to 1 A flow back, for microseconds.
* **FB1 and C26** (220 ohm at 100 MHz, 10 uF) sit at J2 pin 2 and keep the switching edges off the carrier's 5 V. The drop is
  below 25 mV at 0.5 A.

**Standby with SW1 off** is tens of uA: DW01A 3 uA, MAX17048 3 to 23 uA, TLV6700 5.5 uA, R27 1.2 uA, and the charger's
leakage.

### Load and battery life

The [carrier's power budget](../DESIGN.md#carrier-power-tree-and-vbus-budget) has 289 mA at 5 V for its converters and up to
130 mA for its USB chip. These are estimates. Measure the board.

* **On battery:** about 1.3 to 2.1 W, or 0.4 to 0.6 A from the cell at 3.7 V. That gives roughly 3 to 5 h from 2000 mAh, and
  5 to 7 h from 3000 mAh.
* **On a 1.5 A or 3 A source:** it runs the carrier and charges at the same time.
* **On a default source (500 mA):** at the highest load the cell gets nothing and slowly discharges. At the typical 1.3 W,
  about 0.15 A is left for charging. Switch SW1 off to charge from such a source.

### What the carrier does with 5 V on J6

Carrier J6 pin 2 (+5V_SW) is behind the carrier's USB load switch Q1.

* **On battery,** the 5 V reaches the carrier's USB side through Q1's body diode. The FT2232H is then powered from about 4.4
  V, which costs battery, and carrier J1's VBUS pin is live. Don't leave carrier J1 plugged into a computer that is switched
  off.
* **With a PC on carrier J1 and SW1 on,** Q1 conducts both ways once the FT2232H has enumerated, and the PC's 5 V meets the
  4.85 V from here. The PC normally wins, and U6 blocks. A weak port below about 4.8 V gets current from this board. The
  safest is to keep SW1 off while carrier J1 is in use.
* **A USB power cycle no longer resets the carrier.** With SW1 on, this board keeps it running when the host switches VBUS
  off. That matters, because a power cycle is the last resort when the MAX2769B comes up in a bad state
  ([troubleshooting](../../docs/troubleshooting.md)). Switch SW1 off for it.
* **For a later carrier:** an ideal diode in front of Q1's drain would make J6 pin 2 a proper input.

## 4. Pins used on the carrier's J6

| J6 pin | Carrier net | Use here |
|---|---|---|
| 1, 27 | +3V3_DIG | panel, booster, pull-ups |
| 2 | +5V_SW | 4.85 V from U5, through U6 |
| 11, 21, 28, 37, 39 | GND | ground |
| 29 | EXP_PA0 | panel CS# (R25, 100k pull-up) |
| 30 | EXP_PA1 | panel D/C# |
| 31 | EXP_PA2 | panel SDA (USART2_TX, synchronous) |
| 34 | EXP_PB5 | panel SCL (USART2_CK) |
| 36 | EXP_PB7 | panel RES# |
| 38 | EXP_PB10 | panel BUSY (high = busy) |
| 32 | EXP_PA3 | gauge ALRT# (through R28, 1k) |
| 33 | EXP_PB4 | PGOOD# (low = USB power present) |
| 35 | EXP_PB6 | gauge SCL |
| 40 | EXP_PB11 | gauge SDA |
| 3 to 10, 12 to 20, 22 to 26 | FPGA lines | not connected |

The six panel lines are those of the separate e-paper breakout in the [status display
guide](../../docs/guides/status-display.md).

## 5. Parts

| Function | Part | LCSC |
|---|---|---|
| Charger and power path | TI BQ24074RGTR, VQFN-16 | C54313 |
| Boost converter | TI TPS61023DRLR, SOT-563 | C919459 |
| Ideal diode | TI LM66100DCKR, SC-70-6 | C2869734 |
| Comparator pair, 400 mV reference | TI TLV6700DDCR, TSOT-23-6 | C2868382 |
| Fuel gauge | ADI MAX17048G+T10, DFN-8 | C2682616 |
| Cell protection | DW01A (PUOLOP) and FS8205A (FUXINSEMI), SOT-23-6 | C351410, C908265 |
| Reverse-polarity switch Q4, its gate switch Q5 | Alpha & Omega AO3401A, SOT-23 | C15127 |
| Reversed-cell detector Q6, booster switch Q3 | Vishay SI1308EDL-T1-GE3, SOT-323 | C469327 |
| EN2 inverter Q1 | 2N7002KW, SOT-323: low enough to sit over the RF module | C504047 |
| Temperature sensor | Murata NCP15XH103F03RC, 10k NTC, 0402 | C77131 |
| Booster diodes | onsemi MBR0530T1G | C82046 |
| Inductors, shielded | cjiang FNR4020S1R0MT (1 uH), FNR4030S470MT (47 uH) | C167822, C167888 |
| VBUS protection | Littelfuse SMF15A, SOD-123FL | C151294 |
| CC protection | TI TPD2E2U06DRLR, SOT-553 | C1972959 |
| 5 V filter bead | Murata BLM18KG221SN1D, 0603 | C88980 |
| Panel connector | BXCONN FC-05B24P21H20, 24 pins, contacts on both faces | C23398820 |
| USB-C | HRO TYPE-C-31-M-12, as on the carrier | C165948 |
| Battery connector | JST S2B-PH-K-S(LF)(SN), through-hole, right angle | C173752 |
| Carrier socket | BOOMELE 2.54-2*20P, 8.5 mm | C5124634 |
| Power switch | SHOU HAN MSK12C02 | C431540 |
| Charge LED | Lite-On LTST-S270KRKT, side-looking red | C125114 |

[kicad/glonass_bms_bom.csv](kicad/glonass_bms_bom.csv) has every part with its LCSC number and its purpose. Two choices to
keep when you substitute parts:

* **C3 and C4** are 22 uF, 6.3 V, 0603 (C59461). About 8 uF is left of each at 4.4 V. The BQ24074 asks for 4.7 to 47 uF, and
  only 0603 parts and smaller fit over the RF module.
* **J3** is the through-hole JST part because the surface-mount one (S2B-PH-SM4-TB) wasn't available at JLCPCB.

## 6. Radio noise

The boost converter (1 MHz, always running) and the ideal diode are on the right-hand side. From the RF module's edge (x 90)
to the nearest pad it is 4.3 mm to C25, 5.9 mm to C23, 6.5 mm to L1 and 13.3 mm to U5.

* **Return paths.** Every part is on B.Cu, which faces the module. In2.Cu, 0.21 mm above, is solid ground, so the converter's
  loop and every signal on the underside has its return right next to it.
* **Stitching.** Over 30 ground vias above the module tie the four ground layers together. Without them the planes could
  resonate between 1 and 2 GHz.
* **No shield.** Nothing shields the module from the parts themselves. Any switching frequency below about 8 MHz has
  harmonics inside the band, 1597.5 to 1605.9 MHz, so only a measurement tells.
* **The panel's booster** (x 90 to 100) switches only while the panel refreshes, and its switch node runs on B.Cu only.

Step 9 of the [first power-up](fab_revA/ORDER_JLCPCB.md#first-power-up) measures it: the satellites' C/N0 with the board and
without it. **Not yet tested.**

## 7. Firmware

Build the STM32's firmware for this board with `BMS=1` ([firmware/stm32](../../firmware/stm32/README.md)). It differs from
the build for the separate e-paper breakout:

* **PA3 is an input,** the gauge's alert. Never run the breakout's build with this board fitted: it drives PA3 as an output.
* **The panel** has an SSD1680 driver on the same USART2 lines. BUSY is high while the controller works, with a pull-up, so a
  missing panel times out. **Verified on hardware.**
* **The gauge** is read once a second: cell voltage, charge and rate. **Not yet tested** with a cell.
* **PGOOD#** on PB4 is polled. PB4 and PB6 need the STM32's USB-C pull-downs switched off first after a reset, which the
  start-up code does.
* **BATTERY LOW** appears below 3.45 V, before the hardware cuts off. The e-paper keeps that picture afterwards. **Not yet
  tested.**

## See also

* [Battery and display board](../../docs/hardware/top-board.md): the product page
* [fab_revA/ORDER_JLCPCB.md](fab_revA/ORDER_JLCPCB.md): ordering and the first power-up
* [MECHANICAL_PLAN.md](../MECHANICAL_PLAN.md): the stack in an enclosure
