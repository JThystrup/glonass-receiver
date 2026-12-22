# Battery and display board, rev A

A board that stacks on the carrier, runs it from one LiPo cell with USB-C charging, and carries a 2.7" e-paper display.

**Status: Not yet tested** from a cell. The first board is built and sits on the first carrier, where the STM32
updates its panel without a fault and the picture reads the right way up
([the record](../../firmware/stm32/README.md#battery--e-paper-top-board-bms1)). Its
charger, boost and fuel gauge have not run from a cell yet: everything else on this page comes from the design files,
the parts' data sheets and a circuit simulation, not from a measurement. ([Status](../STATUS.md))

![3D render of the board's display side, without the panel](../img/top-board-render-top.png)

![3D render of the board's underside, where every part sits](../img/top-board-render-bottom.png)

*3D renders made from the design files, not photographs. The first shows the display side without the panel, which
covers most of it. The second shows the underside as seen from below, so left and right are swapped.*

## Overview

The [carrier](carrier.md) normally takes its power from a PC on its USB port. This board lets it run on its own:

* **Battery.** One LiPo cell (lithium-polymer, the flat rechargeable kind) plugs into J3. A boost converter, a
  switching regulator that raises a voltage, turns the cell's voltage into 4.85 V for the carrier.
* **Charger.** USB-C connector J1 charges the cell at 1.0 A and can run the carrier at the same time.
* **Display.** A 2.7" e-paper panel is glued to the top side. E-paper keeps its picture without power, like the page
  of an e-reader. The panel is wired to the carrier's STM32.
* **Fuel gauge.** A chip that estimates how full the cell is, also wired to the STM32.

The board has the carrier's 68 x 62 mm outline and stands on its four corner holes, on 12 mm standoffs, with the RF
module between the two boards. Its 2 x 20 socket J2 plugs onto the carrier's expansion header J6. Every part is on the
underside, so the top is flat for the panel, which is 70.42 mm wide and overhangs the board by 1.2 mm on each side.
The battery does not fit between the boards: it sits off the board, and its lead plugs into J3 at the top edge.

Both boards number their parts from 1. On this page J1, J2 and SW1 are this board's, and the carrier's are written
"carrier J1". Other terms: [glossary](../glossary.md).

> **Note:** The board covers the carrier's JTAG and SWD headers, its two buttons and its LEDs. To program the carrier
> or press a button, take the board off.

## Tech specs

| Item | Value |
|---|---|
| Board | 68 x 62 mm, 4 layers, 1.6 mm. Four M2.5 holes on the carrier's pattern. Every part on the underside. |
| Stack | 12.04 mm from the carrier's top face to this board's underside. J2 then sits 1.0 mm short of fully mated, with about 5 mm of the carrier's 6 mm pins engaged: the standoffs carry the load. |
| Battery | One LiPo cell (1S) on J3, a 2-pin JST PH connector. **Pin 1 is +.** Use a protected pack of 2000 mAh or more. |
| Charging | BQ24074 charger from USB-C J1. 1.0 A, set by resistor R8. Only while the board is between about 0 and 50 °C. Safety timers: 9.5 h, and 57 min for the slow first stage of an empty cell. |
| USB input | 5 V. Up to 1.34 A from a USB-C source that offers 1.5 A or 3 A, which the board reads from USB-C's two CC lines. 500 mA from any other source. Keep it below about 9.5 V. |
| Output to the carrier | 4.85 V from a TPS61023 boost converter (1 MHz), through an LM66100 ideal diode (a one-way switch) and a filter, into J6 pin 2: about 4.8 V at the pin. |
| Runtime | An estimate, not a measurement: roughly 3 to 5 h from 2000 mAh and 5 to 7 h from 3000 mAh, for a carrier that takes 1.3 to 2.1 W. |
| Low-battery cut-off | The 5 V output starts above 3.59 V and stops below 3.17 V, measured behind the charger. Under full load that is about 3.3 V at the cell. |
| Cell protection | DW01A with an FS8205A switch: over-charge at 4.30 V, over-discharge at 2.50 V, over-current. |
| Reverse polarity | Three transistors (Q4 to Q6) disconnect a cell that is plugged in backwards. Limits: [Battery safety](#battery-safety). |
| Static (ESD) protection | An SMF15A diode (15 V) on the USB input and a TPD2E2U06 on the two CC lines. |
| Fuel gauge | MAX17048 on the cell, I2C address `0x36`. |
| Display | Good Display GDEY027T91: 2.7", 264 x 176 pixels, SSD1680 controller, 4-wire SPI. It runs from the carrier's 3.3 V. |
| Switch | SW1, a slide switch on the right edge: the 5 V output on or off. Charging works in both positions. |
| Indicator | D1, a red LED at the top edge: lit while the cell charges. |
| Standby | Tens of uA from the cell with SW1 off. |

## Connectors

![The board from the display side: J1 to J4, SW1, D1, the test points and the panel](../img/top-board-connectors.svg)

| Ref | What | Notes |
|---|---|---|
| J1 | USB-C, charging input | Top edge. Power only: its data pins are not connected. |
| J2 | 2 x 20 socket, 2.54 mm | Underside, bottom edge. Pin n mates with pin n of the carrier's J6. |
| J3 | Battery, JST PH, 2 pins | Top edge. Pin 1 is +, as on Adafruit's Feather boards. `+` and `-` are printed beside it on the top side. |
| J4 | Panel connector, 24 pins, 0.5 mm | Underside. The panel's FPC (its flat flexible cable) folds round the right edge into it. Bend it 1.0 to 1.5 mm from the glass, not at the glass edge. |
| SW1 | Power switch | Right edge. On = knob toward the J2 end. ON and OFF are printed on the underside. |
| D1 | Charge LED | Top edge, shining sideways out of the board. |
| TP14, TP15 | Probe pads: VSYS, the charger's output, and GND | Top side, above the panel: the only two you can reach once the board is stacked. |
| TP1 to TP13 | Bench test points | Underside, each labelled with its signal. For the first power-up, before the board is stacked. |

J2 uses these pins of the carrier's [J6](carrier.md#connectors-and-test-points):

| J6 pins | Carrier signal | Use on this board |
|---|---|---|
| 2 | +5V_SW | 4.85 V **out** to the carrier |
| 1, 27 | +3V3_DIG | 3.3 V in, for the panel, its voltage booster and the pull-up resistors |
| 11, 21, 28, 37, 39 | GND | Ground |
| 29, 30, 31, 34, 36, 38 | STM32 PA0, PA1, PA2, PB5, PB7, PB10 | Panel: chip select, data/command, data, clock, reset, busy |
| 35, 40 | STM32 PB6, PB11 | Fuel gauge: I2C clock and data |
| 32 | STM32 PA3 | Fuel gauge alert, through 1 kohm |
| 33 | STM32 PB4 | Low while USB power is present on J1 |
| 3 to 10, 12 to 20, 22 to 26 | FPGA balls | Not connected |

The six panel lines are the STM32 pins that the [status display guide](../guides/status-display.md) uses for its
breakout, so the firmware's way of sending bytes to a panel carries over. The panel itself has its own driver in the
firmware's `BMS=1` build.

## Power

```text
USB-C J1 --> charger with power path --> VSYS --> boost --> ideal diode --> filter --> J6 pin 2 --> carrier
                    (BQ24074)         3.0-4.4 V   4.85 V     (LM66100)
                        ^
                        v
battery J3 <--> reverse-polarity switch, cell protection, fuel gauge
```

*Power path* means that the charger feeds the carrier first, gives the cell what is left, and lets the cell help when
the load needs more than the USB source allows. The *ideal diode* is a switch that passes current one way only, with
far less loss than a diode: it stops a PC on carrier J1 from pushing current back into the boost converter and the cell.

| You have | What happens |
|---|---|
| USB only | VSYS sits at about 4.4 V and, with SW1 on, the carrier runs. Use a source that offers 1.5 A or 3 A: on a 500 mA source a heavy load can pull VSYS down until the cut-off trips, over and over. |
| Battery only | The 5 V output starts only when VSYS is above about 3.59 V (3.48 to 3.70 V with part tolerances) and runs down to 3.17 V. After a cut-off it stays off until the cell is charged or USB is plugged in. |
| Both | A 1.5 A or 3 A USB-C source runs the carrier and charges the cell. A 500 mA source, which is what any USB-A to USB-C cable gives, is not enough for both: at the carrier's highest load the cell gets nothing and slowly discharges, and at its typical 1.3 W about 0.15 A is left for charging. To charge from one, switch SW1 off. |

**SW1 is the carrier's power switch.** J6 pin 2 feeds the carrier's regulators directly, behind the switch that
normally waits for a PC on carrier J1. With SW1 on, the carrier runs whenever USB is in or the cell is above the
cut-off. With SW1 off, the boost converter disconnects its output, and the cell still charges.

* **Use a 5 V source.** Above about 9.5 V on J1, two pins of the charger pass their limit. A USB-C source gives 5 V
  unless a device asks for more, and this board never asks.
* **Keep SW1 off while carrier J1 is plugged into a PC.** With both on, the PC's 5 V and this board's 4.85 V share a
  rail. The PC normally wins and the ideal diode blocks. A weak port below about 4.8 V gets current pushed into it.
* **On battery, carrier J1 is live.** About 4.4 V leaks back to its VBUS pin, and the carrier's USB chip is powered,
  which costs battery. Don't leave carrier J1 plugged into a switched-off computer.
* **A USB power cycle no longer resets the carrier.** With SW1 on, this board keeps it powered when the PC's port
  switches off. To power-cycle the carrier, switch SW1 off too.
* **After a low-battery cut-off, switch SW1 off.** Left on, the board draws about 60 uA and drains the cell to its
  2.50 V protection limit within weeks.

## Battery safety

> **Warning:** One LiPo cell only (1S), as the top side says. Check the plug's polarity with a meter before you
> connect a pack: + must be on J3 pin 1, the pin marked `+`. JST PH packs are wired both ways.

* **Use a protected pack**, one with its own protection circuit, of 2000 mAh or more. For a smaller cell, lower the
  charge current with a larger R8: the current in amps is 890 divided by R8 in ohms (1.27 kohm gives 0.7 A).
* **The reverse-polarity circuit** disconnects a cell that is plugged in backwards: nothing works until the plug is
  turned round. Two cases need care:
  * A reversed cell below about 1.5 V is not detected. The case that matters is a dead bare cell (0 V, no protection
    circuit) plugged in backwards while USB is in: the charger then charges it the wrong way round, at about 100 mA
    for up to 57 min, and at 1 A if its voltage passes 3 V. A protected pack blocks that current itself.
  * A reversed pack plugged into a live J3, which is the case with USB in and no cell, or within about 2 s of pulling
    a pack out. That case passes in simulation only. For about a microsecond the switch carries 6 to 36 A, against a
    rating of 27 A for repeated pulses. The [order notes](../../hardware/bms_display/fab_revA/ORDER_JLCPCB.md) hold
    the bench test that proves it.
* **Temperature.** Charging pauses below about 0 °C and above about 50 °C, but the sensor measures the board, not
  the cell. Keep the cell away from the charger's corner of the board.
* **Don't clamp a pouch cell.** Hold it with foam, with no sharp edges or screw tips near it.

## Known limits

* **Build the firmware with `BMS=1`.** `make -C firmware/stm32 BMS=1` (with `MCU=G473` for the first carrier's
  STM32) drives this panel and reads the fuel gauge
  ([firmware notes](../../firmware/stm32/README.md#battery--e-paper-top-board-bms1)). The default display build is for
  the status display guide's breakout and drives PA3 as an output, which here is the gauge's alert line: never run it
  with this board fitted. `make -C firmware/stm32 EPD=0` builds without a display and leaves J6's STM32 pins in their
  reset state.
* **No record of the carrier running from J6 pin 2**, which is the only way this board powers it. The order notes
  begin with that bench test.
* **JLCPCB's edge rule is open.** Its assembly terms want every part at least 2.5 mm from the board edge, and nine
  parts are closer. Ask before you pay, or order with the rails described in the order notes.
* **Soldering and placement.** JLCPCB solders J2 and J3 by hand, and J1's four shell legs may come back unsoldered.
  The order notes say what to ask for, and which parts to check in JLCPCB's placement preview.
* **Clearance over the RF module.** The underside clears the module's SMA connector by 0.96 mm, by the 3D model.
  Measure a real module first. Corner hole H1 takes a round spacer of 3.8 mm or less across, or none: a hex standoff
  there hits the module.
* **Radio noise.** The 1 MHz boost converter's parts start 4.3 mm from the RF module's edge, with no shield between.
  The last step of the order notes' power-up list compares the satellites' C/N0 with and without the board.
* **Heat and gauge error.** The charger dissipates up to about 2 W and may lower its charge current in a warm case,
  which is safe. The gauge reads about 80 to 100 mV low at 0.8 A of load, and high by as much while charging.
* **No enclosure.** [MECHANICAL_PLAN.md](../../hardware/MECHANICAL_PLAN.md) is a plan, not a design.

## Design files

| File | What |
|---|---|
| [glonass_bms_schematic.pdf](../../hardware/bms_display/fab_revA/drawings/glonass_bms_schematic.pdf) | The schematic, one sheet |
| [kicad/](../../hardware/bms_display/kicad/) | The KiCad project. Its files are generated by the scripts in `tools/`: [README.md](../../hardware/bms_display/README.md) |
| [fab_revA/](../../hardware/bms_display/fab_revA/) | Manufacturing files: [glonass_bms_gerber.zip](../../hardware/bms_display/fab_revA/glonass_bms_gerber.zip), the assembly BOM and placement files, drawings, [FAB_NOTES.md](../../hardware/bms_display/fab_revA/drawings/FAB_NOTES.md) |
| [ORDER_JLCPCB.md](../../hardware/bms_display/fab_revA/ORDER_JLCPCB.md) | Order options, what to check before ordering, and the first power-up, step by step |
| [SPEC.md](../../hardware/bms_display/SPEC.md) | The design: mechanics, display, power, J6 pins, parts, firmware |
| STEP model | Not kept in the repository: `tools/make_fab.py` writes `fab_revA/drawings/glonass_bms.step` |
| [MECHANICAL_PLAN.md](../../hardware/MECHANICAL_PLAN.md) | How the stack, the battery and an enclosure go together |
| [PARTS_TO_BUY.md](../../hardware/PARTS_TO_BUY.md) | The panel, a cell, standoffs: what the JLCPCB order leaves out |

Source of truth: the PCB file [glonass_bms.kicad_pcb](../../hardware/bms_display/kicad/glonass_bms.kicad_pcb) for
every J2 pin, part position and part value on this page, the carrier's PCB file for J6, and `SPEC.md` and
`ORDER_JLCPCB.md` for the rest.

## Next

* [Add an e-ink status display](../guides/status-display.md): the display you can add to a carrier today
* [Carrier board](carrier.md)
* [Hardware overview](README.md)
