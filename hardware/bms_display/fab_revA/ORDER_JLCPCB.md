# Ordering the battery and display board, rev A, at JLCPCB

The files and settings to order the board with its parts fitted, what to check before you pay, and how to power it up for the
first time.

The first boards were made from this folder. One sits on the first carrier with a working panel. **Not yet tested:** the
charger, the boost converter, the protection and the gauge. Of the first power-up below, only the panel (step 8) has been
checked. JLCPCB's rules, prices and stock are from November 2026, so check them again.

## Files

| File | Use |
|---|---|
| [glonass_bms_gerber.zip](glonass_bms_gerber.zip) | The PCB order: 4 copper layers, masks, silkscreen, paste, outline, plated and unplated holes |
| [assembly/glonass_bms-BOM-JLCPCB.csv](assembly/glonass_bms-BOM-JLCPCB.csv) | The assembly BOM: 47 lines, each with an LCSC number |
| [assembly/glonass_bms-CPL-JLCPCB.csv](assembly/glonass_bms-CPL-JLCPCB.csv) | The placement file: 84 parts, **all on the bottom side** |
| [drawings/](drawings) | The [schematic](drawings/glonass_bms_schematic.pdf), both sides of the board, the [assembly drawing](drawings/glonass_bms_assembly_bottom.pdf) of the bottom (mirrored, as seen from below), and [FAB_NOTES.md](drawings/FAB_NOTES.md) for a board house that wants a drawing |

The test points TP1 to TP15 are bare pads, so they aren't in the BOM. `tools/make_fab.py` makes the whole folder from the
KiCad files.

The board passes KiCad's design-rule check without errors or warnings, has nothing unconnected and matches its schematic. The
spacing between holes and slots, which KiCad doesn't check, is within JLCPCB's limits: 0.434 mm between vias (0.20 mm needed)
and 0.634 mm between the other holes (0.45 mm needed).

## Before you order

1. **Run your carrier from J6 on the bench.** This board powers it through J6 pin 2 and nothing else, and no carrier has been
   run that way yet. Unplug the carrier's J1. Feed 4.85 V from a supply limited to about 1 A into J6 pin 2 (+5V_SW), with
   ground on pin 28 (11, 21, 37 and 39 are ground too). Pin 1, right next to pin 2, is the 3.3 V rail, so probe with care.
   Note the current. Then switch it on several times, and check that the carrier starts and tracks satellites every time, as
   it does from USB.
2. **Measure your RF module's SMA.** In the 3D model its flange stands 1.98 mm above the module's back. The underside of this
   board is 2.94 mm above the module's back, which leaves 0.96 mm.
3. **Ask JLCPCB about its 2.5 mm edge rule.** Its assembly terms want every part's body at least 2.5 mm from the edge of the
   board. Nine parts are closer:

   | Edge | Parts |
   |---|---|
   | Right | SW1 (1.05 mm past the edge), R12 and R13 (0.73 mm inside), C5 (0.75 mm), R31 (0.92 mm) |
   | Top | J1 (0.50 mm past the edge), J3 (0.20 mm inside), D1 (0.34 mm) |
   | Bottom | J2 (1.18 mm inside) |

   Ask whether JLCPCB assembles it as it is. If not, order it with the rails described under [PCB options](#pcb-options), and
   say so in the order's remark.
4. **Decide who solders J2 and J3,** and ask for J1's shell legs ([Assembly options](#assembly-options)).

## PCB options

| Option | Value |
|---|---|
| Layers, size, thickness | 4 layers, 68 x 62 mm, 1.6 mm. A single board, no panel. J1, J3 and SW1 reach past the edge, by up to 1.4 mm |
| Stack-up | JLC04161H-7628, JLCPCB's usual one for 4 layers. If the form offers no choice, its default will do. No impedance control |
| Material, copper | FR-4 TG155. 1 oz outside, 0.5 oz inside |
| Surface finish | ENIG is better for the 0.5 mm pitch parts. HASL works |
| Solder mask | **Green,** the only colour that JLCPCB's Economic PCBA offers for 4 layers at 1.6 mm |
| Smallest track and gap | 0.12 mm and 0.15 mm |
| Smallest hole | 0.2 mm (four thermal vias under U1). Vias are 0.5 / 0.25 mm and 0.6 / 0.3 mm |
| Via covering | Tented, the default |
| Order number | "Remove order number". No place on the board is marked for it |
| Rails, only if JLCPCB wants them | Rails with mouse bites on the top and bottom edges only, with gaps of 2 mm or more. On the top edge, tabs only at x 62 to 90 and x 110 to 116 (board coordinates), clear of D1, J1 and J3. Nothing on the right edge, because of SW1's knob and the panel's cable. No V-cut: parts overhang, and copper comes to 0.3 mm of the edge |

## Assembly options

* **Economic PCBA, bottom side only, without rails.** It takes single boards of this size, with parts on one side. Standard
  PCBA needs at least 70 x 70 mm with rails, which this board only reaches as a panel of two.
* **J2 and J3** are through-hole parts, on the bottom and soldered from the top. JLCPCB solders them by hand, for about $7 on
  five boards. It does that without the carrier underneath, so J2 may not sit square to the carrier's J6. The other way is to
  take J2 and J3 out of the BOM and the placement file, and solder them yourself: J2 while it is plugged onto the carrier's
  J6, with the standoffs fitted.
* **J1's shell legs** may come back unsoldered. JLCPCB treats J1 as a surface-mount part, and the four plated legs get no
  paste. Ask for them in the order's remark, or solder them yourself.

## Check in the placement preview

The placement file follows the bottom-side convention of the JLCPCB plug-in for KiCad. `tools/check_jlc_rotation.py` places
JLCPCB's own footprint for every part that way, and every pin lands on its pad. Compare the preview with the [assembly
drawing](drawings/glonass_bms_assembly_bottom.pdf).

**Most likely to be wrong,** turned by 180 degrees if JLCPCB uses the other convention: D2, D3, D4, D5, J4, Q2, Q5, SW1, U2,
U4, U6 and U7. Look for:

* pin 1 of U2, U4, U6 and U7 (U2's on the side of Q5, U6's on the side of C11), and of Q2 (towards J3 pin 2);
* Q5's single pin, its drain, towards R29 and away from J3;
* the cathode bars of D2 to D5 (D5's towards J1);
* J4's cable entry towards the right edge of the board;
* SW1's knob outside the right edge.

**Also worth a look:** U1 (the dot at pin 1), U3, U5, Q1, Q3, Q4 (its single pin, the drain, towards Q2), Q6, and D1 (its
lens at the top edge).

## What it costs (November 2026)

| Item | For five boards |
|---|---|
| Parts | about $54 |
| Loading fees: 30 of the 47 lines are extended parts, at $3.07 each | about $92 |
| Set-up and stencil | $9.71 |
| Soldering J2 and J3 by hand, and the other joints | about $9 |

The boards and the shipping come on top. The parts with the thinnest stock were TLV6700DDCR (about 1,200) and FNR4020S1R0MT
(about 1,800).

## Not from JLCPCB

[PARTS_TO_BUY.md](../../PARTS_TO_BUY.md) has the sources.

| Item | Per board | Note |
|---|---|---|
| E-paper panel, Good Display GDEY027T91 | 1 | Or Waveshare's raw 2.7" panel, whose V2 is the same one |
| LiPo cell, one cell, with a JST PH 2.0 plug | 1 | A protected pack of 2000 mAh or more, for the 1.0 A charge current. It doesn't fit between the boards. Its lead leaves over the top edge |
| M2.5 x 12 mm hex standoffs (female-female, 5 mm), M2.5 x 5 mm screws | 3 + 6 | Between the carrier's H2 to H4 and this board |
| Round spacer for H1, 12 mm long, **3.8 mm or less across**, with an M2 x 16 to 18 mm screw and nut | 1 | H1 is 2.0 mm from the RF module's edge. A hex standoff hits the module, and a 3.8 mm spacer clears it by 0.1 mm. You can leave H1 empty |
| Double-sided foam tape, about 1 mm | strips | Holds the panel, inside the corner marks |

> **Warning:** Check the cell's plug with a meter: + goes to J3 pin 1, which is marked on the top side. JST PH packs are
> wired both ways. Q4 to Q6 cut a reversed pack off (**Simulation only**), but not a dead bare cell while USB is in
> ([SPEC.md](../SPEC.md#reverse-polarity-protection)).

**Gluing the panel.** Bend its cable 1.0 to 1.5 mm past the edge of the glass, nearer to 1.0, and not at the edge: Good
Display asks for that. The 24 mm cable still reaches J4 round the edge of the board, with about 3 to 4 mm to spare, and J4
takes 2.1 to 2.7 mm. Tape thicker than 1 mm uses up that reserve. Keep the stiff last 5 mm straight.

## First power-up

Do steps 1 to 7 on the bench, before the board goes on the carrier and before you glue the panel: the test points and the
joints of J1 and J3 are then easy to reach.

The test points are on the bottom, each with its name: TP1 VBUS, TP2 VSYS, TP3 VBAT, TP4 BOOST_OUT, TP5 +5V_OUT, TP6
BOOST_EN, TP7 UV_SENSE, TP8 TS, TP9 CC_SUM, TP10 EN1, TP11 EN2, TP12 and TP13 GND. On the top strip, for a stacked board:
TP14 VSYS and TP15 GND.

1. **USB only.** No battery, SW1 off, USB-C in.
   * VSYS (TP2) is about 4.4 V. The charge LED is off, because there is no cell. +5V_OUT (TP5) and J2 pin 2 are at 0 V.
   * With a 1.5 A or 3 A USB-C source, EN1 (TP10) is low and EN2 (TP11) high. With any other source it is the other way
     round.
2. **Switch on.** SW1 on: the knob towards the J2 end, marked ON on the bottom. BOOST_EN (TP6) is high, BOOST_OUT (TP4) about
   4.85 V, and +5V_OUT (TP5) and J2 pin 2 about 4.8 V.
3. **Cut-off.** A bench supply on J3 instead of a cell, limited to 1 A. USB out, SW1 on.
   * Raise it from 3.0 V: the boost converter starts at about 3.59 V, when UV_SENSE (TP7) crosses 0.4 V.
   * Lower it: the converter stops at about 3.17 V, and stays off until 3.59 V again.
4. **Reverse polarity, from a discharged board.** Never swap the leads on a live board: that is step 7.
   1. Take the supply off, USB out, SW1 off. Wait until VBAT (TP3) is below 0.1 V, or hold a 100 ohm resistor across TP3 and
      TP12 for a second.
   2. Set the supply to 0 V, limited to 100 mA. Connect it the wrong way round, + on J3 pin 2. Turn it up slowly to 4.2 V: it
      delivers a few uA at most.
   3. Plug USB in: still only a few uA from the supply. Unplug USB, turn the supply down to 2 V, plug USB in again: the same.
   4. Unplug USB, turn the supply down to 0 V, and only then turn its leads round.

   Never raise a reversed supply from 0 V with USB in. Below about 1.5 V nothing can tell that it is reversed.
5. **Reverse blocking.** With the supply on J3 the right way round and SW1 on, feed 5.1 V into J2 pin 2 from a second supply
   with a current limit. No current may flow into the board: U6 blocks it.
6. **A real cell.** The charge LED is on while it charges. Below about 0 °C and above about 50 °C, on the board, charging
   pauses (TS, TP8).
7. **A reversed pack plugged in live, with an oscilloscope.** One board is enough. This case is covered by simulation only.
   1. You need a charged, protected pack that you can spare, and a JST PH lead with its two wires swapped.
   2. USB in, no cell, SW1 off. Channel 1 goes to VBAT (TP3), channel 2 to Q5's gate (the pad of R30 on the side of R32, see
      the assembly drawing), both against TP12. Set 1 us per division and a single trigger on channel 1, falling through 3 V.
   3. Plug the pack in through the swapped lead.
   4. **It passes** if VBAT never goes below -0.3 V (the limit of U1 and U4), channel 2 minus channel 1 never goes below -12
      V (the limit of Q5's gate; the simulation gives -8.3 V at worst), and VBAT is back at 4.2 V afterwards with the pack
      still plugged in.
   5. Repeat it three times. Then plug the pack in the right way round, and check that it charges.
   6. **If it fails,** Q4 stayed on. Stop, and check Q4 to Q6 and R29 to R32 before you use the board.
8. **On the carrier.** Build and flash the STM32's firmware for this board first, from the repository's root:

   ```bash
   make -C firmware/stm32 BMS=1 MCU=G473 flash
   ```

   `MCU=G473` is for the STM32G473 that the carrier's BOM orders. Never run the build for the separate e-paper breakout with
   this board fitted. Keep SW1 off while the carrier's J1 is plugged into a PC. The screen shows the panel working, and the
   fuel gauge's figures once a cell is plugged in.
9. **C/N0 with and without the board.** Use an antenna with an open sky. Log the C/N0 of the tracked satellites for 10
   minutes on this board: on battery, SW1 on, with the panel refreshing every 30 s. Then log 10 minutes with the carrier on
   USB and this board removed.
   * **It passes** if the average C/N0 of the same satellites drops by less than 1 dB with the board, and none is lost.
   * **If it fails,** look at the boost converter's corner first (U5, L1, C25), then at the panel's booster: compare
     refreshing with not refreshing.

## See also

* [SPEC.md](../SPEC.md): how the board works
* [Battery and display board](../../../docs/hardware/top-board.md): the product page
* [CARRIER_BRINGUP.md](../../../docs/CARRIER_BRINGUP.md): the carrier's own bring-up
