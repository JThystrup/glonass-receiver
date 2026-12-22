# Assembling the active antenna, rev A

The bench procedure: from the bare patch board and the assembled LNA board to a tuned antenna on the receiver.

> **Note:** **Not yet tested.** No antenna has been built by this procedure yet. The expected values come from the models and
> the data sheets.

Order the boards with [fab_revA/ORDER_JLCPCB.md](fab_revA/ORDER_JLCPCB.md). Build one antenna first, then the others the same
way. Keep the order of the steps: the bare patch can only be measured before the LNA board goes on, because the LNA board
then connects its probes to the hybrid.

```
 sky
  |  patch board   gold patch and the SKY SIDE text facing up
  |  ===========   the two bare-copper sides together; screw heads on top, nuts underneath
  |  LNA board     parts and J2 facing down; J2's pins sit in the patch board's 11 mm cut-out
  v
```

![The two boards in section: the patch board on top, the LNA board underneath with its parts and J2 facing down, a rod through both, a screw with its nut](img/stack.png)

The pictures are renders of the design files and drawn diagrams, not photographs.

## What you need

| | |
|---|---|
| Parts | Two 4 mm pieces of 1.3 mm solid copper wire (16 AWG is 1.29 mm). Three M3 x 8 mm screws and three M3 nuts, metal. Optional: three M3 x 25 mm female-female standoffs as legs, in place of the nuts |
| Cables | An SMA plug-to-plug RG316 cable of about 15 cm, cut in half for two pigtails. For the receiver: an SMA plug-to-plug cable without a DC block. It has to be SMA, not RP-SMA |
| Power check | A multimeter and a 3 V source: a bench supply with a current limit, or two AA cells with a 100 ohm resistor in series |
| VNA | One that reaches 1.7 GHz: a NanoVNA V2 (SAA-2N, to 3 GHz) or a LiteVNA (to 6.3 GHz). A NanoVNA-H4 is rated only to 1.5 GHz (see step 4) |
| Tools | A soldering iron with a 2 to 3 mm chisel tip, solder, solder wick, a desoldering pump, flush cutters, a small file, calipers, a loupe and isopropyl alcohol. For trimming the patch: a new scalpel blade and a steel rule |

[PARTS_TO_BUY.md](../PARTS_TO_BUY.md) says where to buy the parts, the cables and the VNA.

## 1. Inspect both boards

**LNA board.** The [assembly drawing](fab_revA/drawings/glonass_lna_assembly.pdf) shows where every part is, seen from the
parts side.

![Render of the LNA board's parts side, with the feed pads, the amplifier chain and the SMA jack numbered](img/lna_parts.png)

*The LNA board's parts side: 1 J1, the X feed pad; 2 J3, the Y feed pad; 3 the amplifier chain; 4 J2.*

![The amplifier chain, close up: J1 and J3 feed pads, HY1, R3, C1, L1, U1, FL1, L2, U2, C4, L3, U3 with pins 1 and 5, C7](img/lna_chain.png)

*The amplifier chain. U1, U2 and HY1 show as pads only, because the 3D library has no model for them.*

* **Parts:** under a loupe, check that all 21 surface-mount parts are there and none has tipped up on one end. Look for
  solder bridges between the pads of U1 and U2 (0.4 mm pitch), HY1 and FL1. The orientations should match the placement
  preview that you approved at JLCPCB.
* **J2:** fitted or not, depending on your order. If it is fitted, it stands straight, with its five pins soldered on the
  bare-copper side.
* **Bare-copper side:** flat and clean, with no solder balls, no flux and no solder outside J2's pads. Anything raised here
  holds the two boards apart.
* **Edge rails:** if JLCPCB added them, snap them off and file the edges smooth.

**Patch board.**

![Render of the patch board's sky side, with the feed points, the centre via, the cut-out and the SKY SIDE text marked](img/patch_sky.png)

*The patch board's sky side: X and Y the feed holes; 1 the grounding via; 2 the 11 mm cut-out; 3 the SKY SIDE text.*

* **Material:** it has to be RO4350B. The order and the packing slip name it, and the edge of the board shows an off-white
  core, not the yellow-green glass of FR4. On FR4 the patch would resonate about 130 MHz too low.
* **Size of the patch:** the patch is gold-plated copper without solder mask. Measure it with calipers in both directions, at
  the middle of the edges. Nominal is 47.85 mm. Write both numbers down.
* **Ground side:** it has bands of bare copper, a bare ring around each feed hole, and the 11 mm cut-out.

![Render of the LNA board's bare-copper side](img/lna_bare.png)

![Render of the patch board's ground side](img/patch_ground.png)

*The two faces that go together, each drawn lying face up: the LNA board's bare side, and the patch board's ground side. 1
the bare rings; 2 the bands of bare copper; 3 J2's pins, and the cut-out; 4 a plated M3 pad.*

**The bare copper doesn't touch.** The solder mask around each opening stands 0.01 to 0.02 mm higher than the copper, so the
two boards' copper stays roughly 0.01 to 0.04 mm apart. That is fine:

* **For DC,** the screws join the two grounds.
* **At 1.6 GHz,** a gap this thin couples the grounds almost like a short. The model ([sim/board_gap.py](sim/board_gap.py))
  puts it below 0.3 ohm in series with each rod, about 0.02 dB of gain.
* **A bigger gap at the feeds does cost something:** 0.1 to 0.3 mm, from a bowed board or a blob of solder, costs 0.1 to 0.8
  dB. That is why step 5 checks that the boards sit flat.

**Both boards:** a 1.3 mm rod has to slide freely through each probe hole.

## 2. Fit and trim J2

* **If J2 isn't fitted:** place it on the parts side, in its outline next to the RF OUT / DC IN label. Hold it square to the
  board and solder its five pins on the bare-copper side.
* **Trim:** cut all five pins, the centre pin too, to 1.4 mm or less below the board. Then touch the iron to each joint to
  reflow it. The pins sit inside the patch board's 11 mm cut-out, and that board is only 1.6 mm thick, so nothing may poke
  out on the sky side.

## 3. Check the LNA board's current

Do this with the LNA board on its own. Plug a pigtail into J2: its centre wire is + and its braid is -. Feed it about 3 V,
and never more than 5.5 V. Use one of these:

* a bench supply at 3.0 V with a 20 mA current limit, and the multimeter in series on its mA range; or
* two AA cells, a 100 ohm resistor and the multimeter (mA range), all in series. The resistor drops about 0.7 V, and limits a
  short to about 30 mA.

![The current check: two AA cells, 100 ohms and a milliammeter in series into J2's centre; a voltmeter on U3 pin 5](img/power.png)

| Check | Expect |
|---|---|
| Current | About 7.3 mA: two BGA725L6 at 3.6 mA each. 6 to 9 mA is fine |
| VDD: U3 pin 5 to J2's shell. Pin 5 is the corner pin straight across U3 from pin 1, which the silkscreen triangle marks | 1.80 V |

| If you see | Look at |
|---|---|
| About 0 mA | The path of the supply: J2's centre joint, L3 and U3 |
| About 3.6 mA | One amplifier without power: the joints and the orientation of U1 or U2, and R1 and R2 |
| Over 12 mA | A solder bridge or a misplaced part around U1, U2 or U3 |
| VDD outside 1.75 to 1.85 V | U3 and its joints |

## 4. Measure the bare patch, and trim it if needed

Measure at least two patch boards. Boards cut from one panel should agree closely.

**VNA.** It has to reach 1.7 GHz. A NanoVNA-H4 is rated to 1.5 GHz. Some firmware sweeps it up to 2.7 GHz, but its noise
floor above 1.5 GHz is much higher: the dip's frequency may still show, but don't trust its depth. A NanoVNA V2 or a LiteVNA
covers 1.6 GHz within its normal range.

**Which hole is which.** Hold the board sky side up with the text upright, so that the 11 mm cut-out is at the bottom left. X
is the hole to the left of the centre, Y the hole below it. The small hole at the exact centre is the grounding via: leave it
alone.

**Fit a pigtail to each probe hole:**

1. Strip the cut end so that 2 mm of the PTFE dielectric shows beyond the jacket, and 2.5 mm of centre wire beyond that. Comb
   the braid out into short strands.
2. From the ground side, push the centre wire up through the feed hole until the dielectric meets the board.
3. On the sky side, solder the centre wire to the patch with a small joint.
4. On the ground side, solder the braid to the bare ring beside the hole, with short strands. The ring is part of the ground
   plane and soaks up heat, so use a hot iron, about 370 °C.
5. Check with the meter: centre wire to braid reads a short, through the via at the patch's centre. An open reading means
   that the centre wire isn't soldered to the patch.

![A pigtail on the bare patch: the centre wire through the feed hole and soldered to the patch, the braid soldered to the bare ring](img/pigtail.png)

**Measure:**

* **Calibrate** (open, short, load) at the connector that the pigtail plugs into. The pigtail's own length doesn't move the
  dip. It only turns the Smith chart, so it needs no correction.
* **Set up** the patch facing up, on something non-metallic, at least 20 cm from metal, with the cable hanging straight down
  and your hands away.
* **Sweep** 1500 to 1700 MHz to find the dip, then 1580 to 1630 MHz with at least 101 points. Read the frequency of the
  lowest |S11| (LOGMAG).
* **Measure both probes,** X, then Y. The other probe can be left open or go to the VNA's second port. It makes no
  difference, because the probes are 46 dB apart.

**What to expect** (openEMS, `sim/runs/nominal/patch.s2p`):

* **The model** has its dip at 1604.5 MHz, about -23 dB deep, with |S11| below -10 dB from 1596.5 to 1612.5 MHz.
* **The pigtail's joint** adds a little inductance. 0.5 nH moves the dip to 1605.5 MHz and makes it shallower, -20 dB. So a
  dip at about 1605 MHz is on target.
* **The laminate** alone can move it by +/-11 MHz.
* **If the dip is shallower than -10 dB,** check the pigtail's joints and the calibration.

![|S11| at one probe, 1570 to 1640 MHz: the model dips to -22.8 dB at 1604.5 MHz, and to -19.9 dB at 1605.5 MHz with a 0.5 nH pigtail joint](img/s11.png)

**Decide,** from the average of X and Y:

| Dip | Trim |
|---|---|
| 1602 MHz or above | None |
| 1595 to 1602 MHz | 0.1 mm off every edge, so each side is 0.2 mm shorter: +6.5 MHz |
| 1589 to 1595 MHz | 0.2 mm off every edge: +13 MHz |
| Below 1589 MHz | Check the material before you trim further |

* **If the patch is high** (dip above about 1609 MHz), leave it: trimming only raises the frequency. A radome lowers it. At
  10 MHz high, the gain at the far edge of the band is about 1.4 dB lower.
* **If X and Y differ** by more than 3 MHz, trim only the pair of edges that sets the lower one: the left and right edges for
  X, the top and bottom edges for Y (sky side up, cut-out at the bottom left). About 0.05 mm off each of the two edges raises
  that one mode by 3 MHz.

![The patch's edges: blue for X, orange for Y](img/patch_trim.png)

*Blue: the left and right edges, which set X. Orange: the top and bottom edges, which set Y.*

**Trim.** Practise on a spare patch board first.

* Score a line 0.1 mm inside the edge, with the scalpel against the steel rule. Then scrape the copper back to the line with
  the blade held upright. Take off the copper only, not the laminate.
* Trim opposite edges equally, and keep each edge straight.
* Check with calipers at both ends and in the middle of each edge, then measure again.

**Clean up.**

* Desolder the pigtails.
* Clear each feed hole with the pump or the wick, until the rod passes again.
* Wick the rings flat, and the patch around each hole. Solder left on a ring holds the boards apart right at the feed. A bump
  on the patch lifts the board off the block in step 5, and the rod then ends up proud of the patch.
* Clean off the flux with isopropyl alcohol.

## 5. Put the boards together

1. Clean both bare-copper sides with isopropyl alcohol, and feel for bumps with a fingernail.
2. Put the boards together, bare-copper side to bare-copper side:
   * the patch and its SKY SIDE text face out;
   * J2 points away from the patch;
   * J2's pins sit in the cut-out.

   The patch board also lines up when it is upside down, so check that the patch faces out.
3. Push the three screws through from the patch side and put the nuts on, finger-tight. The SMA's corner has no screw. If you
   use legs, screw the standoffs on instead of the nuts.
4. Lay the antenna patch side down on a small flat block, about 50 mm across (a small tile works). Centre the block under the
   patch, so that the screw heads hang over its edges.
5. Drop one rod into J1 (X FEED) and one into J3 (Y FEED). Each slides down to the block, so its lower end is flush with the
   patch. The rods line the boards up.
6. Tighten the nuts snugly. Look along the seam against a light: no light should show between the boards, and pressing the
   middle should move nothing.
7. Solder each rod to its pad, with a full fillet around the 2.3 mm pad. Press the LNA board down beside the rod while the
   solder sets.
8. Turn the antenna over. Support it under the edges of the boards or on the legs, not on J2. Solder each rod to the patch
   with a small, low joint, without a dome. Press the patch board down beside the rod while it sets.
9. Clean off the flux with isopropyl alcohol.

![Steps 4 and 5: the antenna patch side down on a flat block, screw heads hanging past its edge, one rod resting on the block, another dropped in from above](img/jig.png)

A meter now shows each rod shorted to ground. That is right: the via at the patch's centre grounds both probes.

## 6. Check it again

Repeat step 3 through J2. You should see the same current and 1.80 V. Then look over the four rod joints with the loupe.

## 7. Test it on the receiver

1. **Connect** it to the RF module's SMA with the plug-to-plug cable. The receiver feeds it about 2.8 V.
2. **Put it outdoors,** flat, sky side up, with an open view of the sky.
3. **Compare the C/N0** of the strongest satellites with that of your previous antenna in the same spot: the `GLGSV` lines
   give it for every satellite ([NMEA output](../../docs/firmware/nmea.md)), and the [map
   viewer](../../docs/guides/map-viewer.md) draws it.

The RF chip also flags an antenna that draws more than 1.1 mA, and this one draws about 7.3 mA. The FPGA has the flag in bit
4, `antflag`, of its `clkmon_status` register, which the self-test image of the [bring-up
procedure](../../docs/CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration) can read.

| If you see | Look at |
|---|---|
| `antflag` 0, but step 6 passed | The cable (a DC block, or RP-SMA), or the receiver's supply: about 2.8 V at its SMA with nothing connected |
| C/N0 10 dB or more below the old antenna | The patch facing the wrong way, the rods' joints, or the tuning of the patch (step 4) |

For each antenna, write down the size of the patch, the X and Y dips (frequency and depth), what you trimmed, the current and
VDD. You need them to compare antennas, and to find out later what has changed.

## See also

* [README.md](README.md): the design and its numbers
* [Active antenna](../../docs/hardware/antenna.md): the product page
* [Troubleshooting](../../docs/troubleshooting.md): when the receiver finds no satellites
