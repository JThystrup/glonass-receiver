# Ordering the active antenna, rev A, at JLCPCB

The files and settings for the antenna's two boards: a bare patch board in RO4350B, and an LNA board in FR4 with its parts
fitted.

The antenna takes two orders, because the boards use different materials. The first boards were made from this folder. They
haven't been assembled or measured yet. Prices and stock below are from November 2026, so check them again.

| Order | Upload |
|---|---|
| 1. Patch board (bare, RO4350B) | [patch_board_gerber.zip](patch_board_gerber.zip) |
| 2. LNA board (4-layer FR4, assembled) | [glonass_lna_gerber.zip](glonass_lna_gerber.zip), with the [BOM](glonass_lna/assembly/glonass_lna-BOM-JLCPCB.csv) (14 lines) and the [placement file](glonass_lna/assembly/glonass_lna-CPL-JLCPCB.csv) (22 parts) |

`drawings/` has both sides of each board and the LNA board's [assembly drawing](drawings/glonass_lna_assembly.pdf). The
schematic is [glonass_lna_schematic.pdf](../glonass_lna_schematic.pdf). `tools/make_fab.py` makes the whole folder from the
KiCad files.

**On both boards:**

* **Order number:** neither board has the `JLCJLCJLCJLC` placeholder. Under "Mark on PCB", choose "Remove Mark" (a small
  fee). Otherwise JLCPCB prints the number wherever it likes, and on the patch board that can be the bare patch.
* **Confirm production file:** worth choosing. JLCPCB then shows you its processed gerbers, and you can check that the
  bare-copper areas are still there.

**Not from JLCPCB:** the probe rods, the screws and the cable. [PARTS_TO_BUY.md](../../PARTS_TO_BUY.md) lists them.

## 1. Patch board

* **Layers:** 2. **Size:** 80 x 80 mm.
* **Material:** High-frequency, **Rogers RO4350B, 1.52 mm**, 1 oz copper.
* **Surface finish:** ENIG. The patch has no solder mask: its copper is the antenna.
* **Mask colour:** green with white silkscreen, the only choice JLCPCB offers for its Rogers boards.
* **No assembly.** Leave the rest at its default.

> **Warning:** Don't accept FR4 in its place. The patch is sized for RO4350B (dielectric constant 3.66). On FR4 (about 4.4)
> it would resonate about 130 MHz too low.

The board has two 1.5 mm plated holes for the probes, a 0.5 mm via at the patch's centre (it grounds the patch for DC, on
purpose), three plated M3 holes with small stitching holes around them, and one routed 11 mm hole for the SMA's legs.

Paste this remark:

> Intentional, please keep: the top-side patch is bare ENIG copper with no solder mask (mask opened 0.5 mm past it). The
> bottom has bare-copper ground bands and two bare rings around the feed holes. The 11 mm circle is a routed, unplated
> interior cutout. The 0.5 mm via at the patch centre connects the patch to the bottom ground on purpose.

## 2. LNA board

### PCB options

* **Layers:** 4. **Size:** 80 x 80 mm. **Thickness:** 1.6 mm.
* **Impedance control: yes, stack-up JLC04161H-7628.** JLCPCB then asks for the traces in a form. Both lines are single-ended
  coplanar, on L1 over L2, 50 ohm +/-10 %:

  | Trace width | Gap | Where |
  |---|---|---|
  | 0.30 mm (11.81 mil) | 0.30 mm (11.81 mil) | the RF tracks |
  | 0.32 mm (12.60 mil) | 0.30 mm (11.81 mil) | the three lines at the hybrid HY1 |
* **Mask colour: green.** The webs between the BGA725L6 pads are 0.10 mm wide. JLCPCB holds that in green, and needs 0.13 mm
  in other colours.
* **Surface finish:** ENIG. The BGA725L6 has a 0.4 mm pitch, and the bottom has bare-copper areas.
* **Via covering:** tented, the default. The vias inside the bottom's bare bands and rings come out exposed on purpose. They
  are all ground.
* **Smallest features:** a 0.5 / 0.3 mm via, a 0.18 mm track and a 0.15 mm gap.

Paste this remark:

> Intentional, please keep: the bottom side has bare-copper ground bands and two bare rings around the probe holes, with
> exposed ground via ends inside them. The probe pads and all other vias on the bottom stay masked/tented. Impedance control
> JLC04161H-7628: 50 ohm coplanar waveguide on L1, 0.30 mm track, 0.30 mm gap.

### Assembly options

* **Side:** top only. Use Economic PCBA if it is offered for this board, otherwise Standard.
* **Edge rails:** not needed. The board has three fiducials, and every surface-mount part is at least 6.7 mm from an edge. If
  the quote insists on rails, let JLCPCB add them.
* **Confirm parts placement: yes.** JLCPCB then sends its placement for your approval before it builds.
* **J2** (Amphenol 132134, SMA, through-hole, C3174425): let JLCPCB solder it by hand for an extra fee, or leave it out and
  do it yourself. It mustn't be wave soldered, because the bottom has bare copper. You trim its legs afterwards either way.
* **J1 and J3** are the two probe rods. They have no part number and aren't in the assembly files.
* **D1** (Littelfuse SP0402B-ULC-01ETG, C468904) is bidirectional, so its orientation doesn't matter. Keep this listing:
  parts of the same name from Leiditech and ElecSuper are rated for 5 V, below the antenna's 5.5 V maximum.

Paste this remark:

> HY1 (C1517J5003AHF hybrid): pin 1 is the pad next to R3. U1 and U2 (BGA725L6, DFN-6 0.7x1.1): pin 1 is the bottom-right pad
> of our land pattern, next to the silk dot. FL1 (1.1x0.9 SAW): pin 1 is the single pad on the left. The CPL rotations are
> already corrected for your library footprints; please check these orientations in the placement confirmation. J2 is
> through-hole: hand-solder only, no wave soldering (the bottom side has bare copper).

### Check in the placement preview

The placement file is already turned for JLCPCB's own footprints: against KiCad's angles, the BGA725L6 by +90 degrees, and
the SOT-23-5 and the hybrid by 180 degrees. So every part should look right. Confirm the pin-1 marks:

* **HY1** (0805, turned by 45 degrees): pin 1 is at the pad towards **R3**, below the part. Pin 3 then faces C1 (right), pin
  4 the X probe (up) and pin 6 the Y probe (left).
* **U1 and U2:** pin 1 is at the **bottom right** pad, next to the silkscreen dot and towards C8 and C9.
* **FL1:** pin 1, the single pad, is on the **left**, towards U1.
* **U3** (SOT-23-5): pin 1 is at the top left, next to the silkscreen triangle.

If one looks wrong, ask JLCPCB to correct it instead of turning it yourself. An error of 90 degrees on U1 or U2 puts the RF
input on the supply pad.

### Stock

In November 2026 every line was available for 5 boards. These had the least margin:

| Part | LCSC | Available |
|---|---|---|
| U1, U2 BGA725L6 | C534168 | 730 (minimum order 5) |
| J2 SMA jack | C3174425 | 1,049 |
| HY1 C1517J5003AHF | C33016543 | 3,679 |
| FL1 B39162B8813P810 | C2962560 | 4,295 |

If FL1 runs out, Murata's SAFFB1G56KB0F0AR1X (C91647) has the same footprint and pins. `tools/jlc_stock.py` reads the current
stock of every line.

## When the boards arrive

[ASSEMBLY.md](../ASSEMBLY.md) goes on from here: inspecting the boards, fitting J2, checking the current, measuring and
trimming the patch, putting the two boards together, and the test on the receiver.

## See also

* [Active antenna](../../../docs/hardware/antenna.md): the product page
* [README.md](../README.md): how the antenna works, and the figures behind it
