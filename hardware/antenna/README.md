# Active antenna, rev A

The design record of the project's GLONASS L1 antenna: a right-hand circular patch on RO4350B with an amplifier board bolted
to its back.

**Status: Not yet tested.** The boards have been made. None has been assembled or measured, so every RF figure below is
**Simulation only** or comes from a data sheet.

```
 sky
  |  [patch_board]  RO4350B 1.52 mm, 80 x 80 mm: patch on F.Cu, ground on B.Cu
  |  ===============  B.Cu to B.Cu, 3 x M3 at three corners, two 1.3 mm probe rods through both boards
  |  [glonass_lna]    FR4, 4 layers, 1.6 mm (JLC04161H-7628), 80 x 80 mm: hybrid and amplifiers on F.Cu, ground on In1, In2, B.Cu
  v                   the vertical SMA points down; the patch board has an 11 mm hole for its legs
```

The patch has two probe feeds. A 90 degree hybrid on the LNA board combines them into right-hand circular polarisation
(RHCP). After the hybrid come a BGA725L6 amplifier, a GNSS SAW filter and a second BGA725L6. The coax carries the supply, 1.9
to 5.5 V. The RF module gives about 2.8 V, which leaves about 1 V of margin.

| To | Go to |
|---|---|
| read an introduction | [the product page](../../docs/hardware/antenna.md) |
| order the boards | [fab_revA/ORDER_JLCPCB.md](fab_revA/ORDER_JLCPCB.md) |
| build and tune one | [ASSEMBLY.md](ASSEMBLY.md) |
| read the schematic | [glonass_lna_schematic.pdf](glonass_lna_schematic.pdf) |

## The patch

The figures in this table are from [sim/dual_feed_model.py](sim/dual_feed_model.py), a cavity model, unless the row names the
full-wave model.

| | |
|---|---|
| Shape | A plain square, side a = **47.85 mm**, no corner cuts, on an 80 x 80 mm board |
| Feeds | Two probes, **7.35 mm** from the centre. Seen from above, **X** is left of the centre and **Y** below it |
| Sense | **RHCP**: the X feed goes to the hybrid's coupled port, which leads the direct port (Y) by 90 degrees. Swapping the two feed lines gives left-hand polarisation |
| Resonance | 1601.0 MHz (full-wave, 80 mm board), the same for both modes (TM10 from X, TM01 from Y) |
| Axial ratio, straight up | 0.45 to 0.80 dB across 1597.55 to 1605.89 MHz with a typical hybrid, 1.2 to 1.3 dB with the data sheet's worst figures |
| RHCP over LHCP | 27 to 32 dB typical, 22 dB worst case |
| Match at the LNA input | S11 of -23 to -26 dB in the band |
| Loss in the feed network | 0.25 to 0.40 dB in the band: hybrid, 4.6 mm lines and mismatch together |
| GPS L1 (1575.42 MHz) | -4.0 dB realised RHCP, with an axial ratio of 1.7 dB |
| Q, radiation efficiency | 73, about 65 %. Thin RO4350B is lossy: an air patch would reach about 90 % |
| Sensitivity | Dk +0.05 lowers the resonance by 10.6 MHz, and Dk -0.05 raises it as much. A side 0.2 mm longer lowers it by 6.5 MHz. With Dk off by 0.05 the axial ratio stays below 1.4 dB, and the gain at the far edge of the band drops by about 1.4 dB |
| Uncertainty of the frequency | Mostly the laminate's Dk, +/-10.6 MHz. Etching adds about +/-2 MHz. The bandwidth is about 22 MHz. Trimming ([below](#trimming)) covers both directions |

The cavity model has the TM modes, the two probes, the grounded via at the centre, and the whole feed network of the LNA
board: probe rods, 50 ohm lines, hybrid and the 49.9 ohm termination. That the coupled port leads comes from TTM's data
sheets.

**Why two feeds.** A single probe with cut corners gives circular polarisation only near the centre frequency: for this patch
the axial ratio reaches 3.6 dB at the edges of the band ([sim/cavity_model.py](sim/cavity_model.py) has that version). The
hybrid keeps it below 1 dB across the band. A purer RHCP antenna rejects reflections better, because a reflection turns into
left-hand polarisation. The phase centre also moves less, which matters for timing. The cost is the hybrid's 0.2 dB, about
0.2 to 0.3 dB of noise figure.

**Static.** A plated via at the patch's centre ties it to the ground plane for DC. The centre is a null of both modes, so the
via doesn't disturb them, and static drains to ground instead of into U1 (C1 blocks the DC). In the board file it is a net
tie, and a rule in `kicad/patch_board.kicad_dru` exempts it from the clearance check. On a meter, both probe rods read as a
short to ground once they are fitted. That is right.

### Full-wave check

[sim/patch_openems.py](sim/patch_openems.py) runs openEMS on the patch, both probes, the centre via, the 80 mm ground plane
and the SMA cut-out in the RO4350B, then adds the LNA board's feed network. The results at the LNA's input, for 1597.55 to
1605.89 MHz (`sim/runs/nominal/`):

| | |
|---|---|
| Resonance (peak of the probe's resistance) | 1601.0 MHz, 47 ohm. S11 at a bare probe dips at 1604.5 MHz |
| Realised RHCP gain, straight up | 4.75 to 4.93 dBic, with hybrid, lines and mismatch. The peak is near 1602.5 MHz |
| Axial ratio | 0.64 to 0.86 dB |
| RHCP over LHCP | at least 26 dB |
| S11 at the LNA's input | -23.0 dB or better |
| Directivity, radiation efficiency, total efficiency | 6.5 dBi, 74 %, 70 % |
| Realised RHCP gain at 10, 20 and 30 degrees elevation | -3.1, -1.4 and +0.1 dBic, averaged over azimuth |
| Back lobe | -7.7 dBi straight down. 10 % of the radiated power goes below the horizon |
| GPS L1 | 3.7 dB below the centre of the GLONASS band |
| Check of the sense | with the feeds swapped, LHCP leads by 27.9 dB |

The mesh is fine enough: a 0.35 mm mesh instead of 0.5 mm, and a finer mesh around the patch, leave the resonance within 0.5
MHz.

> **Warning:** Don't size a patch from the cavity model's own resonance formula. For this patch it is about 2 % high: at a =
> 48.84 mm it says 1601.5 MHz and openEMS gives 1570.5 MHz, close to GPS L1 (`sim/runs/a48.84_original`). Its resistance and
> bandwidth do agree. `FW_SCALE` in `dual_feed_model.py` corrects the formula for this board.

### Size of the ground plane

The same 47.88 mm patch on four sizes of board (`sim/runs/gnd100_a47.88`, `sim/runs/sweep_gnd_*`):

| Board | 100 mm | 80 mm | 70 mm | 60 mm |
|---|---|---|---|---|
| Resonance | 1601.5 MHz | 1600.5 MHz | 1597.5 MHz | 1578.0 MHz |
| Realised RHCP gain straight up, worst in the band | 4.98 dBic | 4.82 dBic | 4.32 dBic | 0.26 dBic |
| Realised RHCP gain at 10 degrees elevation, mean | -3.5 dBic | -3.1 dBic | -3.1 dBic | -6.6 dBic |
| Axial ratio, worst in the band | 0.83 dB | 0.81 dB | 0.71 dB | 1.36 dB |
| Back lobe, straight down | -11.4 dBi | -7.7 dBi | -5.3 dBi | -6.1 dBi |
| Radiated power below the horizon | 8 % | 10 % | 14 % | 19 % |

The boards are 80 mm. Against 100 mm that costs 0.16 dB straight up and gains 0.4 dB at low elevations. The price is a back
lobe about 4 dB stronger, which picks up more reflections from below. At 70 mm the SMA's hole no longer fits between the
patch and the edge of the board, and at 60 mm the resonance falls by 24 MHz.

### Trimming

* **Removing copper only raises the frequency.** Taking 0.1 mm off every edge (a shorter by 0.2 mm) raises it by about 6.5
  MHz. Trim all four edges equally, to keep the two modes together.
* **To lower it,** put a dielectric over the patch: a radome, tape or a thin plastic sheet.
* **Do the last trim with the radome fitted.**

A bare patch can only be measured before the LNA board goes on. Solder a short coax pigtail to each probe hole and read S11
with a VNA that reaches 1.7 GHz. Both probes should show the same resonance: the S11 dip is at about 1604.5 MHz and -23 dB,
above the resistance peak at 1601 MHz because of the probe's inductance. The pigtail's joint can raise the dip by about 1 MHz
more. [ASSEMBLY.md](ASSEMBLY.md), step 4, has the procedure and the trim table.

## The LNA board

The signal chain ([schematic](glonass_lna_schematic.pdf)):

X probe (J1) and Y probe (J3) → HY1, 90 degree hybrid (R3, 49.9 ohm, on its isolated port) → C1 1 nF → L1 7.5 nH → U1
BGA725L6 → FL1 SAW → L2 7.5 nH → U2 BGA725L6 → C4 22 pF → J2 SMA

* **Hybrid.** HY1 is a TTM C1517J5003AHF, a coupled-line hybrid in an 0805 package for 1.5 to 1.7 GHz, with 0.2 dB of
  insertion loss and 25 dB of isolation. Pin 3 (input) goes to the LNA, pin 4 (coupled) to the X probe, pin 6 (direct) to the
  Y probe, and pin 1 (isolated) to R3. What the patch reflects, and whatever is left-hand polarised, ends up in R3.
* **Gain:** about 38 dB. That is 2 x 20 dB, less 1.2 dB in the SAW and 0.2 dB in the hybrid.
* **Noise figure:** about 1.0 to 1.1 dB, referred to the patch: 0.65 dB in the first amplifier, its input match, 0.2 dB in
  the hybrid and about 0.06 dB in each 4.6 mm feed line. The SAW and the second stage add less than 0.02 dB behind 20 dB of
  gain.
* **SAW filter.** FL1 is TDK's B39162B8813P810 for GPS, BeiDou and GLONASS: 1.2 dB typical loss from 1597.55 to 1605.89 MHz,
  and at least 37 dB of rejection from 1710 to 1785 MHz. It is there for mobile phones and other blockers outside the band.
  It passes GPS L1, which does no harm: the receiver's IF filter and its channels separate GPS, and GPS is far below the
  noise. Murata's SAFFB1G56KB0F0A has the same footprint and pins.
* **Supply.** The choke L3 (47 nH), C5 (100 pF) and C6 (1 uF) take the DC off the coax, and U3, a TLV73318, makes 1.8 V. It
  regulates from about 1.85 V up to 5.5 V. The RF module gives 2.8 V at up to 20 mA: its 3.0 V, less 0.2 V in the MAX2769B's
  bias switch.
  * **Why 1.8 V.** The BGA725L6 has the same gain, noise figure and current (3.6 mA) at 1.8 V and at 2.8 V. Only its
    linearity is lower at 1.8 V: in-band compression at -16 dBm instead of -15 dBm, and an out-of-band IIP3 of -5 dBm instead
    of -2 dBm.
  * **Current:** about 7.3 mA, well above the 1.1 mA at which the MAX2769B's antenna flag switches.
  * **Below 1.85 V** the regulator passes its input through. The amplifiers work down to 1.5 V.
* **Decoupling.** Each supply pin has 22 pF right at the pin (C8, C9) and 1 uF beside it (C2, C3). R1 and R2 (0 ohm) tie the
  enable pins on.
* **Static at the connector.** D1 is a Littelfuse SP0402B-ULC-01ETG between the bias tap and J2, the same part as at the RF
  module's antenna port. It is bidirectional, works up to 7 V (the bias maximum is 5.5 V), adds at most 0.13 pF and
  withstands +/-20 kV contact discharge. With its pads it costs about 0.01 dB, and S11 stays below -25 dB. Parts of the same
  name from other makers are rated for only 5 V: don't substitute them. The patch side needs no diode, because the centre via
  grounds both probes for DC.
* **No filter ahead of U1,** because the patch is one. Away from its resonance it accepts little power. The cavity model
  gives about 13 dB of rejection at 1710 MHz, 16 to 17 dB at 1750 to 1785 MHz, 19 to 22 dB at 1850 to 1980 MHz, and at least
  17 dB at 700 to 900 MHz. It overstates the loss at low frequencies, and it isn't valid above 2 GHz.
  * **Worst case:** a phone at 1 m that transmits 23 dBm at 1.75 GHz reaches U1 at about -25 dBm or less, below its -16 dBm
    compression point. FL1 takes off another 37 dB before U2.
  * A filter ahead of U1 would add 0.7 to 1 dB of noise figure.

### Layout

* **Hybrid.** HY1 sits on the board's diagonal between the two probes, turned by 45 degrees, so that its two output pads face
  them. The two feed lines are mirror images, with the same length and the same bends.
* **SMA.** J2 is at (132, 132), on the same diagonal, in the corner without an M3 hole. Its 11 mm hole in the patch board is
  then on the axis that swaps X and Y, and disturbs both modes equally. The hole's edge is 5.9 mm from the patch and 2.5 mm
  from the edges of the board.
* **RF lines** are 50 ohm coplanar waveguides on L1 over the ground on L2: 0.30 mm wide with 0.30 mm gaps. A 2D field solver
  ([sim/gcpw_fd2d.py](sim/gcpw_fd2d.py)) gives 51.4 to 51.9 ohm with the solder mask, and Wadell's formula 50.2 ohm. The
  hybrid's three lines are 0.32 mm wide, 49.8 ohm by the same solver.
* **Necks.** Tracks narrow to 0.2 mm (62 ohm) for the last 0.4 to 1.5 mm into the 0.25 mm pads. That is under 5 degrees of
  phase, so the effect is negligible.
* **Ground vias.** Every ground pin of the amplifiers has its own via. Each ground pad of the hybrid has one 0.6 mm away, as
  in TTM's land pattern. A fence runs along every RF track, five vias stand around each probe, and a 5 mm grid stitches the
  rest.
* **SMA launch.** J2's centre pin has 1 mm of clearance to the ground on the inner layers and on B.Cu (a rule in
  `kicad/glonass_lna.kicad_dru`). Without it the transition would add about 0.5 pF.
* **VDD** runs from the regulator as a track on In2.

### Land patterns

Checked against the makers' data sheets:

| Part | Compared with | Result |
|---|---|---|
| U1, U2 BGA725L6 | Infineon, TSLP-6-2 | Matches: 0.25 mm square pads on a 0.4 mm grid, pin 1 at the bottom right seen from above. The paste is 0.22 mm squares, the area of Infineon's 0.25 mm round openings. Infineon shows one mask opening around all six pads. This footprint has a 0.1 mm web between them, which green mask holds |
| HY1 C1517J5003AHF | TTM, rev F, page 5 | Matches: 0.35 x 0.33 mm pads, 0.65 mm pitch, 0.99 mm between the rows, 0.05 mm of mask clearance. TTM's S-parameters confirm the pins: pin 4 (coupled) leads pin 6 (direct) by 90.3 degrees at 1602 MHz |
| FL1 B39162B8813P810 | TDK, page 2 | Matches: pads as large as the terminals (0.18 x 0.25 mm). Pin 1 is the input, pin 4 the output, and the drawing isn't mirrored |
| D1 SP0402B-ULC-01ETG | Littelfuse, page 4 | Matches: 0.35 x 0.60 mm pads, 1.00 mm overall |
| U3 TLV73318 (SOT-23-5) | TI, DBV0005A | The pins match. KiCad's pads are 1.33 x 0.6 mm, TI's 1.1 x 0.6 mm: they reach 0.27 mm further under the body, which is harmless |
| J2 Amphenol 132134 | Amphenol, sheet 3 | Matches: a 1.5 mm centre hole and four 1.7 mm holes on a 5.08 mm square |
| 0402 capacitors, resistors, inductors | Murata, UNI-ROYAL | KiCad's IPC-7351 pads, about 0.1 mm longer than the makers' minimum. That is normal |

[tools/check_jlc_rotation.py](tools/check_jlc_rotation.py) compares the placement file with JLCPCB's own footprint for every
part.

## Mechanical

* **Probes.** Each 1.3 mm rod goes through a 1.5 mm plated hole in each board. The clearance around it in the ground planes
  is 4.3 mm in diameter on the patch board and on the LNA board's inner layers, and 5.1 mm on the LNA board's outer layers.
* **The two ground faces** have mirror-image bands of bare, gold-plated copper, and a bare ring (3.0 to 6.5 mm from the
  centre) around each probe. The probe pads, the hybrid's area and the SMA stay under solder mask. Neither face has
  silkscreen.
  * **The copper doesn't touch.** The mask around each opening stands 0.01 to 0.02 mm higher than the copper, which leaves a
    gap of about 0.01 to 0.04 mm.
  * **For DC,** the grounds join through the M3 pads and the screws, so the screws have to be metal.
  * **At 1.6 GHz** a gap that thin couples the grounds almost like a short. [sim/board_gap.py](sim/board_gap.py) puts the
    cost at 0.02 dB of gain at most, up to 0.04 mm. A gap of 0.1 to 0.3 mm at the feeds, from a bowed board or a blob of
    solder, would cost 0.1 to 0.8 dB.
* **Screws:** three M3, at the corners the SMA leaves free. Their pads are 10.7 mm from the patch, and symmetric about the
  X/Y diagonal.
* **Housing.** There is none yet. It has to keep metal and paint with metal away from the patch, and it lowers the frequency
  a little. See the [mechanical plan](../MECHANICAL_PLAN.md#5-antenna-unit).

[tools/check_boards.py](tools/check_boards.py) checks that the two boards fit: the LNA board's probe holes land on the patch
board's feed holes, and the SMA's pads clear the 11 mm hole.

## The files

| File | What |
|---|---|
| [kicad/](kicad) | The projects: `glonass_lna.kicad_pro` (schematic and board) and `patch_board.kicad_pro` (board only), with their symbols and footprints |
| [fab_revA/](fab_revA) | Gerbers, BOM, placement file and drawings, as ordered |
| [sim/](sim) | The models, and their results in `runs/` |
| [tools/](tools) | The scripts that draw the schematic, lay out both boards, check them and make the manufacturing files |
| [img/](img) | Renders and diagrams for [ASSEMBLY.md](ASSEMBLY.md) |

Both boards pass KiCad's design-rule check with nothing unconnected, and the LNA board matches its schematic.

### Running the models

They need Python with NumPy (`cavity_model.py` also SciPy, the plots Matplotlib). From the repository's root:

```bash
.venv/Scripts/python hardware/antenna/sim/dual_feed_model.py            # cavity model -> sim/dual_feed_design.json
.venv/Scripts/python hardware/antenna/sim/patch_openems.py --selftest   # checks the evaluation, without openEMS
.venv/Scripts/python hardware/antenna/sim/board_gap.py                  # the gap between the boards -> sim/runs/board_gap/
```

The full-wave run also needs [openEMS](https://docs.openems.de/install.html) with its Python bindings. On Windows, set
`CSXCAD_INSTALL_PATH` to the folder that holds `CSXCAD.dll`. Then, with the Python that has openEMS:

```bash
python hardware/antenna/sim/patch_openems.py --sym
```

`--sym` runs one probe and mirrors it for the other, which the symmetry of the patch allows. A run takes about 15 minutes.

### Regenerating the boards

The schematic and both boards are drawn by scripts. These need KiCad 10; where a line says `kicad-python`, use the Python
that comes with KiCad (`C:\Program Files\KiCad\10.0\bin\python.exe`).

> **Warning:** The scripts overwrite the KiCad files and `fab_revA/`. Work on a copy, or be ready to restore them with git.

```bash
cd hardware/antenna/tools
kicad-python gen_footprints.py    # footprints, from dual_feed_design.json and the data sheets
python gen_schematic.py           # the LNA board's schematic
python check_schematic.py         # ERC, and the netlist against the intended one
kicad-python gen_pcb.py           # both boards, rebuilt in place
python check_boards.py            # DRC, and the alignment of the two boards
python make_fab.py                # fab_revA/: gerbers, drill files, BOM, placement file, drawings
python check_jlc_rotation.py      # the placement file against JLCPCB's own footprints (needs the internet)
python jlc_stock.py               # JLCPCB's stock of every part (needs the internet)
python assembly_figures.py        # the diagrams in img/
python assembly_renders.py        # the 3D renders in img/
```

`gen_pcb.py` empties each board and builds it again in the same file. That keeps the stack-up, which KiCad's Python interface
can't write.

## See also

* [Active antenna](../../docs/hardware/antenna.md): the product page
* [ASSEMBLY.md](ASSEMBLY.md): building, measuring and trimming
* [fab_revA/ORDER_JLCPCB.md](fab_revA/ORDER_JLCPCB.md): ordering
* [INTERFACE.md](../INTERFACE.md#antenna-supply): the RF module's side of the supply
