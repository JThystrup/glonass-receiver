# Battery and display board, rev A

A board that stacks on the carrier: one LiPo cell with USB-C charging, a 5 V supply for the carrier, and a 2.7" e-paper
display.

**Status: Not yet tested** from a cell. The first board sits on the first carrier, whose STM32 drives its panel (**Verified
on hardware**). Its charger, boost converter and fuel gauge haven't run from a cell yet.

It has the carrier's 68 x 62 mm outline. It stands on 12 mm standoffs on the carrier's corner holes, and its 2 x 20 socket
plugs onto the carrier's J6.

| To | Go to |
|---|---|
| read an introduction | [the product page](../../docs/hardware/top-board.md) |
| see how it works, and why | [SPEC.md](SPEC.md) |
| read the schematic | [glonass_bms_schematic.pdf](fab_revA/drawings/glonass_bms_schematic.pdf) |
| order it, and power it up for the first time | [fab_revA/ORDER_JLCPCB.md](fab_revA/ORDER_JLCPCB.md) |
| build the firmware for it | [firmware/stm32](../../firmware/stm32/README.md), with `BMS=1` |

## The files

| File | What |
|---|---|
| [kicad/](kicad) | The project, `glonass_bms.kicad_pro`, with its symbols, footprints and 3D bodies |
| [fab_revA/](fab_revA) | Gerbers, BOM, placement file and drawings, as ordered |
| [tools/](tools) | The scripts that draw the schematic, place and route the board, check it and make the manufacturing files |

The board passes KiCad's design-rule check with nothing unconnected, and matches its schematic.

## Layers

| Layer | Use |
|---|---|
| F.Cu | The display side: a ground pour and the wide power tracks. VSYS runs 1.2 mm wide from C3 to the boost converter, VBAT 1.2 mm from C4 to Q4, and +5V_OUT 1.2 mm from C23 to FB1 beside J2 pin 2 (about 56 mm, 23 mohm). There are also about 95 mm of signals. All of them are slow, except the gate drive of the e-paper booster (`EPD_GDR`, 6.5 mm), which switches only while the panel refreshes. TP14 and TP15, two bare pads, are on the strip above the panel |
| In1.Cu | Signals, filled with ground |
| In2.Cu | Solid ground, 0.21 mm from B.Cu. It has no tracks at all |
| B.Cu | All parts, short signals, VBUS (0.8 mm), the boost converter's loop and the e-paper booster's switch node, with a ground pour |

There is no copper within 3.3 mm of the centre of a mounting hole on F.Cu or B.Cu.

## Regenerating the board

Everything in `kicad/` is drawn by scripts. To change the board, edit the scripts and run them in this order.

> **Warning:** The scripts overwrite the KiCad files and `fab_revA/`. Work on a copy, or be ready to restore them with git.

They need KiCad 10. Where a line says `kicad-python`, use the Python that comes with KiCad (`C:\Program
Files\KiCad\10.0\bin\python.exe`).

```bash
cd hardware/bms_display/tools
kicad-python gen_footprints.py    # 1. kicad/glonass_bms.pretty
python gen_schematic.py           # 2. the schematic, one A3 sheet
python check_schematic.py         # 3. ERC, and the netlist pin by pin against the intended one
kicad-python gen_pcb.py           # 4. the placed board, with its mechanical checks
kicad-python route.py all         # 5. planes, hand routes, Freerouting, stitching vias, pours
python make_fab.py                # 6. fab_revA/: gerbers, drill files, BOM, placement file, drawings, FAB_NOTES.md
python check_jlc_rotation.py      # 7. the placement file against JLCPCB's own footprints, pin by pin
```

* **Step 1.** Four footprints are KiCad's own, changed for this board. [THIRD_PARTY.md](../THIRD_PARTY.md) says which, and
  what changed. If a part changes size, first run `gen_3dmodels.py` with the Python that comes with FreeCAD: it writes the
  simple box bodies in `kicad/3dmodels/`.
* **Step 4** empties the board file and builds it again in place, which keeps the stack-up. It checks the parts against the
  RF module's height, its SMA and its screws, the standoffs, the panel's cable, and the decoupling capacitors against their
  pins.
* **Step 5** needs [Freerouting](https://github.com/freerouting/freerouting) 2.5 as a JAR, and a Java 25 runtime. Set
  `FREEROUTING_JAR` to the JAR, and `FREEROUTING_JAVA` to the `java` program if it isn't on the path.
  * The native `freerouting-cli.exe` of version 2.5.0 crashes and hangs on this board: don't use it.
  * Freerouting reports about 20 to 25 unrouted connections. Those are the locked hand routes and the plane, as it sees them.
    KiCad's own check, 0 unconnected, is what counts. If something is open after the import, the script routes once more from
    the saved board.
  * Run step 4 before every step 5. Otherwise the hand routes are added twice.
* **Step 6** stops if two holes are too close. KiCad's check doesn't measure the distance from a round hole to a slot, so
  `check_holes.py` reads the drill files and does. It also stops if a 3D model is missing.
* **Step 7** needs the internet. It fetches JLCPCB's footprint for every part and keeps them in the system's temporary
  folder.

## See also

* [Battery and display board](../../docs/hardware/top-board.md): the product page
* [MECHANICAL_PLAN.md](../MECHANICAL_PLAN.md): the stack, the battery and an enclosure
* [PARTS_TO_BUY.md](../PARTS_TO_BUY.md): the panel, a cell and the standoffs
