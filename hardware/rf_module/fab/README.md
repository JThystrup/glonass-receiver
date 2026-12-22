# Ordering the RF module

The files and settings to have the RF module made, what to check first, and what to know before you change the board.

The first module was made from this design and works in the carrier's socket (**Verified on hardware**). What the module does
is on [its product page](../../../docs/hardware/rf-module.md).

## Files

| File | Use |
|---|---|
| [glonass_rf_JLCPCB.zip](glonass_rf_JLCPCB.zip) | Upload this one for the boards: 6 copper layers, masks, silkscreen, paste, outline and drill file |
| [glonass_rf_gerbers.zip](glonass_rf_gerbers.zip) | The same files, plus the fab, courtyard and comment layers, a drill map and the job file, for another board house |
| [glonass_rf_BOM_jlcpcb.csv](glonass_rf_BOM_jlcpcb.csv) | The assembly BOM: 20 lines, 40 parts |
| [glonass_rf_cpl_jlcpcb.csv](glonass_rf_cpl_jlcpcb.csv) | The placement file: the same 40 parts, all on the top side |
| [glonass_rf_cpl_kicad.csv](glonass_rf_cpl_kicad.csv) | The positions as KiCad writes them, with the holes and test pads |

## PCB options

| Option | Value |
|---|---|
| Layers, size | 6 layers, 40 x 40 mm, corners rounded to 1.5 mm |
| Thickness | **1.6 mm.** J101 is an edge-mount SMA for a board of 0.062 inch (1.575 mm), and it grips the board's edge |
| Stack-up | **JLC06161H-2116A,** with impedance control |
| Impedance | 50 ohm single-ended, coplanar with ground, on L1 over L2: 0.235 mm track, 0.20 mm gap |
| Surface finish | ENIG |
| Smallest track and gap | 0.127 mm |
| Smallest hole | 0.2 mm, in 0.4 mm vias |

> **Warning:** Don't accept another stack-up without working out the RF tracks again. Their width belongs to the 0.1164 mm of
> 2116 prepreg between L1 and L2 ([stack-up and impedance](../../DESIGN.md#stack-up-and-impedance)).

## Before you order

1. **Pick the parts by hand.** Eleven of the 20 BOM lines have no LCSC number, and JLCPCB's automatic choice for them is
   often wrong. The SMA connector J101 and the oscillator X301 need another source. [The BOM's page](../bom/README.md) has
   the list.
2. **Compare every part with a direction in the placement preview.** The placement file has KiCad's rotations as they are,
   and JLCPCB's own footprints can be turned against KiCad's. For the SOT-23-5 package (U401) they are, by 180 degrees. Also
   check U201 (pin 1), FL201, X301 and J401.
3. **For a new revision,** first cut the ground planes away under the SMA connector's centre pad: [Known
   weakness](../../DESIGN.md#known-weakness-the-sma-connectors-pad).

## What the design-rule check reports

KiCad reports four remarks and nothing unconnected, and the board matches its schematic. Leave all four as they are:

* **C101 and C104 overlap,** once with their courtyards and once with their silkscreens. Only one of the two is ever fitted.
  They stand this close so that the empty one leaves no stub on the antenna's track.
* **The solder mask clips J101's silkscreen,** twice. It only looks untidy.

## If you change the board

* **Give a new supply pour a higher priority than the ground pour.** On F.Cu the supply pours have priority 1 and the ground
  pour 0. With equal priorities the ground takes the area first, the supply pours stay empty, and KiCad reports connections
  as missing.
* **Keep the ground pours connected to their pads without thermal reliefs.** The thin spokes of a relief add inductance to
  the RF return path.
* **Keep the slash in the net class patterns.** A label on a sheet gives a net name with a slash (`/ANT`, `/LNA2_IN`), a
  power symbol or a global label one without. A pattern `ANT` doesn't match `/ANT`, and nothing warns you: the RF tracks then
  get the default width of 0.2 mm, which is 55 ohm.
* **Keep the ground vias close together.** 127 of them, 0.4 / 0.2 mm, join the ground layers: 1.5 to 2 mm apart along the RF
  tracks, and at most 3.5 mm apart elsewhere. A twentieth of a wavelength in the board, the usual limit, is about 4.5 mm.
* **Plot the Gerbers with "Subtract soldermask from silkscreen" on,** as these were.

## A 3D model for an enclosure

```bash
cd hardware/rf_module
kicad-cli pcb export step --output fab/glonass_rf.step --force --no-dnp --subst-models glonass_rf.kicad_pcb
```

`--no-dnp` leaves out C104, which would stand inside C101. If KiCad says `Could not add 3D model`, a model is missing. Two of
them come from [3dmodels/](../3dmodels/README.md), the others from KiCad's own library.

## See also

* [The BOM](../bom/README.md)
* [DESIGN.md](../../DESIGN.md#rf-module): the reasons and the arithmetic behind the module
* [INTERFACE.md](../../INTERFACE.md): its header, levels and register settings
