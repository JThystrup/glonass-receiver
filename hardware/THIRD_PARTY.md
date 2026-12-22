# Third-party material

What in this folder comes from others, and on which terms. Everything else is this project's own work, under the [CERN-OHL-P
v2](LICENSE).

## KiCad's libraries

The schematics and boards use symbols and footprints from the [KiCad libraries](https://www.kicad.org/libraries/license/),
made by the KiCad library contributors. Those are licensed under CC-BY-SA 4.0 with an exception: a design that uses them, and
the files made from it, can have any licence.

The exception doesn't cover passing on parts of KiCad's libraries as a collection, changed or not. The parts below are in
this project's own libraries and were adapted from KiCad's, so they stay under [CC-BY-SA
4.0](https://creativecommons.org/licenses/by-sa/4.0/):

| Part | Made from | Changed |
|---|---|---|
| Footprint `Lattice_caBGA256_14x14_P0.8mm_Pad0.35_NSMD` in `lib/footprints/glonass.pretty` | `Package_BGA:BGA-256_14.0x14.0mm_Layout16x16_P0.8mm_Ball0.45mm_Pad0.32mm_NSMD` | 0.35 mm pads, a size that Lattice's layout guide gives |
| Symbols in `lib/symbols/glonass_power.kicad_sym` | KiCad's `power` library | Named after this project's supply rails |
| Symbol `TLV62569DRL` in `lib/symbols/glonass_fpga.kicad_sym` | `Regulator_Switching:TLV62568DRL` | Name, and pin 6 |
| Symbols `TLV75725PDRV_pkg` and `TLV75733PDRV_pkg` in the same file | `Regulator_Linear:TLV75725PDRV` and `TLV75733PDRV` | Pins arranged as on the package |
| Footprint `JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal_Drill0.85mm` in `bms_display/kicad/glonass_bms.pretty` | `Connector_JST:JST_PH_S2B-PH-K_1x02_P2.00mm_Horizontal` | 0.85 mm holes, wider pads |
| Footprint `PinSocket_2x20_P2.54mm_Vertical_Drill1.1mm`, same place | `Connector_PinSocket_2.54mm:PinSocket_2x20_P2.54mm_Vertical` | 1.1 mm holes |
| Footprint `USB_C_Receptacle_HRO_TYPE-C-31-M-12`, same place | the one of that name in `Connector_USB` | Silkscreen trimmed at the board's edge, another 3D model |
| Footprint `VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_AxisVias`, same place | `Package_DFN_QFN:VQFN-16-1EP_3x3mm_P0.5mm_EP1.68x1.68mm_ThermalVias` | Thermal vias moved clear of the solder paste |

KiCad's 3D models aren't included. The boards look for them in your own KiCad installation.

## Lattice's pinout table

[lib/FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv](lib/FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv) is Lattice Semiconductor's pinout
table of the ECP5U-25: document FPGA-SC-02033, revision 2.0, 17 September 2021. Lattice publishes it with the ECP5's
documentation. The file states no copyright and no licence, so this project's licence doesn't cover it.

It's here because `gateware/tools/gen_carrier_lpf.py` reads it, and `tests/test_boards.py` checks the carrier's pin
assignment against it.

## Drawn from data sheets

All other symbols and footprints in `lib/`, `bms_display/kicad/` and `antenna/kicad/` were drawn for this project from the
makers' data sheets. The 3D bodies in `bms_display/kicad/3dmodels/` and `rf_module/3dmodels/` are simple boxes in the parts'
outline sizes, made for this project.

The antenna's simulation results (`antenna/sim/`) are this project's own. [openEMS](https://www.openems.de) and the other
programs that made them aren't included.

## See also

* [LICENSE](LICENSE): the licence of this folder
* [README.md](README.md): what is in it
