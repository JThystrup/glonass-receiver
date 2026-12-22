# Hardware design files

The receiver's four boards: KiCad projects, schematics, manufacturing files, and the reasons behind the design.

New to the project? Start with [the hardware overview](../docs/hardware/README.md). It shows how the boards fit together, and
it has a page with the specs and pinouts of each one. This folder is for making, changing and checking the boards.

## The four boards

| Board | Size | Main parts | Status |
|---|---|---|---|
| **RF module.** Turns the antenna's signal into a 19.2 MHz clock and 2-bit I and Q samples | 40 x 40 mm, 6 layers | MAX2769B receiver chip, SAW filter, 19.2 MHz oscillator | **Verified on hardware** in the carrier's socket |
| **Carrier, Rev D.** Finds and tracks the satellites and works out the position | 68 x 62 mm, 8 layers | Lattice ECP5 FPGA (LFE5U-25F), STM32G473 microcontroller, 32 MB of SDRAM, FT2232H for USB | **Verified on hardware:** it runs the receiver |
| **Battery and display board, rev A.** Stacks on the carrier, powers it from one LiPo cell and shows the position | 68 x 62 mm, 4 layers | BQ24074 charger, TPS61023 boost converter, MAX17048 fuel gauge, 2.7" e-paper panel | **Not yet tested** from a cell. Its panel works on the first carrier |
| **Active antenna, rev A.** A patch and its amplifier, bolted back to back | Two boards of 80 x 80 mm: 2 layers of RO4350B, and 4 layers of FR-4 | Quadrature hybrid, two BGA725L6 amplifiers, SAW filter | **Not yet tested:** boards made, not yet assembled or measured |

The RF module and the carrier are enough for a receiver, with a bought active antenna that covers GLONASS. Every result comes
from one board of each kind.

## Where everything is

| | RF module | Carrier | Battery and display board | Antenna |
|---|---|---|---|---|
| Specs, pinout | [rf-module.md](../docs/hardware/rf-module.md) | [carrier.md](../docs/hardware/carrier.md) | [top-board.md](../docs/hardware/top-board.md) | [antenna.md](../docs/hardware/antenna.md) |
| KiCad project | [glonass_rf](rf_module/glonass_rf.kicad_pro) | [glonass_carrier](carrier/glonass_carrier.kicad_pro) | [glonass_bms](bms_display/kicad/glonass_bms.kicad_pro) | [glonass_lna](antenna/kicad/glonass_lna.kicad_pro), [patch_board](antenna/kicad/patch_board.kicad_pro) |
| Schematic | [PDF](rf_module/glonass_rf.pdf) | [PDF](carrier/glonass_carrier_schematic_revD.pdf), 9 pages | [PDF](bms_display/fab_revA/drawings/glonass_bms_schematic.pdf) | [PDF](antenna/glonass_lna_schematic.pdf) (amplifier) |
| Parts list | [bom/](rf_module/bom/README.md) | [BOM.csv](carrier/BOM.csv) | [glonass_bms_bom.csv](bms_display/kicad/glonass_bms_bom.csv) | [glonass_lna_bom.csv](antenna/kicad/glonass_lna_bom.csv) |
| Manufacturing files | [fab/](rf_module/fab) | [fab_revD/](carrier/fab_revD) | [fab_revA/](bms_display/fab_revA) | [fab_revA/](antenna/fab_revA) |
| How to order | [fab/README.md](rf_module/fab/README.md) | [ORDER_JLCPCB.md](carrier/fab_revD/ORDER_JLCPCB.md) | [ORDER_JLCPCB.md](bms_display/fab_revA/ORDER_JLCPCB.md) | [ORDER_JLCPCB.md](antenna/fab_revA/ORDER_JLCPCB.md) |
| First power-up | [bring-up, step 6](../docs/CARRIER_BRINGUP.md#6-rf-module-and-clkout-on-a7) | [bring-up](../docs/CARRIER_BRINGUP.md), [first-article checks](carrier/FIRST_ARTICLE.md) | [in the order notes](bms_display/fab_revA/ORDER_JLCPCB.md#first-power-up) | [ASSEMBLY.md](antenna/ASSEMBLY.md) |
| How and why it works | [DESIGN.md](DESIGN.md#rf-module) | [DESIGN.md](DESIGN.md#carrier), [LAYOUT_PARAMS.md](carrier/LAYOUT_PARAMS.md) | [SPEC.md](bms_display/SPEC.md) | [README.md](antenna/README.md) |

## Shared documents

| Document | What it's for |
|---|---|
| [DESIGN.md](DESIGN.md) | The reasons, the arithmetic and the traps behind the RF module and the carrier |
| [INTERFACE.md](INTERFACE.md) | The contract between those two: header, levels, clock plan and register settings |
| [FIRMWARE_REQUIRED.md](FIRMWARE_REQUIRED.md) | What firmware has to set, and the hazards that no design-rule check finds |
| [MECHANICAL_PLAN.md](MECHANICAL_PLAN.md) | The height and outline of the stack, and a plan for an enclosure |
| [PARTS_TO_BUY.md](PARTS_TO_BUY.md) | What the board orders don't include: standoffs, screws, cables, a cell, the panel |
| [lib/](lib) | Symbols and footprints that the RF module and the carrier share, Lattice's pinout table, and `carrier_pin_allocation.json`: the net on every FPGA ball, which the gateware's scripts read |

## Open a project

You need [KiCad](https://www.kicad.org/download/) 10. Open the `.kicad_pro` file. There's nothing to install: the symbols and
footprints that aren't KiCad's own are in this folder, and the projects find them by relative paths. So keep the folders
where they are.

KiCad's checks should give you this:

| Project | Electrical rules | Design rules |
|---|---|---|
| RF module | 2 warnings: two short ends of wire | 1 error and 3 warnings, [all intended](rf_module/fab/README.md#what-the-design-rule-check-reports) |
| Carrier | 1 warning: a supply flag on pin PA10 | 16 warnings, [all accepted](carrier/LAYOUT_PARAMS.md) |
| Battery and display board, amplifier, patch | none | none |

No board has anything unconnected, and each one matches its schematic. The patch board has no schematic.

> **Note:** The KiCad, Gerber, BOM and placement files are the ones the boards were made from. That's why some notes in them
> are out of date, or name documents that aren't published. [DESIGN.md](DESIGN.md#names-on-the-schematic-sheets) explains
> them.

## Licence

The hardware is under the [CERN-OHL-P v2](LICENSE), the permissive version of the CERN Open Hardware Licence. A few files
come from others and keep their own terms: [THIRD_PARTY.md](THIRD_PARTY.md).

## See also

* [Hardware overview](../docs/hardware/README.md)
* [What you need](../docs/getting-started/what-you-need.md) to build a receiver
* [Status](../docs/STATUS.md): what has been verified, and what is still open
