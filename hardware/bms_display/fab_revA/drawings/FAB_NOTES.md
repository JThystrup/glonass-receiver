# Fabrication notes: glonass_bms rev A (battery + e-paper top board)

Written by `tools/make_fab.py` from the job file and the drill files. JLCPCB needs only the order form, the
gerber zip and the job file (see `../ORDER_JLCPCB.md`); this page is for a fab that wants a drawing.

| Item | Value |
|---|---|
| Board | 68.0 x 62.0 mm (the job file's 68.1 x 62.1 includes the 0.1 mm outline stroke), 4 corner radii R2, outline in `Edge_Cuts.gm1` |
| Layers | 4 copper: F.Cu (L1), In1.Cu (L2, signals + GND fill), In2.Cu (L3, solid GND), B.Cu (L4, all parts) |
| Finished thickness | 1.60 mm |
| Copper | outer 1 oz (35 um), inner 0.5 oz (15.2 um) (JLC04161H-7628) |
| Impedance control | none (`ImpedanceControlled: False` in the job file) |
| Material | FR-4, Tg 150 C or more |
| Surface finish | ENIG (0.5 mm pitch QFN / DFN / FPC pads) |
| Solder mask / silk | both sides; vias tented; silk text 1.0 mm / 0.15 mm stroke |
| Plated slots | J1 shell legs (0.6 mm wide) |
| Panel | single board; no V-score (parts overhang the top and right edges) |

| Design rules (job file) | Track to track | Min track |
|---|---|---|
| Outer | 0.15 mm | 0.12 mm |
| Inner | 0.15 mm | 0.15 mm |

## Stack-up

| Layer | Type | Material | Thickness (mm) | Er |
|---|---|---|---|---|
| F.Cu | Copper |  | 0.035 |  |
| F.Cu/In1.Cu | Dielectric | 7628 | 0.2104 | 4.4 |
| In1.Cu | Copper |  | 0.0152 |  |
| In1.Cu/In2.Cu | Dielectric | FR4 | 1.065 | 4.6 |
| In2.Cu | Copper |  | 0.0152 |  |
| In2.Cu/B.Cu | Dielectric | 7628 | 0.2104 | 4.4 |
| B.Cu | Copper |  | 0.035 |  |

## Drill table

| File | Tool | Diameter (mm) | Holes |
|---|---|---|---|
| glonass_bms-NPTH.drl | T1 | 0.650 | 2 |
| glonass_bms-NPTH.drl | T2 | 0.850 | 2 |
| glonass_bms-NPTH.drl | T3 | 2.700 | 4 |
| glonass_bms-PTH.drl | T1 | 0.200 | 4 |
| glonass_bms-PTH.drl | T2 | 0.250 | 167 |
| glonass_bms-PTH.drl | T3 | 0.300 | 26 |
| glonass_bms-PTH.drl | T4 | 0.600 | 4 |
| glonass_bms-PTH.drl | T5 | 0.850 | 2 |
| glonass_bms-PTH.drl | T6 | 1.100 | 40 |

Smallest plated hole 0.20 mm (U1's thermal vias, 0.15 mm ring); vias 0.5 / 0.25 mm (0.125 mm ring) and 0.6 / 0.3 mm. Tolerances: the fab's standard (JLCPCB: outline +-0.2 mm, plated holes +0.13 / -0.08 mm).

Hole spacing, slots included (`tools/check_holes.py`; KiCad's DRC does not measure holes to slots): closest via pair 0.434 mm (JLCPCB minimum 0.20 mm), closest pair of component holes 0.634 mm (0.45 mm). J1's plated slots: 0.60 mm wide, at least 2.0 times as long as wide (JLCPCB: 0.35 mm on 4 layers, 2 times).
