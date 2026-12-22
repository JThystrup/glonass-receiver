# 3D bodies for two parts

Two footprints of the RF module ask for a 3D model that KiCad 10 doesn't have. These two files are simple bodies in their
place.

| File | Part | Body |
|---|---|---|
| [D_0402_1005Metric.step](D_0402_1005Metric.step) | D101, SP0402B-ULC-01ETG | 1.0 x 0.5 x 0.5 mm. The part works in both directions, so it needs no mark |
| [TQFN-28-1EP_5x5mm_P0.5mm_EP3.25x3.25mm.step](TQFN-28-1EP_5x5mm_P0.5mm_EP3.25x3.25mm.step) | U201, MAX2769BETI/V+ | 5.0 x 5.0 x 0.75 mm, with a dot at pin 1 |

They have the parts' outline sizes, which is enough for the 3D view and for checking clearances. They were drawn in FreeCAD
for this project.

The board finds them at `${KIPRJMOD}/3dmodels/`. All other models on the board come from KiCad's own library. If you want the
makers' models, save them here under the same two names.

## See also

* [Ordering the RF module](../fab/README.md#a-3d-model-for-an-enclosure): how to export the whole board
