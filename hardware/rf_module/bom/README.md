# RF module: bill of materials

The module's 40 parts in 20 lines, how to pick the ones without an order number, and which parts not to replace.

| File | Use |
|---|---|
| [glonass_rf_BOM.csv](glonass_rf_BOM.csv) | The full list, for a quote or a distributor. It has a recommended rating for every part, and a 21st line for C104, which isn't fitted |
| [glonass_rf_BOM_jlcpcb.csv](../fab/glonass_rf_BOM_jlcpcb.csv) | The same list in JLCPCB's format, without C104 |

## Pick these by hand

> **Warning:** JLCPCB's BOM tool matches a line without an LCSC number by its text and ignores the package. For this BOM it
> chose 0805, 01005 and 0201 parts for 0402 pads, X5R for X7R, and a 300 ohm bead for the 600 ohm one. The comment in the
> assembly BOM names the package for that reason. Check each line all the same.

| Parts | What to pick |
|---|---|
| C101, C208, C209 | 47 pF, C0G, 50 V, 5 %, 0402 |
| C102, C207 | 100 pF, C0G, 50 V, 5 %, 0402 |
| C103, C201 to C206, C301 | 100 nF, X7R, 25 V (16 V at least), 0402 |
| C302 | 10 nF, X7R, 25 V, 0402 |
| C401, C402, C403 | 1 uF, **X7R,** 16 V, 0603 |
| L401 | ferrite bead, 600 ohm at 100 MHz, 200 mA or more, 0603 |
| R301 | 0 ohm, 0402 |
| R401, R402 | 10 kohm, 1 %, 0402 |
| R405 to R412 | 33 ohm, 1 %, 0402 |
| J101 | Amphenol 132289, edge-mount SMA |
| X301 | ECS-TXO-20CSMV4-192-AN-TR, 19.2 MHz TCXO |

For J101 and X301, have JLCPCB source the part, send your own, or solder it yourself.

## Parts not to replace

* **U201, MAX2769BETI/V+,** is the receiver itself and has no second source. Order it with the `/V+` at the end. Stocks are
  small and the lead time is long, so get it before you order the boards. The same goes for J401, FTSH-110-02-L-DV.
* **C101 or C104,** never both. C101 is fitted and feeds the input for an active antenna. C104 would feed the input for a
  passive one ([signal chain](../../DESIGN.md#signal-chain)).
* **C0G stays C0G.** CLF1 and CLF2 are in the PLL's loop filter. C101, C102, C104, C207, C208 and C209 are on the RF side. An
  X7R part there changes with voltage and temperature.
* **CLF2, GRM1885C1H103JA01J,** has an equal from another maker: TDK C1608C0G1H103J080AA.
* **C401 to C403 are X7R.** A small X5R part can lose most of its capacitance under DC voltage, and the regulator U401 needs
  that capacitance to stay stable.
* **L101, LQW15AN47NG00D,** is wire-wound, with a high Q. It sits on the antenna's track ahead of every amplifier, so its
  loss adds directly to the noise figure. A cheap multilayer inductor isn't a substitute.
* **D101** has three properties to keep: [Antenna input](../../DESIGN.md#antenna-input).
* **J101** needs a board of 0.062 inch (1.575 mm).

## See also

* [Ordering the RF module](../fab/README.md)
* [PARTS_TO_BUY.md](../../PARTS_TO_BUY.md): the screws and standoffs
