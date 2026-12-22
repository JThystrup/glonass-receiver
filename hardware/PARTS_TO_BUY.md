# Parts to buy outside the board orders

Connectors, cables, standoffs, screws and a few loose parts that an assembly house doesn't supply with the boards.

The orders ([carrier](carrier/fab_revD/ORDER_JLCPCB.md), [top board](bms_display/fab_revA/ORDER_JLCPCB.md),
[antenna](antenna/fab_revA/ORDER_JLCPCB.md), [RF module](rf_module/fab/README.md)) cover the boards and the parts soldered to
them. Part numbers and prices are from November 2026: check both in the cart. The Amazon links are searches, so pick a
listing yourself.

> **Warning:** Buy SMA, not RP-SMA. An RP-SMA plug has a hole where the pin should be, and makes no contact.

## 1. Antenna

| Qty | Part | DigiKey, Mouser | Amazon | Note |
|---|---|---|---|---|
| 10 cm | Probe rods: 1.3 mm solid copper wire (16 AWG is 1.29 mm) | only as 100 ft spools (about $185) | [16 AWG solid bare copper wire](https://www.amazon.com/s?k=16+AWG+solid+bare+copper+wire) | Two pieces of 4 mm for J1 and J3, and some spare. They go through 1.5 mm plated holes |
| 3 + 3 | M3 x 8 mm pan-head screws and M3 nuts, stainless | | the screw kit below | They hold the two boards together ([ASSEMBLY.md](antenna/ASSEMBLY.md), step 5). They have to be metal, because they also join the two grounds |
| 1 | Antenna cable: SMA plug to SMA plug, RG316, about 1 m | Crystek CCSMA-MM-RG316DS-36 (91 cm), [DigiKey](https://www.digikey.com/en/products/detail/crystek-corporation/CCSMA-MM-RG316DS-36/1867562); or Amphenol 135103-01-M1.00 (one right-angle plug, 1 m), [DigiKey](https://www.digikey.com/en/products/detail/amphenol-rf/135103-01-M1-00/4865184) | [RG316 SMA male to SMA male, 1 m](https://www.amazon.com/s?k=RG316+SMA+male+to+SMA+male+cable+1m), or [with a right angle at one end](https://www.amazon.com/s?k=RG316+SMA+male+right+angle+to+SMA+male+1m) | J2 and the RF module's SMA are both jacks. The cable carries the antenna's 2.8 V supply, so there can't be a DC block or any other adapter that stops DC |
| 0 or 1 | J2: Amphenol 132134 SMA jack | [DigiKey](https://www.digikey.com/en/products/detail/amphenol-rf/132134/1011907), [Mouser 523-132134](https://www.mouser.com/ProductDetail/Amphenol-RF/132134?qs=b8dDPpdgesvQEpS4IQp3aA%3D%3D) (about $7.75) | | Only if you ordered the LNA board without J2 |
| 1 | For measuring the bare patch: a short RG316 cable with SMA plugs, cut in half to make two pigtails | Crystek CCSMA-MM-RG316DS-6 (15 cm), [DigiKey](https://www.digikey.com/en/products/detail/crystek-corporation/CCSMA-MM-RG316DS-6/1964573) | [RG316 SMA male to SMA male, 15 cm](https://www.amazon.com/s?k=RG316+SMA+male+to+SMA+male+cable+15cm), cheaper to cut up | [ASSEMBLY.md](antenna/ASSEMBLY.md), step 4 |
| 1 | A vector network analyser (VNA) that reaches 1.7 GHz, if you don't have one | | [NanoVNA V2 (SAA-2N)](https://www.amazon.com/s?k=NanoVNA+V2+SAA-2N), to 3 GHz, or [LiteVNA](https://www.amazon.com/s?k=LiteVNA), to 6.3 GHz | The NanoVNA-H4 is rated only to 1.5 GHz |
| 3 (optional) | Legs for the bench: M3 x 25 mm hex standoffs, female-female | Keystone 24448 (aluminium, 5.5 mm hex), [DigiKey](https://www.digikey.com/en/products/detail/keystone-electronics/24448/1532947) | [M3 x 25 mm female-female standoffs](https://www.amazon.com/s?k=M3+25mm+female+female+hex+standoff) | See below |

**Legs for the bench.** J2 points straight down from the LNA board, so the antenna can't lie flat on a table.

* **Fitting:** the legs replace the nuts. The M3 x 8 mm screws go through both boards (3.1 mm) and about 4.9 mm into the
  legs.
* **Base plate:** screw the legs to a plate. The three holes leave the board's centre on the line between two of the legs, so
  the weight of a cable at the SMA's corner tips a free-standing antenna over.
* **Cable:** use a right-angle plug at the antenna's end. The jack is about 10 mm tall (an estimate), and a straight plug
  would need much longer legs.

## 2. Receiver: RF module and top board

| Qty | Part | DigiKey, Mouser | Amazon | Note |
|---|---|---|---|---|
| 4 + 4 + 8 | RF module: M2 x 7 mm nylon hex standoffs, 0.5 mm nylon washers, M2 x 4 mm screws | not found there. Newark: 61AC7694 (Essentra HTSN-M2-7-5-1) and 25AK0908 (washer MP008054) | | The mated connectors stand 7.47 mm high. Use 7 mm and the 0.5 mm washer, never 8 mm. Lines 71 to 73 of the carrier's [BOM.csv](carrier/BOM.csv) |
| 3 | M2.5 x 12 mm hex standoffs, female-female, 5 mm hex | Würth 970120154 (brass), [DigiKey](https://www.digikey.com/en/products/result?keywords=970120154) or [Mouser](https://www.mouser.com/c/?q=970120154), about $0.53 | [M2.5 brass standoff kit](https://www.amazon.com/s?k=M2.5+brass+hex+standoff+kit) | Between the carrier's H2 to H4 and the top board |
| 6 | M2.5 x 5 mm screws | | the screw kit below | Two for each standoff |
| 1 + 1 + 1 | For H1: a 12 mm spacer no more than 3.8 mm across, an M2 x 18 mm screw and an M2 nut | no spacer under 3.8 mm found | [brass tube, 3 mm outside](https://www.amazon.com/s?k=brass+tube+3mm+OD+2.2mm+ID), 2.2 mm or more inside, cut to 12 mm | H1 is 2.0 mm from the RF module's edge, so smaller is better. You can also leave H1 empty |
| strips | Double-sided foam tape, about 1 mm thick | | [1 mm double-sided foam tape](https://www.amazon.com/s?k=1mm+double+sided+foam+tape) | Holds the panel on the top board, inside the corner marks |
| 1 | E-paper panel: Good Display GDEY027T91 (2.7", 264 x 176, SSD1680) | | [Waveshare 2.7" raw panel](https://www.amazon.com/s?k=Waveshare+2.7+inch+e-Paper+raw+display) | From Good Display, or Waveshare's raw 2.7" panel, whose V2 is the same one. Get the bare panel, not the HAT and not the module with a board |
| 1 | LiPo cell, one cell, protected, 2000 mAh or more, with a JST PH 2.0 plug | Adafruit 2011 (2000 mAh, 60 x 36 x 7 mm), [DigiKey 1528-1857-ND](https://www.digikey.com/en/products/detail/adafruit-industries-llc/2011/6612469), about $12.50 | | Adafruit and SparkFun put + on pin 1, as J3 expects. Check with a meter all the same: other packs come wired both ways |

**Screw kit:** one [assortment of M2, M2.5 and M3 stainless screws and
nuts](https://www.amazon.com/s?k=M2+M2.5+M3+stainless+steel+pan+head+screw+nut+assortment+kit) covers all the screws and nuts
above.

## 3. For an enclosure

If you build one from the [mechanical plan](MECHANICAL_PLAN.md):

* **Inserts:** brass heat-set inserts for a printed base, 4 x M2.5 and 1 x M2
  ([search](https://www.amazon.com/s?k=M2.5+brass+heat+set+inserts)).
* **Standoffs:** M2.5 x 12 mm male-female (Würth 971120154, brass) in place of the female-female ones. They screw into the
  inserts.
* **Cable inside the receiver:** a right-angle SMA plug to an SMA bulkhead jack, RG316, about 15 cm: Amphenol
  [135111-03-06.00](https://www.amphenolrf.com/135111-03-06-00.html), or an [Amazon
  search](https://www.amazon.com/s?k=SMA+male+right+angle+to+SMA+female+bulkhead+RG316+15cm).
* **Antenna unit:**
  * an SMA feed-through or a cable gland, and an O-ring;
  * [self-amalgamating tape](https://www.amazon.com/s?k=self+amalgamating+tape) for an SMA joint outdoors;
  * for a long fixed run, an LMR-200 or LMR-240 cable with SMA plugs, and a surge arrestor for GNSS that passes DC.

## See also

* [MECHANICAL_PLAN.md](MECHANICAL_PLAN.md): where these parts go
* [Antenna](../docs/hardware/antenna.md), [battery and display board](../docs/hardware/top-board.md), [RF
  module](../docs/hardware/rf-module.md)
