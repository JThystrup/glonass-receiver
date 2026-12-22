# Hardware design record

The reasons, the arithmetic and the traps behind the RF module and the carrier board.

Both boards are built and work together (**Verified on hardware** on the first board of each kind: [bring-up
record](../docs/CARRIER_BRINGUP.md)). The figures on this page are calculated or come from data sheets, unless the text says
that something was seen on a board. No RF figure has been measured yet.

| If you want | Read |
|---|---|
| the header between the two boards, the levels and the register settings | [INTERFACE.md](INTERFACE.md) |
| what firmware has to set, and the hazards no design-rule check finds | [FIRMWARE_REQUIRED.md](FIRMWARE_REQUIRED.md) |
| the carrier's stack-up, net classes, lengths and placement | [carrier/LAYOUT_PARAMS.md](carrier/LAYOUT_PARAMS.md) |
| the antenna; the battery and display board | [antenna/README.md](antenna/README.md); [bms_display/README.md](bms_display/README.md) |

## Names on the schematic sheets

The design files are kept exactly as they were fabricated. Some notes on the carrier's sheets name working documents that
aren't published. This is what those notes refer to:

| On the sheet | What it means |
|---|---|
| `DRAFTING.md` A5 | SDRAM_CLK leaves ball `R5` through an output DDR register, so it needs no clock-capable ball |
| `DRAFTING.md` A7 | The STM32 has no crystal, on purpose: [Clocking](#clocking) |
| `DRAFTING.md` A10 | The carrier's own harmonics in the band are accepted, and distance keeps them from the RF module: [Clocking](#clocking) |
| `DRAFTING.md` A11 | Buck and linear regulators behind a load switch that USB enumeration controls: [power tree](#carrier-power-tree-and-vbus-budget) |
| `DRAFTING.md` A12 | The crystal Y1 is fitted and R19 is not. Never fit both: [Clocking](#clocking) |
| `BUILD_STATUS.md` | J6 pin 2 carries less than about 0.2 A. Y1 is an 18 pF crystal, so C20 and C21 are 27 pF. The output capacitance of U4 is C12 plus the FPGA's core capacitors |
| `REVIEW_FINDINGS.md` | An internal review log. Nothing in it is needed to use the board |

Some notes on the sheets are out of date:

* **Carrier:** the FPGA_IO sheet suggests a PLL VCO of 768 MHz, and the SDRAM sheet asks for a 96 MHz SDRAM clock. The
  gateware runs the VCO at 576 MHz and the SDRAM at 48 MHz ([FW-9 and FW-12](FIRMWARE_REQUIRED.md)).
* **RF module:** the sheet names R403, R404, TP301 and TP401, which aren't on the board. SHDN and IDLE have only their
  pull-ups, R401 and R402. The lock flag PLL_LD is on header pin 19. "Both fitted" for C101 and C104 no longer applies: [fit
  one of them](#signal-chain).

## How this design comes up dead

Each of these gives a board that powers up, draws the right current and doesn't receive, or doesn't start at all. They cost
nothing to prevent and a long time to find.

| Trap | What happens | Detail |
|---|---|---|
| `INT_PLL` is set at power-up | The local oscillator comes up at 1593.6 MHz, 8.4 MHz low. No channel is where the receiver looks, and the lock flag is high all the same | [FW-1](FIRMWARE_REQUIRED.md) |
| `LNAMODE` follows the antenna's current at power-up | With an antenna that draws less than 1.1 mA the chip listens to LNA1, which isn't connected | [FW-2](FIRMWARE_REQUIRED.md) |
| `IQEN` and `PGAQEN` are clear at power-up | I looks normal, Q is silent or stuck | [FW-6](FIRMWARE_REQUIRED.md) |
| FT2232H `TEST` (pin 13) floats | Erratic or dead USB | [HW-1](FIRMWARE_REQUIRED.md) |
| FT2232H `PWRSAV#` (pin 59) floats | The chip can suspend itself | [HW-2](FIRMWARE_REQUIRED.md) |

## RF module

### Signal chain

```
SMA --+-- ESD diode -- 47 pF -- LNA2 (pin 25) --[LNA]-- LNAOUT (2) -- 47 pF -- SAW -- 47 pF -- MIXIN (5) --[mixer, ADC]
      |
      +-- 47 nH -- ANTBIAS (pin 3)
```

LNAOUT and MIXIN are matched to 50 ohm inside the MAX2769B, so the SAW filter needs no matching parts, only a DC block on
each side.

C101 feeds LNA2 and is fitted. C104 would feed LNA1 and is not: fit one of them, never both. The two capacitors stand pad to
pad, because the empty one leaves an open stub on the most sensitive net of the board. Keep that stub to about 1 mm.

### SAW filter

FL201 is the B39162B8813P810 (Qualcomm RF360). The B39162B7560P810 has the same 1.1 x 0.9 mm package and the same pins.

| Data-sheet figure | B8813 (fitted) | B7560 |
|---|---|---|
| Band specified for GLONASS | 1597.55 to 1605.89 MHz | the same |
| Insertion loss there | 1.2 dB typical, 1.9 dB maximum | 1.7 dB, 2.4 dB |
| Group-delay ripple there | 3 ns typical, 12 ns maximum | 1.6 ns, 5 ns |
| Rejection at 1710 to 1785 MHz | **37 dB** minimum, 39 dB typical | **23 dB** minimum, 31 dB typical |
| VSWR in band | 1.55 typical, 1.9 maximum | 1.3, 2.0 |
| Temperature | -30 to +85 °C | -40 to +85 °C |

* **The passband fits with almost no margin.** The 14 channels with their main lobes span about 1597.56 to 1605.88 MHz. The
  specified band clears that by 13 kHz at the bottom and 15 kHz at the top.
* **Why the B8813.** 1710 to 1785 MHz is where a phone transmits in LTE band 3, at up to +23 dBm. The B8813 guarantees 14 dB
  more rejection there, and loses 0.5 dB less in band.
* **What that costs.** Each GLONASS satellite has its own frequency, so group-delay ripple becomes a different range error
  for each channel: 0.90 m typical and 3.60 m maximum, against 0.48 m and 1.50 m for the B7560. The error is constant for a
  channel, so software can calibrate it out. It can't undo an overload from a phone.
* **Neither data sheet says anything about Iridium** (1616 to 1626.5 MHz). Expect about 2 dB: [Iridium](#iridium).

### PLL loop filter

The data sheet's values are for another reference frequency. These are calculated for this one: 19.2 MHz at the phase
detector, N = 83.4375, a VCO gain of 57 MHz/V and a charge-pump current of 0.5 mA (the default).

| Part | Role | Value |
|---|---|---|
| CLF1 | from CPOUT (pin 12) to ground | 1 nF C0G |
| RLF1 | in series | 1 kohm, 1 % |
| CLF2 | behind RLF1, to ground | 10 nF C0G |

| Values | Loop bandwidth | Phase margin |
|---|---|---|
| fitted | 49.9 kHz | 56.4 degrees |
| fitted, with the charge pump at 1 mA by mistake | 89.4 kHz | 52.9 degrees |
| the data sheet's 27 pF, 20 kohm and 0.47 nF at this N | 525 kHz | 28.8 degrees: unusable |

The zero is at 15.9 kHz and the pole at 175 kHz.

> **Warning:** The data sheet calls its own parts C1, C2 and R1. These have the same roles and different values, which is why
> they are named CLF1, CLF2 and RLF1 here. Both capacitors have to be C0G. An X7R part of the same size changes with voltage
> and picks up vibration, on a node where 1 mV is 57 kHz of the local oscillator.

### Reference oscillator

X301 is a 19.2 MHz TCXO, +/-0.5 ppm, ECS-TXO-20CSMV4-192-AN-TR. Why 19.2 MHz: [INTERFACE.md](INTERFACE.md#clock-plan).

* It has a clipped-sine output. A CMOS output would overdrive the reference input and put more harmonics on the board.
* It is coupled into XTAL (pin 15) through 10 nF X7R (C302). R301 is a 0 ohm link where a tuning part can go.
* The PLL multiplies the reference's phase noise by 20 log10(83.4375) = 38.4 dB. From the data sheet's noise figures that
  gives about 0.3 degrees RMS on the carrier, against a budget of 3 degrees.
* The Epson TG2016SMN 19.2000M-MCGNNM3 has the same 2.0 x 1.6 mm size and lower phase noise. Its drawing forbids any copper
  between the pads.

### Package and ground

The MAX2769B's exposed pad is its **only** ground connection. The right KiCad footprint is
`Package_DFN_QFN:TQFN-28-1EP_5x5mm_P0.5mm_EP3.25x3.25mm_ThermalVias`: its description names Maxim's drawing 21-0140, package
T2855-3.

> **Warning:** Don't take one of the similar `QFN-28` footprints. They have another exposed pad (3.1 mm), and their lead pads
> are drawn from another maker's part: a lead at the long end of its tolerance hangs over the pad by about 0.1 mm.

Nine 0.2 mm vias connect the pad to L2, which is only 0.12 mm away: an estimated 0.1 ohm at 1602 MHz. More vias bring little
and draw solder away from the pad.

### Antenna input

| Part | What | Why |
|---|---|---|
| L101 | 47 nH, LQW15AN47NG00D | Feeds DC to the antenna. It costs about 0.03 dB. A ferrite bead would cost 0.2 to 0.7 dB |
| C101 | 47 pF C0G | DC block into LNA2 |
| D101 | SP0402B-ULC-01ETG, ESD diode | 0.13 pF at most, which is 29.7 dB of return loss at 1602 MHz |
| J101 | Amphenol 132289, edge-launch SMA | |

If you have to replace D101, keep three properties:

* The data sheet gives a *maximum* capacitance, not only a typical one.
* It stands off more than 3.1 V, because it sits on the DC side of C101. The fitted part is a 7 V type.
* It is bidirectional. The land pattern fits both ways round, and a one-way diode turned the wrong way shorts the antenna
  supply.

The antenna supply is a switch from the 3.0 V rail to pin 3, not a regulator. It drops 0.2 V at 20 mA, so the antenna gets
about 2.8 V. It limits a short circuit to 57 mA. ANTFLAG goes high above 1.1 mA.

### The 3.0 V supply

The MAX2769B works from 2.7 to **3.3 V**. A 3.3 V rail has no margin at the top, and a lower rail lowers the antenna's supply
with it. 3.0 V suits both:

| Rail, +/-2 % | Margin to 3.3 V | Antenna gets | |
|---|---|---|---|
| 3.3 V | **-0.066 V** | 3.10 V | out of specification |
| 3.15 V | +0.087 V | 2.95 V | tight |
| **3.0 V** | **+0.240 V** | **2.80 V** | chosen: most active antennas start at 2.7 V |
| 2.85 V | +0.393 V | 2.65 V | too low for many antennas |

The module makes the 3.0 V itself, so it runs from any board that has 3.3 V:

```
+3V3_J1 (J401 pins 1, 3) -- C403 1 uF -- U401 TPS7A2030 -- C401 1 uF -- L401 600 ohm bead -- C402 1 uF -- +3V0_RF
```

Two things follow from that:

* **U401's EN pin is tied to VIN and has to stay there.** The regulator has a 500 kohm pull-down on EN. If EN floats, the
  module draws no current and shows no other sign.
* **The digital inputs of the MAX2769B must stay below 3.3 V**, its supply plus 0.3 V. That is why R410 to R412 are in the
  three lines the host drives, and why the carrier drives them at 2.5 V: [INTERFACE.md](INTERFACE.md#series-resistors).

SHDN and IDLE are held high by R401 and R402 (10 kohm).

### Noise figure

| Stage | Gain | Noise figure |
|---|---|---|
| ESD diode, DC block, bias choke, track | -0.3 dB | 0.3 dB |
| LNA2 of the MAX2769B | +13 dB | 1.14 dB |
| SAW filter | -1.2 dB | 1.2 dB |
| Mixer, referred to its input | | 10.3 dB |
| **The module** | | **3.22 dB** |

The data sheet says 2.7 dB for this input, without a filter between the LNA and the mixer. The SAW filter adds 0.5 dB.

**The antenna decides the receiver's noise figure.** Its own amplifier comes first and hides everything behind it:

| Active antenna | Receiver with this module | Receiver with an extra LNA (1.13 dB) on the module |
|---|---|---|
| 20 dB gain, 2.0 dB | 2.03 dB | 2.01 dB |
| 25 dB gain, 2.0 dB | 2.01 dB | 2.00 dB |
| 28 dB gain, 1.5 dB | 1.51 dB | 1.50 dB |

So an LNA on the module (the MAX2659 is the usual suggestion) buys about 0.02 dB, and so does the quieter input LNA1 (0.83
dB, 19 dB of gain). An antenna that is 0.5 dB better buys 0.5 dB. With a *passive* antenna the module is the first stage, and
then both would be worth having.

### Stack-up and impedance

6 layers, JLCPCB JLC06161H-2116A, 1.6 mm, ENIG. On a 2-layer board of this thickness a 50 ohm track would be 2.3 mm wide,
wider than the filter it feeds.

| Layer | Use | Dielectric below it |
|---|---|---|
| L1 | RF and all components | 0.1164 mm, 2116 prepreg, Dk 4.16 |
| L2 | ground, unbroken under the RF path | 0.13 mm core |
| L3 | +3V0_RF | 0.9564 mm |
| L4 | digital tracks | 0.13 mm core |
| L5 | ground | 0.1164 mm, 2116 prepreg |
| L6 | ground | |

L2 and L3 are close together, which makes a small capacitor with very little inductance under the chip.

A thinner prepreg between L1 and L2 isn't better. The etching error is a fixed +/-0.02 mm, so it hurts a narrow track more:

| Prepreg | 50 ohm microstrip | Impedance with +/-0.02 mm |
|---|---|---|
| 1080, 0.0764 mm | 0.124 mm | 46.4 to 54.2 ohm |
| 3313, 0.0994 mm | 0.162 mm | 47.1 to 53.3 ohm |
| **2116, 0.1164 mm** | **0.192 mm** | **47.5 to 52.8 ohm** |
| 7628, 0.2104 mm | 0.356 mm | 48.6 to 51.5 ohm, but wider than the pads it connects |

The ground pour runs along the RF tracks, so the RF path is a coplanar waveguide over ground: **0.235 mm of track with a 0.20
mm gap to the pour is 50 ohm.** The two numbers belong together. With the pour more than 0.5 mm away the structure is a
microstrip and needs 0.192 mm.

### Layout rules

* The seven RF nets (`ANT`, `LNA1_IN`, `LNA2_IN`, `LNAOUT`, `SAW_IN`, `SAW_OUT`, `MIXIN`) stay on L1, without a via. They are
  in the net class `RF_50`, matched by their exact names: a pattern like `ANT*` would also catch ANTBIAS, which is DC, and
  ANTFLAG.
* The data lines and CLKOUT stay 0.5 mm or more from the RF tracks, other signals 0.25 mm. `glonass_rf.kicad_dru` checks
  both, and the 0.20 mm gap.
* Each of the six supply pins has its own 100 nF within about 2 mm (C201 to C206).
* The ground ends of CLF1 and CLF2 go back to the chip's pad by the shortest way. CLF1 is 8.3 ohm at the 19.2 MHz comparison
  frequency, so a few nH in series with it already weaken the filter. Keep the serial lines (pins 8 to 10) and CLKOUT away
  from CPOUT.
* The data lines don't have to be matched to CLKOUT. A period is 52.08 ns, and the largest difference that fits on a 40 mm
  board is 0.24 ns. The 10 mm rule in the rule file only stops an autorouter from taking the long way round. **Don't add
  meanders to meet it**: next to the LNA they do more harm than the skew.

### Known weakness: the SMA connector's pad

The centre pad of the SMA connector is 1.5 x 5.08 mm, and on this stack-up the ground plane is only 0.12 mm below it. The
connector is made for a board where that distance is 1.6 mm. The pad is therefore a capacitor of about 2.4 pF to ground: an
estimated 5.7 dB of return loss and 1.4 dB of mismatch loss, if nothing compensates for it.

The board has the text `VOID L2/L3` there on a comment layer, but **the planes under the pad are solid**, in the board file
and in the Gerbers. With an active antenna the loss comes after the antenna's own amplifier and costs about 0.01 dB of noise
figure, so the receiver works. For a new revision, cut L2 and L3 away under the pad (about 0.2 pF and 0.01 dB remain), and
taper from the pad to the track.

## Clocking

The MAX2769B samples a complex signal at 19.2 MSPS around 1602 MHz, so it digitises everything from **1592.4 to 1611.6 MHz**.
A clock on either board with a harmonic in that window puts a line into the data. The window is wider than the GLONASS band,
and it is the one that counts, because the sampling folds whatever is in it.

The rule: no oscillator, clock or PLL VCO may have a harmonic in the window. 16, 20, 32, 40 and 100 MHz all hit 1600.0 MHz
exactly, and so does a VCO at 800 MHz. [FW9_CLOCK_RULE.md](../docs/FW9_CLOCK_RULE.md) has the list for the gateware, and
every gateware build checks it.

These lines are in the window all the same:

| Clock | Lines in the window | Why it is accepted |
|---|---|---|
| The 19.2 MHz reference | 1593.6 MHz | It is the reference itself. The line is outside the GLONASS band |
| FT2232H, 12 MHz | 1596.0 and 1608.0 MHz | The chip needs 12 MHz. Both lines are outside the GLONASS band |
| The STM32's internal oscillator, 16 MHz | 1600.0 MHz, between k = -4 and k = -3 | The firmware switches it off: [FW-8](FIRMWARE_REQUIRED.md) |
| The input of the STM32's PLL, 9.6 MHz | 1593.6 and **1603.2 MHz**, 75 kHz from k = +2 | No legal divider of 19.2 MHz avoids it. Its effect is **Not yet tested** |
| The FPGA's configuration clock, 2.4 MHz at first | eight lines | Only while the FPGA loads |

What keeps them out of the antenna input is distance. The RF module is a separate board with its own regulator. Three ground
planes lie between it and the carrier's converters. With nylon standoffs its ground touches the carrier's only in the
connector. The module has no shield can. The first board tracks satellites with all of these clocks running, and nobody has
compared that with a clock stopped.

**The STM32 has no crystal.** Crystals of 8, 16 and 25 MHz all have a harmonic at 1600.0 MHz, and 24 MHz has one at 1608.0
MHz. The STM32 gets 19.2 MHz from the FPGA (ball `A3`) instead, so it has no clock until the FPGA is configured and the RF
module runs.

**The FT2232H has its own crystal, Y1.** The FPGA could make the 12 MHz (ball `G16`, through R19), and the board would have
one oscillator fewer. But the FPGA has no power until the FT2232H has been enumerated, and the FT2232H can't be enumerated
without a clock. So Y1 is fitted and R19 is not. Never fit both: they would drive the same pin.

## Carrier

### The FT2232H

* Channel B can't be used while channel A runs as a synchronous FIFO. So the FPGA configures the MAX2769B, and JTAG has its
  own header, J2.
* The receiver doesn't use the FIFO: its link to a PC is the STM32's USB port. The FT2232H's job is to enumerate, which
  switches the board on. The FIFO's lines are wired to bank 2 of the FPGA for other uses.
* The EEPROM U6 has to be programmed before the FIFO can be used: [FW-5](FIRMWARE_REQUIRED.md).

### FPGA configuration

The FPGA (U8, LFE5U-25F-6BG256C) loads itself from the flash U9 as an SPI master. The values are from Lattice's sysCONFIG
guide, FPGA-TN-02039:

| Pin | Ball | Part | Note |
|---|---|---|---|
| CFG_2 | `R10` | R43, 100 ohm to ground | Mode 010, SPI master. A 0 needs **less than 500 ohm**: the pin has an internal pull-up, and 10 kohm doesn't win against it |
| CFG_1 | `P10` | R44, 4.7 kohm to 3.3 V | |
| CFG_0 | `N10` | R45, 100 ohm to ground | |
| CSSPIN | `N8` | R37, 4.7 kohm to 3.3 V | |
| MOSI, MISO | `T8`, `T7` | R38, R39, 10 kohm to 3.3 V | |
| MCLK | `N9` | R36, 33 ohm in series; R40, 1 kohm to 3.3 V | The pull-up is 1 kohm, not the usual 4.7 to 10 kohm |
| PROGRAMN | `R9` | R33, 4.7 kohm to 3.3 V; C84; SW2 | |
| INITN | `T9` | R34, 4.7 kohm to 3.3 V; TP12 | Open drain: holding it low delays the configuration |
| DONE | `P9` | R35, 1 kohm to 3.3 V; DS2 through R46; TP8 | |
| TCK | `T10` | R32, 4.7 kohm to **ground** | The only JTAG pin without an internal pull-up |

* The configuration clock always starts at 2.4 MHz. The bitstream's header then raises it to 38.8 MHz.
* Without a valid bitstream in the flash, INITN and DONE stay low. That is the normal state of a new board, not a fault.
* After configuration the clock pin isn't an ordinary I/O. User logic reaches the flash through the `USRMCLK` primitive.
* Bank 8 has a single supply ball, `L6`. It feeds the configuration pins and JTAG, which makes it the most important supply
  ball of the FPGA.
* Before configuration, every I/O is an input with a weak pull-**down**. A line that has to idle high needs a pull-up strong
  enough to win: [HW-8](FIRMWARE_REQUIRED.md).
* The FPGA has 56 block RAMs, 126 KiB in all: less than one 128 KiB buffer.

### Carrier power tree and VBUS budget

```
USB J1 -- F1 (1.1 A hold) -- D1 -- +5V_VBUS_F --+-- U5 TLV75733P -- +3V3_FT   always on: FT2232H, EEPROM
                                                |
                                                +-- Q1 load switch -- +5V_SW --+-- U3 TLV62569P buck -- +3V3_DIG
                                                    (on while FT_PWREN_N       |
                                                     is low)                   +-- U4 TLV62569P buck -- +1V1_CORE
                                                                               |   (enabled by PG_3V3)
                                                                               +-- J6 pin 2

+3V3_DIG --+-- U1 TPS3839K33 supervisor -- PG_3V3, 200 ms later: enables U4 and U2
           +-- U2 TLV75725P -- +2V5_AUX --+-- FB3 -- +2V5_FLT  (VCCAUX)
           |                              +-- FB4 -- +2V5_IO7  (VCCIO7)
           +-- FB5 filter -- +3V3_J1  (RF module)
```

* **Enumeration switches the board on.** FT_PWREN_N is high until a host has configured the FT2232H, and again in USB
  suspend. It drives Q2 and Q3, which pull the gate of Q1 to VBUS x R5 / (R2 + R5) = 0.45 V. Shorting R8 forces the rail on.
* **The order of the rails.** The ECP5 wants its I/O supplies before or together with its core and VCCAUX. +3V3_DIG comes
  first. U1 waits until it has been above 2.93 V for 200 ms (120 to 350 ms), then enables the 1.1 V and 2.5 V regulators.
* **The ramps.** The ECP5 allows 0.01 to 10 V/ms on every supply, so a rail can also be too *fast*. A 600 mA regulator
  without a soft start charges 10 uF to 3.3 V at 60 V/ms. U3's soft start is 0.9 ms, about 3.7 V/ms.
* **Output voltages.** U3: 0.6 V x (1 + 100k / 22.1k) = 3.31 V. U4: 0.6 V x (1 + 100k / 120k) = 1.10 V.

**The VBUS budget**, worst case, at 4.5 V. This is an allocation, not a measurement:

| Load | Current | Basis |
|---|---|---|
| +3V3_FT | 130 mA | FT2232H core 70 mA (typical, the only figure given) plus USB PHY 60 mA (maximum). U5 is linear, so its input current is the same |
| Both bucks | 321 mA | (3.3 V x 355 mA + 1.1 V x 91 mA) at 88 % efficiency, from 4.5 V. It is 289 mA at 5.0 V |
| **Sum** | **451 mA** | |
| Left for J6 on a 500 mA port | **49 mA** | everything on J6 together |

The 355 mA on +3V3_DIG are the FPGA's I/O (15), the SDRAM in a continuous burst (80), the STM32 (50), the flash (10), the RF
module (100), and 100 for the 2.5 V rails and reserve.

* **Why switching regulators on a receiver board.** With linear ones everywhere the input current is the sum of the loads,
  576 mA, and a 500 mA port can't give that. The bucks are on the bottom side, far from J3, and the RF module has its own
  linear regulator behind the filter described next.
* **Nothing on the board limits the current at 500 mA** (F1 holds 1.1 A). This budget is the only protection of the host's
  port.
* The always-on part, 130 mA with the PHY at its maximum, is more than the 100 mA a USB device may draw before it is
  configured.
* J6 pin 2 is an output. 5 V fed into it reaches the USB connector through the body diode of Q1.

### J3 supply filter

The RF module's supply is +3V3_DIG behind a filter with a damper:

```
+3V3_DIG -- C58 1 uF -- FB5 600 ohm @ 100 MHz --+-- C59 1 uF -- J3 pins 1, 3
                                                |
                                                +-- R47 0.47 ohm -- C60 10 uF -- GND
```

* **Why the damper.** The bead and the 2 uF behind it (C59 and the module's C403) form a resonant circuit. The bead's
  inductance is about 0.5 to 1 uH, which puts the resonance at 113 to 159 kHz. Without the damper it amplifies supply noise
  there by a calculated 10 to 22 dB. With R47 and C60 the peak is at most 2.2 dB, or 4.2 dB with the capacitors at their
  smallest under DC bias.
* R47 is close to the square root of L / C, 0.5 to 0.7 ohm. C60 blocks DC, so R47 carries no load current.
* FB5 (BLM18KG601SN1D) is rated 1.3 A. The power budget allows the RF module 0.1 A.
* +3V3_J1 has no test point, and the parts are under the module. Probe at FB5, R47 or C59 with the module off, or at C403 on
  the module.

### Bank 7 and the 2.5 V rails

The three lines the FPGA drives into the MAX2769B leave from bank 7 at 2.5 V, because a 3.3 V output can exceed what the chip
tolerates. The module's outputs go to bank 0 at 3.3 V instead, because the banks on the left and right of the ECP5 clamp
their inputs to their own supply. The levels are in [INTERFACE.md](INTERFACE.md#levels-on-the-carrier). FB3 and FB4 separate
the two 2.5 V rails, so that the switching current of bank 7 doesn't pass through VCCAUX.

### Layout

[carrier/LAYOUT_PARAMS.md](carrier/LAYOUT_PARAMS.md) has the stack-up, the net classes, the measured lengths and the
decoupling distances.

## Iridium

Iridium satellites transmit at 1616 to 1626.5 MHz, 11 MHz above the top GLONASS channel. The sampling folds that band onto
GLONASS:

| Iridium | Offset from 1602 MHz | Folds to | 3rd-order filter | 5th-order filter |
|---|---|---|---|---|
| 1616.0 MHz | +14.0 MHz | -5.2 MHz | 28 dB | 46 dB |
| 1621.2 MHz | +19.2 MHz | 0 | 36 dB | 60 dB |
| 1626.5 MHz | +24.5 MHz | +5.3 MHz | 42 dB | 71 dB |

The SAW filter does little there, so the MAX2769B's own baseband filter is the defence. The last two columns are its
attenuation, calculated for an ideal Butterworth filter at the setting this design uses (9.66 MHz two-sided, so a corner at
4.83 MHz). `F3OR5` selects the order. The 3rd order has the flatter group delay and is the default here. If Iridium turns out
to disturb a receiver, the 5th order buys 18 dB or more with one register bit, at the price of more delay difference between
the channels. The PLL's reference spur, at 1602 + 19.2 = 1621.2 MHz, folds to 0 in the same way.

A SAW filter that does reject Iridium exists (Kyocera SF11-1582M5UUD1, 52 dB typical), but it loses 4.7 dB typical and 12 dB
maximum in band.

## Open questions

* **`F3OR5`**, 3rd or 5th order: decide from Iridium's real strength at a site.
* **The SAW filter's group delay** from channel to channel hasn't been measured. The figures above are the data sheet's.
* **The edges of the baseband filter.** An ideal 3rd-order filter takes about 1.1 dB from channel k = -7, at -3.94 MHz. Not
  measured.
* **The line at 1603.2 MHz** next to k = +2, from the STM32's PLL input. Not measured.
* **The bead FB5.** Read its inductance from Murata's curve, and replace the range above by one figure.
* **The SMA pad.** Cut the planes away under it in the next revision.

## See also

* [INTERFACE.md](INTERFACE.md): the contract between the two boards
* [FIRMWARE_REQUIRED.md](FIRMWARE_REQUIRED.md): the settings and hazards, numbered as on the schematic sheets
* [RF module](../docs/hardware/rf-module.md) and [carrier board](../docs/hardware/carrier.md): the product pages
* [README.md](README.md): all four boards and their files
