# Active antenna, rev A

The project's own GLONASS L1 antenna: a patch that receives the satellites, with an amplifier board bolted to its back and its power taken from the coax cable.

**Status: Not yet tested.** The boards have been made, but none has been assembled or measured yet. Every RF figure
on this page is **Simulation only**: it comes from a model of the design or from a part's data sheet, not from a
measurement. ([Status](../STATUS.md))

![Render of the patch board's sky side: a square gold patch in the middle of an 80 mm board, with the two feed points, the centre via and the connector cut-out marked](../../hardware/antenna/img/patch_sky.png)

*The pictures on this page are renders of the design files and drawn diagrams, not photographs. X and Y are the feed
points, 1 the grounding via at the patch centre, 2 the cut-out for the connector's pins, 3 the SKY SIDE text.*

## Overview

The antenna is two 80 x 80 mm boards screwed together back to back. The top one carries the **patch**: a square of
bare, gold-plated copper over a ground plane (a full sheet of copper on the board's other side), sized to receive the
GLONASS L1 band around 1602 MHz. The bottom one is the **LNA board**. An LNA is a low-noise amplifier, the first
amplifier in a radio. This board amplifies and filters the signal and carries the SMA connector for the cable.

The patch is tapped at two points, its *feeds*. A small coupler on the LNA board, the *hybrid*, joins them so that the
antenna receives right-hand circular polarisation (RHCP), the corkscrew-shaped wave the satellites transmit
([How it works](#how-it-works)).

An antenna with its own amplifier is called *active*, and it needs power. This one takes it from the coax cable that
carries the signal: the RF module puts a DC voltage, the antenna *bias*, on the cable ([Powering it](#powering-it)).
The [glossary](../glossary.md) explains the other terms.

**Why a project antenna?** It is made for this receiver: tuned to GLONASS and not to GPS, designed to run from the
2.8 V the RF module supplies, and as open as the other boards, with its models and manufacturing files in the
repository. **You don't need it.** A bought active GNSS antenna works too, if it covers GLONASS (1598 to 1606 MHz) and
runs from 2.8 V. Antennas sold as "GPS" are often tuned to 1575 MHz and can be weak at GLONASS
([What you need](../getting-started/what-you-need.md)).

## Tech specs

**Simulation only.** Nothing below has been measured. The last column says where each figure comes from. The
full-wave model is a field simulation (openEMS) of the patch on its 80 mm board, with the feed network added.

| Item | Value | From |
|---|---|---|
| Size | 80 x 80 mm. Two boards back to back, with the connector pointing down from the lower one. | design files |
| Patch board | 2 layers, Rogers RO4350B laminate, 1.52 mm (about 1.6 mm finished), ENIG (gold) finish. The patch has no solder mask: its copper is the antenna. | design files |
| LNA board | 4 layers, FR4, 1.6 mm, ENIG finish, impedance-controlled stackup (JLC04161H-7628) for its 50 ohm tracks. All parts are on one side. | design files |
| Patch | A plain square, 47.85 mm on a side, with two feeds 7.35 mm from its centre. A plated via at the centre ties it to ground for DC, so static drains away. | design files |
| Polarisation | RHCP. The left-hand sense is at least 26 dB down across the band. | full-wave model |
| Band | 1597.55 to 1605.89 MHz, centre 1601.7 MHz. The model puts the patch's resonance, the frequency it is tuned to, at 1601.0 MHz. | design files, full-wave model |
| Realised gain | 4.75 to 4.93 dBic straight up, across the band. dBic is gain compared with an antenna that receives equally from every direction, for circular polarisation. "Realised" means the losses in the hybrid, the feed lines and mismatch are taken off. The amplifiers come on top. | full-wave model |
| Gain near the horizon | -3.1 dBic at 10 degrees above the horizon, -1.4 dBic at 20 degrees, +0.1 dBic at 30 degrees, averaged over all compass directions | full-wave model |
| Gain at GPS L1 | At 1575.42 MHz the gain is 3.7 dB below the gain at the GLONASS centre | full-wave model |
| Axial ratio | 0.64 to 0.86 dB across the band. Axial ratio says how far the polarisation is from a perfect circle: 0 dB is perfect. This is with the hybrid's typical figures; with its worst-case figures the cavity model gives 1.2 to 1.3 dB. | full-wave model |
| Amplifier gain | About 38 dB: two 20 dB stages (BGA725L6), less 1.2 dB in the filter and 0.2 dB in the hybrid | data sheets |
| Noise figure | About 1.0 to 1.1 dB, referred to the patch. This is the noise the electronics add: lower is better. | data sheets |
| Filter | A SAW (surface acoustic wave) filter, a tiny band-pass filter, between the two amplifiers: TDK B39162B8813P810, 1.2 dB typical loss in the band, at least 37 dB of rejection at 1710 to 1785 MHz. It passes GPS L1 too. | data sheet |
| Supply | 1.9 to 5.5 V DC on the coax's centre conductor, about 7.3 mA. A regulator on the board (TLV73318) makes 1.8 V for the amplifiers. | data sheets |
| Connector | J2, an SMA jack (Amphenol 132134) pointing straight down from the LNA board: signal out, DC in. A diode protects it from static. | design files |
| Mounting | Three M3 screws at three corners clamp the two boards together; the fourth corner has the connector. There is no housing yet. Because J2 points down, the antenna can't lie flat on a bench: three M3 x 25 mm standoffs in place of the nuts make legs. | design files |

## How it works

![Section through the antenna: the patch board on top with the patch facing the sky, the LNA board under it with its parts and the SMA connector facing down, a rod through both boards, and a screw with its nut](../../hardware/antenna/img/stack.png)

1. **Patch.** A patch antenna is a flat piece of copper over a ground plane, and its size sets the frequency it
   receives. This one is a 47.85 mm square. Its gain is highest straight up and falls toward the horizon.
2. **Two probes.** Two rods of 1.3 mm copper wire pass through both boards and join the patch to the LNA board. Seen
   from above, one sits left of the patch centre (X) and one below it (Y). The X rod picks up the part of the wave
   that swings side to side across the patch, the Y rod the part that swings front to back.
3. **Hybrid.** A circularly polarised wave is those two parts with one a quarter cycle behind the other. HY1, a
   90 degree hybrid (TTM C1517J5003AHF), is a four-port coupler that shifts one feed by a quarter cycle and adds the
   two. Wired as it is, the right-hand wave comes out toward the amplifier. The left-hand wave, and whatever the
   patch reflects, ends up in resistor R3.
4. **First amplifier.** U1, a BGA725L6, adds 20 dB. There is no filter in front of it: a filter there would add 0.7
   to 1 dB of noise, and the patch itself only accepts a narrow band.
5. **Filter.** FL1, the SAW filter, removes strong signals outside the navigation bands, such as mobile phones,
   before the second stage.
6. **Second amplifier.** U2, another BGA725L6, adds 20 dB more.
7. **SMA connector.** J2 sends the signal down the coax and takes the supply from it. Choke L3 passes the DC on to
   the regulator U3, capacitor C4 keeps it off U2's output, and diode D1 protects the port from static.

![Render of the amplifier chain, close up, with the parts labelled from the feed pads J1 and J3 through HY1, U1, FL1 and U2 to the regulator U3](../../hardware/antenna/img/lna_chain.png)

*The amplifier chain, close up (render). The signal runs from the feed pads on the left to C4, and from there to J2.
U1, U2 and HY1 show as bare pads, because the 3D library has no model for them.*

**Why two feeds?** A patch can be made circular with one feed and cut corners, but only near its centre frequency:
this one's axial ratio would reach 3.6 dB at the band edges. With two feeds and a hybrid it stays under 1 dB across
the band. That matters because a signal reflected off the ground or a wall arrives with its rotation reversed, and a
purer right-hand antenna rejects more of it. The point the antenna seems to receive from also moves less, which
matters for timing. The cost is the hybrid's loss, about 0.2 dB.

## Powering it

The antenna has no power connector. Its supply comes up the coax from the receiver, as DC on the centre conductor.

* **It works from** 1.9 to 5.5 V and draws about 7.3 mA. The regulator U3 makes 1.8 V for the two amplifiers.
* **The RF module supplies** about 2.8 V at up to 20 mA ([RF module](rf-module.md)), which leaves about 1 V of margin.
  There is nothing to set up: the receiver's configuration switches the bias on.
* **The antenna flag should read "present".** The RF module's chip raises its ANTFLAG output when an antenna draws
  more than 1.1 mA, and this one draws well above that. The FPGA reads the flag as bit 4, `antflag`, of its
  `clkmon_status` register ([FPGA blocks](../fpga/blocks.md#clock-monitor)); the receiver firmware has no register
  for it. **Not yet tested** with this antenna.

> **Warning:** The coax's centre conductor carries DC. Use a plain SMA plug-to-plug cable between J2 and the RF
> module: a DC block or a bias-blocking adapter anywhere in the line leaves the antenna without power. Never put more
> than 5.5 V on J2. The RF module's SMA carries the DC with no antenna connected too, so don't plug it into anything
> that shorts DC to ground.

## Assembly in brief

The board house delivers two boards: the bare patch board, and the LNA board with its 21 surface-mount parts fitted.
The rest is bench work. Keep this order: the bare patch can only be measured before the LNA board goes on. The
procedure is written down but **Not yet tested**: no antenna has been built by it yet.

1. Inspect both boards. Check that the patch board is RO4350B, and measure the patch: 47.85 mm each way.
2. Solder in the SMA jack J2 if the board house didn't, and cut its five pins to 1.4 mm or less below the board.
3. Power the LNA board on its own with about 3 V through J2. Expect about 7.3 mA, and 1.80 V from the regulator.
4. Measure the bare patch at each feed hole with a vector network analyser (VNA), the instrument that shows which
   frequency an antenna is tuned to. The model expects about 1605 MHz. If yours reads below 1602 MHz, trim the
   patch: 0.1 mm off every edge raises it by about 6.5 MHz.
5. Screw the boards together with the bare-copper sides facing and the patch outward. Drop the two rods into the feed
   holes and check that the boards sit flat against each other.
6. Solder each rod to the LNA board, then flush with the patch. A multimeter now shows both rods shorted to ground.
   That is correct: the via at the patch centre grounds them for DC.
7. Repeat the current check. Then connect the antenna to the RF module, put it outdoors with the patch facing up,
   and compare the satellites' signal strength with the antenna you used before.

Full procedure, with the checks and the pictures: [ASSEMBLY.md](../../hardware/antenna/ASSEMBLY.md).

**What the board house doesn't supply** (where to buy: [PARTS_TO_BUY.md](../../hardware/PARTS_TO_BUY.md)):

* Two 4 mm pieces of 1.3 mm solid copper wire (16 AWG) for the rods, and three M3 x 8 mm metal screws with nuts.
* The SMA jack J2 (Amphenol 132134), unless you had it fitted.
* An SMA plug-to-plug cable to the receiver (SMA, not RP-SMA), and a short one to cut in half as two test leads.
* A VNA that reaches 1.7 GHz for the tuning check. A NanoVNA-H4 is rated only to 1.5 GHz.
* A multimeter and a 3 V supply with a current limit, for the power check.

## Known limits

* **Nothing is measured.** No antenna has been assembled, so its tuning, gain, noise and current are all unproven.
* **The laminate decides the frequency.** If the RO4350B's dielectric constant (Dk) is off by 0.05, the resonance moves
  by about 10.6 MHz, and the patch is only about 22 MHz wide. Etching adds about 2 MHz. That is why each patch is
  measured and trimmed before assembly. Trimming only raises the frequency, and only a cover over the patch lowers it.
  A patch left 10 MHz high loses about 1.4 dB at the far edge of the band.
* **Don't accept FR4 for the patch board.** The patch is sized for RO4350B, and on FR4 it would be tuned about 130 MHz
  low. When you order, also confirm the pin-1 marks of U1, U2, HY1 and U3 in the factory's placement preview
  ([order notes](../../hardware/antenna/fab_revA/ORDER_JLCPCB.md)).
* **There is no housing.** A radome (the cover over an antenna) and a base are still to be designed, so the boards have
  no protection from the weather. A radome lowers the frequency, so do the final trim with it fitted.
* **The two ground planes don't touch.** The solder mask holds the bare copper faces 0.01 to 0.04 mm apart, and the
  grounds join for DC only through the three screws: use metal ones. By the model a gap that thin costs at most
  0.02 dB. A gap of 0.1 to 0.3 mm at the feeds, from a bowed board or a blob of solder, would cost 0.1 to 0.8 dB.
* **It also hears what is below it.** On its 80 mm ground plane the model gives a back lobe of -7.7 dBi straight down,
  with 10 % of the radiated power below the horizon. Reflections from underneath get in that way.
* **Nothing filters ahead of the first amplifier.** By the cavity model, a phone 1 m away transmitting 23 dBm at
  1.75 GHz reaches it at about -25 dBm or less, under the -16 dBm at which it starts to overload. That is untried.

## Design files

| File | What |
|---|---|
| [glonass_lna_schematic.pdf](../../hardware/antenna/glonass_lna_schematic.pdf) | The LNA board's schematic |
| [kicad/](../../hardware/antenna/kicad) | The KiCad projects: `glonass_lna` (schematic and board) and `patch_board` |
| [fab_revA/](../../hardware/antenna/fab_revA) | Manufacturing files: [patch_board_gerber.zip](../../hardware/antenna/fab_revA/patch_board_gerber.zip), [glonass_lna_gerber.zip](../../hardware/antenna/fab_revA/glonass_lna_gerber.zip), the BOM and placement files, and drawings |
| [ORDER_JLCPCB.md](../../hardware/antenna/fab_revA/ORDER_JLCPCB.md) | How to order: two orders, the options to choose, what the factory fits |
| [sim/](../../hardware/antenna/sim) | The models: `dual_feed_model.py` (cavity model), `patch_openems.py` (full-wave), `board_gap.py` (the gap between the boards), and their results in `runs/` |
| [ASSEMBLY.md](../../hardware/antenna/ASSEMBLY.md) | The bench procedure, with pictures |
| [README.md](../../hardware/antenna/README.md) | The engineering record: the design and its numbers |

Source of truth: the engineering record, the assembly procedure and the order notes in the table. The full-wave figures
were also checked against `sim/runs/nominal/summary.json`, the board stacks against the two `.kicad_pcb` files, the
signal chain against the schematic, and the receiver's side against [rf-module.md](rf-module.md).

## Next

* [RF module](rf-module.md)
* [What you need](../getting-started/what-you-need.md)
* [Hardware overview](README.md)
