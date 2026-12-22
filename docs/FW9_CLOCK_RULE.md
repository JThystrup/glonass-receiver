# FW-9: the clock harmonic rule

Which clock frequencies the boards and the gateware may use, so that none of them jams the receiver.

**Rule.** No clock in the design may put a harmonic inside the MAX2769B's complex Nyquist zone,
1602 +/- 9.6 MHz = **1592.4 .. 1611.6 MHz**. A clock at f MHz is a jammer if some integer n puts
n x f in that window. PLL VCOs count, even though they never leave the die. The rule comes from
`hardware/FIRMWARE_REQUIRED.md` (FW-9) and `hardware/DESIGN.md` ("Clocking").

The occupied GLONASS L1OF span is narrower: f_k = 1602 + 0.5625 k MHz, k = -7..+6, plus the
+/-0.511 MHz main lobes = **1597.5515 .. 1605.886 MHz**. Flash and link clocks (below) are judged against it.

The carrier has no oscillator on the board: every clock of the running receiver comes from the RF module's 19.2 MHz CLKOUT
through one PLL ([clocks](fpga/clocks.md)), so the rule applies to a short list. The FPGA's own on-chip oscillator is used only
where CLKOUT cannot be, and only behind a clock gate (the last row of the allowlist).

**Status.** The rule is checked on every build and by the tests: a check of the numbers, not of reception. What the accepted
harmonics cost has not been measured on a board: the first carrier board tracks satellites with these clocks running, but nothing
has been compared with a clock stopped (**Not yet tested**).

## What is forbidden outright

| Frequency | Why |
|---|---|
| 100 MHz | 100 x 16 = 1600.0 MHz. The correlator clock is 96 MHz, never 100. |
| 800 MHz VCO | 800 x 2 = 1600.0 MHz. VCOs must also stay in the EHXPLLL range 400..800 MHz. |

## The allowlist (frequencies with an in-window harmonic that are accepted anyway)

| Frequency | Harmonic | Where allowed | Justification |
|---|---|---|---|
| 19.2 MHz | x83 = 1593.6 MHz | anywhere | The MAX2769B reference (TCXO / CLKOUT) itself; outside the occupied band and beyond the IF filter corner at baseband (-8.4 MHz). Not removable. |
| 12 MHz | x133 = 1596.0, x134 = 1608.0 MHz | carrier paths only | The FT2232H's oscillator input, fixed by its datasheet, and the SCK of the FPGA-to-STM32 link (`sys / 4`, in bursts). Both lines are outside the occupied span (1.55 MHz below, 2.11 MHz above). The same lines appear when a ROM-BIOS image reads the flash at 12 MHz at boot. |
| 24 MHz (flash SCK) | x67 = 1608.0 MHz | carrier XIP and SDRAM images | 2.11 MHz above the occupied span. In the XIP image it toggles in bursts on every cache refill, also during RF sampling; the data lines add broadband energy. In the SDRAM image the flash is read only at boot. Bounded only by a measurement on the board with the RF module running (at most 0.5 dB per channel): **Not yet tested**. |
| 2.42 MHz (on-chip oscillator) | x658 .. x665 | `carrier_selftest`; in the carrier's receiver images only the two nets of the CLKOUT watchdog, behind a clock gate | The FPGA's own oscillator, the only clock without the RF module's CLKOUT. The self-test image runs while the board is checked, never as the receiver. In the receiver images it clocks the MAX2769B configuration and the CLKOUT watchdog ([blocks](fpga/blocks.md)): the check accepts the oscillator's output net and its gated copy, and only if a clock gate whose enable is driven by logic stands between them. The gate is shut while the receiver runs, so the lines exist only while CLKOUT is missing or the configuration is being written. |

The clocks the receiver images use: 96 MHz correlator (x16 = 1536, x17 = 1632), 48 MHz `sys` (x33 = 1584, x34 = 1632),
48 MHz SDRAM clock, 96 MHz PLL feedback, a 576 MHz VCO (x2 = 1152, x3 = 1728) and the 19.2 MHz sample clock. An opt-in 72 MHz flash clock
(`--xip-flash-36mhz`, SCK 36 MHz) has no harmonic in the window (x44 = 1584, x45 = 1620). The 38.8 MHz clock that loads the
bitstream from the flash (x41 = 1590.8, x42 = 1629.6) has none either. All of these are checked.

## Where it is enforced

* `tests/test_fw9_clocks.py`: parses every `FREQUENCY` / `PERIOD` constraint in `gateware/boards/*.lpf` and
  every EHXPLLL instance under `gateware/rtl/`, recomputes each VCO and output, and fails on any in-window
  harmonic that is not on its `ALLOWLIST` (with the path restriction and a written justification that must
  name the harmonic correctly).
* `gateware/build.py` (`FW9_ALLOWED_MHZ`, `FW9_FORBIDDEN_MHZ`, `FW9_FLASH_CLOCKS`, `FW9_GATED_OSC_NETS`): the same rule on the
  synthesised netlist and the nextpnr log of every build, plus the SPI flash clock and the STM32-link clock of
  LiteX builds. `.venv/Scripts/python gateware/build.py --fw9-check <build dir> --board carrier` checks a
  finished build offline.
* `gateware/litex/soc.py` runs the check after place-and-route and refuses to write a bitstream
  when it fails. `scripts/carrier_load.py` checks every bitstream again before it programs it.

Logic that is not a clock can still radiate at its toggle rate. Example: the sample hub's
2-of-5 pacer is a 9.6 MHz pattern with harmonics at 1593.6 and 1603.2 MHz, so it runs only while
a paced source streams and never in a live image. Review such logic by hand.

Explained for newcomers, with the real report of the primary image: [clocks](fpga/clocks.md).

## See also

* [FPGA clocks](fpga/clocks.md)
* [Carrier hardware](hardware/carrier.md)
* [MCU_LINK.md](MCU_LINK.md): why the STM32 link runs at 12 MHz
