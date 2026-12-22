# Clocks

Every clock in the FPGA, how the board makes them, and the one rule that decides which frequencies are allowed.

> **Note:** **Verified on hardware** on the first board: CLKOUT reaches the FPGA, the PLL locks, and the CPU, the SDRAM, the flash and the
> STM32 link run on the clocks below ([what the first board has shown](#what-the-first-board-has-shown)). The gated oscillator of the
> CLKOUT watchdog, the PPS pin's delay and the effect of the clock harmonics on reception are **Not yet tested**. The crossing and
> timing results on this page are **Simulation only**.

![Where the clocks come from](../img/fpga-clocks.svg)

## The clocks

The board has no oscillator. The RF module's TCXO output, `CLKOUT_19M2`, reaches the FPGA on ball A7 and is the receiver's only clock: one PLL
makes everything else from it. Without it there is no `sys` clock: no CPU and no LED heartbeat. Two things still run then, on the FPGA's own
oscillator: the `carrier_selftest` image, and the CLKOUT watchdog of the receiver images ([blocks](blocks.md)).

| Clock | Frequency | Made by | Used by |
|---|---|---|---|
| `CLKOUT_19M2` (`clk_adc`) | 19.2 MHz | the RF module's TCXO, ball A7 | the PLL's input, the ADC input registers, the live sample FIFO, the clock monitor, the PPS generator |
| `sys` | 48 MHz | the PLL's `CLKOP`: 576 MHz VCO / 12 | CPU, bus, sample hub, capture, host link, PPS registers, virtual front end |
| `clk96` | 96 MHz | the PLL's `CLKOS`: 576 MHz VCO / 6 | the correlator only |
| `sys_ps` | 48 MHz, phase-shifted by 90 degrees | the PLL's `CLKOS2`: 576 MHz VCO / 12 | the SDRAM clock pin (ball R5); SDRAM images only |
| flash PHY clock | 72 MHz | the PLL's `CLKOS2`: 576 MHz VCO / 8 | the flash controller of `--xip-flash-36mhz` images (SCK 36 MHz); opt-in, **Not yet tested** on a board |
| SPI flash `SCK` | 24 MHz in bursts | `sys / 2`, made by logic | XIP image: every instruction fetch that misses the cache. SDRAM image: at boot, and while the [update service](../guides/updating-the-receiver.md) writes the flash. The ROM-BIOS image `carrier_bram` reads at 12 MHz (`sys / 4`) when the BIOS asks |
| STM32 link `SCK` | 12 MHz in bursts | `sys / 4`, made by logic | `--host-link mcu_spi` images |
| STM32 clock input | 19.2 MHz | a copy of CLKOUT on ball A3 through an output register, no PLL | the STM32's crystal input |
| on-chip oscillator | about 2.42 MHz (310 MHz / 128, +-15 %) | the FPGA's `OSCG` | `carrier_selftest`; in the receiver images the MAX2769B configuration and its CLKOUT watchdog, behind a clock gate that is shut while the receiver runs |
| MAX2769B `SCLK` | about 605 kHz in bursts | the gated on-chip oscillator / 4 | the RF chip's configuration. In `--no-clkout-wdog` images: 1 MHz, `sys / 48` |
| configuration clock | 38.8 MHz | the FPGA itself, while it loads its bitstream from the flash | before the design runs |

The PLL: 19.2 MHz / 1 at the phase detector; its feedback is the `CLKOS3` output (VCO / 6 = 96 MHz) divided by 5, so the VCO runs at 19.2 x 5 x 6 = 576 MHz.
The chip's second PLL is unused (kept for a fallback clock from the FT2232H, which no image uses). The numbers come from [crg.py](../../gateware/litex/cores/crg.py),
[glonass/boards.py](../../glonass/boards.py) and [pll_96.v](../../gateware/rtl/pll_96.v), whose divider plan the PLL follows. Every PLL divider is written out in the
source: the stock LiteX clock generator would pick a VCO of its own, and it can pick a forbidden one.

## Why 96 MHz

The correlator takes one sample every 5 clocks, so 96 MHz / 5 = 19.2 MHz: exactly the sample rate. It has five
channels per engine, one per clock of that five-clock cycle, so each channel meets each sample once. 100 MHz is
not an option: it is forbidden by [the rule](#the-clock-harmonic-rule) below.

## Sampling the RF chip

The MAX2769B changes its four data pins shortly after each *rising* edge of CLKOUT. The FPGA registers them on the
*falling* edge, half a period (26 ns) later, so the pins have settled and stay stable until the next change.
`tb_adc_capture` checks that every pin change is at least 20 ns away from the sampling edge, and its negative test (run
by `run_all.sh`) proves that sampling on the rising edge fails it.

## Crossing from one clock to another

The crossings are built to work with unrelated clocks, so they do not depend on how the PLL relates them. On the carrier `sys` and `clk96` come from one PLL
and CLKOUT is its reference.

| Crossing | How | What counts the loss |
|---|---|---|
| CLKOUT to sys: the live samples | a 16-word asynchronous FIFO inside the [sample hub](blocks.md) | `samplehub_live_drops` |
| sys to clk96: the samples | a 16-word FIFO and a pacer that releases one sample per 5 clk96 cycles | `corr_cdc_drops` |
| sys to clk96 and back: register accesses | a toggle handshake, about 8 sys cycles (170 ns) per access | none: an access either completes or times out |
| CLKOUT to sys: the PPS state | a toggle handshake with a snapshot, at most about 0.5 microseconds old | none |

Both loss counters must stay 0. nextpnr does not time these crossings, so the simulation is the check:
`tb_corr_wb_async` runs the correlator crossing with `clk96` exactly 5 x `clk_adc` and `sys` at an unrelated phase that
drifts by +/-300 ppm, a harsher case than the carrier's single PLL. Real output, and the negative run that proves the test can fail:

```text
  PASS  tb_corr_wb_async  (78 s): PASS: tb_corr_wb_async (live clocking: clk96 = 5 x clk_adc async to sys; 100000 accesses, 280091 samples, 0 drops)
  PASS  tb_corr_wb_async_neg (clk_adc 5000 ppm off clk96/5 correctly FAILS): FAIL: cdc_drops 28 live_drops 0 bridge timeouts 0
```

On the first board neither counter moved in a 16-hour run of the primary image: the firmware's `0x44 HEALTH` register, which latches any
change of `samplehub_live_drops`, `corr_cdc_drops` or the bridge's timeout counter, read 0 in all of its 1,904 reads. The run's log is
not in the repository; [Status](../STATUS.md) has its summary.

## When CLKOUT is missing

`sys` and `clk96` come from the same PLL, so a lost CLKOUT stops both. The PLL's lock is not sticky: it holds `sys` in reset instead of running
the CPU on a dying clock, and the CPU boots again (BIOS, firmware) once the PLL has relocked. SW1 resets the PLL and the CPU. The BIOS `reboot`
and the firmware's REBOOT reset only the logic, with the PLL still running. They must never reset the PLL: the reset pulse is clocked by that
PLL, so the clock would stop with the pulse still high and the board would stay frozen until the FPGA is loaded again
([crg.py](../../gateware/litex/cores/crg.py)).

**Verified on hardware** on the first board: SW1 restarts the BIOS, the BIOS `reboot` returns to its prompt, and the firmware's REBOOT is
back at NMEA within 12 s ([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)). A CLKOUT that stops
and comes back while the receiver runs is **Not yet tested**.

> **Warning:** On the first board some power-ups have left the RF module without CLKOUT: DS2 lit, DS1 dark, no USB serial port. Unplug J1
> for a few seconds and plug it in again. The CLKOUT watchdog is built to recover from this without a replug, and is **Not yet tested** on the
> board: [blocks](blocks.md#the-carrier-the-master-on-the-fpgas-own-oscillator-with-a-clkout-watchdog).

The clock monitor counts CLKOUT and `clk96` against `sys`, which is made from CLKOUT, so it reads exactly 19.2 MHz and 96 MHz once locked. It proves
the PLL is locked, not that the TCXO is accurate (`soc.h` `GLONASS_CLKMON_SELF_REFERENCED`). To measure the TCXO, put a frequency counter on TP7 with the
`carrier_selftest` image, which shows CLKOUT / 1024 there. A correlator bridge timeout (`0xDEADC10C`, `corr_status.dead`) exists as a safety for a `clk96` that stops alone;
that is **Simulation only** (`tb_corr_wb`).

## What the first board has shown

All **Verified on hardware**, on the first board only; the step is the one in [the carrier bring-up](../CARRIER_BRINGUP.md) that records it.

| Clock | What was seen | Step |
|---|---|---|
| on-chip oscillator | TP6 read 2.358 kHz with the self-test image (oscillator / 1024): 2.415 MHz | 4 |
| configuration clock | the FPGA loads itself from the flash after a power cycle | 5 |
| CLKOUT | TP7 read 18.74 kHz with the self-test image (CLKOUT / 1024; 18.750 kHz nominal). A diagnostic image, not in the repository, counted 19.21 MHz against the on-chip oscillator for 5 minutes without a dropout | 6 |
| PLL, `sys`, `clk96` | `clkmon_status` read `0x1F` (CLKOUT present, PLL locked, `clk96` present, and the RF chip's two status pins high) and the counters read 19,200,000 and 96,000,000, which shows the ratios and not the frequency | 7 |
| MAX2769B `SCLK` | 1 MHz from `sys`: the chip took its configuration and its own PLL locked. The 605 kHz clock of the watchdog builds is **Not yet tested** | 7 |
| SPI flash `SCK` | the BIOS reads the flash at 12 MHz in `carrier_bram`, and executes from it at 24 MHz in the primary image | 7, 8 |
| SDRAM clock | the memory test passes at the default 90 degrees | 8 |
| STM32 link `SCK` | about 1,200 frames a second each way, no CRC error and no sequence gap | 7, 9 |
| STM32 clock input | the STM32 runs its PLL from it (144 MHz) and its USB port enumerates | 9 |

None of these readings says how accurate the TCXO is: the frequency figures have four digits. A measurement with a frequency counter on TP7
is **Not yet tested**.

## The clock-harmonic rule

Every digital clock is a square wave, and a square wave also contains weaker copies of itself at 2, 3, 4 ... times its
frequency, called harmonics. The RF chip listens around 1602 MHz and digitises 1592.4 to 1611.6 MHz. If a whole
number n times a clock's frequency lands in that window, the clock sends its own interference into the radio at
exactly the frequency the receiver is tuned to. The rule, **FW-9**: no clock may have a harmonic in the window. A PLL's
internal VCO counts too, although it never leaves the chip.

* **Forbidden outright:** 100 MHz (x16 = 1600.0 MHz) and an 800 MHz VCO (x2 = 1600.0 MHz).
* **The clocks used:** 96 MHz (x16 = 1536, x17 = 1632 MHz), 48 MHz, the 96 MHz feedback output and the 576 MHz VCO (x2 = 1152, x3 = 1728 MHz) all miss the window.
* **Accepted on purpose:** 19.2 MHz is the RF chip's own reference (x83 = 1593.6 MHz) and cannot be removed. The 24 MHz flash clock has one harmonic
  (x67 = 1608.0 MHz), 2.11 MHz above the occupied channels; the 12 MHz STM32 link clock has x133 = 1596.0 and x134 = 1608.0 MHz, 1.55 and 2.11 MHz outside them. Both run
  in bursts while the RF chip is sampling: the link clock in the primary image, the flash clock in the XIP image. The first board tracks satellites at 38 to 49 dB-Hz
  with the link clock running, but what the harmonics cost has not been measured there: **Not yet tested**.
* **Accepted behind a gate:** the on-chip oscillator (2.42 MHz) has lines all through the window. The receiver images may use it on two nets only, the oscillator's
  output and its gated copy, for the MAX2769B configuration and the CLKOUT watchdog. The gate is shut while the receiver runs, so the lines exist only while CLKOUT is
  missing or the configuration is being written ([blocks](blocks.md)).
* **Logic that is not a clock** can radiate at its toggle rate too. The sample hub's 2-of-5 pacer is a 9.6 MHz pattern with
  harmonics at 1593.6 and 1603.2 MHz, so it runs only while a paced source streams and never in a live image.

The full table and the reasoning: [FW9_CLOCK_RULE.md](../FW9_CLOCK_RULE.md).

### Where the rule is enforced

* `tests/test_fw9_clocks.py` reads every `FREQUENCY` line in the `.lpf` files and every PLL in `gateware/rtl/`.
* `soc.py` and `gateware/build.py` check the synthesised netlist and the nextpnr log of every build and write no bitstream
  on a violation.
* `scripts/carrier_load.py` checks the bitstream again before it programs it.

Check a finished build yourself (real output, for the primary image):

```bash
.venv/Scripts/python gateware/build.py --fw9-check <build-root>/carrier_live48_sdram_mcu --board carrier
```

```text
== FW-9 check (LiteX build): board=carrier
  EHXPLLL glonass_sys_pll: CLKI 19.2 MHz (nextpnr), VCO 576.0 MHz, CLKOP 48.0 MHz
  derived constraint: net carriercrg2 = 48 MHz
  derived constraint: net carriercrg3 = 96 MHz
  derived constraint: net carriercrg_clkos2 = 48 MHz
  derived constraint: net carriercrg4 = 96 MHz
  derived constraint: net max2769b_wdog_clk = 2.4 MHz
  SPI flash clock 24 MHz (boot, and while the firmware's update service writes it (flash master), also during RF sampling: the BIOS executes from the flash and copies the firmware into the SDRAM); in-window harmonics x67 = 1608.000 MHz (+2.114 MHz clear of the channels)
  MCU link SCK 12 MHz (64-byte frames, at least every 1 ms, also during RF sampling); in-window harmonics x133 = 1596.000 MHz (+1.552 MHz clear of the channels), x134 = 1608.000 MHz (+2.114 MHz clear of the channels)
  FW-9 OK: no PLL VCO / output / derived clock is 100 or 800 MHz or has a harmonic in 1592.4..1611.6 MHz (allowlist applied)
```

(The two lines with the build's file paths are left out. Use `.venv/bin/python` on Linux.)

### If you add or change a clock

1. Pick a frequency with no whole multiple in 1592.4 to 1611.6 MHz, and write every PLL divider out so the tool cannot
   choose another VCO.
2. Run `.venv/Scripts/python -m pytest -q tests/test_fw9_clocks.py`, then build: both check the rule.
3. If the clock cannot avoid the window, it needs an allowlist entry in both the test and `gateware/build.py` with a written
   justification. Do not add one to make a check pass.

## Source of truth

`gateware/litex/cores/crg.py`, `gateware/rtl/pll_96.v`, `gateware/rtl/max2769b_wdog.v`, `gateware/litex/memmap.py`, `glonass/boards.py`,
`gateware/build.py` (`FW9_*`), `gateware/litex/cores/glonass.py`, `gateware/rtl/corr_wb.v`, `firmware/gnss/gnss.c` (the HEALTH bits),
`docs/CARRIER_BRINGUP.md` (what the first board showed), and the commands shown.

## Next

* [Blocks](blocks.md): the sample hub and the clock monitor in detail.
* [Build](build.md): where the timing numbers come from.
* [FW9_CLOCK_RULE.md](../FW9_CLOCK_RULE.md): the full rule and its allowlist.
