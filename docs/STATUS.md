# Status

What works on real hardware, what has only been simulated, and what's still open. Updated 2026-12-21.

> **Note:** All hardware results come from one board: the first carrier Rev D, brought up in November 2026.
> [CARRIER_BRINGUP.md](CARRIER_BRINGUP.md) records what was seen at each step.

## At a glance

| Part | Status | Notes |
|---|---|---|
| [Carrier board](hardware/carrier.md) Rev D | **Verified on hardware** | Power, JTAG, flash, SDRAM, the STM32 and its USB port, the RF-module socket: all work on the first board, which went through bring-up steps 1 to 10. Two checks of step 9 are still open (the PPS pulse and a harmonic), and one interrupt time read just over its margin. |
| [RF module](hardware/rf-module.md) | **Verified on hardware** | Clock, configuration, PLL lock, sample lines and antenna power, in the carrier's socket. |
| Search, tracking, navigation data | **Verified on hardware** | Real satellites tracked at 38 to 49 dB-Hz and their orbit data decoded, with the antenna indoors by a window. |
| Position and time | **Verified on hardware**, with a held height | A position in 86 % of the seconds of a 64-hour run by a window, a median 18 m from the antenna's reference position, below. The receiver had been told its height. A fix without that help and a fix under an open sky are **Not yet tested**. |
| Position engine on the STM32 | **Verified on hardware** | The STM32 solves and writes the position sentences. A four-hour shadow run compared it with the FPGA's engine and found no difference, below. |
| Navigation Kalman filter | **Verified on hardware** | Part of the STM32 firmware. It keeps the position going when only one or two satellites are in view, which by a window is most of the time: the 64-hour run, below. What it gains over the plain solver has been measured only by replaying logged data, also below, which is **Simulation only**. |
| [E-ink status display](guides/status-display.md) on J6 | **Verified on hardware** | The panel shows the receiver's state. |
| Accuracy under an open sky | **Simulation only** | About 3 m horizontally and 6 m vertically (RMS) on a simulated sky built from real orbits. The target is 5 to 10 m in 3D. |
| CPU budget | **Simulation only** | The model gives 59 to 61 % at 8 channels. The first board read 18 % (median) with the few satellites a window gives. |
| PPS output | **Not yet tested** | The pin has never been measured against a reference. Every time-error figure is the receiver's own prediction. |
| Front-end recovery: CLKOUT watchdog, CHIPEN cycle | **Simulation only** | Built and simulated, not yet installed on the board. |
| [Updating over USB](guides/updating-the-receiver.md) | **Simulation only** | The flash master, the firmware's update service and the link's reset request are built and simulated (the RISC-V image on the SoC model included). The STM32's part runs on the first board. The FPGA's part takes one install over J2, which hasn't been done. |
| Fault handling | **Simulation only** | The fault-injection matrix: [Testing](testing/README.md). |
| [Active antenna](hardware/antenna.md) rev A | **Not yet tested** | Boards made, not yet assembled or measured. Its RF figures are **Simulation only**. |
| [Battery and display board](hardware/top-board.md) rev A | **Not yet tested** from a cell | The first board is built and sits on the first carrier, where the STM32 updates its panel without a fault and the picture reads the right way up (`BMS=1` firmware). Its charger, boost and fuel gauge have not run from a cell yet. |

## What the first board has done

**Bring-up.** Every step of the [bring-up procedure](CARRIER_BRINGUP.md) from first power to the position engine on the
STM32. In short: the FPGA loads from its flash, takes its clock from the RF module, configures the radio and sees its
PLL lock; the SDRAM passes its memory test at the default clock phase; the receiver boots to NMEA in seconds; the
STM32 appears on a PC as a USB serial port and the link to it runs without errors.

**A shadow run** of four hours on 2026-11-05, with both position engines solving every epoch: register `0x74`
ENGINE_SHADOW ended at 12,398 epochs compared and no difference, in a run that held 1,959 position fixes and 1,849
time-only solutions (from that run's log, kept by the author and not in the repository).

**A 16-hour run** on 2026-11-06, with the primary image (8 channels, the position engine on the STM32), read by a
Raspberry Pi over USB. The antenna sat indoors by a window, which showed between none and four satellites at a time,
and the receiver had been told its height. From the run's log (kept by the author, not in the repository):

| | |
|---|---|
| Serial port | opened once, never dropped. Longest gap between lines: 1.8 s. |
| Reboots | none |
| Health register `0x44` | 0 in all 1,904 reads, one every 30 s |
| Seconds with a position fix | 5,740. All were 2D: three or four satellites plus the held height. |
| Seconds with a time-only solution | 24,712 |
| Seconds with no solution | 26,231, nearly all with no satellite in view |
| Fixes from 4 satellites (556) | median 13.5 m from the antenna's reference position, 95 % within 52 m, worst 158 m |
| Fixes from 3 satellites (5,184) | median 51 m, 95 % within 372 m, worst 2.4 km |

The receiver reports weak fixes on purpose and leaves the filtering to you: HDOP is in every GGA sentence. That is why
the worst three-satellite fixes are far out. A view of the whole sky is the cure, and that test hasn't been made.

**The Kalman filter, replayed on that run** (**Simulation only**: the filter did not run during the run, so
`scripts/kf_replay.py` fed it the logged measurements afterwards, with broadcast orbits):

| | Fixes as logged | With the filter |
|---|---|---|
| Seconds with a fix | 10.5 % | 37.2 % |
| Horizontal error, median | 40 m | 17 m |
| Horizontal error, 95 % | 356 m | 64 m |
| Horizontal error, worst | 2.4 km | 121 m |

The percentages are of the 54,925 seconds the replay covers. The filter's own error estimate held: 68 % of its fixes
were within one sigma.

**A 64-hour run**, 2026-12-19 to 2026-12-22 UTC, with the Kalman filter running on the STM32, the height held and the
antenna by a window again. From the run's log (kept by the author, not in the repository):

| | |
|---|---|
| Seconds with a position fix | 199,991 of 232,027, which is 86 % |
| Longest stretch with a fix in every second | 5.5 hours |
| Distance from the antenna's reference position | median 18 m, 95 % within 41 m, 99 % within 45 m |
| Worst | 1.2 km. 151 fixes were more than 100 m out, all of them from three satellites. |

| Satellites used | Fixes | Median | 95 % within |
|---|---|---|---|
| 1 | 56,983 | 17 m | 38 m |
| 2 | 94,074 | 18 m | 41 m |
| 3 | 41,506 | 20 m | 44 m |
| 4 | 7,428 | 19 m | 32 m |

One satellite is enough here because the filter carries the position and the clock from second to second, and because
it was told that the antenna doesn't move (`NAV_MODEL` 1). A receiver that moves is **Not yet tested**.

## Known problems on the first board

| Problem | What to do | Detail |
|---|---|---|
| A power-up can leave the board without its clock: DS2 lit, DS1 dark, no USB serial port. Seen about two times in three after a host-side power-off that leaves 5 V on the cable (USB suspend, a host reboot), and repeatedly with a breakout board powered from J6. A plain replug of J1 on the bare board has nearly always worked. | Unplug J1 for a few seconds and plug it in again. Repeat if DS1 stays dark. | [Carrier board](hardware/carrier.md), [troubleshooting](troubleshooting.md) |
| Plugging J4 before J1 can give the same dark start. | Plug J1 first, then J4. | [Carrier board](hardware/carrier.md) |
| Once, the radio came up putting out tones: channels "tracked" at 50 to 100 dB-Hz with no data, for 18 hours. | A power cycle cleared it. A rule that detects it and resets the radio is built, and not yet installed. | [The life of a fix](firmware/receiver-flow.md) |
| The RF module loses every contact if it isn't pressed fully home and screwed down. | Seat it, fit all four screws. | [RF module](hardware/rf-module.md) |

## Not yet tested

* A fix under an open sky, a fix without a held height, a receiver that moves, and the time to a first fix.
* The PPS output against a reference: [guide](guides/pps-timing.md).
* The CLKOUT watchdog and the CHIPEN cycle on the board.
* The restart exchange between the receiver firmware and the STM32, which carries the settings across a restart of
  either one alone ([registers](firmware/registers.md#position-engine-on-the-stm32)): it runs in the host
  co-simulation. The first board's STM32 has its half, and the FPGA firmware there is older.
* Restoring the settings the STM32 keeps in its flash. The first board's STM32 has stored them, and no power cycle has
  been tried since.
* A harmonic at 1603.2 MHz from the STM32's PLL, 75 kHz from channel k = +2.
* The console image on test points TP6 and TP7, the image that runs from flash without the SDRAM, and the
  SDRAM clock-phase sweep images. The first board has only ever needed the primary image.
* The [active antenna](hardware/antenna.md), and the [battery and display board](hardware/top-board.md) running from a cell.
* Building the FPGA and firmware on Linux.

## Last full verification

All five steps of `scripts/verify_all.py` with `--strict`, on 2026-12-21 and 22: **PASS**, with nothing skipped.

| Step | Result | Time |
|---|---|---|
| Default test tier | 1,536 passed | 78 min |
| Firmware images, stack and RAM budgets | 5 images, at least 888 B of stack to spare | 76 s |
| Slow test tier | 57 passed | 5 h 27 min |
| RTL testbenches and bit-exact regressions | 16 passed | 13 min |
| Fault-injection matrix | 89 of 89 passed | 1 h 52 min |

The steps ran side by side on one PC, so each took longer than it does alone.

How the testing works: [Testing](testing/README.md).

## Open decisions

Each runs at the listed default until decided:

| Decision | Default now |
|---|---|
| A USB product ID | The pid.codes test ID `1209:0001`, for development only |
| STM32 clock: 144 or 168 MHz | 144 MHz |
| Background search: 4 or 2 snapshots per channel | 4 |
| A Raspberry Pi re-sending a held position after a reboot | Not done: the receiver learns it again |
| A more honest time uncertainty for height-aided fixes | Not done. They claim 16 to 18 ns, and their true spread is about 170 ns. |
| Automatic stream restart after a stream fault that the clock watch doesn't catch | Not done |
| Force the board's power on regardless of the host (short R8) | Not done: a host that suspends J1's port powers the receiver down |

## See also

* [Documentation home](README.md)
* [Carrier bring-up](CARRIER_BRINGUP.md)
* [Hardware](hardware/README.md)
