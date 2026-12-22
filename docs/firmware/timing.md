# Timing: clock filter, holdover, PPS and time-only solutions

This page explains how the receiver knows the UTC time, how long it can keep it when the satellites go away, how the PPS pin is driven from it, and how it can keep the time from a single satellite when it knows where the antenna is.

> **Warning:** The PPS pin has never been wired or measured against a reference, on any board: it is **Not yet tested**. Every accuracy and holdover figure on this page is **Simulation only**, and the time uncertainty the firmware reports (`unc` in `$PGLNS,T`, register `0x62`) is its own prediction, not a measurement. The clock filter and the time-only solutions do run on the first board: see [Status](#status).

## The idea

The receiver has no clock of its own except the **sample counter**: a 48-bit count of the samples from the RF module, whose 19.2 MHz comes from that module's TCXO (a temperature-compensated oscillator). A satellite tells you the UTC time of every second it sends, so each accepted solution gives one pair: *this sample is this UTC time*. A small **clock filter** (a two-state Kalman filter) turns a stream of such pairs into a straight line, "UTC second S falls on sample ref_n + x0", plus the oscillator's rate error x1 (for example +8 samples per second for +0.42 ppm). With that line the firmware can:

* label every NMEA epoch with UTC time, even in the seconds it has no fresh solution;
* arm the PPS core to produce an edge at the sample that is the UTC second;
* predict how wrong that line is getting while it waits for the next solution.

## The clock filter

* **Measurements.** Every PVT solution the snapshot solver gives and the receiver accepts (after fault detection and the plausibility gate, 3D or height-aided) gives the GLONASS time of its epoch sample; UTC(SU) = GLONASS time + tau_c - 3 h. On the primary image the solver runs on the STM32 and sends each such measurement back; the filter itself stays on the FPGA's CPU, next to the sample counter and the PPS core ([receiver flow](receiver-flow.md), step 9). The navigation filter's positions are not used for time: they are not independent from one second to the next. Its 1-sigma is TDOP x 2 x 5 m x max(1, sigma0) / c, about 100 ns for a TDOP of 3, and about 150 ns when sigma0 is also 1.5. The solved clock drift (from the Doppler) gives the oscillator's rate with its own sigma.
* **Gate.** A time innovation over 5 sigma and over 500 ns is refused and counted (register `0x63` TIME_REJECTS). Eight refusals in a row mean the filter, not the solutions, is wrong: it starts again from the next one. A drift innovation under 2 ppb always passes.
* **Process noise.** The TCXO is modelled as a two-state clock (white and random-walk frequency noise, compensated-crystal values), so without measurements the uncertainty grows with time. The model says a converged filter stays under 10 us for about 15 min and under 100 us for about 70 min.
* **Valid** after 3 accepted solutions in a row, while no stream fault has happened since the stream started, and while the predicted 1-sigma stays at or below 100 us (so the NMEA second labels hold). A stream restart starts the filter again.

![States of the receiver's time](../img/firmware-time-states.svg)

| State | Letter | Register code | Meaning | Labels and PPS |
|---|---|---|---|---|
| none | `N` | 0 | no solution yet | no |
| initialising | `I` | 1 | 1 or 2 solutions accepted | no |
| valid | `V` | 2 | measured this epoch | yes |
| holdover | `H` | 3 | valid, but no accepted solution for `holdover` seconds (refusals count) | yes |
| expired | `E` | 5 | predicted 1-sigma over 100 us | no |
| stream fault | `F` | 4 | a sample was lost or a stream counter moved: the sample counter no longer equals the PPS core's count, so every edge would be shifted | no, until the stream restarts |

Host model, a clock that goes from nothing to valid and then loses every satellite (**Simulation only**; `unc` in ns, then the holdover seconds):

```
$PGLNS,T,I,,-199995862,419618,0,X,0,0,0,0,F*63
$PGLNS,T,I,,-199995447,419603,0,X,0,0,0,0,F*62
$PGLNS,T,V,34,-199995032,419569,0,A,0,0,0,0,F*6A
$PGLNS,T,H,36,-199995032,419569,2,O,2,0,0,0,-*13
$PGLNS,T,H,54,-199995032,419569,10,O,10,0,0,0,-*17
$PGLNS,T,H,54,-199995032,419569,10,O,10,0,0,0,-*17
```

Note how `unc` grows from 36 to 54 ns over 10 s of holdover while the output stays on: the model's own prediction.

## The PPS

The FPGA has a PPS core ([FPGA blocks](../fpga/blocks.md)) that raises its pin 100 ms wide at a target sample you give it. While the time is valid the firmware arms, for every UTC second S, an edge at sample `ref_n + x0 + (S - ref_s) (fs + x1) + PPS_OFFSET_NS (fs + x1) / 1e9`.

* `timing_poll` runs at the top of every main-loop pass, *before* anything that can hold the loop up (a search step, or on the fallback images the solver, for up to a second), and arms the next second as soon as the previous edge has fired, with a period of `round(fs + x1)` samples. If a pass is late, the core re-arms itself from the period.
* The pin is driven only while the time is valid, the output is enabled (`PPS_CFG` bit 0), the core runs, and the predicted 1-sigma error at the edge is at or below `PPS_LIMIT_NS` (boot value 10 us). It is switched on only between pulses, and off at once on a stream fault, when the limit is passed, and after two refusals in a row.
* With `PPS_CFG` bit 2 (ALIGN, on at boot) the fix instants move to 1 ms after the UTC second. The NMEA epoch's time is then the second the preceding edge marked, and its sentences leave before the next edge.
* `PPS_OFFSET_NS` (register `0x5D`, up to ±500 us) shifts every edge for cable or front-end delay.
* With `PPS_CFG` bit 1 (INVERT) the core holds the pin low while the output is off, which is the asserted level when inverted, so you see a long pulse whenever the output is off.

On the carrier the PPS pin is test point TP6 (ball `D5`). In the builds with a test-point UART that pin is the UART's TX, so only the primary image (the STM32-link build) has the PPS core: in the others `PPS_STATE` bit 4 reads 0 and `$PGLNS,T` shows `-` in the `pps` field ([carrier board](../hardware/carrier.md)). Guides: [PPS timing](../guides/pps-timing.md).

## Time from a held position

The **held position** is an antenna position the receiver may take as known. It comes from you, or from the receiver's own fixes:

* **Register:** write `POS_LAT_E7`, `POS_LON_E7`, `POS_HGT_CM` (registers `0x64` to `0x66`; WGS-84, ellipsoidal height), then `POS_SIGMA_CM` (`0x67`) with your 1-sigma in cm. It replaces a survey. On the primary image it lives in the STM32's position engine, with the survey, and the STM32 keeps a written position in its flash across a power cycle (**Simulation only**; [STM32 firmware](stm32.md)). On the other images write it again after every start.
* **Survey-in** (on at boot, `TIME_SRC_CFG` bit 1): every accepted fix of the snapshot solver is averaged. The fixes of one 30 min window count as **one** sample, because their errors repeat over the geometry's time scale; windows are merged by weight and a window more than 5 sigma away is refused. It is used after 2 windows. The survey's sigma never drops below 3 m or below the mean window sigma over 4.
* **Check:** 30 accepted fixes in a row more than 5 sigma from the held position make the receiver refuse a register position (until you write it again) or restart a survey (`POS_STATE` bit 3).
* It is used for time only while its sigma is at most 300 m (at most 1 us on any line of sight) and `TIME_SRC_CFG` bit 0 (TIME_ONLY) is set. Read it back in `POS_STATE` (`0x68`). Guide: [held position](../guides/held-position.md).

A **time-only epoch** happens when there is a usable held position and no accepted PVT solution (or, with `TIME_SRC_CFG` bit 2 PREFER, only a weak one: height-aided, or fewer than 5 satellites, whose position error leaks into the time). The firmware solves for the clock alone at the held position, from **one or more satellites**. The rules, in order; a refusal falls back to the PVT solution if there is one:

1. the solver's own test (at least one degree of freedom);
2. the clock bias is under 0.5 s;
3. for one satellite: it is at least 15 degrees up, and no more than 1 h has passed since the last **cross-check** (an accepted PVT solution, or an accepted time solution from 2 or more satellites). From boot the first single-satellite solution starts the clock.

It then goes to the clock filter as class *checked* (2 or more satellites) or *single* (1). A run of refused single-satellite measurements never restarts a valid filter, because one satellite or the held position gone wrong looks the same as a wrong filter. Because the held position's error on the line of sight is the same every epoch, the filter does not average it down: it keeps its time variance at or above that part.

Output of a time-only epoch: GGA quality 7, RMC mode `M`, GSA type 1 ([NMEA](nmea.md)), and `P<n>` in the last field of `$PGLNS,T`. On the primary image the navigation filter's position takes the GGA when the filter has one (quality 1 or 6), and quality 7 shows when it has none; `$PGLNS,T` says `P<n>` either way.

```
$PGLNS,U,13803,0,1,1,1,0,1576,38,76212,001001612*3C
$PGLNS,T,V,22,-199993364,419630,0,O,4,0,0,0,P1*49
```

Register `0x6A` TIME_SRC gives the source, the satellites and the seconds since the last cross-check; `0x6B` TIME_ONLY_COUNT counts solutions fed and refused. In the host model, with one satellite left and a held position, the test requires every PPS edge to be within 150 ns of the true second (**Simulation only**; `tests/test_fw_time_only.py`).

## Integrity rules at a glance

| Protection | Refuses |
|---|---|
| fault detection in the PVT | a solution whose residuals disagree; excludes one satellite when it can |
| plausibility gate | clock bias over 0.5 s, or a jump over 2 km + 100 m/s |
| clock filter gate | an innovation over 5 sigma and 500 ns |
| single-satellite rule | a low satellite, or one not cross-checked for an hour |
| stream-fault watch | any time or PPS after a lost sample, until the stream restarts |
| held-position check | a position that 30 fixes in a row disagree with |
| PPS limit | an edge whose predicted error is over `PPS_LIMIT_NS` |

## Status

* **Verified on hardware**, on the first board: the clock filter and the time-only solutions run on real signals. A 16-hour run with the antenna indoors by a window had 24,712 seconds with a time-only solution, each one accepted by the clock filter, beside 5,740 seconds with a position fix ([Status](../STATUS.md); the run's log is not in the repository). That shows the path works. It says nothing about how right the time was.
* **Simulation only:** every accuracy figure on this page, the holdover figures (they come from the TCXO model), the PPS edges (the host model with the PPS core model), and the integrity rules under faults ([fault injection](../testing/fault-injection.md)).
* **Not yet tested:** the PPS pin against a reference pulse, on any board ([PPS timing](../guides/pps-timing.md) says how). Until that is done the time error of the receiver is not known, only predicted.

## Next

* [Registers](registers.md) `0x5C` to `0x6B` and [NMEA](nmea.md) `$PGLNS,T`
* [PPS timing](../guides/pps-timing.md) and [held position](../guides/held-position.md)
* [Configuration](configuration.md): `GNSS_PPS_LIMIT_NS` and the held-position options

Source of truth: [timing.h](../../firmware/gnss/timing.h), [timing.c](../../firmware/gnss/timing.c), [fix.h](../../firmware/gnss/fix.h), [fix.c](../../firmware/gnss/fix.c), [engine.h](../../firmware/lib/engine/engine.h), [engine.c](../../firmware/lib/engine/engine.c), [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h); example lines from host-model runs with the carrier SDRAM image's options.
