# Fault injection

A framework that breaks the receiver on purpose, in simulation, and checks that it never reports a wrong position and recovers on its own. It runs the real firmware on the PC, so everything on this page is **Simulation only**.

## What it is

The receiver firmware (the C code in `firmware/gnss`) is compiled unchanged for the PC, together with [hal_host.c](../../firmware/gnss/host/hal_host.c), which imitates the FPGA's registers. [gnss_host.py](../../firmware/gnss/host/gnss_host.py) plays a simulated sky into it. Every point where hardware meets firmware (a correlator record, a strobe, the sample stream, the UART, a clock) passes through a hook. A **fault** attaches to a hook, is active between two times, and does something nasty: loses a record, flips a bit, stalls the main loop, removes a clock.

A **case** is one scenario, a list of faults, and what the receiver must do about them. The **catalogue** is all the cases. [scripts/fault_matrix.py](../../scripts/fault_matrix.py) runs them and prints a matrix of fault against invariant. Everything is seeded, so a failure repeats.

## The fault classes

All in [faults.py](../../firmware/gnss/host/faults.py). A fault has a start and an end time, optionally a correlator channel, and its own parameters. Times are seconds of the sample stream, or (`clock="tick"`) of the firmware's 1 kHz tick, for faults while no samples flow.

| Group | Classes (`kind` string) |
|---|---|
| Correlator records | `RecordLoss` (`rec_loss`), `RecordDup`, `RecordReorder`, `RecordTorn` (a half-rewritten record), `RecordCorrupt` (`iq`, `zero` or `bitflip`), `RecordNoIrq` (the interrupt runs too late), `ChannelBlank` (one channel sees no satellite) |
| Strobes | `CommandLoss` (`load_loss`, `commit_loss`, `disable_loss`), `CommandDelay` (`*_late`), `CommitStuck` |
| Sample stream | `SampleDrop`, `NoiseBurst`, `CwTone`, `StuckBit`, `IqSwap`, `QInvert`, `FrontEndConfigLost`, `FrontEndTones` |
| SoC | `BusDead` (no 96 MHz clock: every access answers `0xDEADC10C`), `StreamFaultCount`, `CaptureStuck`, `CaptureLost`, `CaptureShift`, `PpsArmDelay` |
| Time | `TickMiss`, `CpuStall`, `CpuSlow`, `SampleClockSkew` |
| Front end (harness build only) | `VfeLoss`, `VfeDelay` |
| UART | `UartRxCorrupt`, `UartRxGarbage`, `UartRxHeld`, `UartTxLine` (a real baud), `UartTxCorrupt` |
| RF clocks (live build) | `RfClockLoss` |
| Firmware state | `ClockAge`, `ClockJump`, `TimeShift`, `AnchorShift` |

Separately, **scenario faults** change the sky before it is played: `sat_dropout` (block or fade a satellite), `nav_symbol_errors`, `wrong_tk`, `broadcast_ephemeris` and `ephemeris_offset` (a wrong or unhealthy orbit), `pseudorange_bias` (a satellite clock running off), `mirror_image`, `with_almanac`, `clock_step`, `shift_ephemerides` (the same sky at midnight).

A third lever is a **build option**. Cases can compile the firmware with a different `GNSS_*` define from [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h). Some cases shorten a firmware timer this way so the run stays short, and a negative control switches a fix off with it.

## The catalogue

[fault_catalogue.py](../../firmware/gnss/host/fault_catalogue.py) holds 89 cases. Most use the Wettzell scenario (real broadcast orbits, six satellites, first fix at 10 s) with a fault around 11 s.

| Group | Cases | Examples |
|---|---|---|
| Correlator records and ticks | 9 | `rec_loss`, `rec_torn`, `rec_bitflip`, `tick_miss` |
| Strobes | 4 | `commit_stuck`, `load_loss` |
| Sample stream, SoC | 11 | `sample_drop_1ms`, `bus_timeout`, `cw_tone`, `iq_swap`, `capture_stuck` |
| Time and front end | 5 | `cpu_stall`, `sample_clock`, `glsc_garbled` |
| Satellites and message | 19 | `sat_dropout`, `all_blocked`, `wrong_eph`, `pr_ramp`, `mirror_image`, `midnight`, `utc_day` |
| UART | 4 | `uart_rx_corrupt`, `uart_tx_115200` |
| Live build and front end | 6 | `live_clkout_loss`, `fe_lost_silent`, `fe_tones_chipen`, `fe_stream_fault` |
| Failures found in live running | 5 | `clock_wrap`, `gate_clock_jump_3sat`, `gate_anchor_3sat` |
| PPS output | 7 | `pps_holdover`, `pps_cdc_drop`, `pps_arm_late` |
| Time from a held position | 9 | `time_hold_621`, `time_hold_1km_refused`, `time_hold_survey` |
| Search while tracking | 10 | `bg_rise`, `bg_dropout_cache`, `rehandoff_2d` |

List them all with their one-line descriptions:

```bash
.venv/Scripts/python scripts/fault_matrix.py --list
```

A case ([Case](../../firmware/gnss/host/fault_catalogue.py)) has a `name`, a `title`, `faults` (a function returning fresh fault objects), `expect`, a `scenario` (`wtzr6`, `wtzr5`, `wtzr3`, `midnight`, `utcday`), a `duration`, optional `harness` options (`live`, `pps`, `defines`, realistic time), `mutate` (a scenario fault), `actions` (register writes at given times), `check` (an extra assertion) and `known` (see below).

## The invariants

[invariants.py](../../firmware/gnss/host/invariants.py) grades every run the same way, against the scenario's truth:

| Invariant | The receiver passes if |
|---|---|
| integrity | no fix is farther than the larger of 300 m and 50 times HDOP from the truth, UTC is within 0.1 s, the NMEA date is right and the speed of the static receiver is below 20 m/s |
| recovery | fixes resume within `recover_s` after the fault ends, and there are at least `min_fixes` |
| liveness | an ID request over the binary protocol is answered within 2 s, throughout |
| health | the expected `$PGLNS,S` health bits are seen and no others |
| check | the case's own assertion holds |
| pps | (PPS cases) every pin edge is within the tolerance of the true UTC second and only while the time was valid |

The point of **integrity** is that a fault may cost fixes, but never produce a wrong one. A case passes when all of its invariants pass.

## Run the matrix

Commands use `.venv/Scripts/python`; on Linux it is `.venv/bin/python`.

```bash
.venv/Scripts/python scripts/fault_matrix.py                         # everything, in parallel
.venv/Scripts/python scripts/fault_matrix.py --only rec_loss bus_timeout --jobs 2
```

Each case runs in its own process, so `--jobs` (default: half the cores, at most 6) sets how many run at once. The firmware DLLs are built once first, into `GLONASS_GNSS_BUILD`. The whole catalogue took 1 h 52 min on 2026-12-22, with other tests running on the same PC. A single case takes from seconds to about 23 minutes.

> **Warning:** `fault_matrix.py` always writes `<build-root>/fault_reports/latest.md` and `latest.json`, even for `--only`. A one-case run replaces the matrix of the full run there. The time-stamped copies are kept.

The matrix, as printed in `latest.md` (three rows of the 89 in the run of 2026-12-22):

```
| fault | verdict | integrity | recovery | liveness | health | check | fixes | max err m | recovery s | health | first fix s | wall s |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| fe_lost_clock_glitch | PASS | pass | pass | pass | pass | pass | 15 | 14.25 | 4.804 | 0x400 | 10.0 | 509.9 |
| fe_lost_silent | PASS | pass | pass | pass | pass | pass | 18 | 12.05 | 14.503 | 0x0 | 10.0 | 872.6 |
| fe_stream_fault | PASS | pass | pass | pass | pass | pass | 10 | 13.74 | 0.5 | 0x400 | 10.0 | 406.4 |
```

The verdict is `PASS` or `FAIL`. A case can also carry a `known` note, a weakness found and not fixed: it then shows `KNOWN` while it fails, and `KNOWN-FIXED` (which counts as a failure) once it passes, so the note gets removed. There are none today. The exit status is 0 only when no case fails. `max err m` is the worst fix error, `recovery s` the time from the end of the fault to the next fix, and `health` the `$PGLNS,S` bits seen (`0x400` is a stream fault, see [registers](../firmware/registers.md)).

All 89 cases passed on 2026-12-22.

The default test tier runs a short smoke set from [tests/test_fault_injection.py](../../tests/test_fault_injection.py): the UART link, corrupt scenario files, the live build without a clock, and one three-satellite run. The slow tier runs the whole catalogue and the negative controls.

## Walk-through: adding fe_lost_silent

This case exists because the failure happened, in a real outage on an earlier development board. The RF chip (MAX2769B) keeps its settings in volatile registers, and the FPGA sends them only once, after configuration. The chip lost them, probably in a supply or clock glitch (the cause was not proven). Its clock kept running and the samples kept coming, but with no satellite in them. The receiver searched noise for 23 hours. Nothing showed it: the self-test reads those registers back as constants and passed. The rule that answers it is in `firmware/gnss`, which the carrier's images are built from too. On the first board the rule has fired, but against a different failure, which sending the settings again did not cure ([receiver flow](../firmware/receiver-flow.md)); the case `fe_tones_chipen` models that one.

**1. Find the fault.** Is the failure already a fault class? No, so add one. `FrontEndConfigLost` in [faults.py](../../firmware/gnss/host/faults.py) replaces the samples with noise from its start time until the firmware sends the chip's configuration again, which the harness sees as the SPI frame counter moving:

```python
class FrontEndConfigLost(_SampleMod):
    kind = "fe_config_lost"

    def active(self, h) -> bool:
        if not super().active(h):
            return False
        if not hasattr(self, "writes"):
            self.writes = h.L.host_spi_writes()
        return h.L.host_spi_writes() == self.writes

    def modify(self, h, nib):
        self.count += 1
        return self.rng.integers(0, 16, nib.size, dtype=np.uint8)
```

(The class docstring is left out here.)

**2. Write the case.** The glitch begins at 11.5 s with no clock event at all, so only the "no navigation string for a long time" rule can notice it. The firmware's `GNSS_FE_RESEND_NOSIG_MS` is 5 minutes; the case sets it to 20 s so the run stays short. The fault ends when the firmware sends the configuration, expected at 31.5 s (11.5 s plus the 20 s timer), and the receiver then has 30 s to produce a fix. The check counts the configuration frames: 8 from start-up plus 8 for the resend.

```python
def _fe_writes(n: int):                  # the docstring is left out here
    def check(res, h):
        x = h.L.host_spi_writes()
        return [] if x == n else [f"{x} MAX2769B frames sent, wanted {n}"]
    return check

add(Case("fe_lost_silent", "live: the MAX2769B resets with no clock event at all; no navigation string for 20 s "
         "(5 min on the target): the firmware sends the configuration and the satellites come back",
         lambda: [F.FrontEndConfigLost(11.5, clock="tick")],
         E(fault_end=31.5, recover_s=30.0, clock="tick"), duration=62.0, clock="tick",
         harness={"live": True, "defines": {"GNSS_FE_RESEND_NOSIG_MS": 20000}}, check=_fe_writes(16)))
```

`live: True` builds the live firmware (`GNSS_HARNESS=0`), the receiver that takes its samples from the RF module's clock; it is the same code for any board, and the host model plays the simulated sky in as the sample stream. `clock="tick"` measures time in firmware ticks because the stream restarts.

**3. Run it.** Use a private build directory so nothing else is overwritten, and mind the warning above about `latest.md`:

```bash
GLONASS_GNSS_BUILD=<private-dir> .venv/Scripts/python scripts/fault_matrix.py --only fe_lost_silent
```

The row in the matrix above is this case in the full run: 18 fixes, a worst error of 12.05 m, and the first fix 14.503 s after the fault's end.

**4. Prove the test can fail.** A test that cannot fail proves nothing. Turn the fix off by setting the option to 0 (which disables the no-signal rule) and run the same case. Save this as `negative_control.py` and run it from the repository root:

```python
import dataclasses
import sys

sys.path[:0] = ["firmware/gnss/host", "scripts", "."]      # run from the repository root
import fault_catalogue as FC

case = FC.CASES["fe_lost_silent"]
defines = dict(case.harness["defines"], GNSS_FE_RESEND_NOSIG_MS=0)     # 0 switches the no-signal rule off
broken = dataclasses.replace(case, harness=dict(case.harness, defines=defines))

r = FC.run_case(broken)
print("pass:", r["pass"])
print("check:", r["check"]["failures"])
print("fixes at:", r["fix_times"])
```

The run takes about 5 minutes and prints:

```
fe_lost_silent: FAIL  fixes 2 max err 8.03 m, recovery None s, health 0x0, wall 321.6 s
pass: False
check: ['8 MAX2769B frames sent, wanted 16']
fixes at: [10.0, 11.0]
```

Without the rule the receiver never recovers: the last fix is at 11.0 s, just before the fault, and only the 8 start-up frames were sent. The same pattern guards the other fixes in the slow tier (`test_clock_wrap_is_seen_without_the_rebase` and others in [tests/test_fault_injection.py](../../tests/test_fault_injection.py)).

**5. Say what was and was not shown.** The recovery is **Simulation only**: the real glitch has not happened again, so the rule has not yet answered a real outage of this kind on any board. On a real receiver, register `0x72 FE_WRITES` counts the configuration frames sent (8 after start-up); the check above reads the same counter in the host model.

## If it doesn't work

| You see | Cause | Fix |
|---|---|---|
| Every case is skipped or errors | The mingw-w64 gcc is missing | See [How the project is tested](README.md) |
| `CRASH` in the matrix | A worker died | Read `<build-root>/fault_reports/work_<stamp>/<case>.err` |
| A case fails and you want to see why | | Read the case's entry under "Cases" in `latest.md`, and `<case>.nmea` in the work directory: the receiver's output for that run |

## Next

* [How the project is tested](README.md): where fault injection sits among the layers
* [Host tools](../software/tools.md): `fault_matrix.py` and `verify_all.py`
* [Firmware configuration](../firmware/configuration.md): the `GNSS_*` options a case can change
* [Troubleshooting](../troubleshooting.md)

Source of truth: `firmware/gnss/host/faults.py`, `fault_catalogue.py` and `invariants.py`, `scripts/fault_matrix.py`, `firmware/gnss/gnss_cfg.h` (`GNSS_FE_RESEND_NOSIG_MS`), the matrix reports of the runs named above (kept under the build root, not in the repository), and the two runs of `fe_lost_silent` shown above.
