# Keep accurate time with a held position

Let the receiver keep time from as little as one satellite, by holding the antenna's position fixed.

**Status: Verified on hardware** for the solution itself. In a 16-hour run on the first board, with the antenna
indoors by a window and the height set, the receiver reported a time-only solution in 24,712 seconds, against 5,740
seconds with a position fix (figures in [Status](../STATUS.md); the run's log is not in the repository).
**Not yet tested:** how good that time is. The PPS pin has never been measured against a reference, so every
time-error figure is the receiver's own estimate. The self-test and the example script used below have not been run
on the first board either: they have run against the same firmware on an earlier development board.

## You'll need

* A running receiver, with J1 and J4 plugged in (J1 first), and its serial port free: `COMx` here, usually
  `/dev/ttyACM0` on Linux
* Nothing else. By default the receiver learns its position by itself.

## 1. Let it learn the position

The receiver averages its own fixes in 30-minute windows (*survey-in*). This starts by itself with the first fix, so
all you have to do is let it run. It uses the result for timing once two windows are in, each with at least 60 fixes,
and the uncertainty is 300 m or better: allow an hour or more. Check on it with the self-test:

```bash
.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier
```

Look for the `held position` line. This is the line from a receiver with no fix yet:

```text
info  held position       none: no position yet, used for timing 0, survey windows 0; time source none (0 sat), last cross-check never, time-only fed 0 / refused 0
```

When the survey is in use, the line starts with `survey-in:` and says `used for timing 1`.

## 2. Or tell it the position

If you know where the antenna is, tell the receiver and it can start at once, even on one satellite:

```bash
.venv/Scripts/python examples/set_held_position.py --port COMx --lat 49.14420 --lon 12.87890 --height 620 --sigma 5
```

You should see this, with your own values:

```text
49.144200, 12.878900, height 620.0 m, sigma 5.0 m; written by you; used for timing: yes
```

`--height` is the height above the WGS-84 ellipsoid, not above sea level. `--sigma` is your honest uncertainty, in
metres. Don't flatter it: this error goes straight into the time, and the receiver's error estimate believes you.

Run the script with `--port` alone to see what the receiver holds now, and with `--clear` to go back to learning the
position by itself:

```bash
.venv/Scripts/python examples/set_held_position.py --port COMx
.venv/Scripts/python examples/set_held_position.py --port COMx --clear
```

> **Note:** On the primary image the STM32 keeps a position you wrote in its flash once it has stood for 30 s, so it
> outlives a power cycle and an STM32 firmware update. A position the receiver refused isn't kept, and neither is one it
> surveyed: it learns that again from its fixes. **Simulation only**: no board has restored a position after a power
> cycle yet. On the other images it's kept in RAM only: after a restart, check what it
> holds and run the command again.

## 3. See it working

**In `$PGLNS,T`:** the last field says where the time of that second came from:

| Field | Time source |
|---|---|
| `F` | A 3D fix |
| `A` | A height-aided fix |
| `P2` | The held position, with 2 satellites (`P3` with 3, and so on) |
| `P1` | The held position, with 1 satellite |
| `-` | None in this second |

**In NMEA:** a time-only second has GGA quality 7, RMC status `A` with mode `M`, and GSA fix type 1. The position in it
is the held one, repeated. It isn't a new measurement, so the project's viewer doesn't plot it.

You should see lines like these two. They come from the firmware running on a PC against a simulated sky with one
satellite left (**Simulation only**): time from the held position with one satellite, and a time-only GGA.

```text
$PGLNS,T,V,22,-199993364,419630,0,O,4,0,0,0,P1*49
$GNGGA,181012.00,4908.652000,N,01252.734000,E,7,01,,620.6,M,45.4,M,,*57
```

> **Note:** The primary image also runs a navigation filter on the STM32, which keeps a position going on one or two
> satellites. While it has one, the second carries the filter's position (quality 1, or 6 while it coasts) instead of
> quality 7, and `$PGLNS,T` still shows `P1` or `P2`. You see quality 7 when the filter has no position: for example
> when you wrote the position yourself and the receiver has had no fix yet. The 16-hour run above was made without
> the filter, and how the two look together on the first board isn't recorded yet.

More: [NMEA output](../firmware/nmea.md).

## What's happening

A position fix has four unknowns, so it takes four satellites. If the receiver already knows where it is, only the
clock error is left, and one satellite is enough to solve it. It's also better than a weak fix: a position error from
poor geometry leaks straight into the time, but a held position doesn't have that problem. The time solved this way
feeds the same clock filter that drives the [PPS output](pps-timing.md).

## The safety rules

The receiver doesn't trust a held position blindly:

| Rule | What it protects against |
|---|---|
| The position's uncertainty must be 300 m or better | Timing from a position that's too rough |
| After 30 fixes in a row that disagree, it refuses a position you wrote, or restarts a survey | A wrong or moved position |
| With one satellite: at least 15 degrees of elevation | Satellites low in the sky, with the largest errors |
| With one satellite: at most 1 hour since the last cross-check (a position fix, or a time solution from 2 or more satellites) | One bad satellite steering the time unnoticed |
| With 2 or more satellites: they must agree, and with 3 or more it can throw one out | A faulty satellite |

> **Note:** With one satellite and no fix since boot, nothing can detect a wrong position. If you write the position
> by hand, get it right.

These limits are options you can change: [Firmware options](../firmware/configuration.md). The theory:
[Time and PPS](../firmware/timing.md).

## Turn it off

Register `0x69 TIME_SRC_CFG` holds three switches, all on by default: bit 0 time-only, bit 1 survey-in, and bit 2
*prefer*, which times a weak fix at the held position. [How to write a register](read-registers.md).

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| `used for timing: no` after you wrote a position | The sigma you gave is over 300 m, or bit 0 of `0x69 TIME_SRC_CFG` is off |
| `REFUSED: the receiver fixes disagree with it` | 30 fixes in a row were far from the position you wrote. Check the coordinates and the height (above the ellipsoid, not above sea level), then write it again |
| The self-test keeps saying `survey windows 0` | A window only counts with 60 fixes in its 30 minutes. With few satellites in view, give the receiver its height so that three are enough: [Your first fix](../getting-started/first-fix.md) |
| One satellite is tracked, but `$PGLNS,T` ends in `-` | The satellite's orbit data isn't in yet, it is below 15 degrees, or the last cross-check is over an hour old |
| `no reply` | The serial port: [Read and write registers](read-registers.md) |

## Next

* [Check the PPS output](pps-timing.md)
* [Read and write registers](read-registers.md)
