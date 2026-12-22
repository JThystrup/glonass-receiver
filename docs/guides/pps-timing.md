# Check the PPS output

Wire the receiver's pulse-per-second output to a Raspberry Pi, and check that every edge arrives when it should.

**Status: Not yet tested.** The first board runs the image that drives this pin, but the pin has never been wired or
measured, on that board or any other. The checker's analysis has only seen synthetic edges, and its idle check has
run on a real, unconnected Pi GPIO. So this page is a procedure nobody has completed: expect to learn something the
first time you run it.

## You'll need

* A running receiver with the primary image, `carrier_live48_sdram_mcu`, connected to the Pi and logged there:
  [Raspberry Pi guide](raspberry-pi-logger.md). The pulse shares TP6 with the console, so the console image has no PPS.
* A Raspberry Pi with the 40-pin header
* A 220 ohm resistor and two wires
* The `gpiod` Python package, version 2 (on Debian: `python3-libgpiod`)

## 1. Check the line is idle

Do this before you connect anything.

```bash
cd ~/glonassl1
python3 scripts/pps_check.py --idle 5
```

You should see this, with nothing connected to the pin:

```text
listening on /dev/gpiochip0 line 18 for 5 s ...
PASS  idle   line low at the start, 0 edge(s) in 5 s
```

The checker reads `/dev/gpiochip0`, line 18, which is header pin 12. `--chip` and `--gpio` pick another.

## 2. Wire it

| From (carrier) | Through | To (Raspberry Pi) |
|---|---|---|
| TP6, ball `D5` | 220 ohm resistor | Header pin 12 (GPIO18) |
| J2 pin 6, or a ground pin of J6 | wire | Header pin 14 (GND) |

Connect the ground first. Solder a thin wire to TP6, or hold it with a good clip.

> **Warning:** TP6 is a 1.5 mm pad in a row at 4 mm pitch with TP2 (+3.3 V) and TP4 (+1.1 V). Keep the clip and the wire
> off those two. [Test points](../hardware/carrier.md).

## 3. Get a valid time

The pin only pulses while the receiver is confident in its time: its predicted 1-sigma error must be at or below
10 us. Watch the `$PGLNS,T` sentence in the log:

```bash
tail -f ~/glonassl1/logs/monitor_*.log | grep --line-buffered 'PGLNS,T'
```

You are waiting for a line like this one. It comes from the firmware running on a PC against a simulated sky
(**Simulation only**):

```text
$PGLNS,T,V,20,-199992944,419689,0,O,5,0,0,0,P1*41
```

`V` after the `T` means the time is valid (`H`, holdover, is good too), and the `O` five fields later means the
output is on. `A`, `D` or `X` there means it is off, and `-` that this image has no PPS output. Field by field:
[NMEA output](../firmware/nmea.md).

## 4. Run the check

```bash
python3 scripts/pps_check.py --seconds 300 --log ~/glonassl1/logs/monitor_<UTC date>.log
```

It prints every edge as it arrives, then a PASS or FAIL for each check, and `RESULT: PASS` or `RESULT: FAIL`. There
is no real output to show here yet.

| Check | What it tests | Passes when |
|---|---|---|
| `period` | Every rising edge comes 1 s after the last. A missing edge shows up as a 2 s gap, and is counted. | No gap is more than 1 ms from a whole second |
| `width` | Pulse width, and no runt pulses shorter than 1 ms | 100 ms, within 1 ms |
| `scatter` | A straight line through the edge times gives the Pi clock's rate against the PPS. The scatter around that line is mostly the Pi's interrupt latency. | Under 200 us RMS |
| `utc` | The offset of each edge from the whole UTC second, by the Pi's clock | Within 20 ms, because the Pi's NTP clock sets this limit |
| `count` | The edges counted by the receiver against those seen here (with `--log`) | Within 2 |

The exit status is 0 if everything passes, 1 if a check fails, and 2 if it can't read the line.

## What's happening

The firmware schedules each edge in advance through the PPS block in the FPGA, on the sample clock. Between
measurements it predicts the error of its own clock, and it turns the pin off rather than output a pulse it can't
stand behind. [Time and PPS](../firmware/timing.md) explains the filter and the states.

The Pi's timestamps can only show that edges are regular and on about the right second. Measuring the true accuracy
takes a better reference, such as a GPS-disciplined PPS on an oscilloscope or a time-interval counter.

## Settings

| Register | Purpose | Default |
|---|---|---|
| `0x5C PPS_CFG` | Enable, invert, align fixes to the second | `0x5`: enabled and aligned |
| `0x5D PPS_OFFSET_NS` | Shift every edge, to calibrate out cable and front-end delay | 0 |
| `0x5E PPS_LIMIT_NS` | Predicted error above which the output turns off | 10000 |

[How to write a register](read-registers.md).

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| `cannot read /dev/gpiochip0 line 18` | The `gpiod` package is missing or older than version 2, another program has the pin, or your user may not use the GPIO device |
| No edges at all | The time isn't valid yet. Check `$PGLNS,T`. Without enough satellites the pin stays off. |
| The `count` check fails | Edges are being lost on the wire. Check the ground and the connections. |
| The `utc` check fails, but the others pass | Check the Pi's own clock first: `timedatectl`. |
| Edges stop after a while | Normal in a gap with no satellites: the error estimate grows past the limit, and the pin turns off until a satellite returns. |

## Next

* [Keep accurate time with a held position](held-position.md)
* [Time and PPS](../firmware/timing.md)
