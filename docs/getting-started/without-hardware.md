# Try it without hardware

See the receiver's search work, watch the map viewer, and run the real receiver firmware on your PC against a simulated
sky. All you need is a computer.

## You'll need

* Python 3.11 or newer
* About 15 minutes, plus about 5 more for step 5
* For step 5 only: the [mingw-w64 compiler](what-you-need.md#software)

The commands use Windows paths and run from Git Bash. On Linux, use `.venv/bin/python` in place of `.venv/Scripts/python`.

## 1. Get set up

From the top of the repository:

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[dev]"
```

This installs numpy, scipy, pytest and pyserial into a private environment, and nothing else on your system changes.

## 2. Watch the search find satellites

```bash
.venv/Scripts/python scripts/demo_acquire.py
```

This simulates seven satellites and a cheap oscillator that's 14 ppm off, which shifts every signal by about 22 kHz. You
should see this, cut short here:

```text
Simulating 7 satellites, 10 ms at 10 MSPS
LO error 14 ppm -> ~22.4 kHz

Narrow search, +/-5 kHz (what you would try first):
  found 0/7 in 0.2 s -- the LO error hid them

Wide search, +/-45 kHz:
  ACQ k=-1  f=1601.4375 MHz  metric=13.00  fd=+23500.0 Hz  phase= 455.05 chip  C/N0= 46.1 dB-Hz
  ACQ k=-7  f=1598.0625 MHz  metric= 9.64  fd=+25000.0 Hz  phase=  12.26 chip  C/N0= 44.6 dB-Hz
  ACQ k=+4  f=1604.2500 MHz  metric= 6.88  fd=+22000.0 Hz  phase= 377.37 chip  C/N0= 43.3 dB-Hz
  ACQ k=-5  f=1599.1875 MHz  metric= 3.22  fd=+18500.0 Hz  phase= 301.75 chip  C/N0= 39.7 dB-Hz
  ACQ k=+0  f=1602.0000 MHz  metric= 2.65  fd=+21000.0 Hz  phase=  88.15 chip  C/N0= 41.9 dB-Hz
    . k=+2  f=1603.1250 MHz  metric= 2.46  fd=+26500.0 Hz  phase= 211.04 chip  C/N0= 38.2 dB-Hz
```

**What's happening:** each line is one GLONASS frequency channel. `metric` is how far the best peak stands above the
noise. Channels with `ACQ` passed the detection threshold. It finds 5 of the 7, because the two weakest are simulated
below the threshold on purpose. Every satellite shows about the same offset, near +22 kHz, once you allow for its own
Doppler shift: that's the oscillator error the narrow search missed.

## 3. Read the NMEA stream

The receiver's output is plain text. This parses a recorded simulation:

```bash
.venv/Scripts/python examples/read_nmea.py --file examples/sample.nmea
```

You'll see lines like this one, then one for each second:

```text
12:00:05  49.14425, 12.87891  height 615.6 m  9 satellites  HDOP 0.9
```

The script is about 90 lines long. Open it and change it: [read_nmea.py](../../examples/read_nmea.py).

## 4. See it on a map

Make a simulated stream, then replay it into the map viewer. The map tiles need internet.

```bash
.venv/Scripts/python scripts/nmea_sim.py --truth 49.1442,12.8789,620 --seed 1 --duration 120 --fast --out demo.nmea
.venv/Scripts/python scripts/nmea_map.py --replay demo.nmea --truth 49.1442,12.8789,620 --open --no-log
```

Your browser opens on a page like this. Stop the viewer with Ctrl-C when you're done:

![The map viewer showing a simulated receiver in Wettzell](../img/map-viewer.png)

[The full viewer guide](../guides/map-viewer.md).

## 5. Run the real firmware on your PC

The firmware is ordinary C, so it can also be compiled for your PC. Here it runs against a sky built from real broadcast
satellite orbits, with models of the FPGA's blocks in place of the hardware. This needs the
[mingw-w64 compiler](what-you-need.md#software), and it takes about 5 minutes:

```bash
.venv/Scripts/python examples/run_firmware_on_pc.py
```

You should see this:

```text
building the firmware and running 30 s of the stream; this takes a few minutes ...
the firmware's output for one second, as it would come out of the board:
  $GNZDA,181027.20,20,09,2026,00,00*7A
  $GNGGA,181027.20,4908.652534,N,01252.733322,E,1,06,1.3,620.5,M,45.4,M,,*7B
  $GNRMC,181027.20,A,4908.652534,N,01252.733322,E,0.03,,200926,,,A*5B
  $GNGSA,A,3,74,84,65,75,83,72,,,,,,,3.1,1.3,2.8*26
  $GLGSV,2,1,06,74,63,050,45,84,41,111,43,65,35,282,42,75,46,300,44*65
  $GLGSV,2,2,06,83,30,041,41,72,20,225,39*63
  $GNVTG,,T,,M,0.03,N,0.1,K,A*0F
  $PGLNS,T,V,17,-199987908,419548,0,-,0,0,0,0,F*07
  $PGLNS,S,29,F,0,0,6,6,0,-*69
first fix 10.0 s into the stream, 20 fixes, 6 satellites
3D error against the true position: 7.00 m RMS, 13.74 m at worst
```

**What's happening:** that's the same source code that runs on the board. It searched a simulated sky from a cold start,
read the satellites' orbit data, and solved for its position once a second. Every fix is graded against the scenario's
true position in Wettzell. [NMEA output](../firmware/nmea.md) explains each line.

> **Note:** The first fix comes faster here than it would on a board, because this model doesn't charge the CPU's time
> for the search. A full sweep took about a minute on an earlier development board. The time to a first fix on the
> carrier is **Not yet tested**: [Your first fix](first-fix.md) says what the first board has shown.

## 6. Run the tests

```bash
.venv/Scripts/python -m pytest tests/test_code.py tests/test_examples.py
```

These two files run in seconds. Run `pytest` with no arguments for the default tier, which takes about an hour. Tests
that need a toolchain you haven't installed skip themselves. [How the testing works](../testing/README.md).

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| `python` isn't found, or it's older than 3.11 | Install Python 3.11 or newer. On some systems the command is `python3`. |
| Step 5 says it needs the compiler | The mingw compiler isn't where it's looked for: `.venv/Scripts/python -m glonass.devpaths` |
| The map area is blank | No internet for the map tiles. The panels still work. |

More in [Troubleshooting](../troubleshooting.md).

## Next

* [How it works](../how-it-works.md)
* [What you need to build one](what-you-need.md)
* [The Python reference receiver](../software/python-package.md)
