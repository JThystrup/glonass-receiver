# See the receiver on a map

Show the receiver's position, satellites, signal strength and health in your browser, on a computer or a phone, with `scripts/nmea_map.py`.

**Status: Verified on hardware** over TCP: the viewer has shown the first board's stream, served from a Raspberry Pi
([Other sources](#other-sources)). Opening the board's own serial port with `--port` is **Not yet tested** on the
first board; the viewer has run that way against the same firmware on an earlier development board. The demo needs
no hardware.

![The map viewer showing a simulated receiver in Wettzell, with fix details, accuracy statistics and signal bars](../img/map-viewer.png)

## You'll need

* The repository set up as in [Try it without hardware](../getting-started/without-hardware.md)
* Internet access for the map tiles. Everything else works offline, with a blank map.
* A receiver with J1 and J4 plugged in (J1 first), or the demo stream below

## 1. Start it

**With a receiver,** pass its serial port. That is the STM32's USB port on J4: `COMx` on Windows, usually
`/dev/ttyACM0` on Linux.

```bash
.venv/Scripts/python scripts/nmea_map.py --port COMx --open
```

It opens the port at 115,200 baud and opens the page at `http://127.0.0.1:8765`. It also writes a log file,
`nmea_<timestamp>.log`, in the current directory. Add `--no-log` if you don't want one. Without
`--port`, the viewer looks for the STM32's USB ID, `1209:0001` (**Not yet tested** on the board). If it doesn't find that, it
stops and lists the serial ports it did find, which is a quick way to learn the name of yours.

**Without a receiver,** make a simulated stream and replay it:

```bash
.venv/Scripts/python scripts/nmea_sim.py --truth 49.1442,12.8789,620 --seed 1 --duration 120 --fast --out demo.nmea
.venv/Scripts/python scripts/nmea_map.py --replay demo.nmea --truth 49.1442,12.8789,620 --open --no-log
```

You should see this in the terminal, and the page above in your browser. Stop the viewer with Ctrl-C.

```text
nmea_map: replay demo.nmea x1 -> http://127.0.0.1:8765/  (log: off)
```

## 2. Read the page

| Panel | What it tells you |
|---|---|
| **Status bar** (at the top; on a phone it stays in view as you scroll) | The receiver's state in one word, and how long ago data and the last fix arrived. **FIX**: a position fix, 3D or height-aided. **COASTING**: the navigation filter carrying the position through a gap with no satellites. **TIME ONLY**: the receiver timing at a held position. **NO FIX**: no position yet, with the number of satellites it tracks. With an antenna at a window, no fix and coasting are normal for long stretches, so they show in calm colours. **NO DATA** (red): nothing has arrived for 10 seconds. Warnings appear under it: HEALTH bits, a receiver restart, bad checksums, a reconnected link. |
| **Receiver** | The receiver's own status lines (`$PGLNS`): mode, uptime and the restarts the viewer has seen, CPU load, the HEALTH bits, the time and PPS state, the navigation filter and each correlator channel. Empty for a receiver that sends only standard NMEA. |
| **History** | The last 6 hours, 24 hours, 7 days, or all of it (14 days are kept), in 5-minute steps: how much of the time had a fix, coasting, time only, no fix or no data; the satellites tracked and used; the horizontal error (median, and up to the 95th percentile). Tap or hover a bar for its numbers. |
| **Fix** | Fix quality, position, height, satellites used, the DOP values, UTC. Q1 means a position fix. Q6 means estimated (coasting). Q7 means time only, and that position isn't plotted as a measurement. |
| **C/N0 by slot** | Signal strength of each satellite. About 40 dB-Hz and up is strong. Greyed out when the satellite list is old. |
| **Sky plot** | Where the satellites are in your sky, once the receiver has their orbit data. |
| **Accuracy** | Statistics of the last 20,000 fixes (the panel says how many, over how long) against your reference point if you gave one with `--truth`, otherwise against their mean. **reset stats** clears the statistics, the trail and the counters, not the history. |
| **Altitude**, **Link**, **Last sentences** | Height over time; where the data comes from, sentences per second and any bad checksums; the raw NMEA, when you open it. |

On the map, **Follow** keeps the current fix in view; moving the map yourself turns it off. On a phone one finger
scrolls the page and two fingers move the map.

## 3. Compare with a known position

Give your position as `--truth LAT,LON,ALT`, with the altitude above sea level. A second marker appears, and the Accuracy panel fills in.

## 4. Watch it from a phone or another computer

Run the viewer on a machine that stays on, such as the [Raspberry Pi](raspberry-pi-logger.md) that logs the receiver,
and bind the page to an address your other devices can reach, for example the Pi's Tailscale address:

```bash
python3 scripts/nmea_map.py --tcp <pi-address>:10110 --http <pi-address>:8765 --no-log --history-file ~/nmea_map_history.jsonl
```

Open `http://<pi-address>:8765/` on the phone. While the page is on screen it asks for what changed since its last
look, a few kilobytes twice a second; in a background tab it stops. `--history-file` keeps the history when the
viewer restarts. From a terminal, one line of status is enough:

```bash
curl http://<pi-address>:8765/status.txt
```

> **Note:** The page has no password: anyone who can reach the address sees the position. Bind it to a private
> address (Tailscale or your own network), never a public one. It answers to IP addresses and to local names (a
> single word, `*.local`, `*.lan`, `*.ts.net`); for any other name add `--allow-host NAME`.

## Other sources

| Source | Command |
|---|---|
| A TCP stream, for example [from a Raspberry Pi](raspberry-pi-logger.md) | `.venv/Scripts/python scripts/nmea_map.py --tcp <pi-host>:10110 --open` |
| A recorded log, at 10x speed | `.venv/Scripts/python scripts/nmea_map.py --replay <file> --speed 10 --open` |

The TCP row is how the first board has been watched so far. The viewer accepts the logger's file format, so a
`pi_monitor.py` log replays directly.

> **Note:** Only one program can hold the serial port. To run several viewers at once, use
> `scripts/nmea_bridge.py`, which shares the port over TCP.

## Using another program

The output is standard NMEA 0183 at 115,200 baud, so most GPS software can read it: pick your serial port and 115200.
It's GLONASS only, so programs that expect GPS show an empty GPS list.

> **Note:** If the port is open when the board resets, you'll see the boot banner as plain text before the NMEA starts.
> Viewers skip it.

## What's happening

The viewer only listens: it sends nothing to the receiver. It takes the position and the fix quality from GGA, the
satellites used and the DOP values from GSA, the sky plot and signal bars from GSV, and the Receiver panel from the
`$PGLNS` S, T, K and C lines, and drops any sentence with a bad checksum (the **Link** panel counts them). The page is
served by the viewer and asks it for the latest state twice a second while it is on screen. What each sentence holds:
[NMEA output](../firmware/nmea.md).

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| The map area is blank but the panels work | No internet, so no map tiles |
| Every map tile says `Access blocked` | OpenStreetMap refuses a request that doesn't say which page it comes from. The viewer's page does; a browser setting or an extension that strips the referrer undoes it. Allow it for the viewer's address |
| The page says `serial error: could not open port` and keeps retrying | Another program has the port: close it. Or the port isn't there: check that J4 is plugged in and that DS1 is blinking |
| The port opens, but no sentences arrive | The wrong port. The FT2232H on J1 can show up as serial ports too, and the receiver isn't on those |
| Connected, but always Q0 | The receiver has no fix yet. [Your first fix](../getting-started/first-fix.md). |
| The page says `Host not allowed` | You opened it by a name the viewer doesn't treat as local. Use the IP address, or start the viewer with `--allow-host NAME` |
| The status bar says VIEWER UNREACHABLE | The page lost contact with the viewer: the network, or the viewer stopped. The page keeps trying |

More in [Troubleshooting](../troubleshooting.md).

## Next

* [Log and monitor it from a Raspberry Pi](raspberry-pi-logger.md)
* [NMEA output reference](../firmware/nmea.md)
