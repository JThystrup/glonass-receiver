# Log and monitor it from a Raspberry Pi

Run the receiver unattended from a Raspberry Pi: log everything it says, keep its settings applied, and watch it from
another computer.

**Status:** the pieces are at different stages. **Verified on hardware:** a Raspberry Pi has read the first board over
the STM32's USB port for 16 hours without the port dropping ([Status](../STATUS.md)), and the feed and the viewer
(step 4) have shown the first board's stream on another computer. **Not yet tested** on the first board: the logger
script itself and the self-test, because nothing records a run of them there. The logger has run for days at a time
against the same firmware on an earlier development board, on a Raspberry Pi 5 with Debian 13 and Python 3.13.

## You'll need

* A Raspberry Pi on your network, with SSH
* The carrier running the primary image, `carrier_live48_sdram_mcu`, with **both J1 and J4** in the Pi's USB ports,
  J1 first. J1 powers the board and J4 carries the data, as a serial port at `/dev/ttyACM0`. The logger expects that
  name, and the FT2232H on J1 shows up under a different one.
* Python packages `pyserial` and `numpy` (on Debian: `python3-serial`, `python3-numpy`)

> **Warning:** A host that suspends J1's port powers the receiver down. And when the Pi reboots or suspends the port,
> the board often comes back without its clock: DS2 lit, DS1 dark, no `/dev/ttyACM0`. Unplug J1 for a few seconds
> and plug it in again. [Carrier board](../hardware/carrier.md).

## 1. Copy the tools over

The Pi needs the tools, not the whole repository. Run this from the repository on your PC:

```bash
ssh <pi-host> mkdir -p glonassl1
scp -r scripts glonass examples pyproject.toml <pi-host>:glonassl1/
```

The tools expect to live in `~/glonassl1`. Check the serial port is there, and that you may use it:

```bash
ssh <pi-host> ls -l /dev/ttyACM0
```

## 2. Start the logger

On the Pi:

```bash
cd ~/glonassl1
nohup python3 scripts/pi_monitor.py >/dev/null 2>&1 &
```

The logger opens the port, writes every sentence to a log with a UTC timestamp, and reads the key registers once a
minute. It reconnects if the port goes away.

You should see lines like these in `~/glonassl1/logs/monitor_<UTC date>.log`, with a new file each UTC day. They
were logged from an earlier development board, during a stretch with no fix:

```text
2026-10-30T00:00:00.558 $GNGGA,,,,,,0,00,,,M,,M,,*78
2026-10-30T00:00:00.558 $GNRMC,,V,,,,,,,,,,N*4D
2026-10-30T00:00:00.558 $GNGSA,A,1,,,,,,,,,,,,,,,*00
2026-10-30T19:13:15.948 REG up=130821 mode=2 trk=0 fixes=0 cpu=22 health=1024 boot=121 ...
```

The `REG` lines hold the register values from the previous poll: names and meanings are at the top of
[pi_monitor.py](../../scripts/pi_monitor.py). The log also notes what the logger itself does, in lines that start with
`MON`: `MON port opened`, `MON port released`, `MON alt_hold set 62000 cm`.

> **Note:** The logger doesn't start by itself after the Pi reboots. Start it again with the command above.

## 3. Keep the height set

With its height known, the receiver can fix its position from three satellites instead of four. By a window that
decides whether it gets a fix at all: the first board, there, has only ever had fixes with a held height. The STM32
keeps the height in its flash (restoring it after a power cycle is **Simulation only** so far), and the logger re-applies
it either way. Put your ellipsoidal height in centimetres in a file:

```bash
echo 62000 > ~/glonassl1/ALT_HOLD_CM
```

On every poll, the logger writes it to register `0x59` if the receiver reads something different.

## 4. Watch it from another computer

Start the feed on the Pi. It follows the newest log and serves the sentences over TCP:

```bash
cd ~/glonassl1
nohup python3 scripts/nmea_tcp_feed.py --bind <pi-address> >/dev/null 2>&1 &
```

Then point the viewer at it from your PC:

```bash
.venv/Scripts/python scripts/nmea_map.py --tcp <pi-host>:10110 --open --no-log
```

The heading of the page's **Fix** panel says `tcp <pi-host>:10110 connected` once the link is up, and the panels fill
in as sentences arrive. [See the receiver on a map](map-viewer.md) explains the page.

> **Warning:** The feed has no password, and it gives away the receiver's position. Bind it to a private address,
> such as a VPN's. Without `--bind`, it uses the Pi's Tailscale address, and stops with an error if the Pi has no
> Tailscale.

## 5. Use the port for something else

The logger holds the serial port. To borrow it, create a file named `PAUSE`, and the logger lets go within a second.
Remove the file to give the port back: the logger takes it again within about 2 seconds.

```bash
touch ~/glonassl1/PAUSE
sleep 4
python3 examples/read_registers.py --port /dev/ttyACM0
rm ~/glonassl1/PAUSE
```

The self-test can do this for you:

```bash
python3 scripts/board_selftest.py --port /dev/ttyACM0 --board carrier --pause-monitor
```

## 6. Install new firmware

The firmware goes on through the J-Link, from your PC. The USB serial port disappears while the FPGA is reprogrammed, and
the logger reconnects when it comes back, so you don't have to stop it. [Your first fix](../getting-started/first-fix.md)
has the commands.

## 7. Look at the results

Copy a log to your PC, then:

```bash
.venv/Scripts/python scripts/live_log_summary.py monitor_20261030.log
.venv/Scripts/python scripts/live_log_plots.py monitor_20261030.log plots/ --near <your-lat>,<your-lon>
```

`live_log_plots.py` needs `matplotlib`, which isn't part of the `.[dev]` install. It draws the fix mode, satellites
and signal strength on one time axis, and the accuracy against the `--near` point. Without `--near` it measures from
the median of the log's fixes.

## What's happening

The logger is one small loop. It reads the port, writes every NMEA line to the log with the time, and once a minute
asks for 26 registers over the [binary protocol](read-registers.md). The answers go into the log at the next poll, as
one `REG` line. Everything else works through files: the feed follows the newest log, the `PAUSE` file tells the
logger to let go of the port, and `ALT_HOLD_CM` holds the height it writes back.

## If it doesn't work

| Symptom | Likely cause |
|---|---|
| No `/dev/ttyACM0`, DS2 lit and DS1 dark | The board came up without its clock. Unplug J1 for a few seconds, then plug in J1 and after it J4 |
| `MON port open failed` in the log | J4 isn't plugged in, or your user can't open the port. The groups `dialout` and `plugdev` are the usual ones. |
| The log stopped growing | Look for a leftover `PAUSE` file. |
| The feed starts but the viewer can't connect | A wrong `--bind` address, or a firewall |

More in [Troubleshooting](../troubleshooting.md).

## Next

* [Check the PPS output](pps-timing.md)
* [Every tool](../software/tools.md)
