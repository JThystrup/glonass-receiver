# Host tools

Every script in `scripts/`, grouped by what you want to do, with whether it touches hardware and a typical command. Run them from the repository root with the project venv (see the [software overview](README.md)); every script that takes options answers `--help`.

> **Note:** A tool that runs offline needs no board, so it carries no status. For the tools that talk to the receiver, the first table has a column for what has happened on the first carrier board: **Verified on hardware** where the tool has been seen working there, **Not yet tested** where nothing is recorded. Every command on this page is checked against the script's options and defaults. What the board itself has shown: [Status](../STATUS.md).

The **Hardware** column says what a tool touches:

| Value | Meaning |
|---|---|
| No | Runs offline. It may write files under `<build-root>` (see the overview). |
| Serial | Opens the receiver's serial port. It reads registers, and says in its description if it writes any. |
| JTAG, GPIO | Uses a J-Link probe, or a Raspberry Pi pin. |

Examples use `.venv/Scripts/python` (Windows). On Linux or a Pi use `python3` or `.venv/bin/python`. `<pi-host>` is your Raspberry Pi. `COMx` is the receiver's serial port: the STM32's USB port on J4 (USB ID `1209:0001`), which Linux usually names `/dev/ttyACM0`.

## On the carrier

| Script | Hardware | On the first board | What it does | Typical command |
|---|---|---|---|---|
| [carrier_load.py](../../scripts/carrier_load.py) | JTAG, except `--dry-run` | **Verified on hardware** with `--backend segger`: `detect`, `sram` and `flash`. **Not yet tested**: `dump`, and the default openFPGALoader backend | Programs the carrier through a SEGGER J-Link: `detect` (the JTAG chain, and with `--flash` the flash's JEDEC ID), `sram` (a bitstream, lost at power-off), `flash` (regions at the carrier's flash map, read back and verified) and `dump`. It refuses a build that is not the carrier's, that fails the clock rule or timing, whose flash layout is not the carrier's, or whose firmware was built for another SoC. There is no option to skip the checks | `.venv/Scripts/python scripts/carrier_load.py detect --flash` |
| [carrier_update.py](../../scripts/carrier_update.py) | Serial (the STM32's USB port) | **Simulation only**: against the firmware's host model and the SoC model; the first board's firmware has no update service yet | Rewrites the flash through the receiver firmware's update service: `firmware` (a new `gnss.bin` into the slot, with a backup, a CRC check and a reboot into it), `restore` (a backup back), `backup`, `recover` (a USB break resets the FPGA's CPU, the BIOS's serial boot starts a good firmware, which then rewrites the slot), `gateware` (bitstream and BIOS; refused without `--i-can-reach-j2`) and `info`. It refuses a firmware built for another SoC. [Guide](../guides/updating-the-receiver.md) | `python3 scripts/carrier_update.py --port /dev/ttyACM0 --dry-run firmware gnss.bin` |
| [board_selftest.py](../../scripts/board_selftest.py) | Serial, read-only | **Not yet tested**. It has run against the same firmware on an earlier development board | One verdict per hardware block of a running receiver (host link, front-end configuration, clock input, sample clock, correlator, health bits, stack and CPU margins, receiver state, time and PPS, held position, satellite search), from registers the firmware already serves. The port is required, and `--board carrier` selects the carrier's wording; on the carrier the clock check only proves the counter runs, because the system clock is derived from the front end's clock. `--pause-monitor` makes the Pi logger let go of the port meanwhile. Exit 1 if a block fails | `.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier` |
| [regread.py](../../scripts/regread.py) | Serial, read-only | **Not yet tested**, as above. The register protocol it speaks is **Verified on hardware** | Reads registers of the receiver firmware: a port, then addresses; with none it reads a default list of 19 | `.venv/Scripts/python scripts/regread.py COMx 0x40 0x42` |
| [nmea_map.py](../../scripts/nmea_map.py) | Serial with `--port`; no with `--replay` or `--tcp` | **Verified on hardware** with `--tcp`: it has shown the first board's stream, served by `nmea_tcp_feed.py` on a Raspberry Pi. **Not yet tested** with `--port` on the board's own port | Map viewer in the browser (http://127.0.0.1:8765): position trail, sky plot, C/N0, accuracy statistics, optional truth marker. A status bar, the receiver's `$PGLNS` status and a 14-day history (`--history-file` keeps it across restarts) make it a remote monitor that also fits a phone; `/status.txt` gives one line for `curl`. Reads a serial port, a recorded log or a TCP stream, and logs every sentence. It opens the port at 115,200 baud. Without `--port` it looks for the STM32's USB ID, `1209:0001` | `.venv/Scripts/python scripts/nmea_map.py --port COMx --open` |
| [nmea_bridge.py](../../scripts/nmea_bridge.py) | Serial with `--port`; no with `--replay` | **Not yet tested**. It has run on an earlier development board | Opens the port once and re-serves checksum-valid NMEA to any number of TCP clients (default `127.0.0.1:10110`), and optionally UDP, so several viewers run at once. Read-only. It finds the port as the viewer does | `.venv/Scripts/python scripts/nmea_bridge.py --port COMx` |
| [uart_capture.py](../../scripts/uart_capture.py) | Serial | **Not yet tested**. It has run on an earlier development board | Logs the receiver's serial stream with host timestamps (`<out>` as text, `<out>.bin` raw). `--restart` first writes `SCN_STATE = 1`, which restarts a scenario in a replay build. `--port` is required | `.venv/Scripts/python scripts/uart_capture.py --port COMx --seconds 150 --out run.log` |
| [pi_monitor.py](../../scripts/pi_monitor.py) | Serial | **Not yet tested**. It has run for days at a time against the same firmware on an earlier development board | The logger. Holds the port, logs every NMEA line with a UTC timestamp to `~/glonassl1/logs/monitor_<UTC date>.log`, and polls 26 key registers once a minute (`REG` lines). `touch ~/glonassl1/PAUSE` makes it release the port. If `~/glonassl1/ALT_HOLD_CM` holds a height in cm, it writes register `0x59` (height aiding) whenever the receiver reads back another value. The port is the constant `PORT` in the script, `/dev/ttyACM0` at 115,200 baud: the name Linux usually gives the STM32's USB port. Edit it if yours differs | `python3 scripts/pi_monitor.py` |
| [nmea_tcp_feed.py](../../scripts/nmea_tcp_feed.py) | No (it reads the logger's file) | **Verified on hardware**: it has served the first board's stream to the viewer | Serves the newest log in `~/glonassl1/logs/` to TCP clients (port 10110), so a viewer on another machine follows live: `nmea_map.py --tcp <pi-host>:10110`. `--backlog-from HH:MM:SS` first sends a new client the file's lines from that UTC time on. `--bind` defaults to the address `tailscale ip -4` prints: pass `--bind` if you do not use Tailscale. `--logs GLOB` follows the newest matching file instead (by modification time), for a log that another program writes | `python3 scripts/nmea_tcp_feed.py --bind <pi-address>` |
| [pps_check.py](../../scripts/pps_check.py) | GPIO (reads one Pi pin) | **Not yet tested**: the PPS pin has never been wired. The checks have only seen synthetic edges | Timestamps the receiver's PPS edges on a Pi GPIO line (libgpiod 2.x, kernel timestamps) and checks them: 1 s spacing (+-1 ms), pulse width 100 ms (+-1 ms), no runt pulses, the Pi clock's rate and scatter against the PPS, the offset from the UTC second, and with `--log` the receiver's own edge count. `--idle S` checks that the line stays low before the first fix. Exit 0 pass, 1 fail, 2 line unreadable. Defaults: `/dev/gpiochip0`, GPIO 18. On the carrier the PPS pin is TP6, and only the builds that use the STM32 link drive it | `python3 scripts/pps_check.py --seconds 60` |
| [fetch_stm32_deps.py](../../scripts/fetch_stm32_deps.py) | No (network only with `--download`) | PC only | Checks the pinned compiler and libraries for the carrier's STM32 firmware against recorded hashes, and with `--download` fetches and unpacks what is missing | `.venv/Scripts/python scripts/fetch_stm32_deps.py` |

The **On the first board** column follows [the bring-up record](../CARRIER_BRINGUP.md): `carrier_load.py` in its [steps 3 to 5](../CARRIER_BRINGUP.md#5-the-flash-path) and [9](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state), register reads and writes in steps 7, 8 and 10. The STM32's own firmware is built, flashed and read with `make -C firmware/stm32` (`flash`, `status`, `bench`), which is **Verified on hardware** too: [STM32 firmware](../firmware/stm32.md).

A first session, in the order the bring-up procedure uses them (see [the carrier bring-up](../CARRIER_BRINGUP.md)):

```bash
.venv/Scripts/python scripts/carrier_load.py --backend segger detect --flash                         # is the FPGA on the JTAG chain?
.venv/Scripts/python scripts/carrier_load.py --backend segger sram --bit <self-test.bit>             # the self-test image, lost at power-off
.venv/Scripts/python scripts/carrier_load.py --backend segger flash --soc <build> --fw <gnss.bin>    # bitstream, BIOS and firmware into the flash
.venv/Scripts/python scripts/board_selftest.py --port COMx --board carrier                           # one verdict per block
.venv/Scripts/python scripts/nmea_map.py --port COMx --open                                          # watch the fixes
```

The first three lines are how the first board was programmed. `--backend segger`, like `--dry-run` and `--yes`, goes before the sub-command; leave it out for a J-Link that openFPGALoader can open (below). The last two lines have not been tried on the first board yet.

`carrier_load.py --dry-run` prints the commands without running them. For `detect --flash` with the default backend it prints:

```
carrier_load: expect LFE5U-25F-6BG256C, IDCODE 0x41111043 (J-Link VTref must read ~3.3 V); flash W25Q16RV, JEDEC 0xEF4015
$ <OSS_CAD_SUITE>\bin\openFPGALoader.exe -c jlink --freq 2000000 --detect -f
```

(The path of openFPGALoader is shortened.) The flash regions, by name for `--regions` and `dump`: `bitstream` at `0x000000`, `bios` at `0x0C0000`, `firmware` at `0x0D0000` and `scenario` at `0x110000`. The probe only senses the board's 3.3 V on VTref: it never powers it, so power the carrier first. On Windows the probe must use the WinUSB driver, or openFPGALoader sees no probe. A writing `flash` asks for confirmation unless you pass `--yes`.

**Two backends.** By default `carrier_load.py` runs openFPGALoader, which opens a J-Link that enumerates as USB 1366:0105 (`--cable jlink`) or 1366:0101 (`--cable jlink_base`). Some J-Links enumerate with SEGGER's newer USB IDs, for example 1366:1020, and openFPGALoader v1.1.1 finds them but then stops with "can't find compatible device". `--backend segger` drives the J-Link through SEGGER's own J-Link library instead (J-Link Software must be installed): the same commands, checks and flash map, with `--serial N` to pick one J-Link when several are plugged in. It refuses to start if the probe's VTref reads below 2.9 V. Reaching the flash erases the FPGA's configuration first, and the refresh at the end of `detect --flash`, `dump` and `flash` reloads it from the flash.

**Verified on hardware** with `--backend segger` on the first board: IDCODE `0x41111043` and the flash's JEDEC ID `EF 40 15`, the self-test loaded into the FPGA in 2.9 s and written to the flash in 8.0 s, the receiver's three flash regions written and verified in 21 s. The openFPGALoader backend has not programmed a board: the J-Link used so far is one it refuses.

A port is held by one program at a time, so close the viewer before starting another tool on the same port, or share it with `nmea_bridge.py`. See [the map viewer guide](../guides/map-viewer.md), [the Raspberry Pi logger guide](../guides/raspberry-pi-logger.md), [reading registers](../guides/read-registers.md) and [the PPS guide](../guides/pps-timing.md).

`pi_monitor.py`, `regread.py` and `board_selftest.py` need numpy and pyserial, because `import glonass` loads numpy. `pps_check.py` needs the `gpiod` Python module, and `nmea_tcp_feed.py` only Python.

## Test streams and recorded logs

| Script | Hardware | What it does | Typical command |
|---|---|---|---|
| [nmea_sim.py](../../scripts/nmea_sim.py) | No | Simulated GLONASS NMEA stream with a chosen truth position, written to a file, stdout or a TCP port, for testing viewers | `.venv/Scripts/python scripts/nmea_sim.py --seed 1 --duration 120 --fast --out demo.nmea` |
| [live_log_summary.py](../../scripts/live_log_summary.py) | No | Summarises a logger or `uart_capture.py` log: each acquisition sweep's scores per channel, the tracking timeline, satellites seen and fixes | `.venv/Scripts/python scripts/live_log_summary.py <monitor log>` |
| [live_log_plots.py](../../scripts/live_log_plots.py) | No | Two figures from a logger log (fix mode, satellites, C/N0, distance from a point, accuracy by fix mode) plus statistics. Needs matplotlib. `--near LAT,LON` sets the reference point for the distances; without it the median of the log's fixes is used | `.venv/Scripts/python scripts/live_log_plots.py <monitor log> <out dir> --near 49.1442,12.8789` |
| [resolve_log.py](../../scripts/resolve_log.py) | No | Re-solves the receiver's logged epochs with the Python solver and broadcast orbits from a RINEX file, and prints both solutions with per-satellite residuals: a cross-check of the firmware's measurements | `.venv/Scripts/python scripts/resolve_log.py <monitor log> <BRDC.rnx> --last 5` |
| [kf_replay.py](../../scripts/kf_replay.py) | No | Replays a logged run through the navigation Kalman filter and the engine's snapshot rules with broadcast orbits from RINEX files, and scores both, and the firmware's own GGA fixes, against a reference position: share of time with a fix, horizontal and vertical error, whether the filter's stated sigma covers its error. The reference needs a height above the ellipsoid: in `--truth`, or as `--alt-hold M` | `.venv/Scripts/python scripts/kf_replay.py <log> <BRDC.rnx> --truth LAT,LON,H --cache <dir>` |
| [handoff_truth.py](../../scripts/handoff_truth.py) | No | Grades the hand-off from acquisition to tracking (the `$PGLNS,A`, `H` and `D` debug lines of a replay-build log) against the rebuilt scenario truth | `.venv/Scripts/python scripts/handoff_truth.py <uart log> --scenario a6_wtzr_gate` |

Without a browser, replay a file and exit at its end:

```bash
.venv/Scripts/python scripts/nmea_map.py --replay demo.nmea --speed 0 --no-log --http 127.0.0.1:0 --exit-when-done
```

```
nmea_map: replay demo.nmea x0 -> http://127.0.0.1:57865/  (log: off)
```

(The port number differs on every run.)

## Tests and verification

| Script | Hardware | What it does | Typical command |
|---|---|---|---|
| [verify_all.py](../../scripts/verify_all.py) | No | Runs every test layer and writes one report; see [how the project is tested](../testing/README.md) | `.venv/Scripts/python scripts/verify_all.py --full` |
| [fault_matrix.py](../../scripts/fault_matrix.py) | No | Runs the fault catalogue against the system invariants; see [fault injection](../testing/fault-injection.md) | `.venv/Scripts/python scripts/fault_matrix.py --only rec_loss` |

## Generators

| Script | Hardware | What it does | Typical command |
|---|---|---|---|
| [make_scenarios.py](../../scripts/make_scenarios.py) | No | The test scenarios (`.glsc` file and truth files) from the broadcast-orbit fixture, into `<build-root>/scenarios`: `a_wtzr_cold`, `a6_wtzr_gate`, `b_syd_1p5ppm`, `c_bou_weak`. A scenario goes into the carrier's `scenario` flash region for a replay build | `.venv/Scripts/python scripts/make_scenarios.py` |
| [make_pvt_vectors.py](../../scripts/make_pvt_vectors.py) | No | Rewrites `tests/data/pvt_vectors.json`, the reference vectors the C position solver is tested against. Has no options: running it overwrites the file | `.venv/Scripts/python scripts/make_pvt_vectors.py` |
| [make_pvt_nav_fixture.py](../../scripts/make_pvt_nav_fixture.py) | No | Cuts the all-satellite fixture `glonass_brdc_2026263_1815_all.rnx` from the public IGS broadcast file | `.venv/Scripts/python scripts/make_pvt_nav_fixture.py <BRDC.rnx> <out.rnx>` |
| [make_rinex_nav_fixture.py](../../scripts/make_rinex_nav_fixture.py) | No | Cuts the four-satellite fixture `glonass_brdc_2026263_trim.rnx` from the same file | `.venv/Scripts/python scripts/make_rinex_nav_fixture.py <BRDC.rnx> <out.rnx>` |

## Analysis of signals and orbits

| Script | Hardware | What it does | Typical command |
|---|---|---|---|
| [demo_acquire.py](../../scripts/demo_acquire.py) | No | Acquisition on a simulated sky of seven satellites with a 14 ppm oscillator error: shows that a narrow Doppler search finds nothing and a wide one does | `.venv/Scripts/python scripts/demo_acquire.py` |
| [acquire_live.py](../../scripts/acquire_live.py) | No | Coherent acquisition over recorded 2-bit captures, with a cross-capture check that separates a satellite (steady channel and Doppler) from noise | `.venv/Scripts/python scripts/acquire_live.py <captures>.iq` |
| [acquire_assisted.py](../../scripts/acquire_assisted.py) | No | Predicts the visible satellites from a RINEX file, searches each, and fits one common oscillator offset with a significance test | `.venv/Scripts/python scripts/acquire_assisted.py <captures>.iq --nav <BRDC.rnx> --lat <lat> --lon <lon> --height <m>` |
| [acq_sensitivity.py](../../scripts/acq_sensitivity.py) | No | Sensitivity of the 8 ms acquisition modes on simulated 2-bit captures: `calibrate`, `pd`, `report` | `.venv/Scripts/python scripts/acq_sensitivity.py report --out <dir>` |
| [validate_glonass_ephemeris.py](../../scripts/validate_glonass_ephemeris.py) | No | Propagation check of the Python orbit model against a RINEX file's next records: each record is propagated 30 minutes and compared with the next one | `.venv/Scripts/python scripts/validate_glonass_ephemeris.py tests/data/glonass_brdc_2026263_1815_all.rnx` |

The last command prints:

```
RINEX 3.04  tau_c=2.7939677238e-09  GLONASS records=50
+30 min position error [m]       n=   23 median 1.95  p95 3.49  max 4.14
15 min midpoint fwd/bwd [m]      n=   23 median 0.847  p95 1.55  max 1.57
+30 min velocity error [m/s]     n=   23 median 0.00172  p95 0.00345  max 0.00426
+30 min clock error [s]          n=   23 median 7.06e-10  p95 3.13e-09  max 4.88e-09
radius 25462.5..25561.1 km, semi-major axis 25505.4..25509.8 km
```

## Next

* [The Python package](python-package.md): what the scripts import
* [How the project is tested](../testing/README.md)
* [The carrier bring-up](../CARRIER_BRINGUP.md): the procedure these tools serve
* [Troubleshooting](../troubleshooting.md)
* [Software overview](README.md): install and build output

Source of truth: the module docstrings and `argparse` setup of every file in `scripts/` (and `python scripts/<name>.py --help`), `glonass/boards.py` (the carrier's flash map, host link and PPS pin), `scripts/carrier_load.py` (the checks and the `--dry-run` output above), `docs/CARRIER_BRINGUP.md` (what each tool has done on the first board), `tests/test_docs.py` (every script not left out of the published tree must be named on this page).
