# scripts/

The host tools: programming, self-test, viewing, logging, generators and analysis. Every script, what it does, whether it touches hardware and a typical command are on one page: **[Host tools](../docs/software/tools.md)**. Run a script from the repository root with the project venv, for example `.venv/Scripts/python scripts/<name>.py --help`. Build outputs, logs and reports go under `<build-root>` (`GLONASS_BUILD_ROOT`, see [glonass/devpaths.py](../glonass/devpaths.py) and the [software overview](../docs/software/README.md)).

## Programming the carrier

> **Warning:** `carrier_load.py` writes the carrier's configuration flash and loads its FPGA over JTAG. It refuses, with no option to skip the check, a bitstream that is not recognisably a carrier build, one that fails the clock-harmonic rule or timing, a SoC whose flash layout is not the carrier's, and firmware built for another SoC build. Read what it refuses before working around it. **Verified on hardware** with `--backend segger`: `detect`, `sram` and `flash` have programmed the first carrier board ([bring-up record](../docs/CARRIER_BRINGUP.md), steps 3 to 5 and 9). `dump`, and the default openFPGALoader backend, are **Not yet tested** on a board.

Most of the scripts run on a PC with no board. Which of the others have run against the first board, and which have not been tried there yet, is in the first table of [Host tools](../docs/software/tools.md).

## Where each script is

| Job | Scripts |
|---|---|
| On the carrier | `carrier_load.py`, `carrier_update.py`, `board_selftest.py`, `regread.py`, `nmea_map.py`, `nmea_bridge.py`, `uart_capture.py`, `pi_monitor.py`, `nmea_tcp_feed.py`, `pps_check.py`, `fetch_stm32_deps.py` |
| Test streams and recorded logs | `nmea_sim.py`, `live_log_summary.py`, `live_log_plots.py`, `resolve_log.py`, `kf_replay.py`, `handoff_truth.py` |
| Tests and verification | `verify_all.py`, `fault_matrix.py` |
| Generators | `make_scenarios.py`, `make_pvt_vectors.py`, `make_pvt_nav_fixture.py`, `make_rinex_nav_fixture.py` |
| Analysis of signals and orbits | `demo_acquire.py`, `acquire_live.py`, `acquire_assisted.py`, `acq_sensitivity.py`, `validate_glonass_ephemeris.py` |

## See also

* [Host tools](../docs/software/tools.md): the full list
* [How the project is tested](../docs/testing/README.md): `verify_all.py` and `fault_matrix.py`
* [The carrier bring-up](../docs/CARRIER_BRINGUP.md)
