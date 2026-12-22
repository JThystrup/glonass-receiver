# tests: the pytest suite

The test files, grouped by what they cover. The suite never touches hardware: tests that talk to a board use a fake one. For how the layers fit together, the two tiers and how long they take, read [How the project is tested](../docs/testing/README.md). The fixtures are described in [data/README.md](data/README.md).

Run from the repository root (`.venv/bin/python` instead on Linux):

```bash
.venv/Scripts/python -m pytest                      # default tier
.venv/Scripts/python -m pytest tests/test_pvt.py    # one file
```

The last column says what some or all of the tests in the file skip without. "Python only" means numpy, scipy and pyserial, which the install provides. A note such as "(2 slow)" counts tests that the default tier leaves out (see the testing overview).

## The Python reference receiver

| File | Covers | Skips without |
|---|---|---|
| [test_code.py](test_code.py) | the ranging code: m-sequence properties, sampling | Python only |
| [test_navmsg.py](test_navmsg.py) | navigation strings, Hamming code, relative code, frames, against the ICD | Python only |
| [test_ephemeris.py](test_ephemeris.py) | orbit propagation and satellite clock against real broadcast data | Python only |
| [test_almanac.py](test_almanac.py) | almanac positions against the ICD worked example | Python only |
| [test_rinex_nav.py](test_rinex_nav.py) | the RINEX navigation reader | Python only |
| [test_pvt.py](test_pvt.py) | the position solver: accuracy, midnight wrap, residuals, fault exclusion | Python only |
| [test_nav_kf.py](test_nav_kf.py) | the navigation Kalman filter: start, convergence, one-satellite fixes, coasting, refusals, restarts, the clock steer, the motion models, the bias states | Python only |
| [test_acquire.py](test_acquire.py) | acquisition against simulator truth | Python only |
| [test_acquire_coherent.py](test_acquire_coherent.py) | coherent short-capture acquisition | Python only |
| [test_acquire_fw_model.py](test_acquire_fw_model.py) | the integer firmware acquisition model against the float reference | Python only |
| [test_correlator_model.py](test_correlator_model.py) | the integer correlator model: widths, overflow, bit-exactness | Python only |
| [test_track.py](test_track.py) | tracking loops, lock detectors, symbol recovery (4 slow) | Python only |
| [test_capture_format.py](test_capture_format.py) | the 2-bit I/Q container and its quantiser | Python only |
| [test_frontend_sim.py](test_frontend_sim.py) | the virtual front end model and its RTL | iverilog for the RTL part |
| [test_max2769b.py](test_max2769b.py) | the MAX2769B register words against the datasheet | Python only |
| [test_host_proto.py](test_host_proto.py) | the serial frame codec and register map, and its constants against the firmware's | mingw gcc for one test |
| [test_scenario_e2e.py](test_scenario_e2e.py) | scenario to position fix entirely in Python (2 slow) | Python only |

## Gateware (Verilog and the LiteX SoC)

| File | Covers | Skips without |
|---|---|---|
| [test_rtl_testbenches.py](test_rtl_testbenches.py) | every `gateware/sim/tb_*.v` testbench from pytest (1 slow) | iverilog |
| [test_corr_rtl.py](test_corr_rtl.py) | the correlator RTL against the Python model, bit-exact (1 slow) | iverilog; one test needs a Verilator build |
| [test_glonass_code_vector.py](test_glonass_code_vector.py) | the code generator's RTL reference vector against `code.py` | iverilog for the simulation test |
| [test_max2769b_rom.py](test_max2769b_rom.py) | the generated Verilog ROM header against the Python register words | iverilog for the simulation test |
| [test_pps_gateware.py](test_pps_gateware.py) | the PPS output core, its sample-hub write index, the SoC pin option | LiteX venv for one test |
| [test_litex_cores.py](test_litex_cores.py) | the correlator, front end and sample hub as LiteX cores: their register maps against the RTL, the firmware's addresses and start sequence, a generated harness SoC | LiteX venv and build output for some tests |
| [test_litex_soc.py](test_litex_soc.py) | the SoC generator without an FPGA toolchain: the memory map, the PLL and its resets, the capture path, the gates before a bitstream is packed | LiteX venv and iverilog for two simulations |
| [test_soc_build.py](test_soc_build.py) | `glonass/soc_build.py`: a build that failed its clock or timing rules is refused, and so is a firmware of another build | build output for some tests |
| [test_fw9_clocks.py](test_fw9_clocks.py) | no gateware clock may put a harmonic in the digitised band | Python only |

## Firmware (C, compiled for the PC)

The firmware C code is built into a DLL with the mingw-w64 gcc and driven from Python. Without the compiler these files skip, and the skips are listed at the end of the run.

| File | Covers | Skips without |
|---|---|---|
| [test_fw_acq.py](test_fw_acq.py) | `firmware/lib/acq` against the integer model, word for word | mingw gcc; riscv gcc for the size part |
| [test_fw_track.py](test_fw_track.py) | `firmware/lib/track` against `track.py`, and its cost on a RISC-V model | mingw gcc; riscv gcc for one test |
| [test_fw_nav.py](test_fw_nav.py) | `navmsg.c` against `navmsg.py` | mingw gcc; riscv gcc for the size part |
| [test_fw_nav_rv32.py](test_fw_nav_rv32.py) | the navigation library as RISC-V code in an instruction-set simulator: results, cycles, stack | riscv gcc, mingw gcc |
| [test_fw_pvt.py](test_fw_pvt.py) | `ephemeris.c` and `pvt.c` against the Python solver | mingw gcc |
| [test_fw_nav_kf.py](test_fw_nav_kf.py) | `nav_kf.c` and `pvt_linearize` beside the Python filter, epoch by epoch | mingw gcc |
| [test_fw_time_solve.py](test_fw_time_solve.py) | the time-only solution at a held position, C against Python | mingw gcc |
| [test_fw_nmea.py](test_fw_nmea.py) | the NMEA sentences, the geoid table and the checksum | mingw gcc |
| [test_e2e_c_chain.py](test_e2e_c_chain.py) | the whole C chain in a loop, against the Python chain (5 slow) | mingw gcc |
| [test_fw_gnss_host.py](test_fw_gnss_host.py) | the real receiver firmware on the PC, graded against truth (7 slow) | mingw gcc |
| [test_fw_rx_robust.py](test_fw_rx_robust.py) | the receive path's robustness rules | mingw gcc |
| [test_fw_search.py](test_fw_search.py) | searching for satellites while tracking others (8 slow) | mingw gcc |
| [test_fw_time_only.py](test_fw_time_only.py) | time from a held position, time-only epochs, registers `0x64`-`0x6B` (9 slow) | mingw gcc |
| [test_fw_pps.py](test_fw_pps.py) | the PPS output's firmware side: clock filter, scheduler, labels (2 slow) | mingw gcc |
| [test_uart_baud.py](test_uart_baud.py) | the receiver's 115,200 baud UART: the tuning word, one baud rate everywhere, the transmit ring under the busiest recorded seconds | firmware images for one test |
| [test_fault_injection.py](test_fault_injection.py) | fault injection on the host firmware; the whole catalogue is slow (6 slow) | mingw gcc |

## The carrier

| File | Covers | Skips without |
|---|---|---|
| [test_boards.py](test_boards.py) | the board profile (clocks, flash map, pins) against the rest of the repository | SoC build output for some tests |
| [test_carrier_soc.py](test_carrier_soc.py) | what the carrier SoC generator emits | the LiteX venv for most tests; build output for some |
| [test_carrier_lpf.py](test_carrier_lpf.py) | the carrier's constraint file, generated from its pin table | Python only |
| [test_xip.py](test_xip.py) | running the firmware from the SPI flash: the flash map, the image format, the flash clock, the linker script, the built images | LiteX venv for one test; build output for some |
| [test_carrier_boot.py](test_carrier_boot.py) | the carrier images booting to NMEA in a RISC-V model of the SoC (7 slow) | the carrier firmware and SoC build output |
| [test_carrier_cpu.py](test_carrier_cpu.py) | the carrier's CPU budget and channel cap; no call from the interrupt code out of block RAM | mingw gcc, riscv gcc and build output for some tests |
| [test_carrier_led.py](test_carrier_led.py) | the carrier's single status LED | mingw gcc |
| [test_carrier_load.py](test_carrier_load.py) | `carrier_load.py` against a stubbed subprocess: every command line and every refusal; `--backend segger` against the simulated board of `test_ecp5_jtag.py` | Python only |
| [test_carrier_update.py](test_carrier_update.py) | updating a carrier over its serial link: the firmware's update service, `glonass/flash_update.py` and `carrier_update.py` together, with every refusal, a lost connection and the recovery through the BIOS | mingw gcc; build output for one test |
| [test_ecp5_jtag.py](test_ecp5_jtag.py) | `glonass/jtag.py` and `glonass/ecp5_jtag.py` against a bit-level model of the ECP5 and its W25Q16 flash: TAP moves, long shifts, the SRAM load, the SPI bridge, erase plans, page programs, read-back, refresh | Python only |
| [test_mcu_link.py](test_mcu_link.py) | the FPGA to STM32 SPI frame model: layout, CRC-8, flow control | Python only |
| [test_mculink_gateware.py](test_mculink_gateware.py) | the link in simulation (1 slow) | the LiteX venv (both tests) |
| [test_stm32_link.py](test_stm32_link.py) | the STM32 firmware's link module against `mcu_link.py` | mingw gcc |
| [test_stm32_clock.py](test_stm32_clock.py) | the STM32 clock plan's register words | mingw gcc |
| [test_stm32_build.py](test_stm32_build.py) | the STM32 firmware cross-build and its image | arm gcc, make and the pinned libraries; mingw gcc for one test |
| [test_stm32_cosim.py](test_stm32_cosim.py) | the link gateware against the STM32 firmware's own link code (1 slow) | LiteX venv, mingw gcc |
| [test_engine_msg.py](test_engine_msg.py) | the position engine's messages between the receiver and the STM32: every message through the framing and the parser, bit for bit | mingw gcc |
| [test_engine_cosim.py](test_engine_cosim.py) | the receiver firmware and the STM32's position engine run together on the PC, against the engine inside the receiver: the same sentences, fixes and PPS edges; the navigation filter keeping a fix on one satellite; a restart of either side alone (the settings carry over, the fix count and the time to first fix start again with the stream); the profile times in microseconds (2 slow) | mingw gcc |
| [test_stm32_merge.py](test_stm32_merge.py) | how the STM32 merges the engine's sentences into the USB stream: only between whole lines and frames | mingw gcc |
| [test_stm32_settings.py](test_stm32_settings.py) | the engine's settings in the STM32's flash: kept over a power cycle, also when the power goes in the middle of a write | mingw gcc |
| [test_stm32_battery.py](test_stm32_battery.py) | the battery gauge code of the `BMS=1` build against a bus-level model of the gauge | mingw gcc |
| [test_stm32_display.py](test_stm32_display.py) | the STM32's e-ink status screen, drawn on the PC | mingw gcc |
| [test_fetch_stm32_deps.py](test_fetch_stm32_deps.py) | `fetch_stm32_deps.py` without the network | installed dependencies optional |

None of these needs a board: they show that the design agrees with its models. What the first board itself has shown is in [the bring-up record](../docs/CARRIER_BRINGUP.md) and [Status](../docs/STATUS.md).

## Host tools

All of these run offline, against fake serial ports or synthetic logs.

| File | Covers | Skips without |
|---|---|---|
| [test_board_selftest.py](test_board_selftest.py) | `board_selftest.py` verdicts against a fake board | Python only |
| [test_serial_transport.py](test_serial_transport.py) | the tools' serial port: its settings are made once, when it is opened | Python only |
| [test_bios_console.py](test_bios_console.py) | `gateware/litex/bios_console.py` against a fake BIOS | Python only |
| [test_make_scenarios.py](test_make_scenarios.py) | `make_scenarios.py`: the scenario files and what their sidecars say | mingw gcc for one test; generated scenarios for some |
| [test_handoff_truth.py](test_handoff_truth.py) | `handoff_truth.py` grading | Python only |
| [test_nmea_map.py](test_nmea_map.py) | the map viewer's parser and statistics, and the simulator | Python only |
| [test_nmea_bridge.py](test_nmea_bridge.py) | the NMEA re-server | Python only |
| [test_pps_check.py](test_pps_check.py) | `pps_check.py` analysis on synthetic edges (the GPIO capture itself is not run) | Python only |
| [test_live_scripts.py](test_live_scripts.py) | `pi_monitor.py`, `resolve_log.py`, `live_log_plots.py`, `nmea_tcp_feed.py` | matplotlib for one test |
| [test_examples.py](test_examples.py) | the scripts in `examples/` against a fake receiver; `run_firmware_on_pc.py` for real (1 slow) | mingw gcc for the slow test |

## The documentation

| File | Covers |
|---|---|
| [test_docs.py](test_docs.py) | every relative link resolves, every page is reachable, every register, `$PGLNS` sentence, option, RTL file, script and Python module is documented, no personal details |

## Adding a test

Put it in the file for the module it covers, or in a new `test_<thing>.py`. Mark a test that runs longer than about a minute with `@pytest.mark.slow`. Take the `mingw_gcc` fixture (from [conftest.py](../conftest.py)) if the test builds C code, so a PC without the compiler skips it. The steps are in [How the project is tested](../docs/testing/README.md).

## See also

* [How the project is tested](../docs/testing/README.md): tiers, `verify_all.py`, timings
* [Fault injection](../docs/testing/fault-injection.md)
* [The Python package](../docs/software/python-package.md) and [glonass/README.md](../glonass/README.md): what most of these tests check

Source of truth: the files in this directory, their docstrings and skip conditions, and `pytest --collect-only` for the slow marks.
