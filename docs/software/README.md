# Software overview

What runs on your PC and on a Raspberry Pi, how to install it, and where the tools put their files. The receiver itself runs on the carrier, in its FPGA and its STM32; everything on this page is the software around it.

> **Note:** Everything that runs on the PC alone (the Python reference receiver, the tests, the host model of the firmware) needs no hardware. Of the tools that talk to the receiver, some have run against the first carrier board and some have not been tried there yet: [the tools page](tools.md) says which, tool by tool, and [Status](../STATUS.md) lists what the board itself has shown.

## What runs where

| Where | What | Needs |
|---|---|---|
| Your PC (development, Windows with Git Bash) | the Python reference receiver, the tests, the build and programming tools, the map viewer, the log analysis | Python 3.11 or newer, the install below |
| A Raspberry Pi (Linux) next to the carrier | the logger, the register reader, the self-test, the PPS check, the feed to a remote viewer | `python3`, numpy and pyserial; `python3-libgpiod` for the PPS check |
| The carrier | the receiver: the [firmware](../firmware/README.md) in the FPGA and the position engine on the [STM32](../firmware/stm32.md). It prints NMEA and answers register reads on the STM32's USB serial port | nothing from this page |

You can do almost everything without hardware: [getting started without hardware](../getting-started/without-hardware.md) shows how. The tools that open a serial port or use a probe are marked in the Hardware column of [the tools page](tools.md).

The logger finds the `glonass` package in `~/glonassl1` or next to its own `scripts/` directory, writes its logs to `~/glonassl1/logs/`, and opens the serial port named in the script. [The Raspberry Pi logger guide](../guides/raspberry-pi-logger.md) walks through the setup.

## Install on the PC

From the repository root:

```bash
python -m venv .venv
.venv/Scripts/python -m pip install -e ".[dev]"
```

On Linux or a Raspberry Pi the venv's interpreter is `.venv/bin/python`. The rest of the documentation writes `.venv/Scripts/python`.

> **Note:** The project is developed on one Windows PC with Git Bash. The Python tools also run on a Raspberry Pi. Building the FPGA images and the firmware on Linux is **Not yet tested**.

What [pyproject.toml](../../pyproject.toml) installs:

| Package | Why | From |
|---|---|---|
| `numpy` 2.0 or newer | all the signal processing; `import glonass` loads it, so every tool that imports the package needs it | dependencies |
| `scipy` 1.11 or newer | acquisition (resampling, FFT, statistics) | dependencies |
| `pytest` 8 or newer | the tests | `dev` extra |
| `pyserial` 3.5 or newer | every tool that opens a serial port | `dev` extra |

`pip install -e` makes `import glonass` work from any directory. You do not need it to run the scripts or the tests: they add the repository root to the path themselves. `scripts/regread.py` adds the current directory instead, so run it from the repository root, as every command in this documentation assumes.

> **Warning:** After you source `gateware/litex/env.sh` for an FPGA or firmware build, plain `python` is the LiteX environment. It is right for `soc.py`, but it has no numpy, so the project's own tools fail under it. Run them with `.venv/Scripts/python`.

> **Note:** `scripts/live_log_plots.py` also needs `matplotlib`, which `pyproject.toml` does not list. Install it with `pip install matplotlib` if you want the plots.

Check the install:

```bash
.venv/Scripts/python -m pytest tests/test_code.py
```

You should see:

```
..............                                                           [100%]
14 passed in 0.11s
```

The firmware tests need more tools (a C compiler, for example) and skip without them; [how the project is tested](../testing/README.md) lists them.

## Layout

| Directory | Contents |
|---|---|
| `glonass/` | the Python reference receiver: [the package guide](python-package.md), [module list](../../glonass/README.md) |
| `scripts/` | the host tools, one file each, listed in [Host tools](tools.md); [scripts/README.md](../../scripts/README.md) points there |
| `tests/` | the pytest suite: [tests/README.md](../../tests/README.md) |
| `firmware/gnss/host/` | the host build of the receiver firmware and the fault-injection framework: [Fault injection](../testing/fault-injection.md) |
| `examples/` | a few short scripts the guides use: [examples/README.md](../../examples/README.md) |

Scripts are run as `.venv/Scripts/python scripts/<name>.py` from the repository root. Every script with command-line options answers `--help`.

## Where build output goes

The tools keep what they generate out of the repository. One directory, the **build root**, holds scenarios, firmware images, SoC builds, logs and reports. It is `~/glonass-build` unless you set `GLONASS_BUILD_ROOT`. The path must not contain spaces: LiteX and `make` cannot handle them. Two things write elsewhere: `make_pvt_vectors.py` rewrites a test fixture in `tests/data/`, and the map viewer writes `nmea_<time>.log` into the current directory unless you pass `--no-log`.

All machine-specific locations are in [glonass/devpaths.py](../../glonass/devpaths.py), each one an environment variable with a default under your home directory:

```bash
.venv/Scripts/python -m glonass.devpaths
```

```
GLONASS_BUILD_ROOT     ~/glonass-build  (default, exists)
OSS_CAD_SUITE          ~/oss-cad-suite/oss-cad-suite  (default, exists)
RISCV_GCC_DIR          ~/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1  (default, exists)
MINGW_GCC_DIR          ~/host-toolchain/xpack-mingw-w64-gcc-15.2.0-2  (default, exists)
XPACK_BUILD_TOOLS_DIR  ~/riscv-toolchain/xpack-windows-build-tools-4.4.1-3  (default, exists)
LITEX_ENV              ~/litex-env  (default, exists)
LITEX_SRC_ROOT         ~/litex  (default, exists)
ARM_GCC_DIR            ~/arm-toolchain/xpack-arm-none-eabi-gcc-15.2.1-1.1  (default, exists)
STM32_DEPS_DIR         ~/stm32-deps  (default, exists)
```

(Your home directory prints as a full path; it is shortened to `~` here.) A location that does not exist prints `MISSING`. This is the quickest way to find out why a build or a test skipped.

| Variable | What |
|---|---|
| `GLONASS_BUILD_ROOT` | every build output, log, report and scenario (`GLONASS_BUILD` is accepted as an alias) |
| `OSS_CAD_SUITE` | yosys, nextpnr-ecp5, ecppack, openFPGALoader, Icarus Verilog, Verilator: the FPGA build, simulation and programming tools |
| `RISCV_GCC_DIR` | the RISC-V compiler for the receiver firmware |
| `MINGW_GCC_DIR` | the PC compiler that builds the firmware DLLs the tests load |
| `XPACK_BUILD_TOOLS_DIR` | GNU make and busybox on Windows |
| `LITEX_ENV`, `LITEX_SRC_ROOT` | the LiteX Python environment and the LiteX checkouts (`LITEX_VENV` is an alias of `LITEX_ENV`) |
| `ARM_GCC_DIR`, `STM32_DEPS_DIR` | the compiler and libraries for the carrier's STM32 firmware |

What you find under the build root, by the tool that writes it:

| Under `<build-root>/` | Written by |
|---|---|
| `scenarios/` | `make_scenarios.py`: the test scenarios and their truth files |
| `verify/<stamp>/`, `verify/latest.md` | `verify_all.py` |
| `fault_reports/` | `fault_matrix.py` |
| `gnss/` | the firmware images and, in `gnss/host/`, the host DLLs |
| one directory per SoC build | `gateware/litex/soc.py --output-dir`; `carrier_load.py` records what it wrote to the board in `carrier_flashed.json` inside it |
| `stm32/` | the STM32 firmware: `make -C firmware/stm32` writes to `stm32/fw`, or `stm32/fw_G473` with `MCU=G473` |
| `host_tests/` | the test programs in `firmware/host_tests`, and the correlator's bit-exact regression in `host_tests/corr/` |
| `gateware/` | the RTL testbenches' outputs |

## Things to know before you use a tool

* **One program per serial port.** A Windows COM port has one owner. Close a viewer before running another tool on the same port; use [nmea_bridge.py](tools.md) to feed several viewers. On the Pi the logger holds the port: create `~/glonassl1/PAUSE` to make it let go and delete the file afterwards.
* **Know the port.** The receiver's port is the STM32's USB serial port on J4: `COMx` on Windows, usually `/dev/ttyACM0` on Linux. The map viewer, the bridge and `carrier_update.py` look for its USB ID, `1209:0001`, when you don't pass `--port` (**Not yet tested** on the board). The other tools need `--port`, and so does every tool on the console image's test-point UART.
* **Baud rate.** Every tool opens the port at 115,200 baud, 8N1. The STM32's USB port has no baud rate of its own (its firmware does not use the setting); the test-point UART of the console image runs at 115,200.
* **Plug J1 before J4, and keep J1's host awake.** J1 powers the board and J4 carries the data. A host that suspends J1's port switches the receiver off. [Carrier board](../hardware/carrier.md).
* **The probe does not power the board.** `carrier_load.py` senses the carrier's 3.3 V through the J-Link; power the carrier first.

## Next

* [Host tools](tools.md): every script, what it does, whether it touches hardware
* [The Python package](python-package.md): the reference receiver, with two worked examples
* [How the project is tested](../testing/README.md)
* [Troubleshooting](../troubleshooting.md)

Source of truth: `pyproject.toml` (Python version, dependencies, extras), `glonass/devpaths.py` (locations and variables; the output above is from `python -m glonass.devpaths`), `gateware/litex/env.sh` (what sourcing it does), the import statements and path handling of `scripts/*.py`, `glonass/boards.py` (the carrier's host links, the USB ID and the baud), `firmware/stm32/src` (the USB port ignores the baud setting).
