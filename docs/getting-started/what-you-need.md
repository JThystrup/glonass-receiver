# What you need

The parts and software for each stage. You can do a lot with only a PC.

## Hardware

| Item | Why | Notes |
|---|---|---|
| [Carrier board Rev D](../hardware/carrier.md) | The FPGA, SDRAM, STM32 and USB | The project's own board. Manufacturing files: [hardware/carrier/fab_revD](../../hardware/carrier/fab_revD). |
| [RF module](../hardware/rf-module.md) | The radio, and the FPGA's only clock | The project's MAX2769B board. It plugs into the carrier. Manufacturing files: [hardware/rf_module](../../hardware/rf_module). |
| Active GNSS antenna | Picks up the satellites | Either the project's own [antenna](../hardware/antenna.md), which is **Not yet tested** (its boards are made, not yet assembled or measured), or a bought active antenna. It must cover GLONASS, 1598-1606 MHz: antennas sold as "GPS" are often tuned to 1575 MHz and can be weak up here. Power comes through the cable at about 2.8 V and up to 20 mA. [Details](../hardware/rf-module.md). |
| SEGGER J-Link | Programs the FPGA through J2, and the STM32 through J5 | The first board was programmed with a J-Link BASE Compact. It and other newer J-Links need `carrier_load.py --backend segger`, which uses SEGGER's own software: [Programming](../hardware/carrier.md#programming). J2 takes six jumper wires. J5 is a 1.27 mm header and takes the J-Link's Cortex-M adapter. |
| Two USB-C data cables | J1 is power, J4 is data | Both stay plugged in during normal use. Plug J1 first. |
| A view of the sky | The satellites have to be visible | The more of it the better. By a window, the first board saw none to four satellites at a time. With its height held it had a fix in 86 % of the seconds of a 64-hour run. An open sky is **Not yet tested**. |

**For bring-up:**

| Item | Why |
|---|---|
| Multimeter | Checking rails and shorts |
| USB power meter between J1 and the PC | Watching the current at first power-up. A bench supply alone won't do: the rails stay off until a host enumerates the FT2232H, unless R8 is shorted. |

**Optional:**

| Item | Why |
|---|---|
| Raspberry Pi | Logs the receiver around the clock, and serves it to other computers. [Guide](../guides/raspberry-pi-logger.md). |
| Adafruit eInk Breakout Friend with a 2.9" panel | Shows the position and the receiver's state, on header J6. [Guide](../guides/status-display.md). |
| 220 ohm resistor and two wires | Connects the PPS output to a Pi for timing checks. The PPS output is **Not yet tested**. [Guide](../guides/pps-timing.md). |
| 3.3 V USB-to-serial adapter | A console on test points TP6 and TP7, with the console image. **Not yet tested**: the first board was brought up without one. |

## Software

Install only what the stage you're at needs.

| Tool | Needed for | Where it's looked for |
|---|---|---|
| Python 3.11 or newer | Everything | your `PATH` |
| xPack mingw-w64 gcc | Running the firmware on your PC, and the tests that use it | `MINGW_GCC_DIR` |
| OSS CAD Suite (Yosys, nextpnr-ecp5, Icarus Verilog, Verilator, openFPGALoader) | Building and simulating the FPGA. Its openFPGALoader is the loader's default way to drive the J-Link. | `OSS_CAD_SUITE` |
| LiteX | Building the FPGA's system on a chip | `LITEX_ENV`, `LITEX_SRC_ROOT` |
| xPack riscv-none-elf-gcc | Building the receiver firmware | `RISCV_GCC_DIR` |
| xPack arm-none-eabi-gcc, TinyUSB, CMSIS | Building the STM32 firmware. `scripts/fetch_stm32_deps.py` checks these. | `ARM_GCC_DIR`, `STM32_DEPS_DIR` |
| SEGGER J-Link software | Flashing the STM32, and programming the FPGA with `carrier_load.py --backend segger` | Where SEGGER's package installs it. The STM32's Makefile expects version V986a (`JLINK=` names another), and `GLONASS_JLINK_DLL` points the loader somewhere else. |
| xPack Windows build tools (make) | The Makefiles | `XPACK_BUILD_TOOLS_DIR` |

Each tool with a variable is looked for under your home directory by default, so you only need the variable if you
installed it somewhere else. This command prints each location and whether it exists:

```bash
.venv/Scripts/python -m glonass.devpaths
```

Install instructions: [Building the FPGA](../fpga/build.md), [Building the firmware](../firmware/build.md) and
[STM32 firmware](../firmware/stm32.md).

> **Note:** All of this was developed on one Windows PC with Git Bash. Building the firmware and FPGA on Linux is
> **Not yet tested**. The firmware's PC build expects the Windows mingw compiler.

Build output goes to `~/glonass-build` unless you set `GLONASS_BUILD_ROOT`. The path mustn't contain spaces, because
LiteX can't build under one. These docs call that directory `<build-root>`.

## Next

* [Try it without hardware](without-hardware.md)
* [Your first fix](first-fix.md)
