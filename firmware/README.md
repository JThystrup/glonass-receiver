# firmware: a map of the code that runs on the carrier and its test harnesses

Five directories for one receiver. [gnss](gnss/README.md) is the receiver firmware on the FPGA's CPU: it finds, tracks and measures the satellites. [stm32](stm32/README.md) is the STM32 firmware: it solves the position and gives the PC its USB serial port. [lib](lib/README.md) holds the libraries the two link; the rest is test support.

The documentation for all of this is in [docs/firmware](../docs/firmware/README.md): [receiver flow](../docs/firmware/receiver-flow.md), [build](../docs/firmware/build.md), [configuration](../docs/firmware/configuration.md), [NMEA](../docs/firmware/nmea.md), [registers](../docs/firmware/registers.md), [timing](../docs/firmware/timing.md), [STM32 firmware](../docs/firmware/stm32.md).

**Status:** the primary image of `gnss` and the `stm32` firmware run the receiver on the first carrier board: **Verified on hardware** ([docs/CARRIER_BRINGUP.md](../docs/CARRIER_BRINGUP.md), steps 8 to 10; [docs/STATUS.md](../docs/STATUS.md)). The two fallback images of `gnss` are **Not yet tested** there. What the host model, the model of the SoC and the benches show is **Simulation only**.

| Directory | What it is | Status | Build |
|---|---|---|---|
| [gnss](gnss/README.md) | the **receiver firmware** (fw v3.0): search, tracking, navigation data, measurements, time, the `$PGLNS` lines, binary protocol; in the fallback images also the position engine. The carrier's primary image is `carrier_gnss_live48_sdram_mcu`: code in SDRAM, interrupt path in block RAM, the position engine and the PC link on the STM32 | **Current**; runs on the first board | `make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu OUT=<build-root>/carrier_gnss_live48_sdram_mcu` |
| [stm32](stm32/README.md) | the **STM32 firmware**: the position engine (snapshot solver, navigation Kalman filter, the position sentences), the USB serial port of the primary image, the e-ink status display | **Current**; runs on the first board | `make -C firmware/stm32 MCU=G473` (the first board's part; without `MCU` for an STM32G474) |
| [lib](lib/README.md) | the libraries the two link: `acq` (search), `track`, `meas` into `gnss`; `nav` (message, ephemeris, PVT, Kalman filter, NMEA) and `engine` (the position engine) into either | **Current** | compiled by the two Makefiles |
| [gnss/host](gnss/host/README.md) | the **host model**: the same C on a PC with the FPGA modelled in Python and C; fault injection, benches | **Current** (tests) | built on demand by `gnss_host.py` |
| [host_tests](host_tests/README.md) | PC harnesses for `lib`: DLL builders, ctypes bindings, an RV32IM simulator with a cycle model | test support | `.venv/Scripts/python firmware/host_tests/...` |

## How they fit

```
firmware/lib  --linked into-->  firmware/gnss  --gnss.bin-->  scripts/carrier_load.py  -->  carrier flash (J2, JTAG)
                                      |
                                      +-- compiled for the PC with gnss/host/hal_host.c --> the host model

firmware/lib (engine, nav)  --linked into-->  firmware/stm32  --stm32_bridge.hex-->  make flash (J5, SWD)  -->  the carrier's STM32
```

On the board the two talk over an SPI link: the receiver firmware sends each second's measurements, the STM32 answers with the solution ([docs/MCU_LINK.md](../docs/MCU_LINK.md)).

Every receiver image is built against a finished SoC build (its generated headers and linker fragments) and records the SoC it belongs to in a `.soc` sidecar; the install tool refuses a mismatch. All build outputs go to `<build-root>` (`GLONASS_BUILD_ROOT`, default `~/glonass-build`), never into the source tree. The repository path contains a space, so run `make` with `-C` and give `BUILD_DIR` and `OUT` without spaces.

## Next

* [docs/firmware](../docs/firmware/README.md): how the receiver firmware works
* [docs/testing](../docs/testing/README.md): how it is tested
* [carrier board](../docs/hardware/carrier.md)
