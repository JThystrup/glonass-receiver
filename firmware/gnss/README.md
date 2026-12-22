# firmware/gnss: the receiver application (fw v3.0)

C99 firmware for the carrier's LiteX SoC that turns the correlator's 1 ms records into NMEA: cold acquisition from the capture-buffer snapshot, a background search that keeps looking while the channels track, a channel manager over the correlator channels, tracking in the 1 kHz interrupt (code in block RAM), navigation-message decoding and ephemerides, measurement formation, the 1 Hz epoch, NMEA 0183 plus `$PGLNS` status lines, and a binary host protocol on the same serial stream. In the carrier's primary image (`ENGINE=mcu`) the position engine runs on the STM32 ([firmware/stm32](../stm32/README.md)): this firmware sends it each second's measurements and keeps the clock filter, and the STM32 solves and writes the position sentences. In the other builds (`ENGINE=local`) the 1 Hz PVT runs here. In the harness build (used by the host model and the tests) a scenario player feeds a virtual front end from a GLSC file in flash. The signal-processing libraries are in [firmware/lib](../lib/README.md).

**Status:** **Verified on hardware** on the first carrier board: the primary image boots from the flash, tracks real satellites, decodes their navigation data and, with the engine on the STM32, gives position fixes and time-only solutions ([docs/CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md), steps 8 to 10; [docs/STATUS.md](../../docs/STATUS.md)). The antenna has only stood indoors by a window: an open-sky fix and a 3D fix without a held height are **Not yet tested**, as are the two fallback images, the PPS pin, the CLKOUT watchdog and the CHIPEN cycle. The CPU figures and the fault cases below are **Simulation only** (host model, a model of the carrier's SoC).

The documentation for this directory is in [docs/firmware](../../docs/firmware/README.md): how it works ([receiver flow](../../docs/firmware/receiver-flow.md)), [build](../../docs/firmware/build.md), [every option](../../docs/firmware/configuration.md), [NMEA](../../docs/firmware/nmea.md), [registers](../../docs/firmware/registers.md), [timing](../../docs/firmware/timing.md) and the [STM32 link](../../docs/firmware/stm32.md).

`fw v3.0` in the ID string (`GLONASS-L1 carrier fw v3.0 GNSS live`, ID register `0x474C0300`) is the generation of the application and its binary protocol. It does not change when the code does and is not a count of installs: tell installs apart by the CRC-32 of `gnss.bin`.

## Builds

The carrier's images, primary first. Each is a SoC build plus the firmware built against it:

| Image pair (SoC + firmware) | Command | PC link | Runs from |
|---|---|---|---|
| **`carrier_live48_sdram_mcu`** + `carrier_gnss_live48_sdram_mcu` | `make -C firmware/gnss HARNESS=0 ENGINE=mcu BUILD_DIR=<build-root>/carrier_live48_sdram_mcu OUT=<build-root>/carrier_gnss_live48_sdram_mcu` | the STM32's USB (J4) | SDRAM |
| `carrier_live48_sdram` + `carrier_gnss_live48_sdram` | the same with `carrier_live48_sdram` and `carrier_gnss_live48_sdram` | UART on test points TP6 / TP7 | SDRAM |
| `carrier_live48` + `carrier_gnss_live48_t5` | `make -C firmware/gnss HARNESS=0 TRACK_MAX=5 BUILD_DIR=<build-root>/carrier_live48 OUT=<build-root>/carrier_gnss_live48_t5` | UART on test points TP6 / TP7 | the SPI flash, in place; 5 channels |

Other builds of the same source:

| Build | How | Output |
|---|---|---|
| harness (virtual front end and scenario player) | `make -C firmware/gnss HARNESS=1 BUILD_DIR=<a soc.py --target harness build> OUT=...` | `gnss.bin` |
| host DLL (the host model, end-to-end tests) | built on demand by `host/gnss_host.py` | `<build-root>/gnss/host/` |
| rv32 CPU-load bench | `.venv/Scripts/python firmware/gnss/host/gnss_cycles.py` | `<build-root>/gnss/cycles.json` |

Run `. gateware/litex/env.sh` first for the target builds. Rebuild after every SoC rebuild: the install tool (`scripts/carrier_load.py`) refuses a firmware built for another SoC, and the firmware itself hands control back to the BIOS if the SoC identifier is not the one it was compiled against. The Makefile compiles against `BUILD_DIR`'s own `software/include`, not the directory its `variables.mak` names (that can be a seed-sweep copy), so the `soc.h` that the install tool checks is the one compiled in; it also decides the board name in the ID string (`proto.h`). It chooses `linker_sdram.ld` and `GNSS_CODE_IN_SDRAM=1` when the SoC build has an SDRAM linker fragment.

## Key facts

* **Primary image:** code and read-only data run from SDRAM through the L2 cache; the interrupt path, data and stack are in block RAM; the PC link is the STM32's USB through an SPI link, so the serial port has no baud rate. Tracks at most 8 channels (`GNSS_TRACK_MAX`, the SDRAM limit; the solve is the STM32's, `ENGINE=mcu`): 59 to 61 % CPU in the calibrated SoC model. With the solve on the FPGA (the test-point UART image, 6 channels) the model gives 55 to 59 % CPU at 6 channels with a 1 Hz fix, 72 to 77 % at 8; 10 do not fit ([docs/CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md), "CPU budget").
* **Searching while tracking** (`gnss_cfg.h`):
  * SDRAM images (`GNSS_BG_SEARCH`, set from the Makefile's `GNSS_CODE_IN_SDRAM`): a **background search** in main-loop steps that end before the next fix epoch, with its own scratch in SDRAM (`.sdram_bss`, `linker_sdram.ld`). No channel is ever dropped for a search, so there is no re-hand-off, and the two re-search rules (`GNSS_RESEARCH_NOFIX_MS`, `GNSS_RESEARCH_2D_MS`) are off.
  * The XIP fallback (`GNSS_REHANDOFF`): the re-search rules keep the tracked satellites' state, sweep only the other k and hand them straight back with their ephemerides; the 2D rule needs fewer than 4 tracked and backs off after a fruitless search.
  * Every live image (`GNSS_NAV_CACHE`): a channel's ephemeris outlives the channel, per k, for 30 min (in SDRAM on the SDRAM images).
  * The harness images have none of these: their scenarios keep at least 6 satellites up.
* Talkers: `GN` for GGA/RMC/GSA/VTG/ZDA, `GL` for GSV; GLONASS satellite IDs = 64 + slot (slots 1..24 are 65..88).
* Time from a held position: with a surveyed or entered antenna position (registers 0x64-0x68, or the survey-in of its own fixes) the receiver keeps its time -- and the PPS -- from as few as one satellite. Such epochs print GGA quality 7 (manual input) at the held position, RMC A/M, GSA fix type 1; `$PGLNS,T` ends with the time source (`F` / `A` / `P<n>` / `-`). Rules: `firmware/lib/engine/engine.h`, [docs/firmware/timing.md](../../docs/firmware/timing.md). The PPS core is in the primary SoC only; its pin is test point TP6.
* `$PGLNS,S,<uptime>,<mode>,<cpu%>,<svc us>,<tracked>,<used>,<health>,<scenario>` once a second; `$PGLNS,C,...` per channel; every sentence field by field in [docs/firmware/nmea.md](../../docs/firmware/nmea.md). Health bits and the register map: [docs/firmware/registers.md](../../docs/firmware/registers.md) and `proto.h`.
* Live builds send the MAX2769B configuration again when the stream fault counters move, after `GNSS_FE_RESEND_NOSIG_MS` (5 min) without a valid navigation string, and when the clocks return from FAULT (on the carrier a clock loss resets the CPU instead, so the 5-minute rule is what recovers); register 0x72 (FE_WRITES) counts the frames and, written with `FERS`, triggers it. Every second firing of the 5-minute rule (`GNSS_FE_CHIPEN_EVERY`) cycles the MAX2769B's CHIPEN first through the carrier's CLKOUT watchdog, for a front end that keeps CLKOUT but puts out garbage; on the carrier that restarts the CPU. Register 0x77 (FE_CYCLES) counts the cycles and, written with `CHIP`, triggers one; 0x78 (FE_WDOG) reports the watchdog. Recovery from a real front-end glitch is only proven in the host model (`fe_*` cases of `host/fault_catalogue.py`); the first board runs a build from before the CHIPEN rule and the CLKOUT watchdog, so both are **Not yet tested** on hardware.
* The firmware parks from its UART interrupt on the PARK frame: the CPU answers `PARKED` and stops, with no flash access afterwards.
* UART: the carrier's SoC runs the serial port at **115,200 baud 8N1** for the BIOS and the receiver alike (`GNSS_UART_BAUD`, or `make UART_BAUD=<n>` then `make clean`; the sidecar `gnss.bin.soc` records it as `uart_baud=`), and `hal_init()` does not switch it. On the STM32 link there is no baud rate: the bytes travel in SPI frames. Register 0x1B (UART_BAUD) is read-only and reports 115,200. The host side's copy of the number is `glonass/host_proto.py` `RECEIVER_BAUD` (a test pins the two equal).

## Files

| File | Role |
|---|---|
| `gnss.c/.h` | start-up checks, mode machine (BOOT / ACQ / TRACK / STOPPED / FAULT), main loop, interrupt entry points, health, CPU accounting |
| `rx.c/.h` | correlator service per record, measurement hand-off, symbol/string handling, channel manager, re-hand-off and nav cache |
| `acqmgr.c/.h` | cold search and background search as state machines over `firmware/lib/acq` |
| `fix.c/.h` | the 1 Hz epoch: the measurement fits, the clock filter's part of the epoch, the registers' way to the position engine and its platform hooks |
| `../lib/engine/engine.c/.h` | the position engine: receiver clock and steering, PVT, plausibility gate, the held position (survey-in / registers POS_* 0x64-0x68) and time-only epochs at it (`pvt_solve_time`, integrity rules in `engine.h`), the NMEA record and the position sentences.  Shared library: three calls per epoch (solve, the clock filter's verdict, finish), so it can run here (`ENGINE=local`) or on the carrier's STM32 (`ENGINE=mcu`, the primary image; `engine_msg.c` carries the three calls as messages) |
| `timing.c/.h` | UTC(SU) time keeping: the clock filter on the sample counter (fed by every accepted solution or time-only solution -- measurement classes, a single satellite never restarts it --, TCXO holdover model), the PPS scheduler (PPSGen core, `hal_litex_pps.h`), the epochs' UTC labels / alignment, $PGLNS,T, registers 0x5C-0x63 |
| `nmea_out.c/.h`, `proto.c/.h`, `uart.c/.h` | NMEA and status sentences, binary host protocol, UART rings |
| `player.c/.h`, `vfe.c/.h`, `corr.c/.h` | harness: scenario player and the virtual front end driver; the correlator register driver |
| `led_status.c/.h` | the status LED: blink codes per mode (the carrier has one green LED), evaluated in the 1 kHz tick |
| `hal.h`, `hal_litex.c`, `hal_litex_pps.h`, `main_litex.c`, `crt0.S`, `linker.ld`, `linker_sdram.ld` | machine interface and the target implementation; XIP and SDRAM memory layouts |
| `host/` | the host model ([host/README.md](host/README.md)): host HAL and harness, SoC model, memory map and stack, CPU-load bench, fault injection, search scenarios |

## Tests

`tests/test_fw_gnss_host.py` (the firmware as a host DLL against a scenario; most of it is in the slow tier), `tests/test_fw_search.py` (the background search), `tests/test_fw_time_only.py` and `tests/test_fw_pps.py` (time-only epochs, the clock filter and the PPS), `tests/test_fault_injection.py` (the fault catalogue), `tests/test_carrier_boot.py` and `tests/test_carrier_cpu.py` (the carrier images in a model of their SoC), `tests/test_engine_cosim.py` (this firmware built `ENGINE=mcu` together with a host build of the STM32's engine), and `tests/test_stm32_*.py` for the STM32 firmware. How they fit together: [docs/testing](../../docs/testing/README.md).
