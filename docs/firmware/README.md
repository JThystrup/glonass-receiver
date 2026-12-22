# Receiver firmware

The receiver's software is two C programs: the receiver firmware on the soft CPU inside the carrier's FPGA, which finds, tracks and measures the satellites, and the STM32 firmware, which turns those measurements into a position and carries everything to the PC over USB.

Both are plain C99. The receiver firmware runs on a VexRiscv RISC-V core (32-bit, 48 MHz, no floating-point unit) and lives in [firmware/gnss](../../firmware/gnss/README.md). The STM32 firmware lives in [firmware/stm32](../../firmware/stm32/README.md) and has [its own page](stm32.md). The part that solves the position, the *position engine*, is a library ([firmware/lib/engine](../../firmware/lib/engine/engine.h)) that either program can link.

![Structure of the receiver firmware](../img/firmware-structure.svg)

> **Note:** **Verified on hardware** on the first board: the primary image boots from the flash, tracks real satellites, decodes their navigation data, and gives position fixes and time-only solutions with the position engine on the STM32 ([carrier bring-up](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first), steps 8 to 10; the fixes are in [Status](../STATUS.md)). The antenna has only stood indoors by a window, so a fix under an open sky and a fix without a held height are **Not yet tested**. So are the two fallback images, the PPS pin, the CLKOUT watchdog and the CHIPEN cycle. Accuracy, the CPU budget at 8 channels and the handling of faults are **Simulation only**. Each page has a status section that sorts its own content.

## Who does what

| Where | What runs there (primary image) |
|---|---|
| **FPGA logic** ([FPGA section](../fpga/README.md)) | Mixes and correlates every sample and delivers one record per tracked satellite per millisecond. Counts the samples (the receiver's clock) and makes the PPS pulse. |
| **The FPGA's RISC-V CPU**: the receiver firmware, `firmware/gnss` | Searches for satellites, closes the tracking loops, decodes the navigation message, and once a second forms the *measurements*: one transmit time, Doppler and C/N0 per satellite. Keeps the time (the clock filter) and schedules the PPS. Writes the `$PGLNS` status lines and answers the register protocol. |
| **The STM32**: `firmware/stm32` | Runs the position engine: the *snapshot solver* (a position from one epoch's measurements), then the *navigation filter* (a Kalman filter that carries the position from epoch to epoch). Writes the position sentences GGA, RMC, GSA, GSV, VTG and ZDA. Puts them and the receiver firmware's stream on one USB serial port. Drives the optional [e-ink status display](../guides/status-display.md). |

The receiver firmware:

* **Searches** the whole sky for GLONASS satellites (14 frequency channels, k = -7 to +6) from a snapshot of the sample stream, and keeps searching in small steps while it tracks (the *background search*).
* **Tracks** up to 8 satellites at once on the primary image (6 on the test-point UART image, 5 on the XIP fallback). The carrier and code loops run in the 1 kHz interrupt, from block RAM.
* **Decodes** each satellite's navigation message (ephemeris, date, time marks).
* **Measures** once a second: it reads each tracked satellite's transmit time at the same sample and hands the set to the position engine.
* **Keeps time** with a clock filter on the sample counter, fed by the engine's solutions, and drives the PPS output when the time is good ([timing](timing.md)).
* **Talks** to a PC or a Raspberry Pi on one serial stream: NMEA 0183 sentences plus `$PGLNS` status lines going out, and a binary register protocol going both ways ([NMEA](nmea.md), [registers](registers.md)).

The page [receiver flow](receiver-flow.md) follows one fix from power-up to the first NMEA line.

## Where the position is solved

The build option `ENGINE` ([build](build.md)) decides where the position engine runs. It is the same code in all three cases; only the STM32's build adds the navigation filter.

| `ENGINE=` | The position engine runs | Used by |
|---|---|---|
| `mcu` | on the STM32, with the navigation filter. The STM32 writes the position sentences | the **primary image** |
| `local` (the default of `make`) | inside the receiver firmware, on the FPGA's CPU. Snapshot solver only: that CPU has no room for the filter | the two fallback images, the harness build and the host model |
| `shadow` | in both places. The receiver firmware's engine writes the sentences; the STM32's solves the same epochs with the snapshot solver and register `0x74` ENGINE_SHADOW counts any difference | a check build, not one to leave installed ([carrier bring-up](../CARRIER_BRINGUP.md#10-the-position-engine-on-the-stm32), step 10) |

With `ENGINE=mcu` one epoch is four messages on the link's engine channel: the measurements go to the STM32, the engine's time measurement comes back, the clock filter's verdict goes out, and the engine's summary comes back, with the navigation filter's status behind it ([receiver flow](receiver-flow.md), steps 7 to 10; [MCU_LINK.md](../MCU_LINK.md) "Two channels"). The clock filter stays on the FPGA's CPU because it places the PPS edges in the sample counter.

## The images

The firmware is built against a finished SoC build, and the pair is what you install ([build](build.md)).

| Image pair | PC link | Code runs from | `ENGINE` | Role | On the first board |
|---|---|---|---|---|---|
| `carrier_live48_sdram_mcu` + `carrier_gnss_live48_sdram_mcu` | the STM32's USB (J4) | SDRAM | `mcu` | **primary**: 8 channels, background search, PPS core | **Verified on hardware**: the board runs it, in a build from before the CLKOUT watchdog and the CHIPEN rule went in |
| `carrier_live48_sdram` + `carrier_gnss_live48_sdram` | UART on test points TP6 and TP7 | SDRAM | `local` | fallback if the STM32 link does not work; 6 channels | **Not yet tested** |
| `carrier_live48` + `carrier_gnss_live48_t5` | UART on test points TP6 and TP7 | the SPI flash, in place | `local` | fallback if the SDRAM does not work; 5 channels | **Not yet tested** |

The primary image answers an ID request with `GLONASS-L1 carrier fw v3.0 GNSS live` (register `0x00` ID reads `0x474C0300`). `v3.0` is the generation of the application and its binary protocol. It does not change when the code changes and it is not a count of installs. To tell two installs apart, compare the CRC-32 of `gnss.bin`.

The same source also builds a **harness** variant: a virtual front end in the FPGA plays a scenario file, so the receiver can run with no RF module. The host model and the tests use it; it is not one of the carrier's images. The **host model** is the same C compiled for a PC, with the front end and correlator modelled in Python ([host model](../../firmware/gnss/host/README.md)); the example output in these pages comes from it. It runs the position engine inside the receiver firmware (`ENGINE=local`) unless a page says it was run together with the STM32's engine.

## Source map

Everything in [firmware/gnss](../../firmware/gnss/README.md) unless a path is given.

| File | What it does |
|---|---|
| [gnss.c](../../firmware/gnss/gnss.c) | start-up, the mode machine, the main loop `gnss_poll`, the three interrupt entry points, health bits, CPU accounting |
| [rx.c](../../firmware/gnss/rx.c) | correlator service per record, the channel manager, string queue and decoding, measurement blocks, re-hand-off, nav cache |
| [acqmgr.c](../../firmware/gnss/acqmgr.c) | the cold search and the background search as state machines over `firmware/lib/acq`; hand-off verification |
| [fix.c](../../firmware/gnss/fix.c) | the 1 Hz epoch: the measurements, the exchange with the STM32's engine (or the call into the local one), the clock filter's part |
| [engine.c](../../firmware/lib/engine/engine.c) | the position engine: receiver clock, PVT, plausibility gate, held position, time-only epochs, the position sentences (shared library: on the carrier's STM32 with `ENGINE=mcu`, in the receiver firmware with `ENGINE=local`) |
| [engine_msg.c](../../firmware/lib/engine/engine_msg.c) | the engine's messages on the link's engine channel: framing, packing, parsing |
| [nav_kf.c](../../firmware/lib/nav/nav_kf.c) | the navigation Kalman filter the STM32's engine runs after the snapshot solver (`GNSS_KF`): position, velocity, clock and per-satellite biases, a fix with one or two satellites |
| [engine_port.c](../../firmware/stm32/src/engine_port.c), [merge.c](../../firmware/stm32/src/merge.c) | the STM32's side: the engine behind the engine channel, and the merge of its sentences into the USB stream ([STM32 firmware](stm32.md)) |
| [timing.c](../../firmware/gnss/timing.c) | the clock filter, holdover, the PPS scheduler, NMEA time labels |
| [nmea_out.c](../../firmware/gnss/nmea_out.c) | the epoch's output: the `$PGLNS` sentences, and with `ENGINE=local` the call that writes the position sentences |
| [proto.c](../../firmware/gnss/proto.c), [uart.c](../../firmware/gnss/uart.c) | binary host protocol; the UART rings and the PARK frame |
| [corr.c](../../firmware/gnss/corr.c) | register driver for the correlator core |
| [vfe.c](../../firmware/gnss/vfe.c), [player.c](../../firmware/gnss/player.c) | harness only: the virtual front end and the scenario player |
| [led_status.c](../../firmware/gnss/led_status.c) | the status LED: blink codes per mode, evaluated in the tick |
| [hal.h](../../firmware/gnss/hal.h), [hal_litex.c](../../firmware/gnss/hal_litex.c), [main_litex.c](../../firmware/gnss/main_litex.c), [crt0.S](../../firmware/gnss/crt0.S) | the only interface to the machine, and its LiteX SoC implementation |
| [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h) | every build-time option ([configuration](configuration.md)) |
| [proto.h](../../firmware/gnss/proto.h) | the register map and frame format ([registers](registers.md)) |
| [linker.ld](../../firmware/gnss/linker.ld), [linker_sdram.ld](../../firmware/gnss/linker_sdram.ld), [Makefile](../../firmware/gnss/Makefile) | memory layout and the build ([build](build.md)) |
| [firmware/lib/acq](../../firmware/lib/acq/acq.h) | search maths: decimate, FFT, detection rules |
| [firmware/lib/track](../../firmware/lib/track/README.md) | per-channel tracking: discriminators, loops, lock tests, symbol sync, string bits |
| [firmware/lib/meas](../../firmware/lib/meas/README.md) | the straight-line fit that turns a second of records into one transmit time |
| [firmware/lib/nav](../../firmware/lib/nav/README.md) | navigation message, ephemeris propagation, PVT solver, navigation filter, geoid, NMEA formatting |

Each library is a port of a reference in the Python package ([Python package](../software/python-package.md)) and is tested bit-for-bit or to a stated tolerance against it.

## Which directory is which

| Directory | What | Status |
|---|---|---|
| [firmware/gnss](../../firmware/gnss/README.md) | the receiver firmware, fw v3.0 | **Current.** It runs on the first board's FPGA. |
| [firmware/stm32](../../firmware/stm32/README.md) | the STM32 firmware: the position engine, the USB serial port, the e-ink display | **Current.** It runs on the first board's STM32 ([STM32 firmware](stm32.md)). |
| [firmware/lib](../../firmware/lib/README.md) | the libraries both link: `acq`, `track`, `meas`, `nav` and `engine` | **Current.** `acq`, `track` and `meas` go into `firmware/gnss`, `nav` and `engine` into either. |
| [firmware/gnss/host](../../firmware/gnss/host/README.md) | the host model: the same C on a PC | **Current**, used by the tests and for example output. |
| [firmware/host_tests](../../firmware/host_tests/README.md) | PC harnesses and an RV32 simulator for `firmware/lib` | Test support. |

The index of all of these is [firmware/README.md](../../firmware/README.md).

## Where the time goes

The FPGA's CPU runs at 48 MHz. The 1 kHz tick has 1 ms for everything it does, and the main loop gets what is left. With the position solved on the STM32 (the primary image), the calibrated model of the carrier's SoC gives 59 to 61 % CPU with 8 satellites tracked, so that image tracks 8 by default. More do not fit: at 9 the tick passes 1 ms and records are lost ([configuration](configuration.md)). With the position solved on the FPGA's CPU (the fallback images) the model gives 55 to 59 % with 6 satellites and a fix every second, and 72 to 77 % with 8, so those track 6 ([build](build.md)). All of these figures are **Simulation only**.

On the first board the load has only been read with the few satellites a window shows: about 12 % with one satellite tracked, a median of 18 % over a 16-hour run, and near 98 % while it searches with nothing tracked, because the search takes whatever is left ([Status](../STATUS.md)). The load with 8 satellites tracked is **Not yet tested**. Read it in register `0x43` CPU_PERMILLE or the cpu % of `$PGLNS,S`. The STM32 has time to spare: its bench solves an 8-satellite epoch in about 46 ms on the first board, 18 ms for the snapshot solver and 28 ms for the filter ([STM32 firmware](stm32.md)).

## Next

* [Receiver flow](receiver-flow.md): one fix, step by step
* [Build and install](build.md), [configuration](configuration.md) and [STM32 firmware](stm32.md)
* [NMEA output](nmea.md), [registers](registers.md), [timing](timing.md)
* [How it works](../how-it-works.md) for the GLONASS ideas behind the code, [glossary](../glossary.md) for terms
* [FPGA section](../fpga/README.md) for the hardware the firmware talks to; [carrier board](../hardware/carrier.md)

Source of truth: [gnss.c](../../firmware/gnss/gnss.c), [fix.c](../../firmware/gnss/fix.c), [Makefile](../../firmware/gnss/Makefile), [proto.h](../../firmware/gnss/proto.h) (ID string), [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h), [engine.h](../../firmware/lib/engine/engine.h), [firmware/stm32/Makefile](../../firmware/stm32/Makefile), the READMEs in each firmware directory, and [CARRIER_BRINGUP.md](../CARRIER_BRINGUP.md) for what the first board showed and for the modelled CPU figures.
