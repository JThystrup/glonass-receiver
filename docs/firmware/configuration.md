# Firmware configuration

Every build-time option of the receiver firmware, with its default, what it does and when you would change it.

The options live in [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h). Each can be overridden with a `-DNAME=value` compiler define: edit the header, or add the define to the `CFLAGS +=` line of the [Makefile](../../firmware/gnss/Makefile). Four have `make` variables: `HARNESS`, `ENGINE`, `TRACK_MAX` and `UART_BAUD` ([build](build.md)). A few can also be changed while the firmware runs, through a register ([registers](registers.md)); those are marked *run time*.

The **Default** column is the value in the carrier's SDRAM image (`carrier_gnss_live48_sdram_mcu`, the primary image), with the other images' values in the text where they differ. The last section lists them side by side.

> **Note:** **Verified on hardware** on the first board: the primary image runs the receiver with these defaults ([Status](../STATUS.md)), in a build from before `GNSS_FE_CHIPEN_EVERY` was added. **Not yet tested** there: that option, any value other than the default, and the fallback images' values. The CPU figures quoted for `GNSS_TRACK_MAX` are **Simulation only**.

> **Note:** `GNSS_CFG_H`, which a search for `#ifndef GNSS_` also finds, is the header's include guard, not an option.

Most defaults are right as they are. The ones worth knowing are `GNSS_TRACK_MAX`, `GNSS_ACQ_FD_MAX_HZ` and the held-position group. The options marked *tests only* switch off a protection so a regression test can show what it prevents.

## Build variant and channels

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_HARNESS` | 0 (the header's own default is 1; `make` sets it) | 1: harness build (a virtual front end plays a scenario file, no RF module). 0: live build (MAX2769B check, ADC stream). The carrier images are live; the harness is for the host model and tests | `HARNESS=0` for the RF module |
| `GNSS_ENGINE` | 1 (the header's own default is 0; `make` sets it from `ENGINE`) | where the position engine runs: 0 in this firmware, on the FPGA's CPU (`ENGINE=local`: the fallback images, the harness, the host model); 1 on the carrier's STM32 over the link's engine channel (`ENGINE=mcu`: the FPGA forms the measurements and runs the clock filter, the STM32 solves and writes the position sentences); 2 both, the STM32's results compared with the FPGA's in register `0x74` (`ENGINE=shadow`: a check build). 1 and 2 need a `--host-link mcu_spi` SoC with the engine channel | `ENGINE=local` on a SoC without the STM32 link |
| `GNSS_KF` | 0 in this firmware; 1 in the STM32's build of the engine | the engine runs the navigation Kalman filter after the snapshot solver and reports its position (register `0x75` NAV_MODEL picks the motion model; 0 = the snapshot fixes alone). Only the STM32's engine has the CPU and the memory for it; the FPGA firmware keeps 0 | `firmware/stm32/Makefile` |
| `GNSS_MAX_CH` | 10 | correlator channels the firmware books; sizes the tracking state in block RAM. The Makefile fixes it at 10 together with `TRK_MAX_CHANNELS` | do not |
| `GNSS_TRACK_MAX` | 8 (the header's own default is 6; `make` sets it from `TRACK_MAX`) | channels tracked at once: the CPU budget. With the solve on the STM32 (the primary image) the model gives 59 to 61 % CPU at 8; with the solve on the FPGA's CPU it gives 55 to 59 % at 6 channels and 72 to 77 % at 8, so the other images get 6. More than 8 do not fit either way: the tick passes 1 ms and records are lost. Limit 8 on SDRAM images, 7 on XIP images. Strongest candidates first, so the cap keeps the best satellites | `TRACK_MAX=5` on the XIP fallback. Lower it if `CPU_PERMILLE` or HEALTH bit 2 show trouble with 8 satellites tracked: the first board has not had that many in view |

## Search and hand-off

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_ACQ_SNAPSHOTS` | 2 | capture snapshots of 3 ms searched together per k. 2 is more sensitive and needs 6 KiB more block RAM; a SoC with less than 48 KiB of block RAM gets 1 | never on a built SoC |
| `GNSS_ACQ_FD_MAX_HZ` | 8000 | half-width of the Doppler search, Hz, in 500 Hz bins (33 bins). ±5 kHz of satellite motion plus the RF module's oscillator error must fit: a bench unit read about -1.7 ppm, which is +2.8 kHz of apparent Doppler | widen if the oscillator error passes about 2 ppm; search time grows with it |
| `GNSS_ACQ_VERIFY_BINS` | 3 | bins (250 Hz apart) of the second search that checks a candidate right before its hand-off. 0 hands off the sweep result unverified | leave |
| `GNSS_ACQ_VERIFY_TRIES` | 2 | verification attempts before a candidate is rejected | raise to catch weaker satellites at the cost of search time |
| `GNSS_ACQ_MAX_AGE_MS` | 10000 (0 when `GNSS_ACQ_VERIFY_BINS` is 0) | oldest search result a channel may be loaded with: the code phase drifts with the Doppler error | leave |
| `GNSS_LOAD_COST_US` | 1000 | host model only: time charged for the channel `LOAD` | host tests |
| `GNSS_HANDOFF_FRESH_START` | 1 | start sample taken from the counter read right before the `LOAD`. 0 reproduces an old bug | *tests only* |

## Tracking and loss

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_MAX_RESTARTS` | 1 | restarts of a lost channel from its last loop state before it gets another candidate | leave |
| `GNSS_ALL_LOST_RESTART_MS` | 15000 | no channel in TRACKING for this long: a new cold search | shorten to search sooner after a total loss |
| `GNSS_SILENT_MS` | 1000 | a channel that delivers no record for this long is given up | leave |
| `GNSS_CODE_LOCK` | 1 | the tracker's code-lock test (drops a channel locked on an in-band tone) | *tests only* |
| `GNSS_CORR_COALESCE` | 1 | the 1 kHz tick services every channel's records in one pass. 0: one correlator interrupt per record (lowest latency, more cache misses) | leave |

## Fix and measurements

> **Note:** The options in this section and under *Held position and time-only epochs* belong to the position engine. On the primary image the engine is built into the STM32 firmware, so that is where they take effect: change them in `gnss_cfg.h`, which both builds read, and rebuild `firmware/stm32` ([STM32 firmware](stm32.md)). A `-D` added to `firmware/gnss`'s command line doesn't reach it.

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_PVT_WARM_TOL_M` | 1e-2 | convergence tolerance of a warm solve, metres. Looser means fewer iterations and less CPU | leave |
| `GNSS_CLOCK_REBASE` | 1 | moves the receiver clock's anchor every epoch (the 32-bit counter wraps every 223.7 s). 0 reproduces that bug | *tests only* |
| `GNSS_FIX_GATE` | 1 | the plausibility gate: refuses a clock bias over 0.5 s or a jump too large for a vehicle | *tests only* |
| `GNSS_RAIM` | 1 | chi-square fault detection and exclusion in the PVT | *tests only* |

## Time and PPS

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_PPS_LIMIT_NS` | 10000 | boot value of register `0x5E` PPS_LIMIT_NS: the pin is driven only while the predicted 1-sigma time error at the edge is at or below this (*run time*) | set the register instead; see [timing](timing.md) |

## Held position and time-only epochs

How these fit together: [timing](timing.md). The held position is the antenna position the receiver may take as known: written to registers `0x64` to `0x68`, or surveyed from its own fixes.

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_HOLD_SIGMA_MAX_CM` | 30000 | a held position is used for time only while its 1-sigma is at or below this (300 m: at most 1 us on any line of sight) | tighten for a better time claim |
| `GNSS_TO_SINGLE_MIN_EL_DEG` | 15.0 | a single-satellite time solution needs its satellite at least this high | lower to use low satellites |
| `GNSS_TO_SINGLE_MAX_S` | 3600 | single-satellite solutions may feed the clock filter this long after the last cross-check | shorten if you distrust one satellite |
| `GNSS_SURVEY_WIN_S` | 1800 | survey-in window, seconds of uptime. The fixes of one window count as one sample, because their errors repeat | shorten for tests |
| `GNSS_SURVEY_WIN_MIN_FIXES` | 60 | a window with fewer accepted fixes is dropped | leave |
| `GNSS_SURVEY_MIN_WIN` | 2 | windows merged before the survey is used | raise to wait for a better survey |
| `GNSS_SURVEY_NEFF_MAX` | 16.0 | at most this many windows count as independent: the survey's sigma never drops below the mean window sigma over its square root | leave |
| `GNSS_SURVEY_SIGMA_MIN_CM` | 300 | floor of the survey's 1-sigma, cm (unmodelled biases) | leave |
| `GNSS_HOLD_BAD_FIXES` | 30 | accepted fixes in a row more than 5 sigma from the held position: a register position is refused until written again, a survey restarts | leave |

## UART and NMEA

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_UART_BAUD` | 115200 | the baud of the serial port after boot, 8N1, 9600 to 4,000,000. The carrier's SoC resets at 115,200 as well, so the firmware does not switch; on the STM32 link there is no baud at all (bytes travel in SPI frames). Register `0x1B` reads 115,200 | leave; changing `UART_BAUD` also needs `glonass/host_proto.py` `RECEIVER_BAUD` to match |
| `GNSS_REBOOT_DELAY_MS` | 200 | how long a `REBOOT` holds the reset when the firmware's baud differs from the SoC's. Unused on the carrier images | leave |
| `GNSS_NMEA_GN_TALKER` | 1 | 1: talker `GN` for GGA, RMC, GSA, VTG, ZDA and `GL` for GSV. 0: `GL` everywhere (*run time*: register `0x45` NMEA_CFG) | for a viewer that wants `GL` |
| `GNSS_DEBUG_NMEA` | 1 | the `$PGLNS` debug lines (A, H, D, P, Q, R, O, U) on at boot, in both builds (*run time*: NMEA_CFG bit 10) | 0 for a quieter port |
| `GNSS_UART_RX_LEN` | 256 (1024 on SDRAM images) | bytes of the receive ring between the serial interrupt and the protocol parser. On the SDRAM images it lives in the SDRAM and holds four of the update service's 263-byte requests, however long a main-loop pass takes | leave |

## Harness build

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_PLAYER_AUTOSTART` | 1 | the harness starts playing its scenario at boot | 0 to wait for a start command |

## Live clocks and the front end

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_CLK_WAIT_MS` | 5000 | after boot, how long the live build waits for `CLKOUT`, the PLL and the 96 MHz clock before reporting FAULT (it retries every second). On this board the CPU's clock comes from `CLKOUT` too, so this only runs with the PLL up | leave |
| `GNSS_SCLK_SETTLE_MS` | 500 | the sample-clock check opens its window this long after the stream starts | leave |
| `GNSS_SCLK_WINDOW_MS` | 2000 | length of that window; 1 us of read jitter is 0.5 ppm | leave |
| `GNSS_FE_RESEND_NOSIG_MS` | 300000 | send the MAX2769B configuration again after this long without a valid navigation string. 0 turns this rule off | leave ([receiver flow](receiver-flow.md)) |
| `GNSS_FE_CHIPEN_EVERY` | 2 | every n-th firing of that rule cycles the MAX2769B's CHIPEN (off 13.5 ms, then the configuration) instead of only sending the words: 2 alternates, 1 cycles every time, 0 never. On the carrier a cycle stops CLKOUT, so the CPU restarts; a SoC without the CLKOUT watchdog sends the words instead. Register `0x77` counts the cycles. **Not yet tested** on the board | leave ([receiver flow](receiver-flow.md)) |

## Searching while tracking

| Option | Default | Meaning | When you would change it |
|---|---|---|---|
| `GNSS_SDRAM` | 1 | the firmware runs from the carrier's SDRAM (set by the Makefile for `linker_sdram.ld` images through `GNSS_CODE_IN_SDRAM`) | do not |
| `GNSS_FLASH_UPDATE` | 1 (SDRAM images) | the flash update service ([update.h](../../firmware/gnss/update.h), frame `0x30`) and the 263-byte requests it needs, its buffers in the SDRAM. 0 on XIP images (the CPU runs from the flash it would rewrite). Without a flash master in the SoC it answers `NO_FLASH`. **Simulation only** ([updating the receiver](../guides/updating-the-receiver.md)) | do not |
| `GNSS_BG_SEARCH` | 1 (SDRAM live images) | search for new satellites in small main-loop steps while every channel keeps tracking. 0 on XIP and harness images. It is part of the image the first board runs; what it found there has not been recorded apart from the cold search's finds | do not |
| `GNSS_BG_SNAPSHOTS` | 4 | snapshots per k of the background search (1 to 5): about 1.5 dB more sensitive than the cold search at twice its CPU per k | leave |
| `GNSS_BG_MARGIN_US` | 5000 | a background step starts only if it ends this long before the next fix epoch | leave |
| `GNSS_REHANDOFF` | 0 (1 on the XIP fallback) | a re-search keeps the tracked satellites' state, sweeps only the other k and hands the tracked ones straight back. Not with the background search: no channel is dropped, so nothing needs handing back | do not |
| `GNSS_NAV_CACHE` | 1 | a stopped channel's ephemeris is kept per k and reused for 30 min. In SDRAM on the SDRAM image, in the block-RAM union's tail on the XIP image | do not |
| `GNSS_RESEARCH_NOFIX_MS` | 0 (60000 on the XIP fallback) | with fewer than 4 satellites tracked and no fix this long after a hand-off, start a re-search. Off with the background search | 0 to disable on XIP |
| `GNSS_RESEARCH_2D_MS` | 0 (900000 on the XIP fallback) | with only a height-aided fix and fewer than 4 tracked, search again this often; a search that finds nothing new doubles the wait. Off with the background search | longer if risers are rare |
| `GNSS_RESEARCH_2D_MAX_MS` | `4 x GNSS_RESEARCH_2D_MS` (0 on SDRAM, 1 h on XIP) | the longest that wait grows to | leave |

## What each image gets

| Option | Carrier SDRAM (primary, and the test-point UART image) | Carrier XIP fallback, 5 channels | Harness (host model, tests) |
|---|---|---|---|
| `GNSS_HARNESS` | 0 | 0 | 1 |
| `GNSS_ENGINE` | 1 (primary, `ENGINE=mcu`); 0 (test-point UART image) | 0 | 0 |
| `GNSS_TRACK_MAX` (default) | 8 (primary, `ENGINE=mcu`); 6 (test-point UART image) | 5 | 6 |
| most channels allowed | 8 | 7 | 7 |
| `GNSS_ACQ_SNAPSHOTS` | 2 | 2 | 2 |
| `GNSS_BG_SEARCH` | 1 | 0 | 0 |
| `GNSS_REHANDOFF` | 0 | 1 | 0 |
| `GNSS_NAV_CACHE` | 1 | 1 | 0 |
| `GNSS_RESEARCH_NOFIX_MS` | 0 | 60000 | 0 |
| `GNSS_RESEARCH_2D_MS` | 0 | 900000 | 0 |

These values come from compiling `gnss_cfg.h` with the images' defines. The host model reproduces the SDRAM image's options with `HostHarness(..., live=True, defines={"GNSS_CODE_IN_SDRAM": 1})` ([host model](../../firmware/gnss/host/README.md)).

## Fixed constants

Not overridable, but they shape behaviour: sample rate 19.2 MHz; search bins 500 Hz (hand-off verification 250 Hz); channel `LOAD` margin 2 ms (38,400 samples), retry 4 ms; a fit block needs 900 dumps; the fix waits at most 20 ms for the last block; the receiver clock is steered when its bias passes 1 ms; the PPS pulse is 100 ms wide and an edge is not armed closer than 20 ms to now; the epoch is aligned 1 ms after the UTC second; the TX ring is 1,024 B and the RX ring 256 B; a debug line is queued only while 384 B stay free; the nav cache keeps an ephemeris 30 min; a saved channel state is used for up to 100 s; the clock filter is valid after 3 accepted solutions, restarts after 8 refusals in a row, and is "valid" only while its predicted error is under 100 us (all in [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h) and [timing.h](../../firmware/gnss/timing.h)). With `ENGINE=mcu` the STM32's engine has 1.5 s to answer each message of an epoch, and the messages wait for the link in a 2 KiB queue ([fix.c](../../firmware/gnss/fix.c)).

## Next

* [Build and install](build.md)
* [Receiver flow](receiver-flow.md) and [timing](timing.md) for what the options do
* [Registers](registers.md) for the settings you can change while it runs

Source of truth: [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h), [timing.h](../../firmware/gnss/timing.h), [Makefile](../../firmware/gnss/Makefile). `tests/test_docs.py` checks that every `#ifndef GNSS_` option is named on this page.
