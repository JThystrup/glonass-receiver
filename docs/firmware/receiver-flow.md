# Receiver flow: the life of a fix

This page follows one fix through the carrier's primary image, from power-up to the first NMEA line: the receiver firmware on the FPGA's CPU finds and measures the satellites, and the position engine on the STM32 turns the measurements into a position. Then it shows how the main loop and the interrupts share the FPGA's CPU, how the background search works, and what the receiver does when something goes wrong.

![The life of a fix](../img/firmware-life-of-a-fix.svg)

> **Note:** **Verified on hardware** on the first board: the ten steps below run there, from the boot to position fixes and time-only solutions ([carrier bring-up](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first), steps 8 to 10, and [Status](../STATUS.md)). The example lines on this page are **Simulation only**: they come from the host model running the live build with the SDRAM image's options (the code in SDRAM, background search on) and playing the Wettzell, Germany test scenario ([host model](../../firmware/gnss/host/README.md)). The [status section](#status) at the end sorts the rest. The images and their options: [build](build.md), [configuration](configuration.md).

## The life of a fix

**1. Boot.** The carrier has no oscillator: the FPGA's clocks, the CPU's included, are made from the RF module's `CLKOUT` ([carrier board](../hardware/carrier.md)). The BIOS in the flash tests the SDRAM, checks the firmware image, copies it to SDRAM and jumps to it. `crt0` copies the interrupt code and the variables into block RAM, `main` checks that the SoC it finds is the one the firmware was built for (otherwise it hands control back to the BIOS), and `hal_init` starts the 1 kHz timer; there is no baud switch, because the STM32 link has no baud rate. The firmware then waits in mode BOOT until the PLL has locked and the 96 MHz clock runs, because the correlator does not answer without it; after 5 s without the clocks the mode becomes FAULT and the check is repeated every second. It also reads back the five MAX2769B configuration words and compares them with its design values (registers `0x08` to `0x0C`). Register `0x4F` BOOT_FLAGS records each check; on the first board it reads `0x79`, every check passed. The STM32 starts when the FPGA gives it its clock. Its position engine then announces itself on the link (register `0x73` ENGINE, bit 0), and the receiver firmware answers with the settings the engine keeps.

**2. Stream start.** `start_stream` stops the sample hub, clears it, resets the correlator, and starts both together, so the hub's 48-bit sample counter and the correlator's counter both count from sample 0. Everything later is timed in that counter (19.2 million samples per second). TTFF (register `0x4B`) counts from here. A 2 s sample-clock check against the 48 MHz tick starts 0.5 s later: its result is in register `0x51` SAMPLE_RATE_HZ.

**3. Search (mode ACQ).** GLONASS satellites share one code and are told apart by frequency: 14 channel numbers, k = -7 to +6 (two satellites on opposite sides of the Earth share a number, so one k is never two visible satellites). For each k the firmware takes snapshots of the sample stream (2 snapshots of 3 ms, captured into SDRAM), shifts them onto a common time grid and tries 33 Doppler bins from -8 kHz to +8 kHz in 500 Hz steps. It does **one bin per main-loop pass**, so the serial protocol stays alive. How long the whole sweep takes on the carrier has not been measured. A result is a candidate when the peak stands out of the noise (a peak-to-mean test); candidates are ordered strongest first. The strongest ones, as many as the image tracks (8 on the primary image), are searched again on fresh snapshots right before the hand-off, over 3 narrow bins, because an old result's Doppler error would pull the code phase off by the time it is used. Each search result is printed as `$PGLNS,A` (see [NMEA](nmea.md)) and register `0x50` ACQ_CAND shows which k had a candidate. The first lines of a run:

```
$PGLNS,A,44,-7,3,-1721,1AC0B8F,4B00,5165,428*5A
$PGLNS,A,89,-6,0,-2000,1E579CA,D7A00,903,340*5C
```

The first is a detection on k = -7 at -1721 Hz with an estimated C/N0 of 42.8 dB-Hz; the second found nothing on k = -6 (C/N0 34.0, the noise floor).

**4. Hand-off.** `rx_begin` sets up the tracking state in block RAM (on the XIP fallback the search's scratch used the same memory until now), and `rx_manage` gives each free correlator channel a candidate: Doppler, code phase, and a start sample about 2 ms (38,400 samples) after the counter read right before the `LOAD` strobe. If the strobe is found late it is redone once with 4 ms; each late load sets health bit 11. A result older than 10 s is not used. If the receiver tracked that k within the last 30 minutes, the ephemeris it decoded then is restored at once (the *nav cache*, kept in SDRAM).

**5. Tracking (mode TRACK).** Every millisecond each channel delivers one record. The 1 kHz tick reads them, runs the carrier loop (PLL with FLL assist) and the code loop (DLL), and commits new NCO words, which take effect two records later. A channel goes HANDOFF, PULLIN (wide loops, 3 s timeout), TRACKING. A lock test on the code (a continuous-wave interferer fools the carrier loop but not the code) can still give a channel up. Register `0x41` TRACKED counts channels in TRACKING. While fewer than `GNSS_TRACK_MAX` channels are active, the **background search** keeps looking for more satellites (below).

**6. Navigation data.** Each channel finds its symbol timing and the time marks and hands 100-bit strings to the main loop: one string per 2 s, 15 per 30 s frame. The main loop checks the Hamming code, collects strings 1 to 4 of a frame into an ephemeris (satellite orbit), reads the date (strings 4 and 5) and the UTC offset (string 5), and uses the time of string 1 to *anchor* the channel: it now knows the satellite's own time at a given sample. Allow up to 30 s after hand-off for the first ephemeris. Each new ephemeris also goes to the STM32, which needs it to solve: that message is never dropped, and it arrives before the next epoch's measurements. In `$PGLNS,C`, the flags `E`, `A` and `S` appear as ephemeris, anchor and satellite slot become known:

```
$PGLNS,C,0,-7T45,+2T43,+1T41,+0T42,+3T41*57
$PGLNS,C,0,-7T46A,+2T43A,+1T42A,+0T44A,+3T41A*10
$PGLNS,C,0,-7T46EAS,+2T43EAS,+1T43EAS,+0T43EAS,+3T40EAS*01
```

**7. Measurements.** At every whole second of the sample counter (`fix_step`) the receiver firmware waits until each tracking channel has closed its 1 s block (or 20 ms have passed), then fits a straight line of satellite transmit time against sample index and reads it at the epoch. That gives one *measurement* per satellite that has an ephemeris and an anchor: its transmit time at the epoch sample, with the mean Doppler and the C/N0. The set goes to the STM32 as one message on the link's engine channel ([MCU_LINK.md](../MCU_LINK.md) "Two channels"). The main loop does not wait for the answer: it goes on with the search, the strings and the protocol.

**8. Position, on the STM32.** The position engine first runs the *snapshot solver*, which uses this epoch's measurements alone. With 4 satellites it solves for position and receiver clock (a *PVT* solution). With 3 satellites it needs a held height (the last good 3D fix, or register `0x59`) and gives a height-aided "2D" fix. It also holds the height when 4 or more satellites give a geometry too weak for a 3D fix (a PDOP over 8, as when they all sit on one side of the sky). A plausibility gate refuses a solution whose clock bias is over 0.5 s or that jumps further than 2 km plus 100 m/s from the last accepted fix. The first fix in the example:

```
$GNGGA,181008.20,4908.652540,N,01252.732326,E,1,06,1.3,628.3,M,45.4,M,,*7E
$GNGSA,A,3,74,84,65,75,83,72,,,,,,,3.1,1.3,2.8*26
```

Then the *navigation filter*, a Kalman filter, takes over. It starts from an accepted snapshot fix, carries position, velocity and clock from epoch to epoch, and takes each satellite's pseudorange and Doppler one at a time. So it keeps a fix with one or two satellites, and coasts for up to 30 s with none (GGA quality 6). From its second epoch on, the position in the sentences is the filter's. Register `0x75` NAV_MODEL picks its motion model: static by default, walking, vehicle, or 0 for the snapshot fixes alone. In the host model run together with the STM32's engine (the same scenario, [engine_host.py](../../firmware/stm32/host/engine_host.py) `cosim`) the filter's debug line shows it start on that first fix, then take 6 pseudoranges and 6 Doppler values a second later and refuse none, while its horizontal 1-sigma falls from 43.5 m to 27.2 m:

```
$PGLNS,K,10002,1,1,6,0,0,435,308,0,0,0,0*2D
$PGLNS,K,11002,1,1,6,6,0,272,222,6,0,0,0*20
$GNGGA,181009.20,4908.651940,N,01252.730610,E,1,06,1.3,629.0,M,45.4,M,,*70
```

**9. Time, back on the FPGA.** The engine sends the epoch's time measurement back: the GLONASS time of the epoch sample from the snapshot solution, or from a *time-only solution* at a held position when there is no fix, which works with one satellite ([timing](timing.md)). UTC is GLONASS time minus 3 h plus a small correction from string 5. The receiver firmware's clock filter takes the measurement or refuses it, and answers with its verdict and the epoch's UTC label. Once the filter is valid the NMEA time labels come from it, and the PPS output can be driven. The snapshot solutions feed the clock filter, not the navigation filter's positions: they are independent from one epoch to the next.

**10. Output.** The engine finishes the epoch's record with that UTC label and writes the position sentences (ZDA, GGA, RMC, GSA, GSV, VTG) into a 2 KiB queue on the STM32. Its summary goes back to the receiver firmware, whose registers show it (`0x42` FIXES, `0x4C` LAT_E7 and the others).

The receiver firmware's `nmea_out_epoch` writes its own lines, `$PGLNS,T`, `S` and `C`, into a 1,024-byte ring; each millisecond the tick moves bytes from it into the serial port's 64-byte FIFO, which on the primary image is the SPI link to the STM32 ([STM32 firmware](stm32.md)). A frame answering a register read is queued between two sentences, never inside one. A message that does not fit the ring is dropped whole and sets health bit 7. The STM32 puts both streams on the USB port, and lets a position sentence in only between two whole lines or frames of the other stream, so nothing is ever cut. The order of the two groups within a second can vary. While no program has the USB port open, the STM32 drops both streams.

**On the fallback images** (`ENGINE=local`) steps 8 to 10 happen inside the receiver firmware's main loop: the same snapshot solver, no navigation filter, and every sentence goes into the one ring. Their port is a UART at 115,200 baud, and a full epoch takes about 45 ms to leave.

## Searching while tracking

The carrier's SDRAM image does not stop its channels to look for satellites. After the cold search it runs a **background search** (`GNSS_BG_SEARCH`):

* In every main-loop pass in mode TRACK, while fewer than `GNSS_TRACK_MAX` channels are active, it runs **one bounded step**: a capture, a decimation, or one Doppler bin of one 1 ms block. The step starts only if it will end at least 5 ms before the next fix epoch, judged by the longest time that kind of step took recently, so the 1 Hz fix and the 1 kHz tick never wait for it.
* It searches the k that have no active channel, the oldest-searched first, over 4 snapshots (12 ms) per k, a little more sensitive than the cold search. A detection on a k whose Doppler mirrors that of a tracked satellite on -k, with the same code phase, is that satellite's *zero-IF image* and is dropped.
* A detection is checked on fresh snapshots and handed to a free channel exactly like a cold-search candidate. **No channel is ever dropped for a search**, so there is nothing to hand back afterwards (`GNSS_REHANDOFF` is off), and the two re-search rules are off.
* Its scratch and the nav cache live in SDRAM (`.sdram_bss`). Its CPU time is not in `CPU_PERMILLE`: read it in `BG_CPU_PERMILLE` (`0x6F`).

In the host model, with slot 8 (k = +6) hidden until 12 s and the other five tracked, the search finds it (`det` 35 = 1 + 2 + 32: both detection rules, from the background search), verifies it (39 adds the verification flag), and a sixth channel starts; no channel stops, and the fix continues on 5 satellites meanwhile:

```
$PGLNS,A,15947,+6,35,-4795,17BAB4B,11C58300,2039,384*57
$PGLNS,A,16015,+6,39,-4753,17AF129,12408F00,2219,388*5E
$PGLNS,H,16016,5,+6,1254C600,12543000,378,D6781D00,2CEFC6C4,12408F00*5D
$PGLNS,S,16,F,0,0,5,5,0,-*65
$PGLNS,S,17,F,0,0,6,5,0,-*67
$PGLNS,C,5,+6T40,-,-,-,-*51
```

The new satellite joins the fix (`used` 6) once its ephemeris and anchor are in. At the end of that run register `0x70` BG_SEARCH reads `0x0024010D`: the search was on k = +6 (`0x0D` = k + 7), handed on 1 detection and finished 36 k searches; `0x6C` CH_DROPS reads 0.

## Modes

![Receiver modes](../img/firmware-modes.svg)

Register `0x40` MODE and the mode letter of `$PGLNS,S` show the mode: BOOT `B` (0), ACQ `A` (1), TRACK `T` or `F` when there is a fix (2), STOPPED `X` (3, harness only), FAULT `E` (4). NMEA epochs go out every second of sample time in ACQ and TRACK, with no-fix sentences until a fix. In the other modes only `$PGLNS,S` goes out, once a second.

## Main loop and interrupts

| | Runs from | Does |
|---|---|---|
| **1 kHz tick** (`gnss_isr_tick`) | block RAM | correlator service for all channels, measurement blocks, TX drain, LED every 10 ms, CPU load every second |
| **UART receive interrupt** | block RAM | moves bytes into a ring; matches the PARK frame and parks the CPU at once |
| **Main loop** (`gnss_poll`) | SDRAM | protocol frames, clock and front-end watches, PPS scheduler, one search step or the channel manager and the background search step, strings, the 1 Hz epoch (the measurements, the messages to and from the engine, the clock filter), the `$PGLNS` lines |

This table is about the FPGA's CPU. One trap handler calls the interrupt parts in order and nothing nests. A main-loop pass is not short: a search step takes tens of milliseconds. On the primary image the epoch costs this CPU little, because the STM32 solves: the model gives 20 ms for the measurements of 8 satellites and 4 ms for the rest, and on the first board, with the antenna by a window, the epoch took under 1 ms. On the fallback images the solver runs in this loop and an epoch takes a few hundred milliseconds (the model gives 0.2 s at 6 channels, 0.4 s at 8 from SDRAM). The tick keeps tracking and the serial port going meanwhile, but **a register read is answered only between passes**: wait up to 3 s for a reply. If the tick itself takes more than 1 ms the main loop is starved: no fixes and no replies. That is why 8 channels is the limit ([configuration](configuration.md)).

## When something goes wrong

| Situation | The receiver does |
|---|---|
| A channel loses lock, or delivers nothing for 1 s | restarts it once from its last loop state (only if it had reached TRACKING and was not given up by the code-lock test), otherwise gives it the next candidate, which may be one the background search found |
| No channel in TRACKING for 15 s | a new cold search of all 14 k |
| Fewer than `GNSS_TRACK_MAX` channels active | the background search keeps looking; there is no stop-and-sweep on the SDRAM image |
| A satellite returns on a k seen in the last 30 min | its channel starts with the cached ephemeris |
| `CLKOUT` lost, or absent after a power-up | on this board the CPU's clock is made from `CLKOUT` too, so nothing runs without it: DS1 stays dark and there is no USB port. A loss while running stops everything, and the PLL's loss of lock resets the CPU, so the firmware boots again from the start when the clock returns. The gateware's CLKOUT watchdog is built to write the MAX2769B's configuration again until the clock is back. It is **Not yet tested** on the board, where the cure so far is to replug J1 ([troubleshooting](../troubleshooting.md)). The no-signal rule below is the firmware's own fallback |
| Stream fault counters move (registers `0x55` to `0x58`) | the time filter goes to state F until the stream restarts; the front-end configuration is sent again |
| 5 min without a navigation string that passes its check | the front-end configuration is sent again; every second time (`GNSS_FE_CHIPEN_EVERY`) the firmware asks for a cycle of the MAX2769B's CHIPEN instead, which on the carrier also restarts the FPGA's CPU |
| The STM32's engine does not answer an epoch within 1.5 s | the epoch ends without a fix and the clock filter holds over. Bits 8 to 15 of register `0x73` ENGINE count such epochs; the first board's 16-hour run had none |
| An implausible solution | refused, warm start dropped; after 60 refusals in a row the reference fix is forgotten |

**The XIP fallback** (`carrier_gnss_live48_t5`) has no background search. It uses re-search rules instead: with fewer than 4 satellites tracked and no fix for 60 s after a hand-off, or with only a height-aided fix and fewer than 4 tracked every 15 min (the wait doubles after a search that finds nothing, up to 1 h), it saves the tracked satellites' state, sweeps only the other k, and **hands the tracked ones back** from the saved state without a search, with their ephemerides. The sweep stops the channels for its duration.

**Front-end configuration resend.** The MAX2769B keeps its settings in volatile registers and the FPGA sends them once, after it is configured (a build with the CLKOUT watchdog sends them again while CLKOUT is absent). A CPU reset doesn't send them. On this board that makes the 5-minute no-signal rule the one that recovers from a chip reset that leaves CLKOUT running. If the chip resets in a supply or clock glitch the receiver would search noise until the next power-up. So the firmware sends the words again when the clocks return, when the stream fault counters move (at most once a second), and after `GNSS_FE_RESEND_NOSIG_MS` (5 min) without a valid navigation string. You can also trigger it with register `0x72` FE_WRITES and the value `0x46455253`, which counts 8 frames per sequence. Sending is harmless to a chip that kept its settings.

> **Warning:** Sending the words does not clear every bad state. Once, the first board powered up with CLKOUT running but the front end putting out CW tones: seven channels "tracked" at 50 to 100 dB-Hz, no string passed for 18 hours, and the rule sent the words 41 times without effect. A power cycle cleared it. If channels sit at 50 dB-Hz or more for minutes and none gets the `E` flag in `$PGLNS,C`, cycle the power.

So every second firing of the no-signal rule (`GNSS_FE_CHIPEN_EVERY` 2) asks the CLKOUT watchdog for a CHIPEN cycle instead: CONF1 with CHIPEN = 0 (the chip off except its serial bus), 13.5 ms off, then the words, and the words again once CLKOUT is back. The MAX2769B has no reset command and SHDN / IDLE are tied high on the module, so CHIPEN is the nearest lever there is. CHIPEN = 0 stops CLKOUT, so on the carrier the CPU is reset and boots again; that also restarts the firing count, so from a boot the rule sends plain words at 5 min and cycles CHIPEN at 10 min. Register `0x77` FE_CYCLES counts the cycles (the count survives the reset) and the rule's firings since boot; writing `0x43484950` to it cycles CHIPEN by hand. On a SoC built without the watchdog (`soc.py --no-clkout-wdog`) the rule sends the words instead. In the host model (case `fe_tones_chipen`, the rule shortened to 20 s, a front end that puts out tones until CHIPEN cycles) the plain send at 31.5 s leaves the tones, the cycle at 51.5 s ends them and the first fix follows 14.5 s later; with `GNSS_FE_CHIPEN_EVERY` 0 the receiver never recovers. The CLKOUT watchdog and the CHIPEN rule are not in the image the first board runs, so the cycle is **Not yet tested** on hardware; and whether it clears the real tone state is unknown, because that state has not been seen since and cannot be produced on demand.

In the host model with no RF clock, the receiver sits in BOOT and then FAULT; when the clock returns the registers read as below and a search starts. The carrier cannot show this, because its CPU has no clock then either:

```
$PGLNS,S,4,B,0,0,0,0,0,-*52
$PGLNS,S,5,E,0,0,0,0,0,-*54
```

| Register | Clock absent (6 s) | Clock back (3 s later) |
|---|---|---|
| `0x40` MODE | 4 (FAULT) | 1 (ACQ) |
| `0x4F` BOOT_FLAGS | `0x08` (the front end's words match) | `0x19` (+ correlator found, CLKOUT present) |
| `0x72` FE_WRITES | 8 (the FPGA's own sequence) | 16 (the firmware sent it again) |

## Status

* **Verified on hardware**, on the first board with the antenna indoors by a window:
  * the boot from the flash to NMEA, and the search, hand-off and tracking of real satellites at 38 to 49 dB-Hz with their ephemerides decoded ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first));
  * the position engine on the STM32: a four-hour shadow run compared 12,398 epochs, 1,959 of them position fixes, and found no difference ([Status](../STATUS.md)), and since then the engine has run alone ([step 10](../CARRIER_BRINGUP.md#10-the-position-engine-on-the-stm32));
  * in a 16-hour run without the navigation filter, 5,740 seconds with a position fix, all with a held height, and 24,712 with a time-only solution, with no health bit set and no epoch left unanswered by the engine ([Status](../STATUS.md));
  * the navigation filter: in a 64-hour run, a fix in 86 % of the seconds, most of them from one or two satellites;
  * the plain re-send of the front-end configuration, which has fired there.
* **Simulation only:** the example lines on this page; the CPU load and the epoch times from the model of the carrier's SoC; what the navigation filter gains over the snapshot solver, known only from a replay of logged measurements ([Status](../STATUS.md)); and the recovery cases, which the host model plays: a satellite that rises, a dropout bridged by the nav cache, the zero-IF image, lost clocks, stream faults and the tone state ([fault injection](../testing/fault-injection.md); catalogue cases `bg_rise`, `bg_dropout_cache`, `bg_image`, `fe_lost_clock_glitch`, `fe_lost_silent`, `fe_stream_fault`, `fe_tones_chipen` in [fault_catalogue.py](../../firmware/gnss/host/fault_catalogue.py)).
* **Not yet tested:** a fix under an open sky, a fix without a held height, the time to a first fix and the length of the search sweep; the two fallback images, and with them the re-search rules and the re-hand-off (those have run on real signals on an earlier development board); the CLKOUT watchdog and the CHIPEN cycle on hardware (so far only `tb_max2769b_wdog` and the host model); recovery from a real front-end glitch. The background search and the nav cache are part of the image that ran, but no record separates what they found from what the cold search found.

## Next

* [Configuration](configuration.md): the options behind the numbers above
* [NMEA output](nmea.md) and [registers](registers.md)
* [Timing](timing.md): the clock filter, PPS and time-only epochs
* [First fix](../getting-started/first-fix.md) and [troubleshooting](../troubleshooting.md)

Source of truth: [gnss.c](../../firmware/gnss/gnss.c), [rx.c](../../firmware/gnss/rx.c), [acqmgr.c](../../firmware/gnss/acqmgr.c), [fix.c](../../firmware/gnss/fix.c), [engine.c](../../firmware/lib/engine/engine.c), [nav_kf.c](../../firmware/lib/nav/nav_kf.c), [engine_port.c](../../firmware/stm32/src/engine_port.c), [main.c](../../firmware/stm32/src/main.c), [gnss_cfg.h](../../firmware/gnss/gnss_cfg.h), [hal_litex.c](../../firmware/gnss/hal_litex.c), [main_litex.c](../../firmware/gnss/main_litex.c), and host-model runs of the Wettzell scenario with the SDRAM image's options, one of them together with the STM32's engine.
