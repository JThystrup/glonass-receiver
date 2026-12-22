# FPGA blocks: the front end

What each block between the RF module and the correlator does, why it exists, its interface and its status:
the MAX2769B configuration, the clock monitor, the sample hub and the capture engine.

> **Note:** The statuses below say what the first carrier board has shown, with the step of the [carrier bring-up](../CARRIER_BRINGUP.md)
> that records it. A testbench result stays **Simulation only** even where the board works. [Status](../STATUS.md) has the overview.

All blocks are Wishbone or CSR peripherals of the LiteX SoC. Their registers are in the [memory map](memory-map.md);
the Python wrappers are in [glonass.py](../../gateware/litex/cores/glonass.py). The other blocks are on
[processing blocks](blocks-processing.md) and [host and memory](blocks-host-memory.md).

## All blocks and their status

| Block | RTL | Clock | Status |
|---|---|---|---|
| [MAX2769B configuration](#max2769b-configuration) | `max2769b_spi.v` (carrier: inside `max2769b_wdog.v`) | sys (carrier: the gated OSCG) | **Verified on hardware** with the master on sys: the chip takes the eight words and its PLL locks (step 7). On the oscillator, with the CLKOUT watchdog: **Simulation only** (`tb_max2769b_spi`, `tb_max2769b_wdog`), **Not yet tested** on the board |
| [Clock monitor](#clock-monitor) | `clk_counter.v` | sys, CLKOUT, clk96 | **Verified on hardware**: reports CLKOUT, the PLL's lock, clk96, PLL_LD and ANTFLAG (step 7). Its testbench (`tb_adc_capture`): **Simulation only** |
| [Sample hub](#sample-hub) | `sample_hub.v` | CLKOUT, sys | **Verified on hardware**: its live stream feeds the correlator, which tracks real satellites (step 8). Sample-exact counting (`tb_sample_hub`, `tb_corr_wb_async`): **Simulation only** |
| [Capture](#capture) | `capture_stream.v` | CLKOUT, sys | **Simulation only** (`tb_capture_stream`, `tb_sample_hub`). On the first board the search finds satellites in its captures (step 8), but no capture has been read back and checked there: **Not yet tested** |
| [Correlator bank](blocks-processing.md#correlator-bank) | `corr_wb.v`, `corr_top.v`, `corr_engine.v` | sys, clk96 | **Verified on hardware**: tracks real satellites (step 8). Bit-exactness against the Python model: **Simulation only** |
| [Virtual front end](blocks-processing.md#virtual-front-end) | `vfe_wb.v`, `sim_frontend.v` | sys | **Simulation only**: bit-exact against the Python model. **Not yet tested** on the board |
| [PPS generator](blocks-processing.md#pps-generator) | `pps_gen.v` | sys, CLKOUT | **Simulation only** (`tb_pps_gen`, `tb_pps_chain`). The pin has never been measured: **Not yet tested** |
| [STM32 link](blocks-host-memory.md#stm32-link) | `cores/mculink.py` | sys | **Verified on hardware**: both channels run with clean counters (steps 7, 9 and 10). Agreement with the reference model: **Simulation only** |
| [SDRAM](blocks-host-memory.md#sdram) | `cores/sdram.py` | sys | **Verified on hardware**: the memory test passes at the default clock phase and the firmware runs from it (step 8). The phase-sweep images: **Not yet tested** |
| [CPU and SPI flash](blocks-host-memory.md#cpu-and-spi-flash) | VexRiscv, litespi | sys | **Verified on hardware**: boots from the flash into the receiver (step 8). Executing in place from the flash (the XIP image): **Simulation only** |
| [UART](blocks-host-memory.md#uart) | LiteX UART | sys | **Simulation only**; **Not yet tested** on a board: no USB-serial adapter has been connected to the test points |

## MAX2769B configuration

**What.** At start-up `max2769b_spi.v` writes the RF chip's eight registers over its 3-wire
bus, in the order CONF1, CONF2, PLLCONF, DIV, FDIV, CONF3, STRM, CLK. The test registers are never written.

**Why.** The chip's registers are volatile and it starts from its power-on defaults, which can leave it receiving nothing, or
only half of the signal. The values the receiver needs come from `glonass/max2769b.py`; `gateware/tools/gen_max2769b_rom.py`
turns them into the generated `max2769b_regs.vh`, and a test fails if the two differ by a byte.

**How it works.** Each register goes out as a 32-bit frame (28 data bits, then the 4-bit address, most significant bit first)
with the chip select low for exactly 32 clock rising edges. The clock idles low and the data changes on the falling edge. With
the master on `sys` the clock runs at 1 MHz (`sys / 48`) and the whole sequence takes about 300 microseconds; the carrier's
default build clocks the same master from the FPGA's oscillator instead ([below](#the-carrier-the-master-on-the-fpgas-own-oscillator-with-a-clkout-watchdog)).

| | |
|---|---|
| Starts | with the master on `sys`: 10 ms after the PLL first locks (the module's CLKOUT starts from its power-up defaults, so no write is needed before that), once; and on every write to `max2769b_control` (bit 0 `start`, a pulse) |
| `max2769b_status` | bit 0 `busy`, bit 1 `done` (stays set until the next sequence) |
| `max2769b_writes_done` | frames completed since configuration: 8 per sequence |
| `max2769b_conf1` to `max2769b_fdiv` | the first five words **as programmed in the gateware** |

> **Warning:** The five word registers are constants from the ROM. The bus to the chip is write-only, so nothing reads the
> chip's real registers back. A chip that resets in a supply or clock glitch loses its settings, and these registers
> still read as if nothing happened.

The reset is power-on only: a CPU soft reset (`REBOOT`, the BIOS `reboot`) neither cuts a frame short nor sends the words
again. To send them again, the firmware writes `max2769b_control`. On this board a clock loss resets the CPU, so in practice it does so when the stream
fault counters move, and when no navigation string has passed its Hamming check for 5 minutes (`GNSS_FE_RESEND_NOSIG_MS`;
on the carrier every second time with a CHIPEN cycle first, `GNSS_FE_CHIPEN_EVERY`, below);
see [configuration](../firmware/configuration.md). The gateware side (start, restart while busy, timing against the datasheet) is checked
by `tb_max2769b_spi` (**Simulation only**).

**Verified on hardware** on the first board, with the master on `sys`
([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)): after the automatic sequence
`max2769b_writes_done` read 8 with `done` set, and 16 after a write to `max2769b_control`; the chip's PLL_LD pin went from low to high
and its four data pins started to toggle. A re-send does not cure everything: in the one episode in which the chip put out tones
instead of noise, 41 re-sends did not clear that state, and a power cycle did.

### The carrier: the master on the FPGA's own oscillator, with a CLKOUT watchdog

On the carrier every clock, the STM32's included, is made from the RF module's CLKOUT, so a master on `sys` stops with
everything else when a power-up leaves the MAX2769B without CLKOUT. That happens: after a host-side power-off that leaves
5 V on the cable and back-feeds +3V3_DIG (a USB suspend, a host reboot) the first board came back from only about 1 power-up
in 3, and it has happened with a breakout board on J6 too. Carrier builds therefore wrap the same `max2769b_spi.v` in
`max2769b_wdog.v` and clock it from the ECP5's on-chip oscillator (OSCG, 310 MHz / 128 = 2.42 MHz, +-15 %) through a DCCA
clock gate. `soc.py --no-clkout-wdog` leaves the watchdog out and builds the master on `sys`, which is what the first board
has run so far.

| | |
|---|---|
| Power-up sequence | the eight frames once CLKOUT has been present for 2^15 oscillator cycles (13.5 ms), instead of 10 ms after the PLL's first lock |
| CLKOUT lost | no edge of CLKOUT / 256 for 2^20 cycles (0.43 s), at power-up or later |
| Attempts | odd attempts send the eight frames; even attempts first send CONF1 with CHIPEN = 0 (the chip off except its serial bus), wait 13.5 ms, then the eight frames. The MAX2769B has no reset command, and SHDN / IDLE are tied high on the module: CHIPEN is the only off/on switch the datasheet offers |
| Back-off | attempt n waits 2^(18 + min(n-1, 5)) cycles for CLKOUT: 0.11, 0.22, 0.43, 0.87, 1.7, then every 3.5 s, for ever |
| Recovered | CLKOUT present for 6.8 ms within the wait: one more plain sequence, now with the reference running |
| `max2769b_wdog_events` | bits 15:0 attempts, bits 31:16 recoveries, since configuration |
| `max2769b_wdog_status` | bits 7:0 attempts the last recovery needed (odd: re-writing the registers was enough; even: it took the CHIPEN cycle), bits 15:8 the current attempt, bit 16 configuration written, bit 17 CLKOUT present (the watchdog's last view) |
| Firmware CHIPEN cycle | `max2769b_control` bit 1 (a pulse): CONF1 with CHIPEN = 0, 13.5 ms off, the eight frames, and the eight frames again once CLKOUT has been back for 6.8 ms. It is for a front end that keeps CLKOUT but puts out tones instead of noise, which plain re-sends did not clear on the first board. CLKOUT stops meanwhile, so the CPU is reset and boots again, and the STM32 runs on HSI16 for about 15 ms. `busy` covers it; a second request while one is outstanding is ignored; taken only while no outage is being handled. The firmware's no-signal rule uses it ([receiver flow](../firmware/receiver-flow.md)) |
| `max2769b_wdog_cycles` | bits 15:0 CHIPEN cycles started by the firmware, since configuration (the reset the cycle causes does not clear it) |
| Bit time | 1.65 us (SCLK 605 kHz; at most 700 kHz at the fastest oscillator); a sequence takes about 0.45 ms |
| DS1 | taken by the watchdog during an outage: one ~60 ms flash per attempt. The counters are cleared by the next FPGA configuration (a J1 replug); the flashes are what a board that does not recover shows |

`max2769b_control`, `max2769b_status`, `max2769b_writes_done` and the word registers keep their meaning and their
addresses; `writes_done` stays a multiple of 8 (the CHIPEN frame is not counted). The block has no soft reset at all.

FW-9: a 2.42 MHz clock puts lines all through the band. The gate is open only while the sys PLL has no lock or the block
has work (a lost CLKOUT, a re-send): while the receiver runs, the gated clock and every register on it stand still.
`gateware/build.py` accepts the two oscillator nets on board `carrier` only, and only with a DCCA whose CE is driven.
The gate opens on a later loss of CLKOUT only if the PLL's LOCK falls with it, which the reset scheme of the CRG already
assumes. Checked by `tb_max2769b_wdog` (seven scenarios, side by side): **Simulation only**. No image with the watchdog has
been installed on the first board, so it is **Not yet tested** there: whether a register re-send or a CHIPEN cycle revives a
MAX2769B that came up without CLKOUT is the open question.

## Clock monitor

**What.** Two frequency counters and a few status bits that answer "is the RF module alive?".

**How.** `clk_counter.v` counts rising edges of the clock it measures during a gate of exactly 1 s of `sys` (48,000,000
cycles) and reports the count as hertz. It is present if the count is above 1 MHz. One counter watches CLKOUT, the other `clk96`.

| Register | Content |
|---|---|
| `clkmon_status` | bit 0 `clkout_present`, 1 `pll96_locked` (the PLL's lock), 2 `clk96_present`, 3 `pll_ld`, 4 `antflag` |
| `clkmon_clkout_freq`, `clkmon_clk96_freq` | edges per 1 s gate; 0 when absent |
| `clkmon_uptime` | seconds since reset |

`pll_ld` and `antflag` are the RF chip's own pins, passed through two flip-flops: its PLL lock, and its antenna flag, which is high while an
antenna draws more than 1.1 mA of bias current.

> **Note:** The gate is timed by `sys`, which the carrier makes from CLKOUT. The reading is therefore always exactly 19.2 MHz and
> 96 MHz once the PLL is locked: it says "present", not "accurate" ([clocks](clocks.md)).

**Status.** **Verified on hardware** on the first board: with the configuration written and an active antenna connected, `clkmon_status` read `0x1F`
(all five bits set) and the counters 19,200,000 and 96,000,000 ([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)).

## Sample hub

**What.** The one place where samples enter the receiver, and the home of the one 48-bit sample counter.

**Why.** Three consumers need to agree on what "sample number n" means: the correlator, the capture engine and the PPS
generator. Giving all three the same stream and the same counter makes their indexes equal by construction.
`corr_top`'s own counter `g` counts the same events, so `g` equals the hub index for every sample as long as the correlator was
reset by the same `clear` and enabled before the first sample flowed.

**Sources** (`samplehub_control.source`, change it only while `run` = 0):

| Source | What | Pacing |
|---|---|---|
| 0 live ADC | the four ADC pins, registered on the falling edge of CLKOUT, through a 16-word asynchronous FIFO into `sys` | CLKOUT, 19.2 MSPS |
| 1 virtual front end | [simulated satellites](blocks-processing.md) | 2 of every 5 sys cycles: exactly 19.2 MSPS |
| 2 pattern | sample k = k mod 16 | the same 2-of-5 pacer |
| 3 zero | all zero | the same |

> **Note:** The live source is *conjugated*: the hub flips the sign bit of Q (`LIVE_Q_INVERT = 1`). On an earlier development board, with real
> satellites, the MAX2769B's stream was spectrally mirrored against the software convention (channel k appeared at -k), and the receiver's software
> assumes the convention. The first carrier board has only run with the correction on, and it tracks satellites and decodes their data that way
> ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)); the stream's sense has not been checked separately there (**Not yet tested**).
> The virtual front end, the pattern, the zero source and the raw capture source 0 are not changed.
> Raw captures from source 0 may therefore be mirrored: tools that read them have a `--conventions mirror` option.

| Register | Content |
|---|---|
| `samplehub_control` | bit 0 `run`; bits 2:1 `source`; bit 3 `clear` (pulse: count to 0, correlator reset, FIFO flushed); bit 4 `snapshot` (pulse). Write the whole word |
| `samplehub_status` | bit 0 `vfe_irq`, 1 `corr_irq`, 2 `corr_dead`, 3 `corr_clk_ok`, 4 `clkout_present` |
| `samplehub_count_lo`, `_hi` | the counter at the last `snapshot` (hi: bits 47:32) |
| `samplehub_live_drops` | live samples lost at the CLKOUT-to-sys FIFO; must stay 0 |

> **Warning:** Never clear the correlator's `CTRL.EN` while the hub runs. Samples offered while `EN` = 0 are counted by the hub
> but not by `g`, and the two indexes are wrong from then on. Stop the hub (`run` = 0) first. The start-up order is in
> [glonass_map.md](../../gateware/litex/glonass_map.md) section 7.

**Status.** **Verified on hardware** on the first board for the live source: the correlator tracks real satellites on the hub's stream
([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)), and no sample was lost at either clock crossing in a 16-hour run
([clocks](clocks.md#crossing-from-one-clock-to-another)). That the hub's count equals the correlator's `g` sample for sample is **Simulation only**
(`tb_sample_hub`, `tb_pps_chain`). Sources 1 to 3 are **Not yet tested** on the board.

## Capture

**What.** Stores a short burst of samples in memory, so the firmware can search for satellites in them.

**Why.** Searching means trying many code delays and Doppler shifts against the same stretch of signal. The correlator tracks
satellites that are already known; for finding new ones the firmware works on a stored burst of a few milliseconds.

**How.** Four bits per sample, two samples per byte (bits 3:0 hold sample n, bits 7:4 sample n+1), packed into 16-bit words
of four samples. `capture_stream.v` takes its samples from one of four sources (`capture_control.source`):
0 the raw ADC pins, 1 the test pattern, 2 zero, 3 the hub's stream. Source 3 is what the receiver uses: it records the hub index of the
first stored sample in `capture_start_sample_lo` and `_hi`, so the firmware knows exactly which absolute samples are in the buffer.

| | |
|---|---|
| Buffer, SDRAM images (the primary image) | 28 MiB at `0x4040_0000`, written through LiteDRAM's DMA behind the 8 KiB L2 cache: 58,720,256 samples, 3.06 s |
| Buffer, XIP image | 32 KiB of block RAM at `0x4040_0000`, read-only for the CPU: 65,536 samples, 3.41 ms. Later samples of a longer capture are counted and checked, then discarded |
| Length | any number of samples up to the buffer's end; the engine rounds it up to a multiple of 4 |
| Check without reading memory | `capture_checksum` (sum of all words), `capture_first`, `capture_stream_errors` (pattern breaks) |
| Loss | `capture_drops`, and `capture_status` bit 6 `lossy`; a lossy capture still finishes |

> **Note:** The CPU must flush its caches before it reads a new capture (the data cache, and in the SDRAM images the L2 cache): the buffer is cached.

**Status.** **Simulation only** (`tb_capture_stream`, `tb_sample_hub`, and `gateware/litex/sim_capture_rtl.py` for the engine around it). On the
first board the receiver's satellite search works on source-3 captures in the SDRAM buffer and finds the satellites it then tracks
([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)), so the path runs there. No capture has been read back and compared
with a known pattern on the board, and sources 0 to 2 have not been used there: **Not yet tested**.

## Source of truth

`gateware/rtl/{max2769b_spi,max2769b_wdog,clk_counter,sample_hub,capture_stream}.v`, `gateware/litex/cores/glonass.py`,
`gateware/litex/glonass_map.md`, `gateware/litex/memmap.py`, `firmware/gnss/gnss_cfg.h`, `firmware/gnss/acqmgr.c` (the search's use of the
capture), `docs/CARRIER_BRINGUP.md`, and the `csr.csv` of the build `carrier_live48_sdram_mcu`.

## Next

* [Processing blocks](blocks-processing.md): what consumes the samples.
* [Memory map](memory-map.md): the registers above, with addresses.
* [Clocks](clocks.md): the clock each block runs on.
