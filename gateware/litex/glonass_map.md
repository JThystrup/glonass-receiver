# GLONASS receiver SoC: memory, CSR, IRQ and clock map for the firmware

The firmware-facing contract of the receiver builds of `gateware/litex/soc.py` for the carrier board
(`--board carrier --target live`; `--target harness` adds the virtual front end). Everything here is generated
from, or checked against, the sources named in each section. **Build the firmware against the headers of the
build you load**: `<build>/software/include/generated/{csr.h, soc.h, mem.h, glonass_memmap.h, glonass_regs.h}`
(`glonass_regs.h` holds the correlator / VFE offsets below). Status: the first carrier board runs the receiver on
this map with the primary image (**Verified on hardware**: [CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md), steps 7 to 10). The
watchdog registers of `max2769b`, the `vfe` window, the PPS pin and the two other images are **Not yet tested** on the board;
the [block pages](../../docs/fpga/blocks.md) say what was seen of each block. The overview with diagrams is the
[FPGA section](../../docs/fpga/README.md); a shorter map is [memory-map.md](../../docs/fpga/memory-map.md).

| | `carrier_live48_sdram_mcu` (primary) | `carrier_live48_sdram` | `carrier_live48` (fallback) |
|---|---|---|---|
| command | `--board carrier --target live --main-ram sdram --host-link mcu_spi --xip-sram-size 0xC000` | the same without `--host-link` | `--board carrier --target live --xip-sram-size 0xC000` |
| host link (the `uart` page) | the STM32 SPI link (section 3) | the test-point UART (TP6 / TP7, 115200) | the test-point UART |
| code runs from | SDRAM: the BIOS copies the firmware there at boot | SDRAM | the SPI flash, in place |
| main RAM | 32 MiB SDRAM at `0x4000_0000` | the same | none |
| capture buffer | 28 MiB of SDRAM from `0x4040_0000` (DMA through LiteDRAM) | the same | 32 KiB of block RAM at `0x4040_0000`, read-only |
| correlator | 2 engines x 5 = **10 channels**, `clk96` from the carrier's PLL (its firmware tracks at most 8 at once) | the same (firmware default: 6 at once) | the same (firmware default: 6 at once) |
| PPS output | TP6 (ball D5) | none (TP6 is the UART's TX) | none |
| block RAM `sram` | 48 KiB | 48 KiB | 48 KiB |

A `--target harness` image (virtual front end with `N_CH` = 10 and `M` = 2 on `sys`, section 6) takes the same options. It still needs the RF module
fitted, because the module's CLKOUT is the board's only clock. Its SoC generates (the `vfe` region at `0x8200_1000` appears in `csr.csv`), but it has not been synthesised or timing-checked for this page.
Firmware start sequence as implemented: `firmware/gnss/gnss.c start_stream` (section 7).

## 1. Clock domains

| Domain | Frequency | Source | FW-9 (harmonics in 1592.4..1611.6 MHz) |
|---|---|---|---|
| clk_adc | 19.200 MHz | CLKOUT_19M2 from the RF module, ball A7 | 19.2 x 83 = 1593.6: the reference itself, allowlisted |
| sys | 48.000 MHz | the carrier's PLL, CLKOP = VCO 576 / 12 | x33 = 1584, x34 = 1632: clear |
| clk96 | 96.000 MHz | the same PLL, CLKOS = VCO 576 / 6, phase-related to sys | x16 = 1536, x17 = 1632: clear |
| sys_ps | 48.000 MHz | the same PLL, CLKOS2 = VCO 576 / 12 at `GLONASS_SDRAM_PHASE_DEG` (90); SDRAM images | clear |
| flash SCK | 24 MHz bursts | litespi, sys / 2 | x67 = 1608.0: 2.11 MHz above the occupied channels, allowlisted |
| MCU link SCK | 12 MHz bursts | `mcu_spi` images, sys / 4 | x133 = 1596.0, x134 = 1608.0: clear of the occupied channels |
| STM32 clock, ball A3 | 19.200 MHz | a copy of CLKOUT through an output register, no PLL | the reference itself |
| watchdog clock | about 2.42 MHz, gated | the ECP5's OSCG (310 MHz / 128) through a DCCA; the MAX2769B configuration master and CLKOUT watchdog (`max2769b_wdog.v`; not with `--no-clkout-wdog`) | lines all through the window: accepted on its two nets only, and the gate is shut while the receiver runs |

One EHXPLLL, `CarrierCRG` in `cores/crg.py`, from CLKOUT_19M2 (ball A7): VCO 576 = 19.2 x 30, CLKOS3 / 6 internal feedback. The board has no
oscillator: CLKOUT is the SoC's only clock, so without the RF module the CPU does not run (only the CLKOUT watchdog does, on the FPGA's own oscillator).
The PLL's `LOCK` is not sticky: a lost CLKOUT holds `sys` in reset, and the CPU boots again once the PLL has relocked. SW1 resets the PLL and the CPU; the
soft reset (`ctrl_reset`, the BIOS `reboot`, the firmware's REBOOT) resets the `sys` domain only and leaves the PLL running (**Verified on hardware**: the
first board comes back from both). `clkmon` counts CLKOUT and `clk96` against `sys`, which is made from CLKOUT, so it reads
19.2 / 96 MHz exactly once locked (soc.h `GLONASS_CLKMON_SELF_REFERENCED`); `clkmon_status` b1 is this PLL's lock. A `--xip-flash-36mhz` XIP image reads the
flash at 36 MHz from a 72 MHz CLKOS2 (opt-in, **Not yet tested** on a board). Flash map: BIOS `0x0C0000`, firmware `0x0D0000`, scenario `0x110000` of the 2 MiB W25Q16RV
(`glonass/boards.py`).

**SDRAM images** (`--main-ram sdram`, `cores/sdram.py`): main RAM `0x4000_0000` - `0x41FF_FFFF` (W9825G6KB, LiteDRAM at sys, CAS latency 2, SDRAM clock =
`sys_ps` through an output register on R5). The BIOS executes from the flash, starts and memtests the SDRAM, then copies the firmware from the firmware slot
to `0x4000_0000` (`FLASH_BOOT_ADDRESS`, soc.h `GLONASS_XIP` = 0, `GLONASS_MAIN_RAM_SDRAM` = 1, linker fragment `generated/glonass_sdram.ld`); block RAM
(`sram`) keeps `.ramtext`, data and stack. Captures land at `GLONASS_CAPTURE_BASE` 0x4040_0000 (LiteDRAM DMA, past the 8 KiB L2: flush it before reading).
Extra CSR page: `sdram` (LiteDRAM's DFII; it starts in software control, the BIOS's `sdram_init` hands it to the controller).

**STM32 link** (`--host-link mcu_spi`, `cores/mculink.py`, [MCU_LINK.md](../../docs/MCU_LINK.md)): the `uart` page (same location, interrupt 0) is the
SPI link: `rxtx`, `txfull`, `rxempty`, `ev_status` / `ev_pending` / `ev_enable`, `txempty`, `rxfull` as the LiteX UART (txempty = every byte has left the FPGA), then
`frames_tx`, `frames_rx`, `bad_magic`, `bad_crc`, `seq_gaps`, `tx_nolink`, `rx_overrun` (32-bit counters) and `status` (b0 link_up, b1 peer_rxrdy, b2
peer_usb_up, b3 rxrdy); no `phy_tuning_word` (no baud). Then the link's second channel, for the messages between the firmware and the position engine on
the STM32: `eng_rxtx` (w: one byte to send; r: the oldest byte received), `eng_rxpop` (w: drop that byte) and `eng_status` (b0 txfull, b1 rxempty, b2
peer_erxrdy, b3 erxrdy). soc.h `GLONASS_HOST_LINK_MCU_SPI` = 1, `GLONASS_MCU_SPI_SCK_HZ` = 12,000,000 (FW-9-checked like the flash clock).

The correlator (corr_top.v) runs entirely on clk96; the CPU, the CSRs, the sample hub, the capture engine and the VFE run on sys. `gateware/build.py fw9_check` runs
on every build's yosys netlist + nextpnr log before ecppack (soc.py refuses to produce a .bit otherwise).

**If the clock stops.** Both `sys` and `clk96` come from the one PLL, so a lost CLKOUT stops the CPU; there is no state in which the CPU runs without `clk96`.
The correlator bridge nevertheless keeps a safety for a `clk96` that stops alone: it abandons each access after 1023 sys cycles (21.3 us) and returns
`0xDEADC10C`; while that access is outstanding every further correlator access returns `0xDEADC10C` at once (writes dropped) and `corr_status.dead` = 1.
When the clock returns, the outstanding access completes and the bridge is live again (`corr_status.clk_ok` = 1). Firmware rule: read
`samplehub_status.corr_clk_ok` (or the correlator ID) before starting the receiver; if it is 0, report "no RF clock" and do not touch the correlator.
This path is **Simulation only** (`gateware/sim/tb_corr_wb.v`).

## 2. Memory map (`mem.h`, csr.csv `memory_region`)

The regions of `carrier_live48_sdram_mcu` (the XIP image's differences follow the table):

| Region | Base | Size | Attributes | Content |
|---|---|---|---|---|
| spiflash | `0x0200_0000` | 2 MiB | cached | bitstream at +0, BIOS at +0x0C0000 (= `rom` 0x020C_0000, 64 KiB), firmware slot +0x0D0000 (image at 0x020D_0008), scenario region +0x110000 (960 KiB) |
| sram | `0x1000_0000` | 48 KiB (49 152 B) | cached | `.data`, `.bss`, `.ramtext`, stack |
| main_ram | `0x4000_0000` | 32 MiB | cached | the firmware (copied there by the BIOS); the capture buffer from `0x4040_0000` |
| **corr** | **`0x8200_0000`** | 4 KiB | **IO (uncached)** | correlator registers (section 5), 32-bit accesses only |
| **vfe** | **`0x8200_1000`** | 4 KiB (1 KiB used) | **IO (uncached)** | virtual front end registers (section 6), harness builds only |
| csr | `0xF000_0000` | 64 KiB | IO | LiteX CSR bus, 32-bit, one 2 KiB page per core (section 3) |

The XIP image (`carrier_live48`) has no `main_ram`: its code runs from `spiflash`. It has a `capture_buf` region instead: 32 KiB of block RAM at `0x4040_0000`, cached and
**read-only** (the first 32 KiB of each capture, 65 536 samples, FW-7 nibbles, sample 2k in bits [3:0] of byte k); flush the D-cache before reading a new capture.
In the SDRAM images the same addresses are SDRAM, written by the capture DMA behind the 8 KiB L2 cache: flush the L2 as well.

## 3. CSR map (32-bit registers, byte addresses; `csr.h` has accessors `<name>_read()/_write()`)

CSR page locations are **pinned** (soc.py `CSR_PINNED`, memmap `CSR_PINNED_GLONASS`): every build has the same address for every core it contains. The
addresses below are those of `carrier_live48_sdram_mcu`.

| Page | Base | Registers (offset: name, access) |
|---|---|---|
| ctrl | `0xF000_0000` | LiteX (reset, scratch, bus_errors) |
| identifier_mem | `0xF000_0800` | build identifier string (the firmware's first check) |
| uart | `0xF000_1000` | the STM32 link (section 1), IRQ 0: +0x00 rxtx, +0x04 txfull, +0x08 rxempty, +0x0C ev_status, +0x10 ev_pending, +0x14 ev_enable, +0x18 txempty, +0x1C rxfull, +0x20 frames_tx ... +0x38 rx_overrun, +0x3C status, +0x40 eng_rxtx, +0x44 eng_rxpop, +0x48 eng_status. In the images with the test-point UART the page is LiteX's: +0x00 `uart_phy_tuning_word`, then the same registers from +0x04 up to rxfull |
| timer0 | `0xF000_1800` | LiteX timer, IRQ 1 |
| capture | `0xF000_2000` | +0x00 control (rw: b0 start, b1 stop, b[3:2] source 0 ADC / 1 pattern / 2 zero / **3 hub stream**), +0x04 base, +0x08 length (samples), +0x0C status, +0x10 words, +0x14 bytes_written, +0x18 drops, +0x1C first, +0x20 checksum, +0x24 stream_errors, +0x28 stored_bytes, **+0x2C start_sample_lo, +0x30 start_sample_hi** (hub builds) |
| clkmon | `0xF000_2800` | +0x00 status (b0 clkout_present, b1 pll96_locked, b2 clk96_present, b3 pll_ld, b4 antflag), +0x04 clkout_freq, +0x08 clk96_freq, +0x0C uptime |
| ledctl | `0xF000_3000` | +0x00 control (b0 firmware override, b1 the one LED on B5) |
| max2769b | `0xF000_3800` | +0x00 control (w: b0 start, b1 cycle: a CHIPEN off/on, builds with the CLKOUT watchdog), +0x04 status (b0 busy, b1 done), +0x08 writes_done, +0x0C..+0x1C conf1, conf2, pllconf, div, fdiv; with the CLKOUT watchdog (soc.h `GLONASS_MAX2769B_WDOG`) +0x20 wdog_events (b[15:0] attempts, b[31:16] recoveries), +0x24 wdog_status (b[7:0] attempts the last recovery needed, b[15:8] the current attempt, b16 configuration written, b17 CLKOUT present), +0x28 wdog_cycles (b[15:0] CHIPEN cycles the firmware started). Described in [blocks](../../docs/fpga/blocks.md) |
| spiflash | `0xF000_4000` | litespi PHY settings (+0x00 phy_clk_divisor, +0x04 phy_mode, +0x08 mmap_clk_divisor, +0x0C mmap_dummy_bits); no master |
| **samplehub** | **`0xF000_4800`** | +0x00 **control** (rw: b0 run, b[2:1] source 0 live ADC (**conjugated**: Q sign bit flipped, see section 7) / 1 VFE / 2 pattern / 3 zero, b3 clear (pulse), b4 snapshot (pulse)), +0x04 **status** (r: b0 vfe_irq, b1 corr_irq, b2 corr_dead, b3 corr_clk_ok, b4 clkout_present), +0x08 **count_lo**, +0x0C **count_hi** (bits 47:32; both = the counter at the last snapshot), +0x10 **live_drops** |
| **corr** | **`0xF000_5000`** | +0x00 **status** (r: b0 dead, b1 irq, b2 clk_ok), +0x04 **timeouts** (bridge accesses abandoned), +0x08 **cdc_drops** (samples lost into clk96; must stay 0) |
| sdram | `0xF000_5800` | SDRAM images only: LiteDRAM's DFII registers (`dfii_control`, `dfii_pi0_*`); location 11 stays free in the other builds |
| **pps** | **`0xF000_6000`** | the PPS output (section 8; receiver SoCs with a PPS ball, `#ifdef CSR_PPS_BASE`): +0x00 **target_lo**, +0x04 **target_hi** (rw: index of the next rising edge; hi [15:0] = bits 47..32, [31:16] ignored), +0x08 **width** (rw, samples, reset 1,920,000), +0x0C **period** (rw, 0 = one-shot), +0x10 **ctrl** (rw: b0 output_en, b1 invert), +0x14 **arm** (w: any write latches target / width / period and arms), +0x18 **status** (r: b0 armed, b1 late, b2 running, b[31:8] fired), +0x1C **last_lo**, +0x20 **last_hi** (r: index of the last edge produced) |

`capture_start_sample_hi`: bits [15:0] = index[47:32], bit 31 = valid (the latch was taken for the current / last source-3 capture). `samplehub_control` is a
storage register: write the whole word (run and source are levels; clear and snapshot are one-cycle pulses whenever written as 1).

The identifier string looks like `GLONASS-L1 LiteX SoC on carrier live sram48k sdram mcu seed 1 <build time>`. soc.h also carries what the firmware must know about
this board: `GLONASS_BOARD_CARRIER` = 1, `GLONASS_LED_SINGLE` = 1, `GLONASS_CLKMON_SELF_REFERENCED` = 1, `GLONASS_MCU_CLK_HZ` = 19,200,000,
`GLONASS_FLASH_SIZE` = 2 MiB, `GLONASS_SCENARIO_FLASH_OFFSET` = 0x110000 and `_MAX` = 0xF0000, `GLONASS_XIP_*` (the flash slots), `GLONASS_SPIFLASH_DUAL` = 1,
`GLONASS_SDRAM_CL` = 2, `GLONASS_SDRAM_PHASE_DEG` = 90, `GLONASS_PPS_BALL` = D5, `GLONASS_PPS_ON_CLKOUT` = 1, `GLONASS_LIVE_Q_INVERT` = 1,
`GLONASS_MAX2769B_WDOG` = 1 (not in a `--no-clkout-wdog` build, whose identifier says `no-wdog`).

## 4. Interrupts

| Line | Source | Type |
|---|---|---|
| 0 | uart (the STM32 link in `mcu_spi` images) | LiteX EventManager |
| 1 | timer0 | LiteX EventManager |
| **2** | **corr** | **level** = `|(DUMP_PENDING & IRQ_MASK)` of corr_top, through 2 sys flops. No EventManager: mask it with the correlator's IRQ_MASK and the CPU mask (`irq_setmask(irq_getmask() | (1 << CORR_INTERRUPT))`). It falls a few sys cycles after the DUMP_PENDING RW1C write has been acknowledged, so an ISR that returns right after clearing may be re-entered once and then finds DUMP_PENDING = 0 (harmless). |

`CORR_INTERRUPT` (= 2) is in `soc.h`, `GLONASS_CORR_IRQ_LINE` in `glonass_regs.h`.

## 5. Correlator registers (`corr`, base `0x8200_0000`)

Source of truth: the header of `gateware/rtl/corr_top.v` (map v2, ID `0x434F5202`); the wrapper `gateware/rtl/corr_wb.v` is proven bit-exact against
`glonass/correlator_model.py` (`gateware/sim/corr/run_corr.sh`, wrapper variants). Byte offset = 4 x RTL word address. **32-bit loads/stores only** (byte
selects are ignored). Macros: `glonass_regs.h` (`CORR_*` offsets, `CORR_CHCFG(c, w)`, `CORR_MAILBOX(c, b, w)`, `CORR_SNAPSHOT(c, j)`).

| Byte offset | Register | Access | Notes |
|---|---|---|---|
| 0x000 | ID | R | 0x434F5202 |
| 0x004 | CAPS | R | [7:0] N_CH = 10, [11:8] N_ENG = 2, [15:12] N_SLOT = 5, [23:16] 24, [27:24] 4 |
| 0x008 | CTRL | RW | b0 EN (samples accepted); W b31 SOFT_RESET |
| 0x00C | STATUS | R/W | b0 rev carries a sample, **b1 SAMPLE_DROP** (sticky, W any clears), b2 FIFO_OVF (sticky), b3 snap busy, b4 loader busy, b5 drain busy |
| 0x010 / 0x014 | SAMPLE_LO / SAMPLE_HI | R | correlator g of the next sample to accept; reading LO latches HI |
| 0x018 | DUMP_PENDING | RW1C | bit c: record ready in the mailbox |
| 0x01C | DUMP_OVERRUN | RW1C | bit c: record completed while pending (must stay 0) |
| 0x020 | IRQ_MASK | RW | [9:0] |
| 0x024 | DUMP_BANK | R | bit c: bank (seq & 1) of channel c's newest record |
| 0x028 | SNAP | W / R | W: request a measurement snapshot; R b0 busy |
| 0x02C / 0x030 | SNAP_LO / SNAP_HI | R | sample index the snapshot describes (LO read latches HI) |
| 0x034 | CH_ENABLED | R | bit c |
| 0x038 / 0x03C / 0x040 | LD_PENDING / CM_PENDING / DIS_PENDING | R | strobes not yet applied |
| 0x100 + 16c + 4j | snapshot of channel c, j = 0..3 | R | j0 {valid[31], epoch_cnt[15:12], chip[8:0]}, j1 code_frac, j2 carr_phase, j3 seq |
| 0x400 + 64c + 4w | channel c configuration, w = 0..13 | W (w13 R) | w0 LD_CARR_PHASE, w1 LD_CARR_FCW, w2 LD_CODE_CHIP, w3 LD_CODE_FRAC, w4 LD_CODE_FCW, w5 LD_HALF_SPACING, w6 LD_DUMP_EPOCHS, w7 LD_START_SAMPLE, w8 SH_CARR_FCW, w9 SH_CODE_FCW, w10 SH_DUMP_EPOCHS, w11 SH_HALF_SPACING, w12 CH_CTRL (b0 LOAD, b1 DISABLE, b2 COMMIT_REQ), w13 SH_MASK (R) |
| 0x800 + 128c + 64b + 4w | mailbox: channel c, bank b, word w = 0..15 | R | EpochRecord words; accept if `w0 >> 16 == w15` |

Channels c >= 10 do not exist: writes are ignored, reads return 0.

**Bus cost.** Every correlator access crosses into clk96 and back: about 8 sys cycles (~170 ns), measured in `gateware/sim/tb_corr_wb.v`. One record service
(DUMP_BANK + 16 mailbox words + RW1C + 2 SH words + CH_CTRL) is ~21 accesses = ~3.6 us, i.e. ~36 us per millisecond for 10 channels (3.6 % CPU at 1 kHz records) on
top of the tracking arithmetic. VFE accesses are 3 sys cycles. How many of the 10 channels the CPU can service is a firmware budget:
[CARRIER_BRINGUP.md](../../docs/CARRIER_BRINGUP.md), "CPU budget".

## 6. Virtual front end registers (`vfe`, base `0x8200_1000`, harness only)

Source of truth: the header of `gateware/rtl/sim_frontend.v` (bit-exact with `glonass/frontend_sim.py`, `gateware/sim/vfe/run_vfe.sh`); wrapper
`gateware/rtl/vfe_wb.v`. Byte offset = 4 x RTL word address; 32-bit accesses only; each write is exactly one bus write (REC_PUSH = 11 consecutive writes), each read
one read strobe.

| Byte offset | Register | Access | Notes |
|---|---|---|---|
| 0x00 | CTRL | RW | b0 RUN, b1 NOISE_EN (reset 1); W b31 SOFT_RESET (LFSRs reload from SEED_I/Q, RUN <- 0) |
| 0x04 | STATUS | R | b0 rec FIFO empty, b1 full, b2 record pending, b3 LATE, b4 REC_OVF, b5 SYM_OVF, b6 any UNDERFLOW, b7 EN_ERR (3..7 sticky), [12:8] records queued |
| 0x08 | STATUS_CLR | W | 1s clear sticky bits 3, 4, 5, 7 |
| 0x0C | THRESH | W | [28:0] quantiser threshold (reset 2 415 200) |
| 0x10 / 0x14 | SEED_I / SEED_Q | W | applied at the next SOFT_RESET |
| 0x18 / 0x1C | SAMPLE_CNT_LO / HI | R | index of the next sample generated (LO read latches HI) |
| 0x20 | REC_PUSH | W | 11 writes = one `Record.to_words()` |
| 0x24 | REC_ABORT | W | discard a partial record |
| 0x28 | SYM_PUSH | W | {ch[27:24], count-1[19:16], symbols[15:0]} |
| 0x2C | SYM_FLUSH | W | [9:0] channel mask |
| 0x30 | SYM_UFL | RW1C | [9:0] per-channel underflow |
| 0x34 | ID | R | 0x53460A21 = {"SF", N_CH 10, M 2, version 1} |
| 0x40 | SYM_STATUS | R | 2 bits per channel: symbol words queued |

The VFE's sample_en is the sample hub's 2-of-5 pacer (exactly 19.2 MSPS from 48 MHz) while `samplehub_control.run` = 1 and source = 1; the VFE generates only while
its own CTRL.RUN = 1.

## 7. The one sample stream and the one sample counter

`gateware/rtl/sample_hub.v` produces the only sample stream the receiver uses and owns the 48-bit sample counter `count` (index of the next sample it emits). Both consumers
take that stream:

* the correlator bank (sys -> 16-deep FIFO -> clk96, >= 5 clk96 cycles apart); corr_top's g counts the same sample events, so **g = hub index** for every sample, provided
  the correlator was reset by the same `clear` and had CTRL.EN = 1 before the first sample flowed;
* the capture engine with `capture_control.source = 3`: buffer byte 0 bits [3:0] is hub sample `capture_start_sample` (the latch is taken on the first stored
  sample), so `acq_decimate(..., start_sample = capture_start_sample, ...)`.

The VFE counts generated samples in SAMPLE_CNT; with source = VFE every generated sample is emitted, so SAMPLE_CNT = hub count once the stream is stopped (after
SOFT_RESET of the VFE and `clear` of the hub).

**Start-up sequence (build with the VFE):**

1. `samplehub_control = 0` (run 0). VFE: THRESH, SEED_I/Q from the GLSC header, then CTRL = SOFT_RESET | NOISE_EN (0x8000_0002).
2. `samplehub_control = (1 << 1) | (1 << 3)` (source VFE + clear): hub count = 0, correlator reset (= its SOFT_RESET) and its sample FIFO flushed. Wait >= 1 us (the reset
   crosses into clk96).
3. Correlator: IRQ_MASK, CTRL = EN (0x1). VFE: push the first records / symbols, CTRL = RUN | NOISE_EN (0x3).
4. `samplehub_control = (1 << 1) | 1` (source VFE, run): samples flow; hub count, correlator g and VFE SAMPLE_CNT advance together.
5. Capture for acquisition: `capture_control = (3 << 2) | 1` (source 3, start); when done, `capture_start_sample_lo/hi` is the absolute index of the buffer's first sample.
6. "Now": correlator SAMPLE_LO/HI (lags the hub by the FIFO fill, < 16 samples) or `samplehub_control` snapshot bit -> `samplehub_count_lo/hi`. `LD_START_SAMPLE` needs a margin of a few
   hundred samples over "now" (loader + bus latency).

Live build: the same with source 0 (live ADC) and no VFE steps. Source 2 (pattern, sample k = k mod 16) and 3 (zero) run from sys at exactly 19.2 MSPS; in the live build their rate
differs from clk96 / 5 by the RF TCXO's offset, so they are for short tests only (watch `corr_cdc_drops`).

**Live samples are conjugated in the hub.** On an earlier development board, with real satellites, the MAX2769B's stream was spectrally mirrored versus the software convention
(channel k appeared at -k, Doppler f at -f). `sample_hub.v` therefore emits conj(sample) for source 0 only: the Q sign bit (FW-7 bit 1, `Q1`) is flipped (`LIVE_Q_INVERT = 1`,
`memmap.LIVE_Q_INVERT`, soc.h `GLONASS_LIVE_Q_INVERT`). The first carrier board has only run with the correction on, and tracks satellites and decodes their data
that way; the stream's sense has not been checked separately there (**Not yet tested**). VFE, pattern and zero pass unchanged. Where captures sit:

| Capture path | Convention |
|---|---|
| capture source 3 (the hub stream) with hub source 0: the receiver's acquisition snapshot, the correlator | conjugated = software convention |
| capture source 0 (raw J1 pins, `capture_stream.v`) | RAW = not conjugated, so mirrored if the stream is: conjugate before processing (`--conventions mirror` in the host acquisition tools) |
| VFE / pattern / zero (hub or capture) | unchanged |

**Health (1 Hz, all must stay 0):** correlator STATUS.SAMPLE_DROP / FIFO_OVF, DUMP_OVERRUN, `corr_cdc_drops`, `corr_timeouts`, `samplehub_live_drops`, VFE STATUS LATE / SYM_OVF /
UNDERFLOW (`samplehub_status.vfe_irq` is their OR).

**Never** clear the correlator's CTRL.EN or pause it while the hub runs (samples offered while EN = 0 are counted by the hub but not by g); stop the hub (run = 0) first.

## 8. PPS output (`pps`, interface v1.1)

`gateware/litex/cores/pps.py` (the full description: the five v1.1 points, the CDC) around `gateware/rtl/pps_gen.v`. One pulse whose rising edge (falling with `ctrl.invert`) falls on the
sample with index `target` (mod 2^48) -- the same index as the hub count and corr_top's g:

* **Live SoCs** (`GLONASS_PPS_ON_CLKOUT` = 1): `sample_hub.v` counts the samples written into its live FIFO in the CLKOUT domain (`wr_index`, loaded from the hub count at each arming of the live
  stream, equal to g sample for sample: `gateware/sim/tb_pps_chain.v`). The comparison and the pin's IO register run on CLKOUT: the pin moves one fixed delay (CLKOUT ball -> clock tree -> pad
  register -> PPS ball; datasheet bound tCO 6.8 ns, -6) after the CLKOUT **rising** edge that writes sample `target`, which is 26.04 ns after the falling edge that sampled it. The delay is not
  modelled by nextpnr and not measured: **Not yet tested**.
* **Harness SoCs** (`GLONASS_PPS_ON_CLKOUT` = 0): compared on sys on the hub's output (the VFE's samples); the edge follows the sys edge after the hub presents sample `target`.

Use: write `target_lo` / `target_hi` / `width` / `period`, then `arm` (any value). `status.late` = 1 (and armed = 0, no pulse) when `(target - count) mod 2^48` was not in [1, 2^47) where the arm landed; it
stays until the next arm. From the arm until the CLKOUT side has answered (< 1 us), status reads armed 1 late 0. `period` != 0 re-arms at last + period after each edge. `status.fired` counts edges (24 bits,
wrapping); `last_lo/hi` is the index of the last edge produced, from the same snapshot as fired (read fired, last_lo, last_hi, fired: equal fired = a consistent pair). `status.running` = 0: no CLKOUT heartbeat for
~1 us -- the core stands still, the pin keeps its level (`ctrl.output_en` = 0 still forces it low). Reset: output_en 0, not armed, pin low.

PPS is invalid after anything that breaks hub count == g or the index -> time mapping: `corr_cdc_drops`, corr_top STATUS.SAMPLE_DROP, CTRL.EN = 0 or SOFT_RESET while samples flow, `samplehub_live_drops` (the
index survives, the timing does not), a stream stop / restart or clear (the mapping restarts). Ball: carrier TP6 = D5, in `--host-link mcu_spi` builds only (TP6 is the test-point UART's TX otherwise);
`GLONASS_PPS_BALL` in `soc.h`. Wiring and use: [PPS timing guide](../../docs/guides/pps-timing.md).
