# Memory map

The memory regions, CSR pages, interrupts and flash layout of the carrier's receiver SoCs, for people writing firmware or tools against them.

> **Note:** The addresses below come from the generated files of the builds. **Verified on hardware** for what the first board has used: at
> the BIOS prompt the `max2769b` and `clkmon` pages and the flash window read as the tables say
> ([step 7](../CARRIER_BRINGUP.md#7-the-rom-bios-self-test-soc-uart-max2769b-configuration)), and the receiver runs from this map and this flash
> layout ([step 8](../CARRIER_BRINGUP.md#8-the-receiver-the-sdram-image-first)). The `vfe` window, the test-point UART's page, the registers of
> the CLKOUT watchdog and the XIP image's map are **Not yet tested** on the board.

This page is a map, not the register reference: the bit-level tables are in
[glonass_map.md](../../gateware/litex/glonass_map.md) (the firmware contract, which this page does not copy). The
authority for *your* build is the build itself: `<build-dir>/csr.csv` and the headers in
`<build-dir>/software/include/generated/`. Build the firmware against the headers of the image you load.

## Memory regions

Values from `csr.csv` and `mem.h` of the primary image `carrier_live48_sdram_mcu`.

| Region | Base | Size | Access | Content |
|---|---|---|---|---|
| `spiflash` | `0x0200_0000` | 2 MiB | cached | the flash chip, memory-mapped; layout below |
| `rom` | `0x020C_0000` | 64 KiB | cached, inside `spiflash` | the BIOS (36 KB used); the CPU resets here |
| `sram` | `0x1000_0000` | 48 KiB | cached | firmware data, stack, `.ramtext` |
| `main_ram` | `0x4000_0000` | 32 MiB | cached | the SDRAM: the firmware (copied there by the BIOS), then the capture buffer from `0x4040_0000` to `0x41FF_FFFF` (28 MiB) |
| `corr` | `0x8200_0000` | 4 KiB | IO, uncached | correlator registers: 32-bit accesses only |
| `vfe` | `0x8200_1000` | 4 KiB (1 KiB used) | IO, uncached | virtual front end; `--target harness` images only |
| `csr` | `0xF000_0000` | 64 KiB | IO | the CSR bus: 32-bit, one 2 KiB page per core |

The firmware is linked into the first 256 KiB of the SDRAM (`glonass_sdram.ld`: origin `0x4000_0000`, length `0x3FFF8`). The other images differ in memory only:

| Image | Differences from the table |
|---|---|
| `carrier_live48_sdram` | none: the same regions |
| `carrier_live48` (XIP) | no `main_ram`; instead `capture_buf`, 32 KiB of block RAM at `0x4040_0000`, cached and **read-only** (the first 32 KiB of a capture) |
| `carrier_bram` | `rom` is the integrated 128 KiB at `0x0000_0000`; `sram` 8 KiB; `main_ram` 16 KiB of block RAM at `0x4000_0000`; `capture_buf` 32 KiB; no `corr` |

`GLONASS_*` constants in `soc.h` tell the firmware which kind of build it has (`GLONASS_XIP`, `GLONASS_MAIN_RAM_SDRAM`, `GLONASS_CAPTURE_BUF_SIZE`,
`GLONASS_HOST_LINK_MCU_SPI`, `GLONASS_MAX2769B_WDOG`).

> **Note:** Flush the CPU's caches before you read a new capture: the data cache (and in the SDRAM images the L2 cache) may still hold the previous one.

## CSR pages

Every page is 2 KiB. A page is at `0xF000_0000 + 0x800 x location`, and the locations are **pinned**: a core has the same
address in every build that contains it, so a register address never moves when another core is added. In C, `csr.h` gives
`<page>_<register>_read()` and `_write()` for every register.

| Location | Page | Base | Registers | What |
|---|---|---|---|---|
| 0 | `ctrl` | `0xF000_0000` | `reset`, `scratch`, `bus_errors` | LiteX: soft reset, scratch word |
| 1 | `identifier_mem` | `0xF000_0800` | the identifier string | the firmware's first check |
| 2 | `uart` | `0xF000_1000` | `rxtx`, `txfull`, `rxempty`, `ev_status`, `ev_pending`, `ev_enable`, `txempty`, `rxfull`, then `frames_tx`, `frames_rx`, `bad_magic`, `bad_crc`, `seq_gaps`, `tx_nolink`, `rx_overrun`, `status`, then `eng_rxtx`, `eng_rxpop`, `eng_status` | the [STM32 link](blocks-host-memory.md#stm32-link) in `mcu_spi` images: the console channel, the link's counters, the engine channel. In the images with the test-point UART the page is LiteX's: `phy_tuning_word` at +0x00, then `rxtx` and the same registers up to `rxfull` |
| 3 | `timer0` | `0xF000_1800` | `load`, `reload`, `en`, `update_value`, `value`, `ev_*` | LiteX timer, the firmware's 1 ms tick |
| 4 | `capture` | `0xF000_2000` | `control`, `base`, `length`, `status`, `words`, `bytes_written`, `drops`, `first`, `checksum`, `stream_errors`, `stored_bytes`, `start_sample_lo`, `start_sample_hi` | [capture](blocks.md) |
| 5 | `clkmon` | `0xF000_2800` | `status`, `clkout_freq`, `clk96_freq`, `uptime` | [clock monitor](blocks.md) |
| 6 | `ledctl` | `0xF000_3000` | `control` | the one LED (ball B5): bit 0 firmware override, bit 1 the LED |
| 7 | `max2769b` | `0xF000_3800` | `control`, `status`, `writes_done`, `conf1`, `conf2`, `pllconf`, `div`, `fdiv`, then `wdog_events`, `wdog_status`, `wdog_cycles` | [RF chip configuration](blocks.md). The three `wdog_*` registers exist in builds with the CLKOUT watchdog (`GLONASS_MAX2769B_WDOG`) |
| 8 | `spiflash` | `0xF000_4000` | `phy_clk_divisor`, `phy_mode`, `mmap_clk_divisor`, `mmap_dummy_bits`, then `master_cs`, `master_phyconfig`, `master_rxtx`, `master_status`, `master_clk_divisor` | the flash PHY's settings. The `master_*` registers exist in live SDRAM images: the [update service](../guides/updating-the-receiver.md) writes the flash through them |
| 9 | `samplehub` | `0xF000_4800` | `control`, `status`, `count_lo`, `count_hi`, `live_drops` | [sample hub](blocks.md) |
| 10 | `corr` | `0xF000_5000` | `status`, `timeouts`, `cdc_drops` | the correlator bridge's health (not the correlator registers) |
| 11 | `sdram` | `0xF000_5800` | LiteDRAM's `dfii_control`, `dfii_pi0_*` | SDRAM images only; free in the others |
| 12 | `pps` | `0xF000_6000` | `target_lo`, `target_hi`, `width`, `period`, `ctrl`, `arm`, `status`, `last_lo`, `last_hi` | [PPS generator](blocks-processing.md); `mcu_spi` images |

Bit fields: [glonass_map.md](../../gateware/litex/glonass_map.md) section 3 (every page), and the register descriptions in
[cores/glonass.py](../../gateware/litex/cores/glonass.py) and [cores/pps.py](../../gateware/litex/cores/pps.py).

The identifier string looks like `GLONASS-L1 LiteX SoC on carrier live sram48k sdram mcu seed 1 <build time>`. It names the image, the
sram size and the seed (and says `no-wdog` for a build without the CLKOUT watchdog), so two builds of one configuration differ. The firmware
compares it with the string it was compiled against, and returns to the BIOS on a mismatch.

> **Note:** `corr` is both a memory region (the correlator's registers, `0x8200_0000`) and a CSR page (`0xF000_5000`, three health
> counters). The page is small and lives on the CSR bus; the region is the real register file and sits behind the clock crossing.

## Interrupts

| Line | Source | Type |
|---|---|---|
| 0 | `uart` (the STM32 link in `mcu_spi` images) | LiteX event manager |
| 1 | `timer0` | LiteX event manager |
| 2 | `corr` | level: `DUMP_PENDING & IRQ_MASK` of the correlator, through two flip-flops |

Line 2 has no event manager. Mask it in the correlator's `IRQ_MASK` and in the CPU's mask. After the handler clears `DUMP_PENDING`, the line falls
a few cycles later, so a handler may run once more and find nothing to do. That is harmless. `CORR_INTERRUPT` is in `soc.h`.

## Correlator and virtual front end windows

Byte offset = 4 x the word address in the RTL header. The macros in `glonass_regs.h` (`CORR_CHCFG(c, w)`, `CORR_MAILBOX(c, b, w)`,
`CORR_SNAPSHOT(c, j)`) hide the arithmetic. Never use anything but 32-bit loads and stores on these two windows.

| Correlator offset | What |
|---|---|
| `0x000` | `ID`, always `0x434F5202` |
| `0x004` to `0x040` | `CAPS`, `CTRL`, `STATUS`, `SAMPLE_LO/HI`, `DUMP_PENDING`, `DUMP_OVERRUN`, `IRQ_MASK`, `DUMP_BANK`, `SNAP`, `SNAP_LO/HI`, `CH_ENABLED`, `LD_PENDING`, `CM_PENDING`, `DIS_PENDING` |
| `0x100 + 16c + 4j` | snapshot j (0 to 3) of channel c |
| `0x400 + 64c + 4w` | configuration word w (0 to 13) of channel c: `LD_*` (load), `SH_*` (commit at the next dump), `CH_CTRL`, `SH_MASK` |
| `0x800 + 128c + 64b + 4w` | mailbox word w (0 to 15) of channel c, bank b |

| Virtual front end offset | What |
|---|---|
| `0x00` to `0x2C` | `CTRL`, `STATUS`, `STATUS_CLR`, `THRESH`, `SEED_I/Q`, `SAMPLE_CNT_LO/HI`, `REC_PUSH`, `REC_ABORT`, `SYM_PUSH`, `SYM_FLUSH` |
| `0x30`, `0x34`, `0x40` | `SYM_UFL`, `ID` (`0x53460A21`), `SYM_STATUS` |

Full descriptions: [glonass_map.md](../../gateware/litex/glonass_map.md) sections 5 and 6, and the header comments of
[corr_top.v](../../gateware/rtl/corr_top.v) and [sim_frontend.v](../../gateware/rtl/sim_frontend.v). The start-up order of the hub,
the correlator and the virtual front end is in section 7 there. `tests/test_litex_cores.py` checks the offsets in `memmap.py`
against the RTL.

## Flash layout

The carrier's flash is a 2 MiB W25Q16RV. Add `0x0200_0000` for a bus address. Each region is erased in 64 KiB blocks.

| Region | Offset | Size | Content |
|---|---|---|---|
| bitstream | `0x00_0000` | 768 KiB | the FPGA's configuration (about 700 KB used) |
| BIOS | `0x0C_0000` | 64 KiB | `bios.bin`, about 36 KB; the CPU resets here |
| firmware | `0x0D_0000` | 256 KiB | a 4-byte length, a 4-byte CRC-32, then the image (at most 262,136 bytes) |
| scenario | `0x11_0000` | 960 KiB | a scenario file for `--target harness` images |

The source is [glonass/boards.py](../../glonass/boards.py); `scripts/carrier_load.py` checks the sizes before it writes and records what it wrote.
**Verified on hardware**: it wrote and verified the bitstream, BIOS and firmware regions on the first board, and the board boots from them
([step 9](../CARRIER_BRINGUP.md#9-the-stm32-link-image-the-end-state)). The scenario region is **Not yet tested**.

## Source of truth

`gateware/litex/memmap.py`, `gateware/litex/soc.py`, `gateware/litex/glonass_map.md`, `glonass/boards.py`, and the `csr.csv`, `mem.h` and
`soc.h` of the builds `carrier_live48_sdram_mcu`, `carrier_live48_sdram`, `carrier_live48` and `carrier_bram` (addresses, constants and register names in the tables above).

## Next

* [Blocks](blocks.md), [processing blocks](blocks-processing.md): what each register group does.
* [Firmware registers](../firmware/registers.md): the host protocol's registers, which are a different thing from these.
* [Read registers](../guides/read-registers.md): look at the registers of a running board.
