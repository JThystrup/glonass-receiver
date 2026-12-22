"""GLONASS SoC memory map and clock plan -- the ONE Python place these numbers live.

soc.py exports the constants here into the LiteX-generated software headers (soc.h, as
#define GLONASS_*), and also writes software/include/generated/glonass_memmap.h, one small header
for C code.  Tests import this module.

SDRAM (W9825G6KB, 32 MiB, 16-bit; soc.py --main-ram sdram) is LiteX main_ram at 0x40000000:

    0x40000000 .. 0x403FFFFF   4 MiB   firmware: the BIOS copies the image here from the flash and it
                                       runs here (firmware/gnss/linker_sdram.ld); .ramtext, .data,
                                       .bss and the stack live in the block RAM 'sram' at 0x10000000
    0x40400000 .. 0x41FFFFFF  28 MiB   capture buffer written by the capture DMA
                                       = 58,720,256 samples = 3.058 s at 19.2 MSPS

The capture DMA refuses a base address below CAPTURE_BASE (status bit 'error') and clamps the
length to the end of SDRAM, so a bad CSR write cannot overwrite the firmware.  The builds without
SDRAM (--main-ram xip, bram) read their captures at the same address, from block RAM.
"""

import os as _os

# <build-root>: GLONASS_BUILD_ROOT (alias GLONASS_BUILD), default as in glonass/devpaths.py.  Inlined
# rather than imported: this module also runs under the LiteX venv.  Forward slashes, no spaces.
BUILD_ROOT = (_os.environ.get("GLONASS_BUILD_ROOT") or _os.environ.get("GLONASS_BUILD")
              or _os.path.expanduser("~/glonass-build")).replace("\\", "/").rstrip("/")

MAIN_RAM_BASE = 0x4000_0000
MAIN_RAM_SIZE = 32 * 1024 * 1024
MAIN_RAM_END = MAIN_RAM_BASE + MAIN_RAM_SIZE  # exclusive

FIRMWARE_BASE = MAIN_RAM_BASE
FIRMWARE_SIZE = 4 * 1024 * 1024

CAPTURE_BASE = FIRMWARE_BASE + FIRMWARE_SIZE  # 0x40400000
CAPTURE_SIZE = MAIN_RAM_END - CAPTURE_BASE  # 28 MiB

SAMPLE_RATE_HZ = 19_200_000
SAMPLES_PER_BYTE = 2  # FW-7 nibble packing: bits[3:0] = sample n, bits[7:4] = sample n+1
SAMPLES_PER_WORD = 4  # the DMA writes 16-bit SDRAM words; capture lengths round up to 4 samples
CAPTURE_MAX_SAMPLES = CAPTURE_SIZE * SAMPLES_PER_BYTE  # 58,720,256

# BRAM capture buffer (--capture-ram bram, the default of the builds without SDRAM): the capture
# engine writes the FIRST CAPTURE_BRAM_SIZE bytes of every capture into a block-RAM buffer that the
# CPU reads at CAPTURE_BASE (same address as the SDRAM buffer, so the firmware is identical); later
# words still flow through the engine (checksum, stream pattern checker, drop counters) and are
# discarded.  Captures up to CAPTURE_MAX_SAMPLES are accepted either way; only the first
# CAPTURE_BRAM_SIZE bytes can be read back / dumped.
CAPTURE_BRAM_SIZE = 32 * 1024  # 16 DP16KD; 65,536 samples = 3.41 ms at 19.2 MSPS
CAPTURE_BRAM_SAMPLES = CAPTURE_BRAM_SIZE * SAMPLES_PER_BYTE

# Clock plan (FW-9: docs/fpga/clocks.md).  Everything comes from the RF module's 19.2 MHz CLKOUT through
# one PLL; its dividers are in the board profile (glonass/boards.py) and cores/crg.py.
SYS_CLK_HZ = 48_000_000  # x33 = 1584, x34 = 1632 MHz: clear
# SoC reset / BIOS / firmware default baud of the UART host link (soc.py --uart-baud).  With the STM32
# SPI link (--host-link mcu_spi) there is no baud: the number is only the stream's nominal rate.
UART_BAUD = 115_200
# The UART PHY is built with a runtime tuning word (CSR uart_phy_tuning_word, LiteX
# with_dynamic_baudrate): tuning_word = round(baud * 2^32 / SYS_CLK_HZ).  The receiver firmware writes
# it once at boot, right after the BIOS: GNSS_UART_BAUD (firmware/gnss/gnss_cfg.h;
# glonass/host_proto.py RECEIVER_BAUD).  A reset (power-up, REBOOT, BIOS 'reboot') comes back at UART_BAUD.
UART_BAUD_MIN = 9_600
UART_BAUD_MAX = 4_000_000  # 12 sys clocks per bit


def uart_tuning_word(baud: int, clk_hz: int = SYS_CLK_HZ) -> int:
    """LiteX RS232PHY phase-accumulator increment for ``baud`` (what the firmware writes)."""
    return (baud * (1 << 32) + clk_hz // 2) // clk_hz


# SPI flash (W25Q16RV, 2 MiB, on the ECP5 configuration pins; clock via USRMCLK).  The FPGA loads its
# bitstream from offset 0; the BIOS and the firmware have slots of their own behind it (below).
FLASH_SIZE = 2 * 1024 * 1024
SPIFLASH_BASE = 0x0200_0000  # bus address of the flash window (soc.py pins it in mem_map)
FLASH_ERASE_BLOCK = 0x0001_0000
# FW-9: the ROM-BIOS build (--main-ram bram) clocks the flash at sys / SPIFLASH_DIV = 12 MHz (x133 =
# 1596.0 and x134 = 1608.0 MHz are in band -- as is a harmonic of ANY clock below 19.2 MHz -- and both
# clear of the channels).  It toggles only while the BIOS reads the flash at boot: the flash ID and the
# BIOS's memspeed test (liblitespi spiflash_memspeed: 4 KiB sequential + 4 KiB random reads; it runs even
# with SPIFLASH_SKIP_FREQ_INIT, which skips only the frequency-tuning spiflash_freq_init), or at a
# console command.  SPIFLASH_SKIP_FREQ_INIT pins the divider so the BIOS does not tune it up to 24 MHz.
SPIFLASH_DIV = 4
SPIFLASH_CLK_HZ = SYS_CLK_HZ // SPIFLASH_DIV


# ------------------------------------------------------------------------------- BIOS in the flash
# The receiver SoCs have no integrated ROM: the CPU executes the LiteX BIOS in place from the
# memory-mapped SPI flash (litespi 1-1-2, READ_1_1_2 = 0x3B, 8 dummy clocks: the flash's IO2 / IO3 are
# not wired to the FPGA, FW-14).  The BIOS then starts the receiver firmware from its slot:
#   --main-ram sdram  copied into the SDRAM and run from there (the primary image)
#   --main-ram xip    executed in place: no SDRAM, no main RAM
# Either way .ramtext/.data/.bss/stack live in --xip-sram-size of block RAM.
#
#   flash 0x000000 .. 0x0BFFFF   bitstream (< 720 KB, uncompressed)
#         0x0C0000 .. 0x0CFFFF   BIOS (bios.bin, linked at spiflash base + XIP_BIOS_OFFSET)
#         0x0D0000 .. 0x10FFFF   firmware slot: <u32 len><u32 crc32><image; XIP: linked at +8>
#         0x110000 .. 0x1FFFFF   the scenario of a harness build
# This is the board profile's layout (glonass/boards.py); the end of this file checks that they agree.
XIP_BIOS_OFFSET = 0x000C_0000
XIP_BIOS_MAX = 0x0001_0000
XIP_FW_OFFSET = 0x000D_0000
XIP_FW_MAX = 0x0004_0000  # the slot, header included
# Block RAM 'sram' of these builds: firmware .data + .ramtext (the code that must run from block RAM) + .bss
# + stack (the BIOS's stack too), 22 DP16KD.  The images built for the board take 48 KiB (soc.py
# --xip-sram-size 0xC000), which gives the satellite search two snapshots at once (docs/fpga/build.md).
XIP_SRAM_SIZE = 44 * 1024
# FW-9: with XIP the flash clock runs (in bursts, one per cache-line refill) whenever the CPU
# misses its caches -- including during RF sampling.  The litespi SDR clock is sys / even divisor
# only: 24, 12, 8, 6, 4.8 ... MHz.  XIP_SPIFLASH_DIV = 2 -> 24 MHz: its ONE in-window harmonic
# (x67 = 1608 MHz) lies 2.11 MHz above the occupied GLONASS band (1597.55..1605.89 MHz incl. the
# +/-511 kHz main lobes); see fw9_flash_clock_table() and gateware/build.py FW9_FLASH_CLOCKS.
XIP_SPIFLASH_DIV = 2
XIP_SPIFLASH_CLK_HZ = SYS_CLK_HZ // XIP_SPIFLASH_DIV

# ------------------------------------------------------------------ correlator / VFE builds
# The two receiver build targets of soc.py (--target harness | live, gateware/litex/glonass_map.md):
# the SoC above plus the sample hub (ONE sample stream + ONE 48-bit sample counter,
# gateware/rtl/sample_hub.v), the correlator bank (gateware/rtl/corr_wb.v around corr_top.v, on
# clk96) and, in the harness build, the virtual front end (gateware/rtl/vfe_wb.v around
# sim_frontend.v, on sys).  The correlator and the VFE are Wishbone slaves in the uncached IO
# region; their register maps are the RTL headers' (word addresses x 4 = byte offsets).
CORR_BASE = 0x8200_0000   # corr_top register window: 1024 words (4 KiB), 32-bit accesses only
CORR_SIZE = 0x0000_1000
VFE_BASE = 0x8200_1000    # sim_frontend register window: 256 words (1 KiB used of a 4 KiB region)
VFE_SIZE = 0x0000_1000
CORR_IRQ = 2              # CPU interrupt line of the correlator (uart = 0, timer0 = 1 are LiteX's)
CORR_CLK_HZ = 96_000_000  # clk96, FW-9: x16 = 1536, x17 = 1632 MHz; never 100 MHz
# CSR locations of the GLONASS cores, pinned like soc.py's CSR_PINNED: the builds without a receiver
# would allocate exactly these anyway (alphabetical), the receiver builds append samplehub + corr, so a
# peripheral sits at the same CSR address in every build.
CSR_PINNED_GLONASS = {"capture": 4, "clkmon": 5, "ledctl": 6, "max2769b": 7, "spiflash": 8,
                      "samplehub": 9, "corr": 10,
                      # the PPS output (cores/pps.py): 12, not 11 -- 11 is where the SDRAM SoCs
                      # allocate their (unpinned) sdram bank, and it stays there
                      "pps": 12}
# sample hub sources (samplehub_control.source) and capture source 3 (the hub stream)
HUB_SRC_LIVE, HUB_SRC_VFE, HUB_SRC_PATTERN, HUB_SRC_ZERO = 0, 1, 2, 3
CAPTURE_SRC_HUB = 3
# sample_hub.v LIVE_Q_INVERT: the hub's live source emits conj(sample) (Q sign bit flipped) because the
# real MAX2769B stream is spectrally mirrored vs the software convention (measured on live
# captures).  Live source only; VFE / pattern / zero and the raw capture source 0 are unchanged.
# soc.h: GLONASS_LIVE_Q_INVERT.
LIVE_Q_INVERT = 1
# the correlator bridge's answer when an access gets none from clk96 (abandoned after the timeout)
CORR_DEAD_WORD = 0xDEAD_C10C
CORR_BRIDGE_TIMEOUT_CYCLES = 1023
# build targets (soc.py --target): everything a target fixes; the command line can override.  Both take
# clk96 from the sys PLL (cores/crg.py).
TARGETS = {
    "harness": {
        "corr_engines": 2,        # 10 channels (corr_top N_ENG x 5)
        "vfe_channels": 10,       # sim_frontend N_CH (M = 2 needs an even count); scenario <= 9 sats
        "capture_fifo_depth": 16,  # the BRAM sink never back-pressures: 16 words (LUT RAM), not 512 (1 DP16KD)
    },
    "live": {
        "corr_engines": 2,
        "vfe_channels": 0,
        "capture_fifo_depth": 16,
    },
}

# GLONASS L1OF FDMA plan (ICD 5.1): f_k = 1602 + k * 0.5625 MHz, k = -7..+6; BPSK 511 kchip/s,
# main lobe +/- 0.511 MHz.  The occupied span every harmonic must avoid.
GLONASS_K_MIN, GLONASS_K_MAX = -7, 6
GLONASS_MAIN_LOBE_HZ = 511_000
FW9_WINDOW_LO_HZ, FW9_WINDOW_HI_HZ = 1_592_400_000, 1_611_600_000
OCCUPIED_LO_HZ = 1_602_000_000 + GLONASS_K_MIN * 562_500 - GLONASS_MAIN_LOBE_HZ  # 1,597,551,500
OCCUPIED_HI_HZ = 1_602_000_000 + GLONASS_K_MAX * 562_500 + GLONASS_MAIN_LOBE_HZ  # 1,605,886,000


def fw9_flash_clock_table(sys_hz: int = SYS_CLK_HZ, divisors=range(2, 21, 2)) -> list[dict]:
    """Every litespi SDR flash clock sys/div (even div) with its harmonics inside the FW-9 window,
    each harmonic's distance to the occupied GLONASS span (negative = inside it), and the relative
    in-window power.  Power model: a square wave's n-th harmonic has amplitude ~ 2A/(pi n); at a
    FIXED frequency F ~ 1.6 GHz that is ~ f_clk / F, i.e. per-line power ~ f_clk^2 while the clock
    runs.  In XIP the clock runs only during refills: the fraction of time it runs is
    (misses/s) x (clocks per miss) / f_clk, so the time-averaged power per line ~ f_clk x clocks
    per miss x misses/s.  'line_power' is f_clk^2 (dB re 12 MHz) while running; 'avg_power' is
    the per-miss energy summed over the in-window lines (dB re 12 MHz, same clocks per miss)."""
    import math

    rows = []
    for d in divisors:
        f = sys_hz / d
        lines = []
        n = math.ceil(FW9_WINDOW_LO_HZ / f)
        while n * f <= FW9_WINDOW_HI_HZ:
            h = n * f
            dist = (OCCUPIED_LO_HZ - h) if h < OCCUPIED_LO_HZ else (h - OCCUPIED_HI_HZ if h > OCCUPIED_HI_HZ else -min(h - OCCUPIED_LO_HZ, OCCUPIED_HI_HZ - h))
            lines.append({"n": n, "mhz": h / 1e6, "clear_mhz": dist / 1e6})
            n += 1
        ok = all(l["clear_mhz"] > 0 for l in lines)
        rows.append({
            "div": d, "mhz": f / 1e6, "harmonics": lines, "misses_occupied": ok,
            "min_clear_mhz": min((l["clear_mhz"] for l in lines), default=None),
            "line_power_db": 20 * math.log10(f / 12e6),
            "avg_power_db": 10 * math.log10(max(len(lines), 1) * f / 12e6) if lines else None,
        })
    return rows


def flash_image(fw: bytes, slot_max: int = XIP_FW_MAX) -> bytes:
    """LiteX flash-boot image of a firmware binary: <u32 LE length><u32 LE CRC32><fw>
    (litex/soc/software/bios/boot.c check_image_in_flash; libbase crc32 = zlib's).
    ``slot_max``: the size of the flash slot, header included."""
    import struct
    import zlib

    if not 32 <= len(fw) <= slot_max - 8:
        raise ValueError(f"firmware image of {len(fw)} bytes does not fit the flash slot")
    return struct.pack("<II", len(fw), zlib.crc32(fw) & 0xFFFF_FFFF) + fw


PATTERN_WORDS = (0x3210, 0x7654, 0xBA98, 0xFEDC)  # test_pattern.v: sample k = k mod 16, FW-7 packed


def capture_words(n_samples: int) -> int:
    """16-bit words the capture DMA writes for a length of n_samples (rounded up, >= 1)."""
    return max(1, (n_samples + SAMPLES_PER_WORD - 1) // SAMPLES_PER_WORD)


def pattern_word(k: int) -> int:
    return PATTERN_WORDS[k % 4]


def pattern_checksum(n_words: int) -> int:
    """capture_checksum for a pattern-source capture of n_words words (sum mod 2^32)."""
    full, rest = divmod(n_words, 4)
    return (full * sum(PATTERN_WORDS) + sum(PATTERN_WORDS[:rest])) & 0xFFFF_FFFF


def c_header() -> str:
    """Contents of glonass_memmap.h."""
    rows = [
        ("GLONASS_FIRMWARE_BASE", FIRMWARE_BASE, "firmware region (4 MiB)"),
        ("GLONASS_FIRMWARE_SIZE", FIRMWARE_SIZE, ""),
        ("GLONASS_CAPTURE_BASE", CAPTURE_BASE, "capture buffer (to end of SDRAM)"),
        ("GLONASS_CAPTURE_SIZE", CAPTURE_SIZE, ""),
        ("GLONASS_CAPTURE_MAX_SAMPLES", CAPTURE_MAX_SAMPLES, "2 samples per byte (FW-7)"),
        ("GLONASS_MAIN_RAM_END", MAIN_RAM_END, "exclusive"),
        ("GLONASS_CAPTURE_BRAM_SIZE", CAPTURE_BRAM_SIZE, "BRAM capture buffer (--capture-ram bram)"),
        ("GLONASS_SAMPLE_RATE_HZ", SAMPLE_RATE_HZ, ""),
        ("GLONASS_SYS_CLK_HZ", SYS_CLK_HZ, ""),
    ]
    out = [
        "/* Auto-generated by gateware/litex/soc.py from gateware/litex/memmap.py -- do not edit. */",
        "#ifndef GLONASS_MEMMAP_H",
        "#define GLONASS_MEMMAP_H",
        "",
    ]
    for name, val, note in rows:
        out.append(f"#define {name:<30} 0x{val:08X}UL" + (f"  /* {note} */" if note else ""))
    out += [
        "",
        "/* Capture source select (capture_control bits [3:2]) */",
        "#define GLONASS_CAPTURE_SRC_ADC      0",
        "#define GLONASS_CAPTURE_SRC_PATTERN  1",
        "#define GLONASS_CAPTURE_SRC_ZERO     2",
        "",
        "#endif",
        "",
    ]
    return "\n".join(out)


# ------------------------------------------------------------------ correlator / VFE register maps
# WORD addresses as in the RTL headers (gateware/rtl/corr_top.v, gateware/rtl/sim_frontend.v);
# byte offset from CORR_BASE / VFE_BASE = 4 x word.  tests/test_litex_cores.py checks
# these against the RTL localparams.  Full semantics: gateware/litex/glonass_map.md.
CORR_REGS = {
    "ID": 0x000, "CAPS": 0x001, "CTRL": 0x002, "STATUS": 0x003, "SAMPLE_LO": 0x004, "SAMPLE_HI": 0x005,
    "DUMP_PENDING": 0x006, "DUMP_OVERRUN": 0x007, "IRQ_MASK": 0x008, "DUMP_BANK": 0x009, "SNAP": 0x00A,
    "SNAP_LO": 0x00B, "SNAP_HI": 0x00C, "CH_ENABLED": 0x00D, "LD_PENDING": 0x00E, "CM_PENDING": 0x00F,
    "DIS_PENDING": 0x010,
}
CORR_SNAPSHOT_BASE = 0x040   # + 4 c + j
CORR_CHCFG_BASE = 0x100      # + 16 c + w
CORR_MAILBOX_BASE = 0x200    # + 32 c + 16 bank + w
CORR_CHCFG_WORDS = {
    "LD_CARR_PHASE": 0, "LD_CARR_FCW": 1, "LD_CODE_CHIP": 2, "LD_CODE_FRAC": 3, "LD_CODE_FCW": 4,
    "LD_HALF_SPACING": 5, "LD_DUMP_EPOCHS": 6, "LD_START_SAMPLE": 7, "SH_CARR_FCW": 8, "SH_CODE_FCW": 9,
    "SH_DUMP_EPOCHS": 10, "SH_HALF_SPACING": 11, "CH_CTRL": 12, "SH_MASK": 13,
}
CORR_ID = 0x434F_5202
VFE_REGS = {
    "CTRL": 0x00, "STATUS": 0x01, "STATUS_CLR": 0x02, "THRESH": 0x03, "SEED_I": 0x04, "SEED_Q": 0x05,
    "SAMPLE_CNT_LO": 0x06, "SAMPLE_CNT_HI": 0x07, "REC_PUSH": 0x08, "REC_ABORT": 0x09, "SYM_PUSH": 0x0A,
    "SYM_FLUSH": 0x0B, "SYM_UFL": 0x0C, "ID": 0x0D, "SYM_STATUS": 0x10,
}


def vfe_id(n_ch: int, m: int = 2, version: int = 1) -> int:
    return (0x5346 << 16) | ((n_ch & 0xFF) << 8) | ((m & 0xF) << 4) | (version & 0xF)


def c_regs_header(corr_engines: int, vfe_channels: int, target: str = "custom") -> str:
    """glonass_regs.h: byte offsets of the correlator / VFE registers for the firmware."""
    o = [
        "/* Auto-generated by gateware/litex/soc.py from gateware/litex/memmap.py -- do not edit.",
        " * Correlator (gateware/rtl/corr_top.v via corr_wb.v) and virtual front end (sim_frontend.v via",
        " * vfe_wb.v) register windows; semantics in gateware/litex/glonass_map.md.  32-bit accesses only;",
        " * the regions are uncached IO.  WORD address w of the RTL header = byte offset 4 * w. */",
        "#ifndef GLONASS_REGS_H",
        "#define GLONASS_REGS_H",
        "",
        f"#define GLONASS_TARGET_{target.upper():<24} 1",
        f"#define GLONASS_CORR_BASE_ADDR       0x{CORR_BASE:08X}UL",
        f"#define GLONASS_CORR_SIZE_BYTES      0x{CORR_SIZE:08X}UL",
        f"#define GLONASS_CORR_IRQ_LINE        {CORR_IRQ}",
        f"#define GLONASS_CORR_N_ENG           {corr_engines}",
        f"#define GLONASS_CORR_N_CH            {corr_engines * 5}",
        f"#define GLONASS_CORR_ID_VALUE        0x{CORR_ID:08X}UL",
        f"#define GLONASS_CORR_CLK_FROM_{'SYS_PLL':<9} 1",  # clk96 is an output of the sys PLL (cores/crg.py)
        f"#define GLONASS_CORR_DEAD_WORD       0x{CORR_DEAD_WORD:08X}UL  /* bridge: clk96 missing */",
        "",
        "/* global registers: byte offsets from GLONASS_CORR_BASE_ADDR */",
    ]
    for k, v in CORR_REGS.items():
        o.append(f"#define CORR_{k:<24} 0x{4 * v:03X}u")
    o += [
        "/* per-channel windows (c = channel 0..N_CH-1, j/w/b as in the RTL header) */",
        f"#define CORR_SNAPSHOT(c, j)          (0x{4 * CORR_SNAPSHOT_BASE:03X}u + 16u * (c) + 4u * (j))",
        f"#define CORR_CHCFG(c, w)             (0x{4 * CORR_CHCFG_BASE:03X}u + 64u * (c) + 4u * (w))",
        f"#define CORR_MAILBOX(c, b, w)        (0x{4 * CORR_MAILBOX_BASE:03X}u + 128u * (c) + 64u * (b) + 4u * (w))",
    ]
    for k, v in CORR_CHCFG_WORDS.items():
        o.append(f"#define CORR_W_{k:<22} {v}u")
    o += [
        "#define CORR_CH_CTRL_LOAD            0x1u",
        "#define CORR_CH_CTRL_DISABLE         0x2u",
        "#define CORR_CH_CTRL_COMMIT_REQ      0x4u",
        "#define CORR_CTRL_EN                 0x1u",
        "#define CORR_CTRL_SOFT_RESET         0x80000000u",
        "",
        f"#define GLONASS_VFE_N_CH             {vfe_channels}",
    ]
    if vfe_channels:
        o += [
            f"#define GLONASS_VFE_BASE_ADDR        0x{VFE_BASE:08X}UL",
            f"#define GLONASS_VFE_SIZE_BYTES       0x{VFE_SIZE:08X}UL",
            f"#define GLONASS_VFE_ID_VALUE         0x{vfe_id(vfe_channels):08X}UL",
            "/* byte offsets from GLONASS_VFE_BASE_ADDR */",
        ]
        for k, v in VFE_REGS.items():
            o.append(f"#define VFE_{k:<25} 0x{4 * v:03X}u")
        o += [
            "#define VFE_CTRL_RUN                 0x1u",
            "#define VFE_CTRL_NOISE_EN            0x2u",
            "#define VFE_CTRL_SOFT_RESET          0x80000000u",
        ]
    o += [
        "",
        "/* sample hub (CSR samplehub_control.source) and capture source 3 */",
        f"#define GLONASS_HUB_SRC_LIVE         {HUB_SRC_LIVE}",
        f"#define GLONASS_HUB_SRC_VFE          {HUB_SRC_VFE}",
        f"#define GLONASS_HUB_SRC_PATTERN      {HUB_SRC_PATTERN}",
        f"#define GLONASS_HUB_SRC_ZERO         {HUB_SRC_ZERO}",
        f"#define GLONASS_CAPTURE_SRC_HUB      {CAPTURE_SRC_HUB}",
        "",
        "#endif",
        "",
    ]
    return "\n".join(o)


# ------------------------------------------------------------------------------------------ boards
# Board profiles: glonass/boards.py (stdlib only, loaded by path: this module also runs under the LiteX
# venv).  The constants above are the default board's (the carrier); its profile must say the same --
# checked right here at import.
def boards_module():
    """glonass/boards.py (the copy the repo venv already imported as glonass.boards, if any)."""
    import importlib.util
    import sys as _sys

    mod = _sys.modules.get("glonass.boards") or _sys.modules.get("glonass_boards")
    if mod is None:
        path = _os.path.join(_os.path.dirname(_os.path.abspath(__file__)), "..", "..", "glonass", "boards.py")
        spec = importlib.util.spec_from_file_location("glonass_boards", _os.path.normpath(path))
        mod = importlib.util.module_from_spec(spec)
        _sys.modules["glonass_boards"] = mod  # dataclasses resolve their annotations through sys.modules
        spec.loader.exec_module(mod)
    return mod


def board(name: str | None = None):
    """The profile (glonass.boards.Board) of board ``name``, default the carrier."""
    return boards_module().get(name)


def xip_layout(name: str | None = None) -> dict:
    """The flash layout on board ``name``: offsets and sizes of the BIOS and firmware slots (the
    carrier: XIP_BIOS_OFFSET / XIP_BIOS_MAX / XIP_FW_OFFSET / XIP_FW_MAX)."""
    f = board(name).flash
    bios, fw = f.region("bios"), f.region("firmware")
    return {"bios_offset": bios.offset, "bios_max": bios.size, "fw_offset": fw.offset, "fw_max": fw.size}


_B = board()
assert xip_layout() == {"bios_offset": XIP_BIOS_OFFSET, "bios_max": XIP_BIOS_MAX,
                        "fw_offset": XIP_FW_OFFSET, "fw_max": XIP_FW_MAX}
assert (_B.flash.size, _B.flash.erase_block) == (FLASH_SIZE, FLASH_ERASE_BLOCK)
assert (_B.flash.xip_clk_hz, _B.flash.loader_clk_hz) == (XIP_SPIFLASH_CLK_HZ, SPIFLASH_CLK_HZ)
assert (_B.sys_pll.role_hz("sys"), _B.sys_pll.role_hz("clk96")) == ([SYS_CLK_HZ], [CORR_CLK_HZ])
assert (_B.sdram.size, _B.host_link.baud) == (MAIN_RAM_SIZE, UART_BAUD)
