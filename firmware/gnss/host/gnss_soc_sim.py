#!/usr/bin/env python
"""gnss_soc_sim.py -- the ACTUAL firmware/gnss target image on an RV32IM model of the carrier's SoC
(gateware/litex/glonass_map.md), no hardware.

    python firmware/gnss/host/gnss_soc_sim.py carrier --build <build-root>/carrier_live48_sdram_mcu \
        --fw <build-root>/carrier_gnss_live48_sdram_mcu/gnss.bin [--scenario live.glsc --fixes 8 --seconds 140] \
        [--min-seconds 1.6] [--json out.json]

run_carrier() starts the image where the carrier's BIOS leaves it (bios_handoff: boot.c check_image_in_flash on
the flash image scripts/carrier_load.py writes, ``memmap.flash_image(gnss.bin)`` = u32 length, u32 CRC-32,
firmware; the SDRAM SoC copies it to MAIN_RAM_BASE 0x40000000 and jumps there, the XIP SoC jumps to
FLASH_BOOT_ADDRESS + 8; boot()'s state: interrupts off, caches flushed, flush_l2_cache's L2 content).  Then the
firmware runs: crt0 (stack, trap vector, .data/.ramtext copy into sram, .bss, stack pattern, fence.i, mie), main
(SoC identifier check against identifier_mem, hal_init: timer0 1 kHz, UART), gnss_init (correlator ID + CAPS, the
MAX2769B check, the hub/correlator start sequence), the main loop and the 1 kHz interrupt, until the first NMEA
epoch ($GNGGA ... $PGLNS,S) is on the UART.

With a scenario, LiveLoop closes the loop: the GLSC is played as the live ADC stream (FastFrontendSim, as
gnss_host.py's live build) into corr_top map v2 with a correlator_model.Channel per LOADed channel, so the real
image acquires, tracks, decodes and fixes -- the CPU accounting is then the firmware's own ($PGLNS,S cpu field,
$PGLNS,P epoch profile) plus every interrupt the model logged.  For a ``soc.py --target harness`` build (firmware
HARNESS=1) the GLSC goes into the flash's scenario region instead and the firmware's own player feeds it to the
virtual front end; no correlator records then (a boot and player check).  tests/test_carrier_boot.py and
tests/test_carrier_cpu.py use it.

The SoC model (only what the firmware touches; every CSR address comes from the build's csr.csv):
  CPU        RV32IM (no C), machine mode: mstatus.MIE/MPIE, mie, mtvec, mepc, mcause, the VexRiscv
             LiteX interrupt mask / pending CSRs 0xBC0 / 0xFC0, mret, fence.i; external interrupt
             when mstatus.MIE & mie.MEIE & (pending & mask).  Cycle model of rv32sim.py (1 per
             instruction, +3 taken branch/jump, +1 load-use, +1 mul, +33 div) with 4 KiB
             direct-mapped I- and D-caches, 32-byte lines.  A miss costs 29 cycles from block RAM; from
             the SDRAM what SdramL2 says (8 KiB direct-mapped write-back L2 with 16-byte lines,
             sim_sdram.py's refill costs, rows closed by every refresh); from the 1-1-2 flash at 24 MHz
             377 (flash_refill_cycles).  .ramtext, data and stack are in block RAM, as the linker scripts
             place them.  Uncached IO: correlator access 8 cycles (clk96 bridge, glonass_map.md 5), VFE 3,
             CSR 2.  run() is a faster interpreter (decode cache, inline block-RAM access), tested cycle
             for cycle against run_reference().
  timer0     LiteX Timer (load / reload / en / update_value / value / ev_*), counting sys cycles.
  uart       rxtx (TX captured), txfull / txempty from a 64-byte TX FIFO that drains at the link's rate:
             the test-point UART (115200 baud, the phy's tuning_word) or the STM32's SPI link; RX: bytes
             given to run_carrier(rx_inject=...).
  engine     a firmware built ENGINE=mcu or shadow (its gnss.bin.soc says so) gets the STM32's position
             engine on the link's engine channel (engine_host.py's host build, answering at once; its
             sentences join the UART text between whole lines, as the STM32's merge does).
  identifier_mem  the build's CONFIG_IDENTIFIER.
  ledctl     every ledctl_control write (the status LED, firmware/gnss/led_status.c) is logged.
  RF module  fitted: clock monitor, the MAX2769B's design words, the hub's live source.
  samplehub  control (run / source / clear / snapshot), status (corr_clk_ok), count_lo/hi; the hub
             count advances 0.4 samples per sys cycle (19.2 MSPS) while run = 1 and, for source VFE,
             the VFE's CTRL.RUN = 1 -- the one sample counter.
  capture    control / length / status (busy until n_samples have streamed, then done), start
             sample latch (valid bit), buffer = the live scenario's samples, or pseudo-random FW-7
             nibbles (no satellite: the search runs its full course and finds nothing).
  corr       corr_top map v2: LiveLoop's channels, or a stub (ID 0x434F5202, CAPS (10 channels, 2
             engines, 5 slots), CTRL, STATUS, SAMPLE_LO/HI = hub count while EN, no records).
  vfe        sim_frontend stub: ID 0x53460A21, CTRL, SAMPLE_CNT, REC_PUSH (11 words per record) into
             a 16-deep FIFO drained when a record's apply_at passes, SYM_PUSH into 2-word queues per
             channel drained every 16 symbols x 10 ms, STATUS / SYM_STATUS from those.
  PPS core   RUNNING / FIRED; flash master (--flash-master builds): FlashMasterModel.

Reported: boot milestones (cycles), the UART text, every interrupt's cycles (trap entry to mret),
the CPU accounting, cache misses, and every CSR the firmware read that the model only defaults.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import random
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from glonass import devpaths  # noqa: E402  (build root + toolchain locations, env-overridable)
NM = str(devpaths.riscv_gcc_bin() / "riscv-none-elf-nm")

MASK32 = 0xFFFFFFFF
BRANCH_PENALTY, MUL_EXTRA, DIV_CYCLES = 3, 1, 33
MISS_SRAM, MISS_FLASH = 29, 377  # sys cycles per 32-byte refill (flash: 1-1-2 reads at 24 MHz, flash_refill_cycles)
IO_CORR, IO_VFE, IO_CSR = 8, 3, 2
SYS_HZ = 48_000_000
SAMPLES_PER_CYCLE = 0.4  # 19.2 MSPS / 48 MHz

FLASH_BASE = 0x02000000
CAPBUF_BASE = 0x40400000
CORR_BASE, VFE_BASE = 0x82000000, 0x82001000
CSR_BASE = 0xF0000000

CSR_MSTATUS, CSR_MIE, CSR_MTVEC, CSR_MEPC, CSR_MCAUSE, CSR_MIP = 0x300, 0x304, 0x305, 0x341, 0x342, 0x344
CSR_IRQ_MASK, CSR_IRQ_PENDING = 0xBC0, 0xFC0
MSTATUS_MIE, MSTATUS_MPIE = 1 << 3, 1 << 7
MIE_MEIE = 1 << 11
# instruction kinds of SocSim._decode (run()'s dispatch order: most frequent first)
_K_OPIMM, _K_LOAD, _K_BRANCH, _K_OP, _K_STORE, _K_JAL, _K_LUI, _K_JALR, _K_AUIPC, _K_FENCE, _K_SYSTEM, _K_BAD = range(12)


def _sext(v: int, bits: int) -> int:
    v &= (1 << bits) - 1
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def _s32(v: int) -> int:
    v &= MASK32
    return v - (1 << 32) if v & 0x80000000 else v


def _load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


def read_csr_csv(build: Path) -> tuple[dict[int, str], dict[str, str], dict[str, tuple[int, int]]]:
    regs, consts, mems = {}, {}, {}
    for line in (Path(build) / "csr.csv").read_text(encoding="utf-8").splitlines():
        f = line.split(",")
        if len(f) >= 3 and f[0] == "csr_register":
            regs[int(f[2], 0)] = f[1]
        elif len(f) >= 3 and f[0] == "constant":
            consts[f[1]] = f[2]
        elif len(f) >= 4 and f[0] == "memory_region":
            mems[f[1]] = (int(f[2], 0), int(f[3], 0))
    return regs, consts, mems


class Halt(Exception):
    pass


# ---------------------------------------------------------------------------------------------------------
# The SDRAM SoC: the memory path behind the CPU caches (gateware/litex/soc.py --main-ram sdram: LiteX
# wishbone.Cache 8 KiB, direct mapped, 128-bit lines, write-back, in front of LiteDRAM at sys = 48 MHz, CAS 2,
# W9825G6KB timings of cores/sdram.py).  gateware/litex/sim_sdram.py measures one VexRiscv 32-byte line refill
# (8 sequential 32-bit reads = two L2 lines) from the CPU side of the L2: 16 cycles on an L2 hit, 50 on an L2
# miss in an open row, 53 with a row change.  Per L2 line that is 8 / 25 / 28 (the first line of a row change
# pays the PRECHARGE + ACTIVATE, the second finds the row open).  The CPU <-> L2 path adds what it adds to a
# block-RAM refill: 29 cycles measured on an earlier development board - 16 for the eight accesses = 13
# (docs/CARRIER_BRINGUP.md 'CPU budget').
SDRAM_L2_HIT, SDRAM_L2_MISS_OPEN, SDRAM_L2_MISS_ACT, SDRAM_CPU_SIDE = 8, 25, 28, 13
SDRAM_L2_STORE = 2       # a write-through store the L2 absorbs (hit, or after its line fill)
SDRAM_TREFI = 375        # one AUTO REFRESH every 375 clocks (7.8125 us): PRECHARGE ALL closes every row
SDRAM_ROW_BYTES, SDRAM_BANKS = 1024, 4  # ROW_BANK_COL: 512 columns x 16 bit per row and bank, banks every 1 KiB


class SdramL2:
    """Cycle model of the carrier's L2 cache + SDRAM controller for 32-byte CPU line refills and stores."""

    def __init__(self, size: int = 8192, line: int = 16):
        self.line = line
        self.n = size // line
        self.tags = [-1] * self.n
        self.dirty = [False] * self.n
        self.open_row: list[int | None] = [None] * SDRAM_BANKS
        self.row_epoch = [0] * SDRAM_BANKS  # refresh epoch in which the row was opened
        self.hits = self.misses = self.activates = self.writebacks = self.refills = self.stores = 0

    def bios_handoff(self, main_ram_base: int, l2_size: int) -> None:
        """The state the BIOS leaves: boot() runs flush_l2_cache() (libbase/system.c: reads 2 x L2_SIZE bytes
        from MAIN_RAM_BASE), so the L2 holds the second L2_SIZE bytes of main RAM, clean (the firmware copy's
        dirty lines were written back by those reads); the last row read in every bank is open."""
        for a in range(main_ram_base + l2_size, main_ram_base + 2 * l2_size, self.line):
            i = (a // self.line) % self.n
            self.tags[i] = a // self.line
            self.dirty[i] = False
        last = main_ram_base + 2 * l2_size - 4
        for b in range(SDRAM_BANKS):
            self.open_row[b] = (last - main_ram_base) // (SDRAM_ROW_BYTES * SDRAM_BANKS)

    def _sdram(self, addr: int, now: int) -> int:
        """One 16-byte L2 line read (or write-back) from the SDRAM controller."""
        off = addr & 0x01FFFFFF
        bank = (off // SDRAM_ROW_BYTES) % SDRAM_BANKS
        row = off // (SDRAM_ROW_BYTES * SDRAM_BANKS)
        ep = now // SDRAM_TREFI
        if self.open_row[bank] == row and self.row_epoch[bank] == ep:
            return SDRAM_L2_MISS_OPEN
        self.open_row[bank] = row
        self.row_epoch[bank] = ep
        self.activates += 1
        return SDRAM_L2_MISS_ACT

    def _access(self, addr: int, now: int, write: bool) -> int:
        tag = addr // self.line
        i = tag % self.n
        if self.tags[i] == tag:
            self.hits += 1
            if write:
                self.dirty[i] = True
            return SDRAM_L2_HIT
        self.misses += 1
        cyc = 0
        if self.dirty[i]:
            self.writebacks += 1
            cyc += self._sdram(self.tags[i] * self.line, now)
        cyc += self._sdram(addr, now + cyc)
        self.tags[i] = tag
        self.dirty[i] = write
        return cyc

    def refill32(self, addr: int, now: int) -> int:
        """A VexRiscv I- or D-cache line refill (32 bytes at addr & ~31): the cycles it stalls the CPU."""
        self.refills += 1
        a = addr & ~31
        c = self._access(a, now, False)
        return SDRAM_CPU_SIDE + c + self._access(a + 16, now + c, False)

    def store(self, addr: int, now: int) -> int:
        """A write-through store into main RAM (the firmware is not expected to make any)."""
        self.stores += 1
        c = self._access(addr & ~15, now, True)
        return SDRAM_L2_STORE if c == SDRAM_L2_HIT else c

    def stats(self) -> dict:
        return {"refills": self.refills, "l2_hits": self.hits, "l2_misses": self.misses,
                "l2_hit_rate": round(self.hits / max(self.hits + self.misses, 1), 4),
                "row_activates": self.activates, "writebacks": self.writebacks, "stores": self.stores}


def flash_refill_cycles(sys_hz: int, flash_hz: int, data_lines: int) -> int:
    """Sys cycles for one 32-byte I-cache refill from the memory-mapped SPI flash: command 8 + address 24 +
    dummy 8 clocks on one line, then 256 data bits on `data_lines` lines, at sys / flash_hz sys cycles per
    flash clock, + 41 cycles of LiteSPI / bus overhead (from a measurement of 1-1-4 reads at 24 MHz on an
    earlier development board: 104 clocks, 249 cycles).  The carrier's 1-1-2 at 24 MHz: 168 clocks -> 377, at
    36 MHz -> 265 (docs/CARRIER_BRINGUP.md 'CPU budget')."""
    return round((40 + 256 // data_lines) * sys_hz / flash_hz) + 41


class LiveLoop:
    """Closed-loop live front end + correlator for the SoC model (live builds).

    The GLSC scenario is played as the live ADC stream from sample 0 at every sample-hub CLEAR, exactly as
    host/gnss_host.py does for its live build (glonass.frontend_fast.FastFrontendSim, bit-exact with
    sim_frontend.v); the correlator is corr_top map v2 at register level (host/hal_host.c's emulation) with one
    glonass.correlator_model.Channel (bit-exact with corr_top.v) per LOADed channel.  Strobes act at once:
    a COMMIT first runs its channel up to the current sample, so the shadow write lands where the CPU wrote
    it (committed at the channel's next dump: the hardware's "record n -> commit -> in effect n + 2").  A
    channel produces its record when the stream passes its dump: every correlator read runs the channels
    whose dump is due.  Captures (source 3, the hub stream) are the generated nibbles from the sample at the
    start strobe."""

    GEN_CHUNK = 4 * 19200

    def __init__(self, glsc: bytes, n_ch: int = 10):
        from glonass.scenario import scenario_from_bytes

        self.scn = scenario_from_bytes(bytes(glsc))
        self.n_ch = n_ch
        self.gen = None
        self.buf = None
        self.base = 0
        self.gen_end = 0
        self.hold = None  # the start sample of a capture in flight: kept until the capture completes
        self.clears = 0
        # correlator register file
        self.ctrl = self.pending = self.overrun = self.irq_mask = self.bank = self.ch_enabled = 0
        self.status_drop = 0
        self.hi_latch = 0
        self.cfg = [[0] * 12 for _ in range(16)]
        self.sh_mask = [0] * 16
        self.mbox = [[[0] * 16, [0] * 16] for _ in range(16)]
        self.chans: dict[int, dict] = {}
        self.next_due = 1 << 62
        self.stats = {"records": 0, "overruns": 0, "loads": 0, "late_loads": 0, "commits": 0, "late_commits": 0,
                      "disables": 0, "captures": 0}

    # -- stream ----------------------------------------------------------------------------------------
    def clear(self) -> None:
        from glonass.frontend_fast import FastFrontendSim
        import numpy as np

        f = self.scn
        m = FastFrontendSim(n_ch=f.n_ch, seed_i=f.seed_i, seed_q=f.seed_q, thresh=f.thresh, noise_en=f.noise_en)
        for r in f.records:
            m.push_record(r)
        for c, bits in f.symbols.items():
            m.push_symbols(c, bits, at_sample=0)
        self.gen = m
        self.buf = np.zeros(0, dtype=np.uint8)
        self.base = self.gen_end = 0
        self.hold = None
        self.clears += 1

    def samples(self, a: int, b: int):
        """Nibbles of stream samples a..b-1.  The generator is sequential: every sample is generated, but only
        what a channel or this request still needs is kept (the oldest channel position, or a)."""
        import numpy as np

        if b > self.gen_end:
            n = max(b - self.gen_end, self.GEN_CHUNK)
            if self.gen_end + n > self.scn.n_samples:
                raise Halt(f"live scenario ends at {self.scn.n_samples / 19.2e6:.1f} s of stream")
            keep = min([a] + [st["pos"] for st in self.chans.values()] + ([self.hold] if self.hold is not None else []))
            self.trim(keep, 0)
            new = self.gen.run(n, chunk=1 << 20)
            if self.gen_end - self.base <= 0:  # nothing kept: the buffer restarts at the new samples
                self.buf, self.base = new, self.gen_end
            else:
                self.buf = np.concatenate([self.buf, new])
            self.gen_end += n
        return self.buf[a - self.base:b - self.base]

    def trim(self, keep: int, slack: int = 1 << 21) -> None:
        cut = min(keep, self.gen_end) - self.base
        if cut > slack:
            self.buf = self.buf[cut:]
            self.base += cut

    # -- correlator --------------------------------------------------------------------------------------
    def _full64(self, lo: int, now: int) -> int:
        full = (now & ~0xFFFFFFFF) | (lo & 0xFFFFFFFF)
        if full < now - (1 << 31):
            full += 1 << 32
        elif full > now + (1 << 31):
            full -= 1 << 32
        return full

    def _due(self, st: dict) -> int:
        m = st["model"]
        return max(st["pos"], m.start_sample) + m.samples_to_dump() - 1

    def _refresh_due(self) -> None:
        self.next_due = min((st["due"] for st in self.chans.values()), default=1 << 62)

    def _run_channel(self, c: int, now: int) -> None:
        """Feed channel c the samples up to (not including) `now`; deliver its records."""
        from glonass import correlator_model as cm

        st = self.chans[c]
        a = max(st["pos"], st["model"].start_sample)
        if now > a:
            i, q = cm.nibbles_to_iq(self.samples(a, now))
            for r in st["model"].process(i, q, a):
                w = r.to_words()
                b, bit = (w[0] >> 16) & 1, 1 << c
                self.mbox[c][b] = list(w) + [0] * (16 - len(w))
                self.bank = (self.bank & ~bit) | (b << c)
                if self.pending & bit:
                    self.overrun |= bit
                    self.stats["overruns"] += 1
                self.pending |= bit
                self.stats["records"] += 1
            st["pos"] = now
        st["due"] = self._due(st)

    def advance(self, now: int) -> None:
        if not self.ctrl & 1 or now < self.next_due:
            return
        for c in sorted(self.chans):
            if self.chans[c]["due"] < now:
                self._run_channel(c, now)
        self._refresh_due()
        self.trim(min([st["pos"] for st in self.chans.values()] + [now] + ([self.hold] if self.hold is not None else [])))

    def read(self, a: int, now: int) -> int:
        if a < 0x020:
            if a in (0x006, 0x007, 0x009):
                self.advance(now)
            if a == 0x000:
                return 0x434F5202
            if a == 0x001:
                return 10 | (2 << 8) | (5 << 12) | (24 << 16) | (4 << 24)
            if a == 0x002:
                return self.ctrl
            if a == 0x003:
                return 2 if self.status_drop else 0
            if a == 0x004:
                g = now if self.ctrl & 1 else 0
                self.hi_latch = (g >> 32) & 0xFFFF
                return g & MASK32
            if a == 0x005:
                return self.hi_latch
            if a == 0x006:
                return self.pending
            if a == 0x007:
                return self.overrun
            if a == 0x008:
                return self.irq_mask
            if a == 0x009:
                return self.bank
            if a == 0x00D:
                return self.ch_enabled
            return 0  # LD / CM / DIS_PENDING: the model executes every strobe at once
        if 0x100 <= a < 0x200:
            c, w = (a - 0x100) >> 4, a & 15
            return self.sh_mask[c] if (w == 13 and c < self.n_ch) else 0
        if 0x200 <= a < 0x400:
            c, b, w = (a - 0x200) >> 5, (a >> 4) & 1, a & 15
            if c >= self.n_ch:
                return 0
            if c in self.chans and self.chans[c]["due"] < now:
                self.advance(now)
            return self.mbox[c][b][w]
        return 0

    def write(self, a: int, v: int, now: int) -> None:
        from glonass import correlator_model as cm

        if a < 0x020:
            if a == 0x002:
                if v & 0x80000000:
                    self.ctrl = self.pending = self.overrun = self.bank = self.ch_enabled = 0
                    self.sh_mask = [0] * 16
                    self.status_drop = 0
                    self.chans.clear()
                    self._refresh_due()
                else:
                    self.ctrl = v & 1
            elif a == 0x003:
                self.status_drop = 0
            elif a == 0x006:
                self.pending &= ~v
            elif a == 0x007:
                self.overrun &= ~v
            elif a == 0x008:
                self.irq_mask = v
            return
        if not 0x100 <= a < 0x200:
            return
        c, w = (a - 0x100) >> 4, a & 15
        if c >= self.n_ch:
            return
        if w < 12:
            self.cfg[c][w] = v
            if w >= 8:
                self.sh_mask[c] |= 1 << (w - 8)
            return
        if w != 12:
            return
        cfgw = self.cfg[c]
        if v & 1:  # LOAD
            self.stats["loads"] += 1
            start = self._full64(cfgw[7], now)
            if start < now:  # corr_top.v starts at once with the phases meant for start_sample
                self.stats["late_loads"] += 1
                start = now
            cfg = cm.ChannelConfig(carr_fcw=cfgw[1], code_fcw=cfgw[4], code_chip=cfgw[2], code_frac=cfgw[3],
                                   carr_phase=cfgw[0], half_spacing=cfgw[5], dump_epochs=cfgw[6], start_sample=start)
            st = {"model": cm.Channel(cfg), "pos": start}
            st["due"] = self._due(st)
            self.chans[c] = st
            self.sh_mask[c] = 0
            self.ch_enabled |= 1 << c
        elif v & 2:  # DISABLE
            self.stats["disables"] += 1
            self.chans.pop(c, None)
            self.sh_mask[c] = 0
            self.ch_enabled &= ~(1 << c)
        elif v & 4:  # COMMIT
            self.stats["commits"] += 1
            st = self.chans.get(c)
            if st is not None:
                if st["due"] < now:
                    self.stats["late_commits"] += 1  # the record it answers is not the latest any more
                self._run_channel(c, now)
                if self.sh_mask[c] & 1:
                    st["model"].write_carr_fcw(cfgw[8])
                if self.sh_mask[c] & 2:
                    st["model"].write_code_fcw(cfgw[9])
            self.sh_mask[c] = 0
        self._refresh_due()

    def capture(self, start: int, n: int) -> bytes:
        from glonass.capture_format import pack_nibbles

        self.stats["captures"] += 1
        return pack_nibbles(self.samples(start, start + n))


class FlashMasterModel:
    """LiteSPI's CSR master (litespi/core/master.py: cs, phyconfig, rxtx, status = tx_ready | rx_ready << 1, the
    1-deep FIFOs) in front of a W25Q16RV on the board's flash image -- the carrier SDRAM SoC's --flash-master, for the
    firmware's update service (firmware/gnss/update.c).  The part answers 9F (JEDEC), 05 (status 1: WIP, WEL), 06,
    04, 03, 02 (AND into the array inside the page, at chip-select release) and D8 (64 KiB block erase); busy for
    a number of status reads after a program / an erase, ignoring everything but 05 meanwhile.  Anything else is
    counted in ``foreign``, every phyconfig other than 8 bits / width 1 / DQ0 in ``bad_phyconfig``."""

    def __init__(self, mem: bytearray, jedec: int = 0xEF4015, pp_reads: int = 1, be_reads: int = 3) -> None:
        self.mem, self.jedec = mem, jedec
        self.pp_reads, self.be_reads = pp_reads, be_reads
        self.cs = 0
        self.cmd = bytearray()
        self.resp: list[int] = []
        self.wel = 0
        self.busy = 0
        self.phyconfig = 0
        self.stats = {"transactions": 0, "programs": 0, "erases": 0, "reads": 0, "foreign": 0, "bad_phyconfig": 0,
                      "cs_errors": 0}

    def read(self, name: str) -> int:
        if name == "spiflash_master_status":
            return 1 | (2 if self.resp else 0)
        if name == "spiflash_master_rxtx":
            return self.resp.pop(0) if self.resp else 0
        if name == "spiflash_master_cs":
            return self.cs
        if name == "spiflash_master_phyconfig":
            return self.phyconfig
        return 0

    def write(self, name: str, v: int) -> None:
        if name == "spiflash_master_phyconfig":
            self.phyconfig = v
            if v != (8 | 1 << 8 | 1 << 16):
                self.stats["bad_phyconfig"] += 1
        elif name == "spiflash_master_cs":
            if v & 1 and not self.cs:
                self.cmd = bytearray()
            elif not v & 1 and self.cs:
                self._end()
            self.cs = v & 1
        elif name == "spiflash_master_rxtx":
            if not self.cs or self.resp:
                self.stats["cs_errors"] += 1  # a byte outside a transaction, or the last answer never read
            self.cmd.append(v & 0xFF)
            self.resp.append(self._answer(len(self.cmd) - 1))

    def _answer(self, i: int) -> int:
        op = self.cmd[0]
        if op == 0x05 and i >= 1:
            sr = (1 if self.busy else 0) | (2 if self.wel else 0)
            if self.busy:
                self.busy -= 1
            return sr
        if self.busy or i == 0:
            return 0xFF
        if op == 0x9F and 1 <= i <= 3:
            return (self.jedec >> (8 * (3 - i))) & 0xFF
        if op == 0x03 and i >= 4:
            a = (self.cmd[1] << 16 | self.cmd[2] << 8 | self.cmd[3]) + i - 4
            return self.mem[a % len(self.mem)]
        return 0xFF

    def _end(self) -> None:
        self.stats["transactions"] += 1
        if not self.cmd:
            return
        op = self.cmd[0]
        if op == 0x05:
            return
        if self.busy:
            return  # ignored while busy
        a = (self.cmd[1] << 16 | self.cmd[2] << 8 | self.cmd[3]) if len(self.cmd) >= 4 else 0
        if op == 0x06:
            self.wel = 1
        elif op == 0x04:
            self.wel = 0
        elif op == 0x9F:
            pass
        elif op == 0x03:
            self.stats["reads"] += 1
        elif op == 0x02 and self.wel and len(self.cmd) > 4:
            self.wel = 0
            self.stats["programs"] += 1
            for k, d in enumerate(self.cmd[4:]):
                x = (a & ~0xFF) | ((a + k) & 0xFF)
                if x < len(self.mem):
                    self.mem[x] &= d
            self.busy = self.pp_reads
        elif op == 0xD8 and self.wel:
            self.wel = 0
            self.stats["erases"] += 1
            a &= ~0xFFFF
            self.mem[a:a + 0x10000] = b"\xff" * min(0x10000, len(self.mem) - a)
            self.busy = self.be_reads
        else:
            self.stats["foreign"] += 1


class SocModel:
    """Peripherals.  ``now()`` is the CPU's cycle counter (set by the simulator before each IO)."""

    def __init__(self, build: Path, seed: int = 1, live_rf: bool = False, live: LiveLoop | None = None,
                 uart_fifo: dict | None = None, pps_model: bool = False):
        # live_rf: the RF module is there -- CLKOUT present, PLL96 locked, clk96 running, the MAX2769B written with
        # the design words (glonass/max2769b.py), the hub's live source (0) streams.  live: a LiveLoop plays a
        # scenario as that stream and closes the correlator loop (else noise and a correlator without records).
        # uart_fifo: {"depth", "bytes_per_cycle", "preload"} -- a TX FIFO that drains at the link's rate (else
        # the UART takes every byte at once).  pps_model: the PPS core's status / FIRED.
        self.live_rf = live_rf
        self.live = live
        self.pps_model = pps_model
        self.regs, self.consts, self.mems = read_csr_csv(build)
        self.names = {v: k for k, v in self.regs.items()}
        ident = self.consts.get("config_identifier", "")
        self.ident = ident.encode("latin1") + b"\0"
        self.ident_base = next((int(l.split(",")[2], 0) for l in (Path(build) / "csr.csv").read_text().splitlines()
                                if l.startswith("csr_base,identifier_mem,")), None)
        self.cycles = 0
        self.tx = bytearray()
        self.log: list[tuple[int, str]] = []
        self.unknown: dict[int, int] = {}
        self.reboots = 0
        self.leds: list[tuple[int, int]] = []  # (cycles, ledctl_control value)
        self.marks: dict[str, int] = {}  # boot milestones (first time, cycles)
        # timer0
        self.t_load = self.t_reload = 0
        self.t_en = 0
        self.t_start = 0
        self.t_latched = 0
        self.t_pending = 0
        self.t_enable = 0
        self.t_next_zero = None  # cycle of the next zero event
        # uart
        self.u_pending = self.u_enable = 0
        self.sys_hz = int(self.consts.get("config_clock_frequency", "48000000"), 0)
        reset_baud = int(self.consts.get("glonass_uart_baud", "1000000"), 0)
        self.uart_tw = round(reset_baud * 2**32 / self.sys_hz)  # the PHY's reset tuning word
        self.uart_tw_writes: list[tuple[int, int, int]] = []  # (cycles, tuning word, TX bytes before it)
        # sample hub
        self.hub_ctrl = 0
        self.hub_count_acc = 0.0  # samples emitted
        self.hub_t = 0            # cycle of the last hub update
        self.hub_snap = 0
        # capture
        self.cap_ctrl_src = 0
        self.cap_len = 19200
        self.cap_base = CAPBUF_BASE
        self.cap_busy_until = None
        self.cap_done = 0
        self.cap_start_idx = 0
        self.cap_valid = 0
        self.caps_taken = 0
        self.capbuf = bytearray(random.Random(seed).getrandbits(8) for _ in range(0x8000))
        self._rng = random.Random(seed + 1)
        # correlator
        self.c_ctrl = 0
        self.c_irq_mask = 0
        self.c_sample_hi_latch = 0
        self.c_writes = 0
        self.c_loads = 0
        self.c_resets = 0
        # vfe
        self.v_ctrl = 2
        self.v_thresh = 2415200
        self.v_rec_words: list[int] = []
        self.v_fifo: list[int] = []  # apply_at of queued records
        self.v_records = 0
        self.v_sym_q = [0] * 16
        self.v_sym_next = [None] * 16  # sample index at which the head word is used up
        self.v_sym_pushes = 0
        self.v_hi_latch = 0
        self.v_late = 0
        # CSR names the firmware touched (reads, writes): the carrier report lists any it reads that this
        # model answers only with the default 0
        self.csr_reads: dict[str, int] = {}
        self.csr_writes: dict[str, int] = {}
        # live front end (live_rf): what the gateware's clock monitor and MAX2769B writer show
        if live_rf:
            from glonass import max2769b as mx

            d = mx.design_configuration()
            self.max_words = [d.conf1, d.conf2, d.pllconf, d.div, d.fdiv]
        else:
            self.max_words = [0] * 5
        # UART TX FIFO (uart_fifo)
        self.uf = dict(uart_fifo) if uart_fifo else None
        self.uf_level = float(self.uf.get("preload", 0)) if self.uf else 0.0
        self.uf_t = 0
        self.uf_full_reads = 0
        self.rx_queue = bytearray()  # UART RX: host bytes waiting in the RX FIFO
        self.fm: FlashMasterModel | None = None  # the live SDRAM SoC's flash master (_carrier_setup)
        # the STM32 link's engine channel (link v2, attach_engine): the STM32's position engine as its host build
        # (firmware/stm32/host/engine_host.py), answering at once; its sentences join the UART text at line ends
        self.eng_on = False
        self.eng = None
        self.eng_rx = bytearray()
        self.eng_nmea = bytearray()
        self.eng_stats = {"to_engine": 0, "from_engine": 0, "nmea_bytes": 0, "starts": 0}
        # PPS core (pps_model)
        self.pps = {"armed": 0, "late": 0, "fired": 0, "target": 0, "period": 0, "last": 0, "arms": 0,
                    "ctrl": 0, "t_lo": 0, "t_hi": 0, "width": 0, "per": 0}

    def __getstate__(self):
        d = dict(self.__dict__)
        if isinstance(d.get("capbuf"), memoryview):
            d["capbuf"] = None  # SocSim.__setstate__ restores the view into main RAM
        d["eng"] = None  # a resumed run starts a new engine: it says HELLO, the receiver sends it everything again
        return d

    # -- the engine channel ---------------------------------------------------------------------
    def attach_engine(self) -> None:
        """The STM32's position engine on the engine channel (an ENGINE=mcu or shadow firmware)."""
        self.eng_on = True

    def _engine(self):
        if self.eng is None:
            import importlib
            host = str(Path(__file__).resolve().parents[2] / "stm32" / "host")
            if host not in sys.path:
                sys.path.insert(0, host)
            self.eng = importlib.import_module("engine_host").Engine()
            self.eng_stats["starts"] += 1
            self._eng_collect()
        return self.eng

    def _eng_collect(self) -> None:
        back = self.eng.take()
        self.eng_rx += back
        self.eng_stats["from_engine"] += len(back)
        self.eng_nmea += self.eng.take_nmea()
        self._eng_nmea_flush()

    def _eng_nmea_flush(self) -> None:
        """The STM32's merge: its sentences go between whole console lines (src/merge.c)."""
        k = self.eng_nmea.rfind(b"\n")
        if k >= 0 and (not self.tx or self.tx[-1:] == b"\n"):
            self.tx += self.eng_nmea[:k + 1]
            self.eng_stats["nmea_bytes"] += k + 1
            del self.eng_nmea[:k + 1]

    # -- UART TX FIFO ---------------------------------------------------------------------------
    def _uf_drain(self) -> None:
        if self.uf is not None:
            self.uf_level = max(0.0, self.uf_level - (self.cycles - self.uf_t) * self.uf["bytes_per_cycle"])
            self.uf_t = self.cycles

    # -- the one sample counter ---------------------------------------------------------------
    def _hub_running(self) -> bool:
        run = self.hub_ctrl & 1
        src = (self.hub_ctrl >> 1) & 3
        if not run:
            return False
        if src == 1:
            return bool(self.v_ctrl & 1)
        if src == 0:
            return self.live_rf  # live ADC: needs CLKOUT (the RF module)
        return src in (2, 3)  # pattern / zero

    def hub_update(self) -> None:
        now = self.cycles
        if self._hub_running():
            self.hub_count_acc += (now - self.hub_t) * SAMPLES_PER_CYCLE
        self.hub_t = now

    def count(self) -> int:
        self.hub_update()
        return int(self.hub_count_acc)

    # -- timer0 ------------------------------------------------------------------------------
    def timer_value(self) -> int:
        if not self.t_en:
            return self.t_load
        el = self.cycles - self.t_start
        if el <= self.t_load:
            return self.t_load - el
        if not self.t_reload:
            return 0
        period = self.t_reload + 1
        return self.t_reload - ((el - self.t_load - 1) % period)

    def timer_tick(self) -> None:
        """Latch zero events up to now (called by the simulator when cycles >= t_next_zero)."""
        while self.t_next_zero is not None and self.cycles >= self.t_next_zero:
            self.t_pending = 1
            self.t_next_zero = self.t_next_zero + self.t_reload + 1 if self.t_reload else None

    def irq_pending(self) -> int:
        p = 0
        if self.u_pending & self.u_enable or (self.__dict__.get("rx_queue") and self.u_enable & 2):
            p |= 1
        if self.t_pending and self.t_enable:
            p |= 2
        return p

    def next_event(self) -> int:
        cands = [c for c in (self.t_next_zero,) if c is not None]
        return min(cands) if cands else 1 << 62

    # -- CSR bus -----------------------------------------------------------------------------
    def csr_read(self, addr: int) -> int:
        if self.ident_base is not None and self.ident_base <= addr < self.ident_base + 0x800:
            if "identifier_check" not in self.marks:
                self.marks["identifier_check"] = self.cycles
            i = (addr - self.ident_base) // 4
            return self.ident[i] if i < len(self.ident) else 0
        name = self.regs.get(addr)
        if name is None:
            self.unknown[addr] = self.unknown.get(addr, 0) + 1
            return 0
        self.csr_reads[name] = self.csr_reads.get(name, 0) + 1
        if self.__dict__.get("fm") is not None and name.startswith("spiflash_master_"):
            return self.fm.read(name)
        if self.live_rf or self.uf is not None or self.pps_model:
            v = self._csr_read_modelled(name)
            if v is not None:
                return v
        if name == "timer0_value":
            return self.t_latched
        if name == "timer0_ev_pending":
            self.timer_tick()
            return self.t_pending
        if name == "timer0_ev_status":
            return 1 if self.timer_value() == 0 else 0
        if name in ("timer0_load", "timer0_reload", "timer0_en", "timer0_ev_enable"):
            return {"timer0_load": self.t_load, "timer0_reload": self.t_reload, "timer0_en": self.t_en,
                    "timer0_ev_enable": self.t_enable}[name]
        if name in ("uart_txfull", "uart_rxfull"):
            return 0
        if name in ("uart_rxempty", "uart_txempty"):
            return 1
        if name == "uart_ev_pending":
            return self.u_pending
        if name == "uart_ev_enable":
            return self.u_enable
        if name == "uart_rxtx":
            return 0
        # the STM32 link's engine channel (link v2): with attach_engine the STM32's engine (txfull 0, rxempty,
        # peer_erxrdy 1, erxrdy 1); without, present and nothing answering (rxempty 1, peer_erxrdy 0)
        if name == "uart_eng_status":
            if not self.eng_on:
                return 0b1010
            self._engine()
            return 0b1100 | (0 if self.eng_rx else 2)
        if name == "uart_eng_rxtx":
            return self.eng_rx[0] if self.eng_rx else 0
        if name == "uart_phy_tuning_word":
            return self.uart_tw
        if name == "samplehub_control":
            return self.hub_ctrl & 7
        if name == "samplehub_status":
            return 1 << 3  # corr_clk_ok (harness: clk96 from the sys PLL)
        if name == "samplehub_count_lo":
            return self.hub_snap & MASK32
        if name == "samplehub_count_hi":
            return (self.hub_snap >> 32) & 0xFFFF
        if name == "corr_status":
            return 1 << 2
        if name == "capture_status":
            self._cap_poll()
            busy = 1 if self.cap_busy_until is not None else 0
            return busy | (self.cap_done << 1)
        if name == "capture_start_sample_lo":
            return self.cap_start_idx & MASK32
        if name == "capture_start_sample_hi":
            return ((self.cap_start_idx >> 32) & 0xFFFF) | (self.cap_valid << 31)
        if name == "capture_stored_bytes":
            return min(0x8000, self.cap_len // 2)
        self.csr_reads.setdefault("~defaulted:" + name, 0)
        self.csr_reads["~defaulted:" + name] += 1
        return 0  # other counters (drops, timeouts, clkmon, max2769b, ...) read 0

    # what the RF module, the TX FIFO and the PPS core answer when they are modelled (None: csr_read's answer)
    def _csr_read_modelled(self, name: str) -> int | None:
        if self.live_rf:
            if name == "clkmon_status":  # CLKOUT present, PLL96 locked, clk96 present, MAX2769B PLL_LD
                return 0xF
            if name == "clkmon_clkout_freq":
                # the carrier's monitor counts CLKOUT against sys made from CLKOUT: exactly 19.2 MHz
                return 19_200_000
            if name == "clkmon_clk96_freq":
                return 96_000_000
            if name == "max2769b_status":
                return 2  # done, not busy
            if name == "max2769b_writes_done":
                return 8
            if name.startswith("max2769b_") and name[9:] in ("conf1", "conf2", "pllconf", "div", "fdiv"):
                return self.max_words[("conf1", "conf2", "pllconf", "div", "fdiv").index(name[9:])]
            if name in ("corr_timeouts", "corr_cdc_drops", "samplehub_live_drops"):
                return 0
        if self.uf is not None:
            rxq = self.__dict__.get("rx_queue")
            if name == "uart_rxempty":
                return 0 if rxq else 1
            if name == "uart_rxtx":
                return rxq[0] if rxq else 0
            if name == "uart_ev_pending":  # RX level event: pending while the FIFO holds a byte
                return (2 if rxq else 0) | (self.u_pending & 1)
            if name in ("uart_txfull", "uart_txempty"):
                self._uf_drain()
                if name == "uart_txfull":
                    full = self.uf_level > self.uf["depth"] - 1
                    self.uf_full_reads += full
                    return int(full)
                return int(self.uf_level <= 0.0)
        if self.pps_model and name.startswith("pps_"):
            return self._pps_read(name)
        return None

    def _pps_tick(self) -> None:
        p = self.pps
        if not p["armed"] or not self._hub_running():
            return
        n = self.count()
        while p["armed"] and n >= p["target"]:
            p["fired"] += 1
            p["last"] = p["target"]
            if p["period"]:
                p["target"] += p["period"]
            else:
                p["armed"] = 0

    def _pps_read(self, name: str) -> int:
        p = self.pps
        self._pps_tick()
        if name == "pps_status":
            running = 1 if self._hub_running() else 0
            return p["armed"] | (p["late"] << 1) | (running << 2) | ((p["fired"] & 0xFFFFFF) << 8)
        if name == "pps_last_lo":
            return p["last"] & MASK32
        if name == "pps_last_hi":
            return (p["last"] >> 32) & 0xFFFF
        return {"pps_target_lo": p["t_lo"], "pps_target_hi": p["t_hi"], "pps_width": p["width"],
                "pps_period": p["per"], "pps_ctrl": p["ctrl"]}.get(name, 0)

    def _pps_write(self, name: str, v: int) -> None:
        p = self.pps
        if name == "pps_arm":
            self._pps_tick()
            t = ((p["t_hi"] & 0xFFFF) << 32) | p["t_lo"]
            d = (t - self.count()) % (1 << 48)
            p["arms"] += 1
            p["late"] = 0 if 1 <= d < (1 << 47) else 1
            p["armed"] = 1 - p["late"]
            p["target"] = self.count() + d if not p["late"] else t
            p["period"] = p["per"]
        else:
            key = {"pps_target_lo": "t_lo", "pps_target_hi": "t_hi", "pps_width": "width", "pps_period": "per",
                   "pps_ctrl": "ctrl"}.get(name)
            if key:
                p[key] = v

    def csr_write(self, addr: int, v: int) -> None:
        name = self.regs.get(addr)
        if name is None:
            self.unknown[addr] = self.unknown.get(addr, 0) + 1
            return
        self.csr_writes[name] = self.csr_writes.get(name, 0) + 1
        if self.__dict__.get("fm") is not None and name.startswith("spiflash_master_"):
            self.fm.write(name, v)
            return
        if self.pps_model and name.startswith("pps_"):
            self._pps_write(name, v)
            return
        if name == "uart_rxtx" and self.uf is not None:
            self._uf_drain()
            if self.uf_level > self.uf["depth"] - 1:
                self.uf.setdefault("overflows", 0)
                self.uf["overflows"] += 1  # a write into a full FIFO: the byte is lost on the SoC
            else:
                self.uf_level += 1.0
        if name == "ctrl_reset":
            if v & 1:
                self.reboots += 1
                raise Halt("ctrl_reset (reboot)")
        elif name == "uart_rxtx":
            self.tx.append(v & 0xFF)
            if self.eng_nmea and v & 0xFF == 0x0A:
                self._eng_nmea_flush()
        elif name == "uart_eng_rxtx":
            if self.eng_on:
                self._engine().feed(bytes([v & 0xFF]))
                self.eng_stats["to_engine"] += 1
                self._eng_collect()
        elif name == "uart_eng_rxpop":
            if self.eng_rx:
                del self.eng_rx[0]
        elif name == "uart_phy_tuning_word":
            if self.uf is not None:  # the TX FIFO drains at the new baud from now on
                self._uf_drain()
                self.uf["bytes_per_cycle"] = (v & 0xFFFFFFFF) / 2**32 / 10
            self.uart_tw = v & 0xFFFFFFFF
            self.uart_tw_writes.append((self.cycles, self.uart_tw, len(self.tx)))
            self.marks.setdefault("uart_tuning_word", self.cycles)
        elif name == "ledctl_control":
            self.leds.append((self.cycles, v & 0xF))
        elif name == "uart_ev_pending":
            self.u_pending &= ~v
            if v & 2 and self.uf is not None and self.__dict__.get("rx_queue"):
                del self.rx_queue[0]  # writing the RX pending bit pops the FIFO (LiteX UART)
        elif name == "uart_ev_enable":
            self.u_enable = v & 3
        elif name == "timer0_load":
            self.t_load = v
        elif name == "timer0_reload":
            self.t_reload = v
        elif name == "timer0_en":
            if v & 1:
                self.marks.setdefault("hal_init_timer0_on", self.cycles)
            self.t_en = v & 1
            if self.t_en:
                self.t_start = self.cycles
                self.t_next_zero = self.cycles + self.t_load
            else:
                self.t_next_zero = None
        elif name == "timer0_update_value":
            self.t_latched = self.timer_value()
        elif name == "timer0_ev_pending":
            if v & 1:
                self.timer_tick()
                self.t_pending = 0
        elif name == "timer0_ev_enable":
            self.t_enable = v & 1
        elif name == "samplehub_control":
            self.hub_update()
            if v & 8:  # clear: count 0 + correlator reset
                self.hub_count_acc = 0.0
                self.c_ctrl = 0
                self.log.append((self.cycles, "hub clear"))
                if self.live is not None and ((v >> 1) & 3) == 0:
                    self.live.clear()  # the scenario starts again from its sample 0 as the ADC stream
                    self.live.write(0x002, 0x80000000, 0)  # the hub's clear resets the correlator too
            if v & 16:
                self.hub_snap = int(self.hub_count_acc)
            self.hub_ctrl = v & 7
            if v & 1:
                self.marks.setdefault("stream_run", self.cycles)
            self.log.append((self.cycles, f"samplehub_control = 0x{v:02x}"))
        elif name == "capture_control":
            self.cap_ctrl_src = (v >> 2) & 3
            if v & 2:
                self.cap_busy_until = None
                self.cap_done = 0
                if self.live is not None:
                    self.live.hold = None
            if v & 1:
                self._cap_start()
        elif name == "capture_length":
            self.cap_len = v
        elif name == "capture_base":
            self.cap_base = v

    def _cap_start(self) -> None:
        self.cap_done = 0
        self.cap_valid = 0
        n = (self.cap_len + 3) & ~3
        self.cap_start_idx = self.count()
        self.cap_valid = 1 if self.cap_ctrl_src == 3 else 0
        self.cap_busy_until = self.cycles + int(n / SAMPLES_PER_CYCLE) + 64
        self.caps_taken += 1
        self.cap_n = min(n, 2 * len(self.capbuf))
        if self.live is not None:
            self.live.hold = self.cap_start_idx
        if self.live is None:
            # fresh noise every capture (no satellite in the model)
            self.capbuf[:] = self._rng.randbytes(0x8000)

    def _cap_poll(self) -> None:
        if self.cap_busy_until is not None and self.cycles >= self.cap_busy_until:
            self.cap_busy_until = None
            self.cap_done = 1
            if self.live is not None and self.live.gen is not None:
                data = self.live.capture(self.cap_start_idx, self.cap_n)
                self.capbuf[:len(data)] = data
                self.live.hold = None

    # -- correlator (word addressed) ----------------------------------------------------------
    def corr_read(self, off: int) -> int:
        a = off >> 2
        if self.live is not None:
            if a == 0x000:
                self.marks.setdefault("corr_id_read", self.cycles)
            return self.live.read(a, self.count())
        if a == 0x000:
            self.marks.setdefault("corr_id_read", self.cycles)
            return 0x434F5202
        if a == 0x001:
            return 10 | (2 << 8) | (5 << 12) | (24 << 16) | (4 << 24)
        if a == 0x002:
            return self.c_ctrl & 1
        if a in (0x004, 0x005):
            g = self.count() if (self.c_ctrl & 1) else self.c_g_frozen()
            if a == 0x004:
                self.c_sample_hi_latch = (g >> 32) & 0xFFFF
                return g & MASK32
            return self.c_sample_hi_latch
        if a == 0x008:
            return self.c_irq_mask
        return 0

    def c_g_frozen(self) -> int:
        return 0

    def corr_write(self, off: int, v: int) -> None:
        a = off >> 2
        self.c_writes += 1
        if self.live is not None:
            if a == 0x002:
                self.c_ctrl = 0 if v & 0x80000000 else v & 1
                if v & 0x80000000:
                    self.c_resets += 1
                self.log.append((self.cycles, f"corr CTRL = 0x{v:08x}"))
            elif 0x100 <= a < 0x200 and (a & 15) == 12 and v & 1:
                self.c_loads += 1
            self.live.write(a, v, self.count())
            return
        if a == 0x002:
            if v & 0x80000000:
                self.c_resets += 1
                self.c_ctrl = 0
            else:
                self.c_ctrl = v & 1
            self.log.append((self.cycles, f"corr CTRL = 0x{v:08x}"))
        elif a == 0x008:
            self.c_irq_mask = v & 0x3FF
        elif 0x100 <= a < 0x200 and (a & 15) == 12 and v & 1:
            self.c_loads += 1

    # -- virtual front end ----------------------------------------------------------------------
    def _vfe_advance(self) -> None:
        now = self.count()
        # a record leaves the FIFO once its apply_at (32-bit, wrap-safe) has passed
        while self.v_fifo and ((now - self.v_fifo[0]) & MASK32) < 0x80000000:
            self.v_fifo.pop(0)
        for c in range(16):
            while self.v_sym_q[c] and self.v_sym_next[c] is not None and now >= self.v_sym_next[c]:
                self.v_sym_q[c] -= 1
                self.v_sym_next[c] = self.v_sym_next[c] + 16 * 192000 if self.v_sym_q[c] else None

    def vfe_read(self, off: int) -> int:
        a = off >> 2
        if a == 0x0D:
            self.marks.setdefault("vfe_id_read", self.cycles)
            return 0x53460A21
        if a == 0x00:
            return self.v_ctrl
        if a == 0x01:
            self._vfe_advance()
            q = len(self.v_fifo)
            return (1 if q == 0 else 0) | (2 if q >= 16 else 0) | (q << 8)
        if a in (0x06, 0x07):
            g = self.count()
            if a == 0x06:
                self.v_hi_latch = (g >> 32) & 0xFFFF
                return g & MASK32
            return self.v_hi_latch
        if a == 0x10:
            self._vfe_advance()
            return sum(min(self.v_sym_q[c], 2) << (2 * c) for c in range(10))
        return 0

    def vfe_write(self, off: int, v: int) -> None:
        a = off >> 2
        if a == 0x00:
            self.hub_update()
            if v & 0x80000000:
                self.v_fifo.clear()
                self.v_rec_words.clear()
                self.v_sym_q = [0] * 16
                self.v_sym_next = [None] * 16
                self.v_ctrl = v & 2
                if self._hub_running():
                    pass
                self.log.append((self.cycles, "vfe SOFT_RESET"))
            else:
                self.v_ctrl = v & 3
                self.log.append((self.cycles, f"vfe CTRL = 0x{v:x}"))
        elif a == 0x03:
            self.v_thresh = v
        elif a == 0x08:
            self.v_rec_words.append(v)
            if len(self.v_rec_words) == 11:
                if len(self.v_fifo) < 16:
                    self.v_fifo.append(self.v_rec_words[0])
                self.v_records += 1
                self.v_rec_words.clear()
        elif a == 0x0A:
            c = (v >> 24) & 0xF
            if self.v_sym_q[c] < 2:
                self.v_sym_q[c] += 1
                if self.v_sym_next[c] is None:
                    self.v_sym_next[c] = self.count() + 16 * 192000
            self.v_sym_pushes += 1


class SocSim:
    def __init__(self, soc: SocModel, flash: bytearray, sram_base: int, sram_size: int, entry: int,
                 capbuf: bytearray, miss_flash: int = MISS_FLASH, main_ram: tuple[int, bytearray] | None = None,
                 l2: SdramL2 | None = None):
        """miss_flash: sys cycles per 32-byte refill from the SPI flash (flash_refill_cycles).  main_ram (base,
        bytes): the SDRAM, behind ``l2`` (every I-/D-cache refill and store from it is costed by the
        L2 / SDRAM model); the capture buffer is then a view into it."""
        self.soc = soc
        self.flash = flash
        self.flash_end = FLASH_BASE + len(flash)
        self.miss_flash = miss_flash
        self.sram = bytearray(sram_size)
        self.sram_base = sram_base
        self.sram_end = sram_base + sram_size
        self.capbuf = capbuf
        self.mram_base, self.mram = main_ram if main_ram else (1 << 40, bytearray(0))
        self.mram_end = self.mram_base + len(self.mram)
        self.l2 = l2
        self.pc = entry
        self.regs = [0] * 32
        self.csr = {CSR_MSTATUS: 0, CSR_MIE: 0, CSR_MTVEC: 0, CSR_MEPC: 0, CSR_MCAUSE: 0, CSR_IRQ_MASK: 0}
        self.cycles = 0
        self.instructions = 0
        self.itags = [-1] * 128
        self.dtags = [-1] * 128
        self.imiss_flash = self.imiss_sram = self.dmiss_flash = self.dmiss_sram = 0
        self.imiss_mram = self.dmiss_mram = self.mram_stores = 0
        self.mram_store_lo, self.mram_store_hi = 1 << 40, 0  # address range the CPU stored into main RAM
        self.mram_cycles = 0  # stall cycles of every main-RAM refill / store
        self.dcache_flushes = 0
        self.dflush = main_ram is not None  # model flush_cpu_dcache (_carrier_setup: always)
        self.isr_log: list[tuple[int, int, int]] = []  # (start cycle, cycles, pending bits)
        self.in_trap = None
        self.stack_min = self.sram_end
        self._dec: dict[int, tuple] = {}  # run(): decoded instructions by address
        self._sram_code_hi = 0            # run(): block RAM below this address holds decoded code
        self.capview_off = None           # the capture buffer is main RAM from this offset (SDRAM SoC)
        # call timing (watch_calls): entry pc -> function name; finished calls longer than watch_min cycles
        self.watch: dict[int, list] = {}
        self.watch_frames: list = []
        self.calls: list = []             # (name, entry cycle, cycles, interrupt cycles inside)
        self.watch_min = 48_000

    def watch_calls(self, syms: dict[str, int], names) -> None:
        """Time every main-loop call of these functions (entry to the return with the entry's sp)."""
        for n in names:
            if n in syms:
                self.watch.setdefault(syms[n], []).append(("enter", n))

    def _on_watch(self, pc: int, cycles: int) -> None:
        for role in list(self.watch.get(pc, ())):
            if role[0] == "enter" and self.in_trap is None:
                ra = self.regs[1]
                self.watch_frames.append((role[1], cycles, self.regs[2], ra, len(self.isr_log)))
                self.watch.setdefault(ra, []).append(("ret",))
            elif role[0] == "ret":
                for i in range(len(self.watch_frames) - 1, -1, -1):
                    name, t0, sp, ra, k = self.watch_frames[i]
                    if ra == pc and sp == self.regs[2]:
                        del self.watch_frames[i]
                        self.watch[pc].remove(("ret",))
                        if not self.watch[pc]:
                            del self.watch[pc]
                        if cycles - t0 >= self.watch_min:
                            isr = sum(c for (_, c, _) in self.isr_log[k:])
                            self.calls.append((name, t0, cycles - t0, isr))
                        break

    def __getstate__(self):  # pickle (run_carrier save=): views are rebuilt, the decode cache refills itself
        d = dict(self.__dict__)
        d["_dec"] = {}
        d["_sram_code_hi"] = 0
        if self.capview_off is not None:
            d["capbuf"] = None
        return d

    def __setstate__(self, d):
        self.__dict__.update(d)
        if self.capview_off is not None:
            self.capbuf = memoryview(self.mram)[self.capview_off:self.capview_off + 0x8000]
            self.soc.capbuf = self.capbuf

    # -- memory ------------------------------------------------------------------------------
    def _region(self, addr: int):
        if self.sram_base <= addr < self.sram_end:
            return self.sram, addr - self.sram_base
        if FLASH_BASE <= addr < self.flash_end:
            return self.flash, addr - FLASH_BASE
        if self.mram_base <= addr < self.mram_end:
            return self.mram, addr - self.mram_base
        if CAPBUF_BASE <= addr < CAPBUF_BASE + len(self.capbuf):
            return self.capbuf, addr - CAPBUF_BASE
        return None, 0

    def load(self, addr: int, size: int, signed: bool) -> int:
        mem, off = self._region(addr)
        if mem is not None:
            if self.dtags is not None:
                line = addr >> 5
                si = line & 127
                if self.dtags[si] != line:
                    self.dtags[si] = line
                    if mem is self.flash:
                        self.cycles += self.miss_flash
                        self.dmiss_flash += 1
                    elif mem is self.mram:
                        c = self.l2.refill32(addr, self.cycles)
                        self.cycles += c
                        self.mram_cycles += c
                        self.dmiss_mram += 1
                    else:
                        self.cycles += MISS_SRAM
                        self.dmiss_sram += 1
            if size == 4:
                return struct.unpack_from("<I", mem, off)[0]
            if size == 2:
                v = mem[off] | (mem[off + 1] << 8)
                return _sext(v, 16) & MASK32 if signed else v
            v = mem[off]
            return _sext(v, 8) & MASK32 if signed else v
        soc = self.soc
        soc.cycles = self.cycles
        if CSR_BASE <= addr < CSR_BASE + 0x10000:
            self.cycles += IO_CSR
            return soc.csr_read(addr & ~3)
        if CORR_BASE <= addr < CORR_BASE + 0x1000:
            self.cycles += IO_CORR
            return soc.corr_read(addr - CORR_BASE)
        if VFE_BASE <= addr < VFE_BASE + 0x1000:
            self.cycles += IO_VFE
            return soc.vfe_read(addr - VFE_BASE)
        raise RuntimeError(f"load from unmapped 0x{addr:08x} at pc 0x{self.pc:08x}")

    def store(self, addr: int, size: int, v: int) -> None:
        if self.sram_base <= addr < self.sram_end:
            off = addr - self.sram_base
            if size == 4:
                struct.pack_into("<I", self.sram, off, v & MASK32)
            elif size == 2:
                self.sram[off] = v & 0xFF
                self.sram[off + 1] = (v >> 8) & 0xFF
            else:
                self.sram[off] = v & 0xFF
            return
        if self.mram_base <= addr < self.mram_end:
            off = addr - self.mram_base
            for k in range(size):
                self.mram[off + k] = (v >> (8 * k)) & 0xFF
            c = self.l2.store(addr, self.cycles)
            self.cycles += c
            self.mram_cycles += c
            self.mram_stores += 1
            self.mram_store_lo = min(self.mram_store_lo, addr)
            self.mram_store_hi = max(self.mram_store_hi, addr + size)
            return
        soc = self.soc
        soc.cycles = self.cycles
        if CSR_BASE <= addr < CSR_BASE + 0x10000:
            self.cycles += IO_CSR
            soc.csr_write(addr & ~3, v & MASK32)
            return
        if CORR_BASE <= addr < CORR_BASE + 0x1000:
            self.cycles += IO_CORR
            soc.corr_write(addr - CORR_BASE, v & MASK32)
            return
        if VFE_BASE <= addr < VFE_BASE + 0x1000:
            self.cycles += IO_VFE
            soc.vfe_write(addr - VFE_BASE, v & MASK32)
            return
        raise RuntimeError(f"store to 0x{addr:08x} (flash / capture buffer are read-only here) at pc 0x{self.pc:08x}")

    # -- interrupts ----------------------------------------------------------------------------
    def irq_check(self) -> None:
        soc = self.soc
        soc.cycles = self.cycles
        soc.timer_tick()
        p = soc.irq_pending()
        ms = self.csr[CSR_MSTATUS]
        if p & self.csr[CSR_IRQ_MASK] and ms & MSTATUS_MIE and self.csr[CSR_MIE] & MIE_MEIE:
            self.csr[CSR_MEPC] = self.pc
            self.csr[CSR_MCAUSE] = 0x8000000B
            ms = (ms & ~MSTATUS_MPIE) | MSTATUS_MPIE
            self.csr[CSR_MSTATUS] = ms & ~MSTATUS_MIE
            self.pc = self.csr[CSR_MTVEC] & ~3
            self.cycles += BRANCH_PENALTY + 2
            self.in_trap = (self.cycles, p & self.csr[CSR_IRQ_MASK])
            soc.marks.setdefault("first_interrupt", self.cycles)

    def csr_op(self, csr: int, funct3: int, src: int) -> int:
        soc = self.soc
        if csr == CSR_IRQ_PENDING:
            soc.cycles = self.cycles
            soc.timer_tick()
            old = soc.irq_pending()
        elif csr == CSR_MIP:
            old = MIE_MEIE if soc.irq_pending() & self.csr[CSR_IRQ_MASK] else 0
        else:
            old = self.csr.get(csr, 0)
        op = funct3 & 3
        if op == 1:
            new = src
        elif op == 2:
            new = old | src
        else:
            new = old & ~src
        if csr not in (CSR_IRQ_PENDING, CSR_MIP) and not (op != 1 and src == 0):
            self.csr[csr] = new & MASK32
        return old

    # -- run ------------------------------------------------------------------------------------
    @staticmethod
    def _decode(ins: int, region: int) -> tuple:
        """One instruction word -> (kind, rd, rs1, dep2, funct3, imm, aux, region) for run().  rs1 is the raw
        field and dep2 the rs2 field of the opcodes whose rs2 the load-use check looks at (OP, STORE, BRANCH),
        else -1: run_reference()'s load-use rule, which reads the fields whatever the format."""
        opcode = ins & 0x7F
        rd = (ins >> 7) & 0x1F
        rs1 = (ins >> 15) & 0x1F
        rs2 = (ins >> 20) & 0x1F
        f3 = (ins >> 12) & 7
        dep2 = rs2 if opcode in (0x33, 0x23, 0x63) else -1
        if opcode == 0x13:
            return (_K_OPIMM, rd, rs1, dep2, f3, _sext(ins >> 20, 12), (rs2 & 31) | (((ins >> 30) & 1) << 5), region)
        if opcode == 0x03:
            size = 4 if f3 == 2 else (2 if f3 & 3 == 1 else 1)
            return (_K_LOAD, rd, rs1, dep2, f3, _sext(ins >> 20, 12), size | ((1 if f3 < 4 else 0) << 3), region)
        if opcode == 0x63:
            imm = _sext((((ins >> 31) & 1) << 12) | (((ins >> 7) & 1) << 11) | (((ins >> 25) & 0x3F) << 5) |
                        (((ins >> 8) & 0xF) << 1), 13)
            return (_K_BRANCH, rd, rs1, dep2, f3, imm, 0, region)
        if opcode == 0x33:
            return (_K_OP, rd, rs1, dep2, f3, 0, ins >> 25, region)
        if opcode == 0x23:
            imm = _sext(((ins >> 25) << 5) | ((ins >> 7) & 0x1F), 12)
            return (_K_STORE, rd, rs1, dep2, f3, imm, 4 if f3 == 2 else (2 if f3 == 1 else 1), region)
        if opcode == 0x6F:
            imm = _sext((((ins >> 31) & 1) << 20) | (((ins >> 12) & 0xFF) << 12) | (((ins >> 20) & 1) << 11) |
                        (((ins >> 21) & 0x3FF) << 1), 21)
            return (_K_JAL, rd, rs1, dep2, f3, imm, 0, region)
        if opcode == 0x37:
            return (_K_LUI, rd, rs1, dep2, f3, ins & 0xFFFFF000, 0, region)
        if opcode == 0x67:
            return (_K_JALR, rd, rs1, dep2, f3, _sext(ins >> 20, 12), 0, region)
        if opcode == 0x17:
            return (_K_AUIPC, rd, rs1, dep2, f3, ins & 0xFFFFF000, 0, region)
        if opcode == 0x0F:
            return (_K_FENCE, rd, rs1, dep2, f3, 0, 0, region)
        if opcode == 0x73:
            return (_K_SYSTEM, rd, rs1, dep2, f3, ins, ins >> 20, region)
        return (_K_BAD, rd, rs1, dep2, f3, opcode, 0, region)

    def run(self, max_cycles: int, stop=None, poll_every: int = 20000) -> str:
        """The interpreter: cycle for cycle what run_reference() computes (same cycle model, same interrupt
        timing, same state), about twice as fast -- decoded instructions cached per address (dropped at
        fence.i and when the CPU stores over them), block-RAM loads / stores inline, the hot state in locals."""
        regs = self.regs
        flash, sram, mram = self.flash, self.sram, self.mram
        sram_base, sram_end = self.sram_base, self.sram_end
        flash_end, miss_flash = self.flash_end, self.miss_flash
        mram_base, mram_end, l2 = self.mram_base, self.mram_end, self.l2
        dflush = self.dflush
        itags, dtags = self.itags, self.dtags
        unpack = struct.Struct("<I").unpack_from
        pack_into = struct.Struct("<I").pack_into
        dec = self._dec
        soc = self.soc
        csr = self.csr
        BIG = 1 << 62
        tz = soc.t_next_zero
        next_ev = tz if tz is not None else BIG
        lld = -1
        cycles, ninstr, pc = self.cycles, self.instructions, self.pc
        watch = self.__dict__.setdefault("watch", {})
        next_poll = ninstr + poll_every
        cur_line = -1  # the I-cache line of the previous instruction (present: it was just fetched)
        code_hi = self._sram_code_hi
        try:
            while cycles < max_cycles:
                d = dec.get(pc)
                if d is None:
                    if sram_base <= pc < sram_end:
                        d = self._decode(unpack(sram, pc - sram_base)[0], 0)
                        if pc + 4 > code_hi:
                            code_hi = self._sram_code_hi = pc + 4
                    elif mram_base <= pc < mram_end:
                        d = self._decode(unpack(mram, pc - mram_base)[0], 1)
                    elif FLASH_BASE <= pc < flash_end:
                        d = self._decode(unpack(flash, pc - FLASH_BASE)[0], 2)
                    else:
                        raise RuntimeError(f"fetch from unmapped 0x{pc:08x}")
                    dec[pc] = d
                kind, rd, rs1, dep2, f3, imm, aux, region = d
                if pc in watch:
                    self._on_watch(pc, cycles)
                line = pc >> 5
                if line != cur_line and itags[line & 127] != line:
                    itags[line & 127] = line
                    if region == 0:
                        cycles += MISS_SRAM
                        self.imiss_sram += 1
                    elif region == 1:
                        c = l2.refill32(pc, cycles)
                        cycles += c
                        self.mram_cycles += c
                        self.imiss_mram += 1
                    else:
                        cycles += miss_flash
                        self.imiss_flash += 1
                cur_line = line
                ninstr += 1
                cycles += 1
                if lld >= 0:
                    if rs1 == lld or dep2 == lld:
                        cycles += 1
                    lld = -1
                next_pc = pc + 4
                if kind == _K_OPIMM:
                    a = regs[rs1]
                    if f3 == 0:
                        r = (a + imm) & MASK32
                    elif f3 == 7:
                        r = a & (imm & MASK32)
                    elif f3 == 1:
                        r = (a << (aux & 31)) & MASK32
                    elif f3 == 5:
                        sh = aux & 31
                        r = ((a - (1 << 32) if a & 0x80000000 else a) >> sh) & MASK32 if aux & 32 else a >> sh
                    elif f3 == 4:
                        r = a ^ (imm & MASK32)
                    elif f3 == 6:
                        r = a | (imm & MASK32)
                    elif f3 == 3:
                        r = 1 if a < (imm & MASK32) else 0
                    else:
                        r = 1 if (a - (1 << 32) if a & 0x80000000 else a) < imm else 0
                    if rd:
                        regs[rd] = r
                        if rd == 2 and r < self.stack_min and sram_base <= r < sram_end:
                            self.stack_min = r
                elif kind == _K_LOAD:
                    addr = (regs[rs1] + imm) & MASK32
                    size = aux & 7
                    if sram_base <= addr < sram_end:
                        dl = addr >> 5
                        if dtags[dl & 127] != dl:
                            dtags[dl & 127] = dl
                            cycles += MISS_SRAM
                            self.dmiss_sram += 1
                        off = addr - sram_base
                        if size == 4:
                            r = unpack(sram, off)[0]
                        elif size == 2:
                            r = sram[off] | (sram[off + 1] << 8)
                            if aux & 8 and r & 0x8000:
                                r |= 0xFFFF0000
                        else:
                            r = sram[off]
                            if aux & 8 and r & 0x80:
                                r |= 0xFFFFFF00
                    else:
                        self.pc, self.cycles = pc, cycles
                        r = self.load(addr, size, bool(aux & 8))
                        cycles = self.cycles
                    if rd:
                        regs[rd] = r
                        lld = rd
                    tz = soc.t_next_zero
                    next_ev = tz if tz is not None else BIG
                elif kind == _K_BRANCH:
                    a = regs[rs1]
                    b = regs[dep2]
                    if f3 == 0:
                        take = a == b
                    elif f3 == 1:
                        take = a != b
                    elif f3 == 4:
                        take = (a - (1 << 32) if a & 0x80000000 else a) < (b - (1 << 32) if b & 0x80000000 else b)
                    elif f3 == 5:
                        take = (a - (1 << 32) if a & 0x80000000 else a) >= (b - (1 << 32) if b & 0x80000000 else b)
                    elif f3 == 6:
                        take = a < b
                    else:
                        take = a >= b
                    if take:
                        next_pc = (pc + imm) & MASK32
                        cycles += BRANCH_PENALTY
                elif kind == _K_OP:
                    a = regs[rs1]
                    b = regs[dep2]
                    if aux == 1:
                        if f3 == 0:
                            r = (a * b) & MASK32
                            cycles += MUL_EXTRA
                        elif f3 == 1:
                            r = ((_s32(a) * _s32(b)) >> 32) & MASK32
                            cycles += MUL_EXTRA
                        elif f3 == 2:
                            r = ((_s32(a) * b) >> 32) & MASK32
                            cycles += MUL_EXTRA
                        elif f3 == 3:
                            r = ((a * b) >> 32) & MASK32
                            cycles += MUL_EXTRA
                        elif f3 == 4:
                            sa, sb = _s32(a), _s32(b)
                            if sb == 0:
                                r = MASK32
                            elif sa == -(1 << 31) and sb == -1:
                                r = sa & MASK32
                            else:
                                q = abs(sa) // abs(sb)
                                r = (-q if (sa < 0) != (sb < 0) else q) & MASK32
                            cycles += DIV_CYCLES
                        elif f3 == 5:
                            r = MASK32 if b == 0 else a // b
                            cycles += DIV_CYCLES
                        elif f3 == 6:
                            sa, sb = _s32(a), _s32(b)
                            if sb == 0:
                                r = a
                            elif sa == -(1 << 31) and sb == -1:
                                r = 0
                            else:
                                q = abs(sa) // abs(sb)
                                q = -q if (sa < 0) != (sb < 0) else q
                                r = (sa - q * sb) & MASK32
                            cycles += DIV_CYCLES
                        else:
                            r = a if b == 0 else a % b
                            cycles += DIV_CYCLES
                    else:
                        if f3 == 0:
                            r = (a - b) & MASK32 if aux == 0x20 else (a + b) & MASK32
                        elif f3 == 1:
                            r = (a << (b & 31)) & MASK32
                        elif f3 == 2:
                            r = 1 if _s32(a) < _s32(b) else 0
                        elif f3 == 3:
                            r = 1 if a < b else 0
                        elif f3 == 4:
                            r = a ^ b
                        elif f3 == 5:
                            r = (_s32(a) >> (b & 31)) & MASK32 if aux == 0x20 else a >> (b & 31)
                        elif f3 == 6:
                            r = a | b
                        else:
                            r = a & b
                    if rd:
                        regs[rd] = r
                elif kind == _K_STORE:
                    addr = (regs[rs1] + imm) & MASK32
                    v = regs[dep2]
                    if sram_base <= addr < sram_end:
                        off = addr - sram_base
                        if aux == 4:
                            pack_into(sram, off, v & MASK32)
                        elif aux == 2:
                            sram[off] = v & 0xFF
                            sram[off + 1] = (v >> 8) & 0xFF
                        else:
                            sram[off] = v & 0xFF
                        if addr < code_hi:  # over decoded code: decode it again when it runs
                            dec.pop(addr & ~3, None)
                            dec.pop((addr & ~3) + 4, None)
                    else:
                        self.pc, self.cycles = pc, cycles
                        self.store(addr, aux, v)
                        cycles = self.cycles
                        if mram_base <= addr < mram_end:
                            dec.pop(addr & ~3, None)
                            dec.pop((addr & ~3) + 4, None)
                    tz = soc.t_next_zero
                    next_ev = tz if tz is not None else BIG
                elif kind == _K_JAL:
                    if rd:
                        regs[rd] = next_pc
                    next_pc = (pc + imm) & MASK32
                    cycles += BRANCH_PENALTY
                elif kind == _K_LUI:
                    if rd:
                        regs[rd] = imm
                elif kind == _K_JALR:
                    t = (regs[rs1] + imm) & ~1 & MASK32
                    if rd:
                        regs[rd] = next_pc
                    next_pc = t
                    cycles += BRANCH_PENALTY
                elif kind == _K_AUIPC:
                    if rd:
                        regs[rd] = (pc + imm) & MASK32
                elif kind == _K_FENCE:
                    if f3 == 1:  # fence.i: the I-cache forgets everything
                        for i in range(128):
                            itags[i] = -1
                        dec.clear()
                        cur_line = -1
                    elif f3 == 5 and dflush:  # VexRiscv D-cache flush (.word 0x500F, libbase flush_cpu_dcache)
                        self.dcache_flushes += 1
                        for i in range(128):
                            dtags[i] = -1
                elif kind == _K_SYSTEM:
                    ins = imm
                    if ins == 0x30200073:  # mret
                        ms = csr[CSR_MSTATUS]
                        csr[CSR_MSTATUS] = (ms | MSTATUS_MIE) if ms & MSTATUS_MPIE else (ms & ~MSTATUS_MIE)
                        next_pc = csr[CSR_MEPC]
                        cycles += BRANCH_PENALTY
                        if self.in_trap is not None:
                            t0, p = self.in_trap
                            self.isr_log.append((t0, cycles - t0, p))
                            self.in_trap = None
                    elif f3 in (1, 2, 3, 5, 6, 7):
                        src = rs1 if f3 >= 5 else regs[rs1]
                        self.pc, self.cycles = pc, cycles
                        old = self.csr_op(aux, f3, src)
                        if rd:
                            regs[rd] = old & MASK32
                        next_ev = 0  # mask / MIE may have changed: check interrupts now
                    elif ins in (0x00100073, 0x00000073):
                        self.pc = pc
                        raise Halt(f"ebreak/ecall at 0x{pc:08x}")
                    elif ins == 0x10500073:  # wfi
                        pass
                    else:
                        self.pc = pc
                        raise RuntimeError(f"unsupported SYSTEM 0x{ins:08x} at 0x{pc:08x}")
                else:
                    self.pc = pc
                    raise RuntimeError(f"unknown opcode 0x{imm:02x} at 0x{pc:08x}")
                pc = next_pc
                if cycles >= next_ev:
                    self.pc, self.cycles = pc, cycles
                    self.irq_check()
                    pc, cycles = self.pc, self.cycles
                    tz = soc.t_next_zero
                    ne = tz if tz is not None else BIG
                    next_ev = min(ne, cycles + 64) if soc.irq_pending() else ne
                if ninstr >= next_poll and stop is not None:
                    next_poll = ninstr + poll_every
                    self.pc, self.cycles, self.instructions = pc, cycles, ninstr
                    why = stop(self)
                    if why:
                        return why
            return "cycle budget"
        finally:
            self.pc, self.cycles, self.instructions = pc, cycles, ninstr

    def run_reference(self, max_cycles: int, stop=None, poll_every: int = 20000) -> str:
        """The original, straightforward interpreter (kept as the reference run() is tested against)."""
        regs = self.regs
        flash, sram = self.flash, self.sram
        sram_base, sram_end = self.sram_base, self.sram_end
        flash_end, miss_flash = self.flash_end, self.miss_flash
        mram, mram_base, mram_end, l2 = self.mram, self.mram_base, self.mram_end, self.l2
        dflush = self.dflush
        itags = self.itags
        unpack = struct.Struct("<I").unpack_from
        last_load_rd = -1
        soc = self.soc
        next_ev = soc.next_event()
        n_poll = 0
        while self.cycles < max_cycles:
            pc = self.pc
            if sram_base <= pc < sram_end:
                ins = unpack(sram, pc - sram_base)[0]
                line = pc >> 5
                si = line & 127
                if itags[si] != line:
                    itags[si] = line
                    self.cycles += MISS_SRAM
                    self.imiss_sram += 1
            elif mram_base <= pc < mram_end:
                ins = unpack(mram, pc - mram_base)[0]
                line = pc >> 5
                si = line & 127
                if itags[si] != line:
                    itags[si] = line
                    c = l2.refill32(pc, self.cycles)
                    self.cycles += c
                    self.mram_cycles += c
                    self.imiss_mram += 1
            elif FLASH_BASE <= pc < flash_end:
                ins = unpack(flash, pc - FLASH_BASE)[0]
                line = pc >> 5
                si = line & 127
                if itags[si] != line:
                    itags[si] = line
                    self.cycles += miss_flash
                    self.imiss_flash += 1
            else:
                raise RuntimeError(f"fetch from unmapped 0x{pc:08x}")
            self.instructions += 1
            self.cycles += 1
            opcode = ins & 0x7F
            rd = (ins >> 7) & 0x1F
            rs1 = (ins >> 15) & 0x1F
            rs2 = (ins >> 20) & 0x1F
            funct3 = (ins >> 12) & 7
            if last_load_rd >= 0:
                if rs1 == last_load_rd or (opcode in (0x33, 0x23, 0x63) and rs2 == last_load_rd):
                    self.cycles += 1
                last_load_rd = -1
            next_pc = pc + 4
            if opcode == 0x13:
                a = regs[rs1]
                imm = _sext(ins >> 20, 12)
                if funct3 == 0:
                    r = (a + imm) & MASK32
                elif funct3 == 2:
                    r = 1 if _s32(a) < imm else 0
                elif funct3 == 3:
                    r = 1 if a < (imm & MASK32) else 0
                elif funct3 == 4:
                    r = a ^ (imm & MASK32)
                elif funct3 == 6:
                    r = a | (imm & MASK32)
                elif funct3 == 7:
                    r = a & (imm & MASK32)
                elif funct3 == 1:
                    r = (a << (rs2 & 31)) & MASK32
                else:
                    sh = rs2 & 31
                    r = (_s32(a) >> sh) & MASK32 if (ins >> 30) & 1 else a >> sh
                if rd:
                    regs[rd] = r
                    if rd == 2 and r < self.stack_min and sram_base <= r < sram_end:
                        self.stack_min = r
            elif opcode == 0x33:
                a = regs[rs1]
                b = regs[rs2]
                f7 = ins >> 25
                if f7 == 1:
                    if funct3 == 0:
                        r = (a * b) & MASK32
                        self.cycles += MUL_EXTRA
                    elif funct3 == 1:
                        r = ((_s32(a) * _s32(b)) >> 32) & MASK32
                        self.cycles += MUL_EXTRA
                    elif funct3 == 2:
                        r = ((_s32(a) * b) >> 32) & MASK32
                        self.cycles += MUL_EXTRA
                    elif funct3 == 3:
                        r = ((a * b) >> 32) & MASK32
                        self.cycles += MUL_EXTRA
                    elif funct3 == 4:
                        sa, sb = _s32(a), _s32(b)
                        if sb == 0:
                            r = MASK32
                        elif sa == -(1 << 31) and sb == -1:
                            r = sa & MASK32
                        else:
                            q = abs(sa) // abs(sb)
                            r = (-q if (sa < 0) != (sb < 0) else q) & MASK32
                        self.cycles += DIV_CYCLES
                    elif funct3 == 5:
                        r = MASK32 if b == 0 else a // b
                        self.cycles += DIV_CYCLES
                    elif funct3 == 6:
                        sa, sb = _s32(a), _s32(b)
                        if sb == 0:
                            r = a
                        elif sa == -(1 << 31) and sb == -1:
                            r = 0
                        else:
                            q = abs(sa) // abs(sb)
                            q = -q if (sa < 0) != (sb < 0) else q
                            r = (sa - q * sb) & MASK32
                        self.cycles += DIV_CYCLES
                    else:
                        r = a if b == 0 else a % b
                        self.cycles += DIV_CYCLES
                else:
                    if funct3 == 0:
                        r = (a - b) & MASK32 if f7 == 0x20 else (a + b) & MASK32
                    elif funct3 == 1:
                        r = (a << (b & 31)) & MASK32
                    elif funct3 == 2:
                        r = 1 if _s32(a) < _s32(b) else 0
                    elif funct3 == 3:
                        r = 1 if a < b else 0
                    elif funct3 == 4:
                        r = a ^ b
                    elif funct3 == 5:
                        r = (_s32(a) >> (b & 31)) & MASK32 if f7 == 0x20 else a >> (b & 31)
                    elif funct3 == 6:
                        r = a | b
                    else:
                        r = a & b
                if rd:
                    regs[rd] = r
            elif opcode == 0x03:
                addr = (regs[rs1] + _sext(ins >> 20, 12)) & MASK32
                self.pc = pc
                size = 4 if funct3 == 2 else (2 if funct3 & 3 == 1 else 1)
                r = self.load(addr, size, funct3 < 4)
                if rd:
                    regs[rd] = r
                    last_load_rd = rd
                next_ev = soc.next_event()
            elif opcode == 0x23:
                imm = _sext(((ins >> 25) << 5) | ((ins >> 7) & 0x1F), 12)
                addr = (regs[rs1] + imm) & MASK32
                self.pc = pc
                size = 4 if funct3 == 2 else (2 if funct3 == 1 else 1)
                if self.dtags is not None and sram_base <= addr < sram_end:
                    pass  # write-through, no allocate
                self.store(addr, size, regs[rs2])
                next_ev = soc.next_event()
            elif opcode == 0x63:
                a = regs[rs1]
                b = regs[rs2]
                if funct3 == 0:
                    take = a == b
                elif funct3 == 1:
                    take = a != b
                elif funct3 == 4:
                    take = _s32(a) < _s32(b)
                elif funct3 == 5:
                    take = _s32(a) >= _s32(b)
                elif funct3 == 6:
                    take = a < b
                else:
                    take = a >= b
                if take:
                    imm = _sext((((ins >> 31) & 1) << 12) | (((ins >> 7) & 1) << 11) |
                                (((ins >> 25) & 0x3F) << 5) | (((ins >> 8) & 0xF) << 1), 13)
                    next_pc = (pc + imm) & MASK32
                    self.cycles += BRANCH_PENALTY
            elif opcode == 0x6F:
                imm = _sext((((ins >> 31) & 1) << 20) | (((ins >> 12) & 0xFF) << 12) |
                            (((ins >> 20) & 1) << 11) | (((ins >> 21) & 0x3FF) << 1), 21)
                if rd:
                    regs[rd] = next_pc
                next_pc = (pc + imm) & MASK32
                self.cycles += BRANCH_PENALTY
            elif opcode == 0x67:
                t = (regs[rs1] + _sext(ins >> 20, 12)) & ~1 & MASK32
                if rd:
                    regs[rd] = next_pc
                next_pc = t
                self.cycles += BRANCH_PENALTY
            elif opcode == 0x37:
                if rd:
                    regs[rd] = ins & 0xFFFFF000
            elif opcode == 0x17:
                if rd:
                    regs[rd] = (pc + (ins & 0xFFFFF000)) & MASK32
            elif opcode == 0x0F:
                if funct3 == 1:  # fence.i: the I-cache forgets everything
                    for i in range(128):
                        itags[i] = -1
                elif funct3 == 5 and dflush:  # VexRiscv D-cache flush (.word 0x500F, libbase flush_cpu_dcache)
                    self.dcache_flushes += 1
                    for i in range(128):
                        self.dtags[i] = -1
            elif opcode == 0x73:
                if ins == 0x30200073:  # mret
                    ms = self.csr[CSR_MSTATUS]
                    self.csr[CSR_MSTATUS] = (ms | MSTATUS_MIE) if ms & MSTATUS_MPIE else (ms & ~MSTATUS_MIE)
                    next_pc = self.csr[CSR_MEPC]
                    self.cycles += BRANCH_PENALTY
                    if self.in_trap is not None:
                        t0, p = self.in_trap
                        self.isr_log.append((t0, self.cycles - t0, p))
                        self.in_trap = None
                elif funct3 in (1, 2, 3, 5, 6, 7):
                    csr = ins >> 20
                    src = rs1 if funct3 >= 5 else regs[rs1]
                    self.pc = pc
                    old = self.csr_op(csr, funct3, src)
                    if rd:
                        regs[rd] = old & MASK32
                    next_ev = 0  # mask / MIE may have changed: check interrupts now
                elif ins in (0x00100073, 0x00000073):
                    raise Halt(f"ebreak/ecall at 0x{pc:08x}")
                elif ins == 0x10500073:  # wfi
                    pass
                else:
                    raise RuntimeError(f"unsupported SYSTEM 0x{ins:08x} at 0x{pc:08x}")
            else:
                raise RuntimeError(f"unknown opcode 0x{opcode:02x} at 0x{pc:08x}")
            self.pc = next_pc
            if self.cycles >= next_ev:
                self.irq_check()
                next_ev = min(soc.next_event(), self.cycles + 64) if soc.irq_pending() else soc.next_event()
            n_poll += 1
            if stop is not None and n_poll >= poll_every:
                n_poll = 0
                why = stop(self)
                if why:
                    return why
        return "cycle budget"


def nm_symbols(elf: Path) -> dict[str, int]:
    try:
        out = subprocess.run([NM, str(elf)], capture_output=True, text=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        return {}
    syms = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    return syms


# ---------------------------------------------------------------------------------------------------------
# The carrier (glonass/boards.py CARRIER): its BIOS hand-off and a boot / tracking run of a carrier image
MCU_FRAME_CYCLES = 64 * 8 * 4 + 960  # cores/mculink.py: 64-byte frame at sys / 4 (12 MHz) + the 20 us NSS gap
MCU_PAYLOAD = 59
LIFTOFF_FIFO_BYTES = 63  # boot(): "Executing booted program ..." + the Liftoff! banner; uart_sync() waits for room


def carrier_kind(consts: dict) -> dict:
    """What the build is, from its csr.csv constants."""
    sdram = consts.get("glonass_main_ram_sdram") == "1"
    xip = consts.get("glonass_xip", "1") == "1"
    return {"carrier": consts.get("glonass_board_carrier") == "1", "sdram": sdram and not xip, "xip": xip,
            "mcu_link": consts.get("glonass_host_link_mcu_spi") == "1",
            "harness": int(consts.get("glonass_vfe_channels", "0"), 0) > 0,
            "l2_size": int(consts.get("config_l2_size", "0"), 0)}


def flash_boot_check(consts: dict, mems: dict, flash: bytes) -> tuple[str | None, int]:
    """boot.c check_image_in_flash() on the modelled flash: (the BIOS's error message or None, image length)."""
    import zlib

    flash_base, flash_size = mems["spiflash"]
    boot_addr = int(consts["flash_boot_address"], 0)
    max_size = int(consts.get("flash_boot_max_size", "0"), 0) or (mems["main_ram"][1] if "main_ram" in mems
                                                                  else 16 << 20)
    avail = flash_base + flash_size - boot_addr
    if avail < 8:
        return "Error: flash image header is outside flash", 0
    length, crc = struct.unpack_from("<II", flash, boot_addr - flash_base)
    if length < 32 or length > max_size:
        return f"Error: invalid image length 0x{length:08x}", length
    if length > avail - 8:
        return "Error: flash image extends beyond flash or the address space", length
    got = zlib.crc32(bytes(flash[boot_addr - flash_base + 8:boot_addr - flash_base + 8 + length])) & MASK32
    if got != crc:
        return f"CRC failed (expected {crc:08x}, got {got:08x})", length
    return None, length


def bios_handoff(consts: dict, mems: dict, fw_bin: bytes) -> dict:
    """The LiteX BIOS's flash boot (litex/soc/software/bios/boot.c flashboot(), this checkout) for the build:
    check_image_in_flash() on the image carrier_load.py writes (memmap.flash_image: <u32 length><u32
    CRC-32><firmware> at FLASH_BOOT_ADDRESS), then -- with main RAM (MAIN_RAM_BASE_VA: the SDRAM SoC) --
    copy_image_from_flash_to_ram() to MAIN_RAM_BASE and boot(0, 0, 0, MAIN_RAM_BASE), else (XIP) boot(...,
    FLASH_BOOT_ADDRESS + 8).  boot(): irq_setmask(0), irq_setie(0), flush_cpu_icache / dcache, flush_l2_cache,
    boot_helper (jr a3).  Returns the flash image, the entry, the main-RAM bytes and every check's result;
    'error' is the BIOS's message where it would stop at the prompt instead."""
    flash_base, flash_size = mems["spiflash"]
    boot_addr = int(consts["flash_boot_address"], 0)
    max_size = int(consts.get("flash_boot_max_size", "0"), 0) or (mems["main_ram"][1] if "main_ram" in mems
                                                                  else 16 << 20)
    fw_off = int(consts["glonass_xip_fw_offset"], 0)
    fw_max = int(consts["glonass_xip_fw_max"], 0)
    out = {"flash_boot_address": boot_addr, "flash_boot_max_size": max_size, "error": None}
    mm = _load_module("glonass_memmap_sim", ROOT / "gateware" / "litex" / "memmap.py")
    img = mm.flash_image(fw_bin, slot_max=fw_max)
    flash = bytearray(b"\xff" * flash_size)
    flash[fw_off:fw_off + len(img)] = img
    out["flash"] = flash
    out["slot_is_boot_address"] = flash_base + fw_off == boot_addr
    out["error"], length = flash_boot_check(consts, mems, flash)
    out["length"] = length
    if "main_ram" in mems:
        base, size = mems["main_ram"]
        if out["error"] is None and length > size:
            out["error"] = f"Error: image is too large for destination (0x{length:08x} > 0x{size:08x} bytes)"
        mram = bytearray(size)
        if out["error"] is None:
            mram[:length] = flash[boot_addr - flash_base + 8:boot_addr - flash_base + 8 + length]
        out.update(main_ram=(base, mram), entry=base, copied=length if out["error"] is None else 0)
    else:
        out.update(main_ram=None, entry=boot_addr + 8)
    return out


def tx_frames(stream: bytes) -> list[list]:
    """The host-protocol frames (A5 5A type len payload CRC-16, good CRC only) in the UART TX stream: [type, hex]."""
    def crc16(d: bytes) -> int:
        c = 0xFFFF
        for x in d:
            c ^= x << 8
            for _ in range(8):
                c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        return c

    out, i = [], 0
    while True:
        i = stream.find(b"\xa5\x5a", i)
        if i < 0 or i + 5 > len(stream):
            return out
        n = stream[i + 3] | stream[i + 4] << 8
        end = i + 5 + n + 2
        if end <= len(stream) and crc16(stream[i + 2:i + 5 + n]) == (stream[end - 2] | stream[end - 1] << 8):
            out.append([stream[i + 2], stream[i + 5:i + 5 + n].hex()])
            i = end
        else:
            i += 1


def run_carrier(build: Path, fw_bin: Path, glsc: bytes | None = None, seconds: float = 1.5,
                min_seconds: float = 0.0, fixes: int = 0, progress=None, flash_hz: int | None = None,
                checkpoint=None, save: Path | None = None, save_every_s: float = 600.0,
                rx_inject: list | None = None) -> dict:
    """Boot a carrier receiver image (gnss.bin, the build's soc) as its BIOS hands over, with the RF module
    fitted (CLKOUT, the MAX2769B configured), and run it: until the first NMEA epoch ($GNGGA, then $PGLNS,S)
    and `min_seconds`, or -- with a live scenario (`glsc`, played as the ADC stream, the correlator loop
    closed) and `fixes` > 0 -- until that many 1 Hz epochs with a position have been sent, or `seconds`.
    A harness build gets the scenario in its flash region (no correlator records: `fixes` stays 0).
    Main RAM (SDRAM SoC): code and read-only data through SdramL2; XIP: refills from the flash at its read
    mode and clock (flash_refill_cycles; flash_hz overrides, e.g. 36 MHz).  The report has the boot milestones,
    the UART text, the CPU accounting (every interrupt, the firmware's own $PGLNS,S cpu field and $PGLNS,P
    epoch profile), the cache / L2 statistics and every CSR the firmware read that this model only defaults.
    save: a pickle of the whole machine every `save_every_s` of wall time; a long run that is stopped goes on
    from there with resume_carrier(save)."""
    ctx = _carrier_setup(build, fw_bin, glsc, flash_hz)
    if "sim" not in ctx:
        return ctx["report"]
    ctx["st"]["rx_inject"] = sorted(rx_inject or [])  # [(seconds, bytes)]: host input to the UART RX FIFO
    return _carrier_run(ctx, seconds, min_seconds, fixes, progress, checkpoint, save, save_every_s)


def resume_carrier(save: Path, seconds: float, min_seconds: float = 0.0, fixes: int = 0, progress=None,
                   checkpoint=None, save_every_s: float = 600.0) -> dict:
    """Continue a run_carrier(save=...) run from its last pickle (the same budget / stop rule arguments)."""
    import pickle

    with open(save, "rb") as f:
        ctx = pickle.load(f)
    ctx["resumed"] = ctx.get("resumed", 0) + 1
    return _carrier_run(ctx, seconds, min_seconds, fixes, progress, checkpoint, save, save_every_s)


def _carrier_setup(build: Path, fw_bin: Path, glsc: bytes | None, flash_hz: int | None) -> dict:
    regs, consts, mems = read_csr_csv(build)
    kind = carrier_kind(consts)
    fw = Path(fw_bin).read_bytes()
    ho = bios_handoff(consts, mems, fw)
    report = {"build": str(build), "fw": str(fw_bin), "identifier": consts.get("config_identifier"),
              "kind": kind, "handoff": {k: v for k, v in ho.items() if k not in ("flash", "main_ram")}}
    sidecar = Path(str(fw_bin) + ".soc")
    if sidecar.exists():
        side = dict(l.split("=", 1) for l in sidecar.read_text(encoding="utf-8").splitlines() if "=" in l)
        report["sidecar"] = side
        report["sidecar_matches_build"] = side.get("identifier") == consts.get("config_identifier")
    if ho["error"]:
        report["result"] = f"BIOS: {ho['error']}"
        return {"report": report}
    if any(n.startswith("uart_phy") for n in regs.values()):
        baud = int(consts.get("glonass_uart_baud", "115200"), 0)
        ufifo = {"depth": 64, "bytes_per_cycle": baud / 10 / SYS_HZ, "preload": LIFTOFF_FIFO_BYTES, "link": "uart"}
    else:  # the STM32 SPI link (cores/mculink.py): 59 payload bytes per frame, at most one frame per gap
        ufifo = {"depth": 64, "bytes_per_cycle": MCU_PAYLOAD / MCU_FRAME_CYCLES, "preload": LIFTOFF_FIFO_BYTES,
                 "link": "mcu_spi"}
    live = None
    if kind["harness"]:  # soc.py --target harness: the firmware's player reads the scenario from the flash
        if glsc is not None:
            off, room = (int(consts[f"glonass_scenario_flash_{k}"], 0) for k in ("offset", "max"))
            if len(glsc) > room:
                raise ValueError(f"scenario of {len(glsc)} bytes does not fit the flash's {room}-byte region")
            ho["flash"][off:off + len(glsc)] = glsc
    elif glsc is not None:
        live = LiveLoop(glsc)
    pps = any(n.startswith("pps_") for n in regs.values())
    soc = SocModel(build, live_rf=True, live=live, uart_fifo=ufifo, pps_model=pps)
    if report.get("sidecar", {}).get("engine") in ("mcu", "shadow") and "uart_eng_rxtx" in regs.values():
        soc.attach_engine()  # the STM32's engine answers on the engine channel; its sentences join the UART text
    sram_base, sram_size = mems["sram"]
    l2 = None
    capbuf = soc.capbuf
    if ho["main_ram"] is not None:
        l2 = SdramL2(kind["l2_size"] or 8192)
        l2.bios_handoff(ho["main_ram"][0], kind["l2_size"] or 8192)
        base, mram = ho["main_ram"]
        cap_base = int(consts.get("glonass_capture_base", "0x40400000"), 0)
        capview = cap_base - base
        capbuf = memoryview(mram)[capview:capview + 0x8000]
        soc.capbuf = capbuf
    # (the live SDRAM image reads its flash only in the BIOS; XIP code, and a harness build's player, from it)
    fhz = flash_hz or int(consts.get("glonass_spiflash_clk_hz", "24000000"), 0)
    miss_flash = flash_refill_cycles(SYS_HZ, fhz, 2 if consts.get("glonass_spiflash_dual") == "1" else 1)
    report["refill_cycles"] = {"flash": miss_flash, "sram": MISS_SRAM,
                               "sdram_l2": [SDRAM_CPU_SIDE + 2 * SDRAM_L2_HIT, SDRAM_CPU_SIDE + 2 * SDRAM_L2_MISS_OPEN,
                                            SDRAM_CPU_SIDE + SDRAM_L2_MISS_ACT + SDRAM_L2_MISS_OPEN] if l2 else None}
    # the BIOS itself is not modelled: its reset address holds an ebreak, so a firmware that hands control back
    # (main_litex.c after a failed SoC identity check, hal_reboot's ctrl_reset) stops the run there
    bios = int(consts.get("config_cpu_reset_addr", "0"), 0)
    if mems["spiflash"][0] <= bios < mems["spiflash"][0] + len(ho["flash"]) - 4:
        struct.pack_into("<I", ho["flash"], bios - mems["spiflash"][0], 0x00100073)
    if "spiflash_master_cs" in regs.values():  # --flash-master: the update service's path to the flash
        soc.fm = FlashMasterModel(ho["flash"])
    sim = SocSim(soc, ho["flash"], sram_base, sram_size, ho["entry"], capbuf, miss_flash=miss_flash,
                 main_ram=ho["main_ram"], l2=l2)
    sim.dflush = True
    if ho["main_ram"] is not None:
        sim.capview_off = capview
    # boot(): interrupts masked and off; boot_helper(r1, r2, r3, addr) = jr a3 with a0..a2 = 0
    sim.regs[13] = ho["entry"]
    sim.csr[CSR_MIE] = 0x880  # the BIOS's crt0 (no effect while mstatus.MIE = 0; the firmware's crt0 sets it again)
    return {"report": report, "sim": sim, "soc": soc, "live": live, "l2": l2, "ufifo": ufifo, "pps": pps, "bios": bios,
            "lines": [], "st": {"off": 0, "fix_epochs": 0, "next_s": SYS_HZ, "snaps": [counters(sim)]}, "wall_s": 0.0}


def _carrier_run(ctx: dict, seconds: float, min_seconds: float, fixes: int, progress, checkpoint,
                 save: Path | None, save_every_s: float) -> dict:
    import os
    import pickle

    sim, soc, live, l2, ufifo, pps, bios = (ctx[k] for k in ("sim", "soc", "live", "l2", "ufifo", "pps", "bios"))
    report, lines, st = ctx["report"], ctx["lines"], ctx["st"]
    if not sim.__dict__.get("watch"):  # the fix epoch's own timing: fix_step / nmea_out_epoch calls >= 1 ms
        for k, v in (("watch", {}), ("watch_frames", []), ("calls", []), ("watch_min", 48_000)):
            sim.__dict__.setdefault(k, v)
        sim.watch_calls(nm_symbols(Path(report["fw"]).with_suffix(".elf")), ("fix_step", "nmea_out_epoch"))
        report["watch_from_s"] = round(sim.cycles / SYS_HZ, 3)
    m = soc.marks
    t_mark = [time.time()]
    t_saved = [time.time()]

    def stop(s: SocSim):
        inj = st.get("rx_inject")
        while inj and s.cycles >= inj[0][0] * SYS_HZ:
            soc.__dict__.setdefault("rx_queue", bytearray()).extend(inj.pop(0)[1])
        if s.cycles >= st["next_s"]:  # per-second counters (cumulative; cpu_report takes the differences)
            st["next_s"] = (s.cycles // SYS_HZ + 1) * SYS_HZ
            st["snaps"].append(counters(s))
        tx = soc.tx
        if len(tx) > st["off"]:
            k = tx.rfind(b"\n", st["off"])
            if k >= 0:
                for ln in bytes(tx[st["off"]:k]).split(b"\n"):
                    t = ln.decode("latin1", "replace").strip()
                    if not t:
                        continue
                    lines.append((s.cycles, t))
                    if "GGA," in t:
                        m.setdefault("first_gga", s.cycles)
                        f = t.split(",")
                        if len(f) > 6 and f[6] not in ("", "0"):
                            m.setdefault("first_fix", s.cycles)
                            st["fix_epochs"] += 1
                    elif t.startswith("$PGLNS,S,"):
                        m.setdefault("first_pglns", s.cycles)
                        if "first_gga" in m:
                            st.setdefault("pglns_after_gga", len(lines))
                st["off"] = k + 1
        if progress:
            progress(s, st)
        if checkpoint:
            checkpoint(s, st, lines)
        if save is not None and time.time() - t_saved[0] >= save_every_s:
            t_saved[0] = time.time()
            ctx["wall_s"] += time.time() - t_mark[0]
            t_mark[0] = time.time()
            with open(str(save) + ".tmp", "wb") as f:
                pickle.dump(ctx, f, protocol=pickle.HIGHEST_PROTOCOL)
            os.replace(str(save) + ".tmp", save)
        if s.cycles < min_cycles:
            return None
        if fixes:
            return "fix epochs seen" if st["fix_epochs"] >= fixes else None
        if "pglns_after_gga" in st:  # the first epoch: $GNGGA ... then its $PGLNS,S status line
            return "wanted output seen"
        return None

    min_cycles = int(min_seconds * SYS_HZ)
    err = None
    try:
        reason = sim.run(int(seconds * SYS_HZ), stop=stop, poll_every=20000)
    except Halt as exc:
        reason = f"halt: {exc}"
        if sim.pc == bios:
            reason = (f"returned to the BIOS (CONFIG_CPU_RESET_ADDR 0x{bios:08x}) at {sim.cycles / SYS_HZ * 1e3:.2f} ms"
                      + (": the SoC identity check failed (firmware built against another SoC build)"
                         if "hal_init_timer0_on" not in m else ""))
    except RuntimeError as exc:
        err = str(exc)
        reason = f"error: {exc}"
    stop(sim)  # the last lines
    if save is not None and err is None:  # the end state too: a run stopped by its budget can be continued
        ctx["wall_s"] += time.time() - t_mark[0]
        t_mark[0] = time.time()
        with open(str(save) + ".tmp", "wb") as f:
            pickle.dump(ctx, f, protocol=pickle.HIGHEST_PROTOCOL)
        os.replace(str(save) + ".tmp", save)
    snaps = st["snaps"] + [counters(sim)]
    report.update(cpu_report(sim, soc, lines, snaps))
    report.update({
        "result": reason, "error": err, "wall_s": round(ctx["wall_s"] + time.time() - t_mark[0], 1),
        "resumed": ctx.get("resumed", 0),
        "sim_cycles": sim.cycles, "sim_seconds": round(sim.cycles / SYS_HZ, 4), "instructions": sim.instructions,
        "milestones_cycles": dict(m), "uart_bytes": len(soc.tx),
        "uart_lines": [t for _, t in lines[:30]], "uart_tail": [t for _, t in lines[-30:]],
        "fix_epochs": st["fix_epochs"],
        "cache": {"imiss_flash": sim.imiss_flash, "imiss_sram": sim.imiss_sram, "imiss_sdram": sim.imiss_mram,
                  "dmiss_flash": sim.dmiss_flash, "dmiss_sram": sim.dmiss_sram, "dmiss_sdram": sim.dmiss_mram,
                  "sdram_stores": sim.mram_stores, "sdram_stall_cycles": sim.mram_cycles,
                  "sdram_store_range": [f"0x{sim.mram_store_lo:08x}", f"0x{sim.mram_store_hi:08x}"]
                  if sim.mram_stores else None,
                  "dcache_flushes": sim.dcache_flushes, "l2": l2.stats() if l2 else None},
        "stack_used_bytes": sim.sram_end - sim.stack_min,
        "uart": {"link": ufifo["link"], "txfull_seen": soc.uf_full_reads, "overflows": soc.uf.get("overflows", 0)},
        "engine": dict(soc.eng_stats) if soc.__dict__.get("eng_on") else None,
        "flash_master": dict(soc.fm.stats) if soc.__dict__.get("fm") is not None else None,
        # the binary frames the firmware sent (type, payload hex), for the protocol checks (tests/test_carrier_update)
        "tx_frames": tx_frames(bytes(soc.tx)),
        "peripherals": {
            "corr_resets": soc.c_resets, "corr_ctrl": soc.c_ctrl, "corr_loads": soc.c_loads,
            "vfe_ctrl": soc.v_ctrl, "vfe_records_pushed": soc.v_records, "vfe_sym_pushes": soc.v_sym_pushes,
            "hub_control": soc.hub_ctrl, "hub_count": soc.count(), "captures": soc.caps_taken, "reboots": soc.reboots,
            "unknown_csr_accesses": {f"0x{a:08x}": n for a, n in soc.unknown.items()},
            "csr_defaulted_reads": sorted(k.split(":", 1)[1] for k in soc.csr_reads if k.startswith("~defaulted:")),
            "csr_read": sorted(k for k in soc.csr_reads if not k.startswith("~")),
            "csr_written": sorted(soc.csr_writes),
            "led_writes_ms": [[round(c * 1000 / SYS_HZ, 2), f"0x{v:x}"] for c, v in soc.leds[:12]],
            "pps": dict(soc.pps) if pps else None,
            "live": dict(live.stats) if live else None,
        },
        "io_log": [f"{c}: {msg}" for c, msg in soc.log[:24]],
    })
    return report


def counters(sim: SocSim) -> dict:
    """Cumulative counters of a run (cpu_report's per-second rows are their differences)."""
    l2 = sim.l2
    return {"cycles": sim.cycles, "instr": sim.instructions, "isr_n": len(sim.isr_log),
            "imiss_flash": sim.imiss_flash, "imiss_sram": sim.imiss_sram, "imiss_sdram": sim.imiss_mram,
            "dmiss_flash": sim.dmiss_flash, "dmiss_sram": sim.dmiss_sram, "dmiss_sdram": sim.dmiss_mram,
            "sdram_stall": sim.mram_cycles, "l2_hits": l2.hits if l2 else 0, "l2_misses": l2.misses if l2 else 0}


def cpu_report(sim: SocSim, soc: SocModel, lines: list[tuple[int, str]], snaps: list[dict] | None = None) -> dict:
    """CPU accounting of a run: every interrupt (trap entry to mret) per simulated second, the firmware's own
    load figure ($PGLNS,S cpu %, = (interrupt + busy main-loop ticks) / 1 s, gnss.c) and its per-epoch profile
    ($PGLNS,P: ms, t_meas, t_pvt, t_report, nmea, epoch, epoch_isr in us, iterations, observations)."""
    per_s: dict[int, list[int]] = {}
    for t0, c, p in sim.isr_log:
        per_s.setdefault(t0 // SYS_HZ, []).append(c)
    secs = []
    for s_, cs in sorted(per_s.items()):
        secs.append({"s": s_, "isr_n": len(cs), "isr_pct": round(100.0 * sum(cs) / SYS_HZ, 2),
                     "isr_mean_cycles": round(sum(cs) / len(cs)), "isr_max_cycles": max(cs)})
    # the memory traffic of each second (snapshots taken at the first poll past each second boundary)
    by_s = {}
    for a, b in zip(snaps or [], (snaps or [])[1:]):
        k = a["cycles"] // SYS_HZ  # the second the interval starts in (the last one may be partial)
        by_s[k] = {key: b[key] - a[key] for key in b if key != "cycles"}
        by_s[k]["cycles"] = b["cycles"] - a["cycles"]
    for row in secs:
        row.update(by_s.get(row["s"], {}))
    status, prof = [], []
    for c, t in lines:
        f = t.split("*")[0].split(",")
        if t.startswith("$PGLNS,S,") and len(f) >= 8:
            status.append({"t": round(c / SYS_HZ, 3), "s": f[2], "mode": f[3], "cpu_pct": int(f[4] or 0),
                           "isr_max_us": int(f[5] or 0), "tracking": int(f[6] or 0), "used": int(f[7] or 0),
                           "health": f[8] if len(f) > 8 else ""})
        elif t.startswith("$PGLNS,P,") and len(f) >= 11:
            keys = ("ms", "t_meas_us", "t_pvt_us", "t_report_us", "nmea_us", "epoch_us", "epoch_isr_us", "iter", "n_obs")
            prof.append({"t": round(c / SYS_HZ, 3), **{k: int(v or 0) for k, v in zip(keys, f[2:11])}})
    calls = [{"fn": n, "t": round(t0 / SYS_HZ, 3), "wall_us": round(c * 1e6 / SYS_HZ), "isr_us": round(i * 1e6 / SYS_HZ),
              "cpu_us": round((c - i) * 1e6 / SYS_HZ)} for n, t0, c, i in getattr(sim, "calls", [])]
    return {"cpu_per_second": secs, "status": status, "epoch_profile": prof, "calls": calls}


CARRIER_IMAGES = {
    # firmware dir under <build-root> -> its SoC build (the pairs carrier_load.py flashes); the SDRAM images first
    "carrier_gnss_live48_sdram": "carrier_live48_sdram",
    "carrier_gnss_live48_sdram_mcu": "carrier_live48_sdram_mcu",
    "carrier_gnss_live_sdram": "carrier_live_sdram",
    "carrier_gnss_live48": "carrier_live48",
    "carrier_gnss_live48_t5": "carrier_live48",
}


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if argv and argv[0] == "carrier":  # the board; the only one, so the word is optional
        argv.pop(0)
    ap = argparse.ArgumentParser(prog="gnss_soc_sim.py [carrier]", description=run_carrier.__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", type=Path, required=True, help="carrier SoC build dir (csr.csv)")
    ap.add_argument("--fw", type=Path, required=True, help="the firmware's gnss.bin (gnss.bin.soc next to it)")
    ap.add_argument("--scenario", type=Path, help="GLSC played as the live ADC stream (closes the correlator loop); harness build: put "
                    "into the flash")
    ap.add_argument("--seconds", type=float, default=1.5, help="simulated time budget")
    ap.add_argument("--min-seconds", type=float, default=0.0)
    ap.add_argument("--fixes", type=int, default=0, help="run until this many epochs with a position (needs --scenario)")
    ap.add_argument("--flash-hz", type=int, help="XIP flash clock override (e.g. 36000000)")
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    last = [time.time()]

    def prog(s, st):
        if time.time() - last[0] > 30:
            last[0] = time.time()
            print(f"  ... {s.cycles / SYS_HZ:.2f} s simulated, {s.instructions / 1e6:.0f} M instructions, "
                  f"{len(s.soc.tx)} UART bytes, {st['fix_epochs']} fix epochs", flush=True)

    res = run_carrier(a.build, a.fw, a.scenario.read_bytes() if a.scenario else None, a.seconds, a.min_seconds,
                      a.fixes, progress=prog, flash_hz=a.flash_hz)
    txt = json.dumps(res, indent=1)
    if a.json:
        a.json.write_text(txt, encoding="utf-8")
    print(txt if len(txt) < 20000 else txt[:20000] + "\n...")
    ok = res["result"] in ("wanted output seen", "fix epochs seen")
    print("gnss_soc_sim carrier:", "PASS" if ok else "FAIL", "-", res["result"])
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
