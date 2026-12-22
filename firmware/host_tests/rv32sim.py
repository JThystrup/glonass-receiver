"""Minimal RV32IM instruction-set simulator with a VexRiscv-flavoured cycle model.

Runs the bare-metal ``rv_bench.elf`` (firmware/host_tests/rv_bench.c) so that the tracking
module's instruction count and modelled cycles per channel-epoch can be measured without
hardware, and so that the rv32im build can be checked bit for bit against the host DLL.

Cycle model (documented assumptions, not a timing-accurate VexRiscv):
  * 1 cycle per instruction issued (5-stage in-order pipeline, warm I-cache, data in BRAM);
  * +``BRANCH_PENALTY`` (3) for every taken branch, JAL and JALR (no branch prediction in the
    LiteX ``standard`` variant: the fetch stages are flushed);
  * +1 for a load whose result is used by the very next instruction (load-use interlock);
  * +``MUL_EXTRA`` (1) for MUL/MULH*: the pipelined multiplier delivers one stage late;
  * +``DIV_CYCLES`` (33) for DIV/DIVU/REM/REMU (iterative divider, 32 steps + 1);
  * optional caches (``icache_sets`` / ``dcache_sets`` > 0): direct-mapped, 32-byte lines, as
    the LiteX VexRiscv ``standard`` variant of gateware/litex/soc.py (4 KiB each = 128 sets);
    +``MISS_CYCLES`` (29, the I-cache refill from block RAM, measured on hardware) for
    every instruction fetch or load that misses; an instruction fetch that misses inside
    ``flash_text`` = (lo, hi) costs ``flash_miss_cycles`` instead (the XIP firmware's .text runs from
    the SPI flash: firmware/gnss/host/gnss_cycles.py FLASH_REFILL; counted in ``imisses_flash``).  The
    D-cache is modelled write-through with no write-allocate (a store updates a resident line and costs
    nothing otherwise: VexRiscv's DBusCachedPlugin default), loads allocate.  Cache state persists across
    ``call``s so that consecutive channel-epochs see a warm cache; ``flush_caches()`` models the slow path
    (running from flash) having evicted everything.
Also reported: the number of distinct 32-byte I-cache lines touched per call.

Only what the bench needs is implemented: RV32I + M, no CSRs, no compressed instructions
(build with -march=rv32im), no traps -- an unknown opcode raises.
"""

from __future__ import annotations

import struct
import subprocess
from pathlib import Path

BRANCH_PENALTY = 3
MUL_EXTRA = 1
DIV_CYCLES = 33
MISS_CYCLES = 29
ICACHE_LINE = 32
LINE_SHIFT = 5

MASK32 = 0xFFFFFFFF


def _sext(v: int, bits: int) -> int:
    v &= (1 << bits) - 1
    return v - (1 << bits) if v & (1 << (bits - 1)) else v


def _s32(v: int) -> int:
    v &= MASK32
    return v - (1 << 32) if v & 0x80000000 else v


class Stats:
    __slots__ = ("instructions", "cycles", "taken_branches", "muls", "divs", "loads", "stores",
                 "load_use", "lines", "pc_cycles", "imisses", "dmisses", "core_cycles")

    def __init__(self):
        self.instructions = 0
        self.cycles = 0
        self.taken_branches = 0
        self.muls = 0
        self.divs = 0
        self.loads = 0
        self.stores = 0
        self.load_use = 0
        self.lines: set[int] = set()
        self.imisses = 0     # I-cache misses (0 when no cache is modelled)
        self.dmisses = 0     # D-cache load misses
        self.core_cycles = 0  # cycles without the miss penalties

    def as_dict(self) -> dict:
        return {
            "instructions": self.instructions, "cycles": self.cycles,
            "taken_branches": self.taken_branches, "muls": self.muls, "divs": self.divs,
            "loads": self.loads, "stores": self.stores, "load_use_stalls": self.load_use,
            "icache_lines": len(self.lines), "imisses": self.imisses, "dmisses": self.dmisses,
            "core_cycles": self.core_cycles,
        }


class RV32Sim:
    SENTINEL = 0xDEAD0000  # return address that ends a call

    def __init__(self, elf_path: str | Path, nm_exe: str | Path | None = None,
                 icache_sets: int = 0, dcache_sets: int = 0, miss_cycles: int = MISS_CYCLES,
                 flash_text: tuple[int, int] | None = None, flash_miss_cycles: int = 249):
        self.elf_path = Path(elf_path)
        self.flash_text = flash_text
        self.flash_miss_cycles = flash_miss_cycles
        self.imisses_flash = 0
        self.icache_sets = icache_sets
        self.dcache_sets = dcache_sets
        self.miss_cycles = miss_cycles
        self.itags = [-1] * icache_sets
        self.dtags = [-1] * dcache_sets
        data = self.elf_path.read_bytes()
        assert data[:4] == b"\x7fELF" and data[4] == 1, "not an ELF32 file"
        e_phoff, = struct.unpack_from("<I", data, 0x1C)
        e_phentsize, e_phnum = struct.unpack_from("<HH", data, 0x2A)
        segs = []
        for i in range(e_phnum):
            p_type, p_offset, p_vaddr, _p_paddr, p_filesz, p_memsz, _fl, _al = struct.unpack_from(
                "<8I", data, e_phoff + i * e_phentsize)
            if p_type == 1:
                segs.append((p_vaddr, data[p_offset:p_offset + p_filesz], p_memsz))
        lo = min(s[0] for s in segs)
        hi = max(s[0] + s[2] for s in segs)
        self.base = lo & ~0xFFF
        self.size = ((hi - self.base) + 0x100000 + 0xFFF) & ~0xFFF  # 1 MiB of headroom for the stack
        self.mem = bytearray(self.size)
        for vaddr, blob, memsz in segs:
            off = vaddr - self.base
            self.mem[off:off + len(blob)] = blob
            # memsz > filesz is .bss, already zero
        self.symbols = self._load_symbols(nm_exe)
        self.stack_top = self.base + self.size - 16
        self.regs = [0] * 32
        self.pc = 0

    def _load_symbols(self, nm_exe) -> dict[str, int]:
        if nm_exe is None:
            return {}
        out = subprocess.run([str(nm_exe), str(self.elf_path)], capture_output=True, text=True,
                             check=True).stdout
        syms = {}
        for line in out.splitlines():
            parts = line.split()
            if len(parts) == 3:
                syms[parts[2]] = int(parts[0], 16)
        return syms

    def sym(self, name: str) -> int:
        return self.symbols[name]

    def flush_caches(self) -> None:
        """Invalidate both caches (the slow path has run from flash in between)."""
        self.itags = [-1] * self.icache_sets
        self.dtags = [-1] * self.dcache_sets

    # ---- memory ---------------------------------------------------------------------------
    def read_u32(self, addr: int) -> int:
        return struct.unpack_from("<I", self.mem, addr - self.base)[0]

    def write_u32(self, addr: int, v: int) -> None:
        struct.pack_into("<I", self.mem, addr - self.base, v & MASK32)

    def read_words(self, addr: int, n: int) -> list[int]:
        return list(struct.unpack_from("<%dI" % n, self.mem, addr - self.base))

    def write_words(self, addr: int, words) -> None:
        struct.pack_into("<%dI" % len(words), self.mem, addr - self.base, *[w & MASK32 for w in words])

    # ---- execution -----------------------------------------------------------------------
    def call(self, symbol: str, args=(), max_instr: int = 50_000_000, profile: bool = False) -> Stats:
        """Call ``symbol(args...)`` (up to 8 integer args in a0..a7) and run until it returns.
        With ``profile`` the returned Stats carries ``pc_cycles`` (cycles charged per pc)."""
        regs = self.regs
        for i in range(32):
            regs[i] = 0
        regs[2] = self.stack_top
        regs[1] = self.SENTINEL
        for i, a in enumerate(args):
            regs[10 + i] = a & MASK32
        self.pc = self.sym(symbol)
        return self._run(max_instr, profile)

    def profile_by_function(self, st: "Stats") -> list[tuple[str, int]]:
        """Cycles per function (from the nm symbol table), descending."""
        syms = sorted((a, n) for n, a in self.symbols.items() if a >= self.base)
        addrs = [a for a, _ in syms]
        import bisect
        from collections import Counter
        acc: Counter = Counter()
        for pc, cyc in st.pc_cycles.items():
            i = bisect.bisect_right(addrs, pc) - 1
            acc[syms[i][1] if i >= 0 else "?"] += cyc
        return acc.most_common()

    def _run(self, max_instr: int, profile: bool = False) -> Stats:
        st = Stats()
        st.pc_cycles = {} if profile else None
        regs = self.regs
        mem = self.mem
        base = self.base
        pc = self.pc
        cycles = 0
        core_extra = 0  # miss penalties, subtracted for core_cycles
        last_load_rd = -1
        lines = st.lines
        isets, dsets = self.icache_sets, self.dcache_sets
        itags, dtags = self.itags, self.dtags
        miss = self.miss_cycles
        flo, fhi = self.flash_text if self.flash_text else (0, 0)
        fmiss = self.flash_miss_cycles
        imisses = dmisses = 0
        unpack_u32 = struct.Struct("<I").unpack_from
        pack_u32 = struct.Struct("<I").pack_into
        n = 0
        while pc != self.SENTINEL:
            if n >= max_instr:
                raise RuntimeError("instruction budget exceeded")
            n += 1
            ins = unpack_u32(mem, pc - base)[0]
            line = pc >> 5
            lines.add(line)
            cyc0 = cycles
            if isets:
                si = line & (isets - 1)
                if itags[si] != line:
                    itags[si] = line
                    if flo <= pc < fhi:
                        cycles += fmiss
                        core_extra += fmiss
                        self.imisses_flash += 1
                    else:
                        cycles += miss
                        core_extra += miss
                    imisses += 1
            opcode = ins & 0x7F
            rd = (ins >> 7) & 0x1F
            rs1 = (ins >> 15) & 0x1F
            rs2 = (ins >> 20) & 0x1F
            funct3 = (ins >> 12) & 7
            cycles += 1
            if last_load_rd >= 0:
                uses_rs2 = opcode in (0x33, 0x23, 0x63)
                if rs1 == last_load_rd or (uses_rs2 and rs2 == last_load_rd):
                    cycles += 1
                    st.load_use += 1
                last_load_rd = -1
            next_pc = pc + 4
            if opcode == 0x13:  # OP-IMM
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
                elif funct3 == 5:
                    sh = rs2 & 31
                    r = (_s32(a) >> sh) & MASK32 if (ins >> 30) & 1 else a >> sh
                else:
                    raise RuntimeError("bad OP-IMM")
                if rd:
                    regs[rd] = r
            elif opcode == 0x33:  # OP
                a = regs[rs1]
                b = regs[rs2]
                funct7 = ins >> 25
                if funct7 == 1:  # M extension
                    if funct3 == 0:
                        r = (a * b) & MASK32
                        cycles += MUL_EXTRA
                        st.muls += 1
                    elif funct3 == 1:
                        r = ((_s32(a) * _s32(b)) >> 32) & MASK32
                        cycles += MUL_EXTRA
                        st.muls += 1
                    elif funct3 == 2:
                        r = ((_s32(a) * b) >> 32) & MASK32
                        cycles += MUL_EXTRA
                        st.muls += 1
                    elif funct3 == 3:
                        r = ((a * b) >> 32) & MASK32
                        cycles += MUL_EXTRA
                        st.muls += 1
                    elif funct3 == 4:
                        sa, sb = _s32(a), _s32(b)
                        if sb == 0:
                            r = MASK32
                        elif sa == -(1 << 31) and sb == -1:
                            r = sa & MASK32
                        else:
                            q = abs(sa) // abs(sb)
                            r = (-q if (sa < 0) != (sb < 0) else q) & MASK32
                        cycles += DIV_CYCLES
                        st.divs += 1
                    elif funct3 == 5:
                        r = MASK32 if b == 0 else a // b
                        cycles += DIV_CYCLES
                        st.divs += 1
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
                        cycles += DIV_CYCLES
                        st.divs += 1
                    else:
                        r = a if b == 0 else a % b
                        cycles += DIV_CYCLES
                        st.divs += 1
                else:
                    if funct3 == 0:
                        r = (a - b) & MASK32 if funct7 == 0x20 else (a + b) & MASK32
                    elif funct3 == 1:
                        r = (a << (b & 31)) & MASK32
                    elif funct3 == 2:
                        r = 1 if _s32(a) < _s32(b) else 0
                    elif funct3 == 3:
                        r = 1 if a < b else 0
                    elif funct3 == 4:
                        r = a ^ b
                    elif funct3 == 5:
                        r = (_s32(a) >> (b & 31)) & MASK32 if funct7 == 0x20 else a >> (b & 31)
                    elif funct3 == 6:
                        r = a | b
                    else:
                        r = a & b
                if rd:
                    regs[rd] = r
            elif opcode == 0x03:  # LOAD
                addr = (regs[rs1] + _sext(ins >> 20, 12)) & MASK32
                off = addr - base
                if dsets:
                    dl = addr >> 5
                    sd = dl & (dsets - 1)
                    if dtags[sd] != dl:
                        dtags[sd] = dl
                        cycles += miss
                        core_extra += miss
                        dmisses += 1
                if funct3 == 2:
                    r = unpack_u32(mem, off)[0]
                elif funct3 == 0:
                    r = _sext(mem[off], 8) & MASK32
                elif funct3 == 1:
                    r = _sext(mem[off] | (mem[off + 1] << 8), 16) & MASK32
                elif funct3 == 4:
                    r = mem[off]
                elif funct3 == 5:
                    r = mem[off] | (mem[off + 1] << 8)
                else:
                    raise RuntimeError("bad LOAD")
                if rd:
                    regs[rd] = r
                    last_load_rd = rd
                st.loads += 1
            elif opcode == 0x23:  # STORE
                imm = _sext(((ins >> 25) << 5) | ((ins >> 7) & 0x1F), 12)
                addr = (regs[rs1] + imm) & MASK32
                off = addr - base
                v = regs[rs2]
                if funct3 == 2:
                    pack_u32(mem, off, v)
                elif funct3 == 0:
                    mem[off] = v & 0xFF
                elif funct3 == 1:
                    mem[off] = v & 0xFF
                    mem[off + 1] = (v >> 8) & 0xFF
                else:
                    raise RuntimeError("bad STORE")
                st.stores += 1
            elif opcode == 0x63:  # BRANCH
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
                elif funct3 == 7:
                    take = a >= b
                else:
                    raise RuntimeError("bad BRANCH")
                if take:
                    imm = _sext((((ins >> 31) & 1) << 12) | (((ins >> 7) & 1) << 11) |
                                (((ins >> 25) & 0x3F) << 5) | (((ins >> 8) & 0xF) << 1), 13)
                    next_pc = (pc + imm) & MASK32
                    cycles += BRANCH_PENALTY
                    st.taken_branches += 1
            elif opcode == 0x6F:  # JAL
                imm = _sext((((ins >> 31) & 1) << 20) | (((ins >> 12) & 0xFF) << 12) |
                            (((ins >> 20) & 1) << 11) | (((ins >> 21) & 0x3FF) << 1), 21)
                if rd:
                    regs[rd] = next_pc
                next_pc = (pc + imm) & MASK32
                cycles += BRANCH_PENALTY
                st.taken_branches += 1
            elif opcode == 0x67:  # JALR
                target = (regs[rs1] + _sext(ins >> 20, 12)) & ~1 & MASK32
                if rd:
                    regs[rd] = next_pc
                next_pc = target
                cycles += BRANCH_PENALTY
                st.taken_branches += 1
            elif opcode == 0x37:  # LUI
                if rd:
                    regs[rd] = ins & 0xFFFFF000
            elif opcode == 0x17:  # AUIPC
                if rd:
                    regs[rd] = (pc + (ins & 0xFFFFF000)) & MASK32
            elif opcode == 0x0F:  # FENCE
                pass
            elif opcode == 0x73:  # SYSTEM (ebreak/ecall end the run)
                break
            else:
                raise RuntimeError("unknown opcode 0x%02x at 0x%08x" % (opcode, pc))
            if profile:
                st.pc_cycles[pc] = st.pc_cycles.get(pc, 0) + (cycles - cyc0)
            pc = next_pc
        self.pc = pc
        st.instructions = n
        st.cycles = cycles
        st.core_cycles = cycles - core_extra
        st.imisses = imisses
        st.dmisses = dmisses
        return st
