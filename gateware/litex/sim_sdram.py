#!/usr/bin/env python3
"""Migen simulation of the carrier's SDRAM path as soc.py --main-ram sdram builds it, minus the pins: LiteDRAM's controller with the W9825G6KB module class at 48 MHz (cores/sdram.py), CarrierSDRPHY's
settings (1:1, CAS latency 2, read latency 3), the SoC's 8 KiB L2 cache (128-bit lines) and the Wishbone <->
native-port bridge (LiteX add_sdram).  Behind the controller's DFI: LiteDRAM's DFI timing checker and a sparse
Python model of the SDRAM (banks, open rows, a dict of written words; read data returned read-latency cycles
after the READ, as LiteDRAM's own model does -- whose 32 MiB array the Migen simulator cannot handle at speed).

Checks (prints 'sim_sdram: PASS'):
  * data: words written through the L2 cache read back, also after the L2 has evicted them (written back to
    the SDRAM model, read from it again), in all four banks and several rows;
  * the controller keeps the module's timings: LiteDRAM's DFI timing checker (tRP, tRCD, tRAS, tRC, tRFC,
    tWR, tWTR, tRRD, tCCD, tREFI) reports no violation, and the model sees no READ / WRITE to a closed row;
  * refresh: one AUTO REFRESH every 375 clocks = 7.8125 us (8192 per 64 ms, FW-12);
  * the cost of one VexRiscv I-cache line refill (8 sequential 32-bit reads = 32 bytes) from the CPU's side
    of the L2: L2 hit, L2 miss in an open row, L2 miss with a row change.  These are the numbers
    docs/CARRIER_BRINGUP.md's CPU budget uses (the same refill from the XIP flash takes up to 377 cycles:
    sim_xip_flash.py).
The CPU <-> L2 path (VexRiscv bus, SoC interconnect) is not simulated: it adds the same few cycles as for a
block-RAM refill (29 cycles, measured on an earlier development board).

Run with the LiteX venv: <litex-env>/Scripts/python.exe gateware/litex/sim_sdram.py
"""

import contextlib
import io
import sys
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from migen import Module, Record  # noqa: E402
from migen.sim import passive, run_simulation  # noqa: E402

from litex.soc.interconnect import wishbone  # noqa: E402

from litedram.core import LiteDRAMCore  # noqa: E402
from litedram.frontend.wishbone import LiteDRAMWishbone2Native  # noqa: E402
from litedram.modules import _speedgrade_timings, _technology_timings  # noqa: E402
from litedram.phy.dfi import Interface  # noqa: E402
from litedram.phy.model import DFITimingsChecker  # noqa: E402

import memmap  # noqa: E402
from cores.sdram import CarrierSDRPHY, W9825G6KB  # noqa: E402

SYS_HZ = memmap.SYS_CLK_HZ
L2_BYTES = 8192  # soc.py --l2-size default
LINE_WORDS = 8  # one VexRiscv I-cache line: 32 bytes
REFILL_MISS_MAX = 80  # sys cycles per 32-byte refill on an L2 miss that the CPU budget relies on
REFRESH_CLOCKS = 375  # 7.8125 us at 48 MHz


def timings(module) -> dict:
    """The controller's timing settings in clocks (tRP, tRCD, tWR, tREFI, ...)."""
    return {k: v for k, v in vars(module.timing_settings).items() if k.startswith("t")}


def phy_settings():
    """CarrierSDRPHY's own settings (built on dummy pads; its IO cells are not simulated)."""
    pads = Record([("a", 13), ("ba", 2), ("cs_n", 1), ("cke", 1), ("ras_n", 1), ("cas_n", 1), ("we_n", 1),
                   ("dq", 16), ("dm", 2)])
    return CarrierSDRPHY(pads, SYS_HZ).settings


class DFIStub(Module):
    """What the controller sees of a PHY: the DFI and the PHY's settings."""

    def __init__(self, module, settings):
        g = module.geom_settings
        self.settings = settings
        self.dfi = Interface(g.addressbits, g.bankbits, settings.nranks, settings.dfi_databits, settings.nphases)


class DUT(Module):
    def __init__(self):
        self.module = module = W9825G6KB(SYS_HZ, "1:1")
        self.submodules.phy = DFIStub(module, phy_settings())
        self.submodules.core = LiteDRAMCore(phy=self.phy, geom_settings=module.geom_settings,
                                            timing_settings=module.timing_settings, clk_freq=SYS_HZ)
        port = self.core.crossbar.get_port()
        self.wb = wishbone.Interface(data_width=32, address_width=32, addressing="word")
        l2_slave = wishbone.Interface(data_width=max(port.data_width, 128), address_width=32, addressing="word")
        self.submodules.l2 = wishbone.Cache(cachesize=L2_BYTES // 4, master=self.wb, slave=l2_slave)
        self.submodules.bridge = LiteDRAMWishbone2Native(wishbone=l2_slave, port=port)
        # the module's timings in ns / clocks, as LiteDRAM's SDRAM model feeds its checker
        t = {"tCK": 1e9 / SYS_HZ}
        for name in _speedgrade_timings + _technology_timings:
            t[name] = module.get(name)
        self.submodules.checker = DFITimingsChecker(dfi=self.phy.dfi, nbanks=module.nbanks, nphases=1, timings=t,
                                                    refresh_mode=None, memtype="SDR", verbose=False)


def sdram_model(dfi, read_latency, res):
    """The SDRAM behind the DFI: commands of each cycle, read data read_latency cycles after its READ."""
    p0 = dfi.p0
    mem, open_row, pending, cycle = {}, {}, [], 0
    while True:
        if not (yield p0.cs_n):
            cmd = ((yield p0.ras_n), (yield p0.cas_n), (yield p0.we_n))
            bank, a = (yield p0.bank), (yield p0.address)
            if cmd == (0, 1, 1):  # ACTIVATE
                open_row[bank] = a
            elif cmd == (0, 1, 0):  # PRECHARGE (A10: all banks)
                for b in (list(open_row) if a & 0x400 else [bank]):
                    open_row.pop(b, None)
            elif cmd == (0, 0, 1):  # AUTO REFRESH
                if open_row:
                    res["model_errors"].append(f"cycle {cycle}: AUTO REFRESH with open rows {open_row}")
                res["refs"].append(cycle)
            elif cmd[1] == 0 and cmd[0] == 1:  # READ (we_n 1) / WRITE (we_n 0); A10 = auto precharge
                if bank not in open_row:
                    res["model_errors"].append(f"cycle {cycle}: column command to closed bank {bank}")
                key = (bank, open_row.get(bank), a & 0x1FF)
                if cmd[2]:
                    pending.append((cycle + read_latency, mem.get(key, 0)))
                else:
                    data, mask = (yield p0.wrdata), (yield p0.wrdata_mask)  # write latency 0: same cycle
                    old = mem.get(key, 0)
                    mem[key] = sum(((old if mask >> i & 1 else data) >> (8 * i) & 0xFF) << (8 * i) for i in range(2))
                if a & 0x400:
                    open_row.pop(bank, None)
        # what the next cycle shows on the DFI read path
        due = [d for c, d in pending if c == cycle + 1]
        pending = [(c, d) for c, d in pending if c > cycle + 1]
        yield p0.rddata_valid.eq(int(bool(due)))
        yield p0.rddata.eq(due[0] if due else 0)
        cycle += 1
        yield


def wb_access(wb, adr, data=None):
    """One Wishbone access (word address); returns (read data, cycles until ack)."""
    yield wb.adr.eq(adr)
    yield wb.we.eq(data is not None)
    yield wb.sel.eq(0xF)
    if data is not None:
        yield wb.dat_w.eq(data)
    yield wb.cyc.eq(1)
    yield wb.stb.eq(1)
    n = 0
    while True:
        yield
        n += 1
        if (yield wb.ack):
            break
        if n > 2000:
            raise TimeoutError(f"no ack at 0x{adr:x}")
    rd = (yield wb.dat_r)
    yield wb.cyc.eq(0)
    yield wb.stb.eq(0)
    yield wb.we.eq(0)
    return rd, n


def line_refill(wb, adr):
    """8 sequential reads, as the I-cache refills a line; returns (words, cycles first request -> last ack)."""
    words, total = [], 0
    for i in range(LINE_WORDS):
        rd, n = yield from wb_access(wb, adr + i)
        words.append(rd)
        total += n
    return words, total


def pattern(adr: int) -> int:
    return (adr * 0x9E3779B1 + 0x5A5A0F0F) & 0xFFFFFFFF


def run():
    dut = DUT()
    res = {"errors": [], "model_errors": [], "refill": {}, "refs": []}
    l2_words = L2_BYTES // 4
    row_words = 512 * 2 // 4  # 512 columns x 16 bit = 1 KiB per row and bank; banks interleave every 1 KiB

    def gen():
        wb = dut.wb
        for _ in range(50):  # let the controller come out of reset
            yield
        # data: words that share one L2 line (8 KiB apart: each write evicts the previous, dirty, line, so
        # the read pass reads them back from the SDRAM model), words in all four banks (1 KiB apart:
        # ROW_BANK_COL mapping), and neighbours in one line
        addrs = [k * l2_words + 5 for k in range(6)] + [k * row_words + 7 for k in range(1, 9)]
        addrs += [96 * row_words + i for i in range(4)]
        for a in addrs:
            yield from wb_access(wb, a, pattern(a))
        for a in addrs:
            rd, _ = yield from wb_access(wb, a)
            if rd != pattern(a):
                res["errors"].append(f"0x{a * 4:08x}: read 0x{rd:08x}, wrote 0x{pattern(a):08x}")
        # refill costs: a fresh line (L2 miss) right after one in the same row, the same line again
        # (L2 hit), and a line in another row of the same bank (row change)
        base = 64 * row_words * 4  # row 16 of bank 0, away from the data words
        yield from line_refill(wb, base)  # opens the row
        _, res["refill"]["l2_miss_row_open"] = yield from line_refill(wb, base + LINE_WORDS)
        _, res["refill"]["l2_hit"] = yield from line_refill(wb, base + LINE_WORDS)
        _, res["refill"]["l2_miss_row_change"] = yield from line_refill(wb, base + 4 * row_words * 4)
        for _ in range(4 * REFRESH_CLOCKS):  # idle: refresh only
            yield

    model = passive(sdram_model)(dut.phy.dfi, dut.phy.settings.read_latency, res)
    out = io.StringIO()
    try:
        with contextlib.redirect_stdout(out):
            run_simulation(dut, [gen(), model])
    except AssertionError as e:
        # the checker's violation message passes a Python int to Display, which this Migen's simulator
        # refuses (assert isinstance(arg, _Value)): the checker fired, its text is lost
        if "isinstance(arg, _Value)" not in (traceback.extract_tb(e.__traceback__)[-1].line or ""):
            raise
        out.write("DFI timing checker fired: violation (message not printable by the Migen simulator)\n")
    res["violations"] = [ln for ln in out.getvalue().splitlines() if "violation" in ln]
    res["timings"] = timings(dut.module)
    return res


def main() -> int:
    r = run()
    ok = True
    for key, what in (("errors", "data errors"), ("model_errors", "SDRAM model errors"),
                      ("violations", "DFI timing violations")):
        if r[key]:
            ok = False
            print(f"sim_sdram: {what}:\n  " + "\n  ".join(r[key][:10]))
    t = r["timings"]
    print("sim_sdram: controller timings (clocks): " + ", ".join(f"{k} {v}" for k, v in t.items() if v is not None))
    gaps = [b - a for a, b in zip(r["refs"], r["refs"][1:])]
    idle_gaps = gaps[-3:]  # the idle tail: nothing delays a refresh there
    print(f"sim_sdram: {len(r['refs'])} AUTO REFRESH, last intervals {idle_gaps} clocks")
    if t["tREFI"] != REFRESH_CLOCKS or not idle_gaps or any(g != REFRESH_CLOCKS for g in idle_gaps):
        ok = False
        print(f"sim_sdram: refresh interval is not {REFRESH_CLOCKS} clocks")
    for k, v in r["refill"].items():
        print(f"sim_sdram: 32-byte line refill, {k}: {v} sys cycles")
    if r["refill"]["l2_miss_row_change"] > REFILL_MISS_MAX:
        ok = False
        print(f"sim_sdram: L2-miss refill above the {REFILL_MISS_MAX} cycles the CPU budget assumes")
    print("sim_sdram: PASS" if ok else "sim_sdram: FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
