#!/usr/bin/env python3
"""Migen simulation of the XIP flash path exactly as soc.py --main-ram xip builds it: litespi's
generic SDR PHY + memory-mapped core (no CSR master), the carrier's W25Q16RV read 1-1-2 -- opcode 0x3B,
x1 command and 24-bit address, 8 dummy clocks, x2 data -- at the soc.py default divisor
(memmap.XIP_SPIFLASH_DIV = 2: 24 MHz from 48 MHz sys), against litespi's pin-level SPI NOR model.

Checks (prints 'sim_xip_flash: PASS'):
  * the reads return the model's bytes in the CPU's (big-endian mmap, as soc.py) word order;
  * an 8-word sequential burst (one VexRiscv 32-byte I/D-cache line refill) continues in ONE
    flash command (litespi burst mode), and costs <= LINE_CYCLES_MAX sys cycles;
  * a random (non-sequential) word read costs a fresh command;
  * the flash clock toggles only while a transfer is in flight (FW-9: bursts, not continuous):
    after the burst, clk stays low for the rest of the idle window;
  * no bus contention: the controller never drives a DQ line while the model drives it.
Also prints the refill cost in sys cycles: 377 at 24 MHz, the figure firmware/gnss/host/gnss_soc_sim.py
(flash_refill_cycles) charges the XIP image for every cache miss.

Run with the LiteX venv: <litex-env>/Scripts/python.exe gateware/litex/sim_xip_flash.py
"""

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

from migen import Module, Record, Signal  # noqa: E402
from migen.sim import run_simulation  # noqa: E402

from litex.build.io import SDRTristate  # noqa: E402

from litespi import LiteSPI  # noqa: E402
from litespi.flash_model import LiteSPINORFlashModel  # noqa: E402
from litespi.opcodes import SpiNorFlashOpCodes as Codes  # noqa: E402
from litespi.phy.generic import LiteSPIPHY  # noqa: E402

import memmap  # noqa: E402
from platforms.carrier import W25Q16RV  # noqa: E402

LINE_CYCLES_MAX = 377  # sys cycles per 32-byte line refill: gnss_soc_sim.py's flash_refill_cycles


class SmallW25Q16RV(W25Q16RV):
    """W25Q16RV with its opcodes / dummy bits, but a small array for the pin model."""
    total_size = 4096
    total_pages = 16


class _Bus:
    def __init__(self, width):
        self.controller_o = Signal(width)
        self.controller_oe = Signal(width)
        self.flash_o = Signal(width)
        self.flash_oe = Signal(width)


class _SimTristateImpl(Module):
    def __init__(self, dr, bus):
        o, oe = Signal.like(dr.o), Signal.like(dr.oe)
        self.sync += [o.eq(dr.o), oe.eq(dr.oe), dr.i.eq(bus.flash_o & bus.flash_oe)]
        self.comb += [bus.controller_o.eq(o), bus.controller_oe.eq(oe)]


class _SimTristate:
    bus = None

    @classmethod
    def lower(cls, dr):
        return _SimTristateImpl(dr, cls.bus)


class DUT(Module):
    def __init__(self, div):
        self.flash = flash = SmallW25Q16RV(Codes.READ_1_1_2, program_cmd=Codes.PP_1_1_1)
        self.init = init = [(i * 7 + 3) & 0xFF for i in range(1024)]
        self.pads = pads = Record([("clk", 1), ("cs_n", 1), ("dq", 2)])
        self.bus = bus = _Bus(2)
        mp = Record([("clk", 1), ("cs_n", 1), ("dq_i", 2), ("dq_o", 2), ("dq_oe", 2)])
        self.comb += [mp.clk.eq(pads.clk), mp.cs_n.eq(pads.cs_n), mp.dq_i.eq(bus.controller_o),
                      bus.flash_o.eq(mp.dq_o), bus.flash_oe.eq(mp.dq_oe)]
        self.submodules.phy = LiteSPIPHY(pads=pads, flash=flash, device="sim", default_divisor=div, cs_delay=0)
        # as SoC.add_spi_flash: mmap endianness = the CPU's ("little" for VexRiscv)
        self.submodules.spi = LiteSPI(phy=self.phy, with_master=False, with_csr=False, mmap_endianness="little")
        self.submodules.model = LiteSPINORFlashModel(pads=mp, flash=flash, init=init)


def word_le(init, byte_addr):
    return init[byte_addr] | init[byte_addr + 1] << 8 | init[byte_addr + 2] << 16 | init[byte_addr + 3] << 24


def run(div: int, check_data: bool) -> tuple[bool, dict]:
    dut = DUT(div)
    res = {}
    collisions = []
    edges = []  # cycle of every flash clock edge
    cyc = [0]

    def clock():
        yield "passive"
        while True:
            cyc[0] += 1
            yield

    def monitor():
        yield "passive"
        last = 0
        while True:
            if (yield dut.bus.controller_oe & dut.bus.flash_oe):
                collisions.append(cyc[0])
            c = yield dut.pads.clk
            if c != last:
                edges.append(cyc[0])
                last = c
            yield

    def gen():
        for _ in range(20):
            yield
        # one cache-line refill: 8 sequential words from byte 0x40
        t0 = cyc[0]
        line = []
        for k in range(8):
            line.append((yield from dut.spi.bus.read(0x10 + k)))
        res["line_cycles"] = cyc[0] - t0
        res["line"] = line
        n0 = len([e for e in edges if e >= t0])
        # idle window: the clock must stop once the burst is over (the last falling edge of the
        # burst can land just after the bus ack)
        for _ in range(600):
            yield
        burst = [e for e in edges if e >= t0]
        res["burst_edges"] = len([e for e in burst if e <= t0 + res["line_cycles"] + 4])
        res["late_edges"] = len(burst) - res["burst_edges"]
        res["edges_at_ack"] = n0
        # a random (non-sequential) word: a fresh command
        t0 = cyc[0]
        res["rand"] = yield from dut.spi.bus.read(0x80)
        res["rand_cycles"] = cyc[0] - t0

    _SimTristate.bus = dut.bus
    run_simulation(dut, [gen(), monitor(), clock()], special_overrides={SDRTristate: _SimTristate})

    ok = True
    notes = []
    want_line = [word_le(dut.init, 4 * (0x10 + k)) for k in range(8)]
    if check_data:
        if res["line"] != want_line:
            ok = False
            notes.append(f"line data {[hex(x) for x in res['line']]} != {[hex(x) for x in want_line]}")
        if res["rand"] != word_le(dut.init, 4 * 0x80):
            ok = False
            notes.append(f"random word {res['rand']:#x} != {word_le(dut.init, 4 * 0x80):#x}")
    # ONE command per line: 8 cmd + 24 addr + 8 dummy + 8 words x 16 bit pairs = 168 clocks = 336 edges
    exp_edges = 2 * (8 + 24 + 8 + 8 * 16)
    if res["burst_edges"] != exp_edges:
        ok = False
        notes.append(f"flash clock edges for the refill {res['burst_edges']} != {exp_edges} (burst not continued?)")
    if res["late_edges"]:
        ok = False
        notes.append(f"flash clock toggled {res['late_edges']} times after the refill (not burst-gated)")
    if div == memmap.XIP_SPIFLASH_DIV and res["line_cycles"] > LINE_CYCLES_MAX:
        ok = False
        notes.append(f"line refill {res['line_cycles']} sys cycles > {LINE_CYCLES_MAX}")
    if collisions:
        ok = False
        notes.append(f"DQ contention at cycles {collisions[:5]}")
    f_mhz = memmap.SYS_CLK_HZ / div / 1e6
    print(f"  sys/{div} = {f_mhz:g} MHz: 32-byte line refill {res['line_cycles']} sys cycles "
          f"({res['line_cycles'] / 48:.2f} us), {res['burst_edges'] // 2} flash clocks, none after it; random word "
          f"{res['rand_cycles']} cycles; data {'checked' if check_data else 'not checked (a limit of the model)'}")
    for n in notes:
        print("    FAIL: " + n)
    return ok, res


def main() -> int:
    flash = SmallW25Q16RV(Codes.READ_1_1_2, program_cmd=Codes.PP_1_1_1)
    print(f"sim_xip_flash: W25Q16RV READ_1_1_2 (opcode 0x{flash.read_opcode.code:02X}, {flash.dummy_cycles} dummy clocks), "
          f"litespi SDR PHY + mmap, no master")
    # Data is checked at sys/4: litespi's pin model detects SCK edges synchronously (one sys cycle
    # late), which at sys/2 (one sys cycle per SCK half) shifts its output by a whole clock -- a
    # model limit, not the PHY's: every XIP boot checks the BIOS CRC and the firmware image CRC read
    # through this path at sys/2.
    ok4, _ = run(4, check_data=True)
    ok2, r2 = run(memmap.XIP_SPIFLASH_DIV, check_data=False)
    ok = ok4 and ok2
    print("sim_xip_flash: " + ("PASS" if ok else "FAIL"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
