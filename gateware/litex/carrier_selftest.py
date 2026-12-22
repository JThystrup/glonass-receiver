#!/usr/bin/env python3
"""Carrier bring-up self-test bitstream: no CPU, nothing in the flash, no RF module needed.

    python gateware/litex/carrier_selftest.py --build [--output-dir <build-root>/carrier_selftest] [--seed N]
    python scripts/carrier_load.py sram --bit <build-root>/carrier_selftest/gateware/carrier_selftest.bit

The carrier has no oscillator (glonass/boards.py): without the RF module the only clock the FPGA has is
its own OSCG, 310 MHz / 128 = 2.42 MHz nominal (its tolerance is wide: nothing here needs a rate).  So
this image proves, before the RF module is fitted, that a bitstream loads over JTAG (and later boots
from the flash: docs/CARRIER_BRINGUP.md), that the user I/O works, and -- once the module is on -- that
CLKOUT_19M2 reaches ball A7 at the right frequency:

    LED (B5)    single blink every ~1.7 s (0.22 s on): the image runs (OSCG)
                double blink: CLKOUT_19M2 toggles on A7 (seen in the last ~0.43 s window)
                fast blink (~4.6 Hz) while SW1 (btn_n) is held
    TP6 (D5)    OSCG / 1024, ~2.37 kHz nominal: what the on-chip oscillator really runs at
    TP7 (E5)    CLKOUT_19M2 / 1024 = 18.750 kHz exactly while CLKOUT runs, static otherwise: a frequency
                counter there checks the TCXO (x 1024 = 19.2 MHz) without the receiver
    A3          a copy of CLKOUT for the STM32's HSE (FW-8), as the receiver SoCs drive it

Everything else stays tristated: the FT2232H FIFO, the SDRAM, the MCU SPI and the MAX2769B's SPI lines
(R48 keeps SPI_CS_N high: the module stays in its power-on configuration, CLKOUT 19.2 MHz).

FW-9: the OSCG puts lines all over the digitised window (2.42 MHz x 659..665) and drifts.  This is a
bring-up image, run while the board is checked and never as the receiver: its build runs soc.py's
FW-9 + timing gate as the pseudo-board 'carrier_selftest', which accepts exactly the OSCG clock
(gateware/build.py FW9_ALLOWED_MHZ).  Do not leave it in the flash for normal operation.
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import memmap  # noqa: E402

BUILD_NAME = "carrier_selftest"
FW9_BOARD = "carrier_selftest"  # gateware/build.py FW9_ALLOWED_MHZ: the OSCG clock, nothing else
OSCG_DIV = 128  # OSCG = 310 MHz / DIV (2 .. 128)
OSCG_MHZ = 310 / OSCG_DIV  # 2.421875
CLKOUT_PRESENT_EDGES = 1000  # CLKOUT/1024 edges per 2^20 OSCG cycles: ~8100 nominal (+-15 % OSCG)


def make_selftest(board):
    from litex.build.io import DDROutput
    from migen import ClockDomain, If, Instance, Module, Signal
    from migen.genlib.cdc import MultiReg

    from platforms.carrier import Platform

    platform = Platform(board)
    j1 = platform.request("j1")
    clkout = j1.clkout_19m2

    class SelfTest(Module):
        def __init__(self):
            self.clock_domains.cd_osc = ClockDomain(reset_less=True)
            self.clock_domains.cd_clkout = ClockDomain(reset_less=True)
            osc = Signal()
            self.specials += Instance("OSCG", p_DIV=OSCG_DIV, o_OSC=osc)
            self.comb += [self.cd_osc.clk.eq(osc), self.cd_clkout.clk.eq(clkout)]
            platform.add_platform_command(f'FREQUENCY NET "{{clk}}" {OSCG_MHZ:g} MHz;', clk=osc)
            platform.add_platform_command(f'FREQUENCY PORT "{{clk}}" {board.clock("clkout_19m2").hz / 1e6:g} MHz;',
                                          clk=clkout)

            # CLKOUT / 1024 in its own domain: out on TP7, and edge-counted against the OSCG
            div_clkout = Signal(10)
            self.sync.clkout += div_clkout.eq(div_clkout + 1)
            ref = Signal()
            self.specials += MultiReg(div_clkout[9], ref, "osc")
            ref_d = Signal()
            edges, present = Signal(14), Signal()
            cnt = Signal(24)
            window_end = Signal()
            self.comb += window_end.eq(cnt[0:20] == (1 << 20) - 1)
            self.sync.osc += [
                cnt.eq(cnt + 1),
                ref_d.eq(ref),
                If(window_end,
                    present.eq(edges > CLKOUT_PRESENT_EDGES),
                    edges.eq(0),
                ).Elif(ref & ~ref_d & (edges != (1 << 14) - 1),
                    edges.eq(edges + 1),
                ),
            ]

            # LED: 8 steps of 2^19 OSCG cycles (~0.22 s); single blink, double blink, fast blink
            btn_n = Signal()
            self.specials += MultiReg(platform.request(board.reset.port), btn_n, "osc")
            step = cnt[19:22]
            blink = Signal()
            self.comb += If(~btn_n, blink.eq(cnt[18])).Elif(present, blink.eq((step == 0) | (step == 2))).Else(
                blink.eq(step == 0))
            active_high = board.leds[0].active_high is not False
            self.comb += platform.request("user_led").eq(blink if active_high else ~blink)

            serial = platform.request("serial")  # the test points (TP6 / TP7), used as plain outputs here
            self.comb += [serial.tx.eq(cnt[9])]
            tp7 = Signal()
            self.sync.clkout += tp7.eq(div_clkout[9])
            self.comb += serial.rx.eq(tp7)
            self.specials += DDROutput(1, 0, platform.request("mcu_clk_19m2"), clkout)

    return platform, SelfTest()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--output-dir", default=f"{memmap.BUILD_ROOT}/carrier_selftest")
    ap.add_argument("--build", action="store_true", help="run yosys / nextpnr / ecppack (else: Verilog + .lpf only)")
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args(argv)
    out = Path(args.output_dir).resolve()
    if " " in str(out):
        ap.error(f"--output-dir {out}: LiteX cannot build under a path with spaces")
    import soc  # the build driver: FW-9 + timing gate before ecppack, ecppack retries, refusing script

    platform, top = make_selftest(memmap.board("carrier"))
    gw = out / "gateware"
    platform.build(top, build_dir=str(gw), build_name=BUILD_NAME, run=False)
    # which board this is for (glonass/boards.py build_board): there is no csr.csv to say it
    (out / "board.txt").write_text("carrier\n", encoding="utf-8")
    print(f"carrier_selftest: Verilog + constraints in {gw}")
    if not args.build:
        return 0
    logp = soc.build_gateware(gw, BUILD_NAME, args.seed, timing_strict=True, board=FW9_BOARD)
    r = soc.report(gw, BUILD_NAME, logp, FW9_BOARD)
    bit = gw / f"{BUILD_NAME}.bit"
    print(f"carrier_selftest: bitstream {bit} ({bit.stat().st_size} B, md5 {hashlib.md5(bit.read_bytes()).hexdigest()})")
    for k, (u, n, pct) in r.get("utilisation", {}).items():
        if k in ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_IO", "DP16KD", "EHXPLLL"):
            print(f"  {k:<14} {u:>6}/{n:<6} {pct}%")
    for clk, (f, verdict, want) in r["fmax"].items():
        print(f"  Fmax {clk}: {f:.2f} MHz ({verdict} at {want:.2f})")
    if r["fw9_problems"]:
        print("carrier_selftest: FW-9 FAILED:\n  " + "\n  ".join(r["fw9_problems"]))
        return 3
    return 0


if __name__ == "__main__":
    sys.exit(main())
