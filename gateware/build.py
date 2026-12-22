#!/usr/bin/env python3
"""GLONASS L1 gateware checks: the FW-9 clock gate on a finished build, and the Verilog testbenches.

The receiver's gateware is a LiteX SoC, built by gateware/litex/soc.py; this script holds what that build and the
programming tools share.  Stdlib only; runs with the repo venv or any Python >= 3.9.  Finds the OSS CAD Suite on PATH
or at $OSS_CAD_SUITE / the default install, and puts its lib/ on PATH for the DLLs, so it works without sourcing
gateware/env.sh.

The FW-9 clock gate (docs/FW9_CLOCK_RULE.md: no clock may put a harmonic on the GLONASS L1 band):
  python gateware/build.py --fw9-check <build-root>/carrier_live48_sdram_mcu
      [--board carrier|carrier_selftest] [--fw9-json FILE] [--fw9-log FILE]
      Checks a LiteX output directory: the yosys JSON is <dir>/gateware/<name>.json (csr.json and *_report.json are
      ignored) and the nextpnr log is the newest *.log / *.rpt under <dir> or <dir>/gateware that contains nextpnr's
      "Max frequency for clock" report (soc.py writes it as <dir>/gateware/build.log).
      Every EHXPLLL in the netlist is checked against nextpnr's DERIVED constraints -- "Input frequency of PLL 'x' is
      constrained to F MHz" must equal the instance's FREQUENCY_PIN_CLKI attribute -- and the VCO, recomputed from F
      and the JSON's CLKI_DIV / CLKFB_DIV / <feedback divider>, and every enabled output must not be 100 or 800 MHz
      nor put a harmonic in 1592.4..1611.6 MHz (19.2 MHz, the RF chip's own reference, excepted).  So must every
      "Derived frequency constraint" net, every clock net an .lpf FREQUENCY constraint names ("constraining clock
      net"), the SPI flash clock and the STM32 link's clock (csr.csv).
      Exit 0 = clean, 1 = violations, 2 = inputs not found.
      gateware/litex/soc.py runs the same gate before it writes a bitstream, and scripts/carrier_load.py before it
      programs one.

Simulation (Icarus Verilog, plain Verilog-2005):
  python gateware/build.py --sim                       # every gateware/sim/tb_*.v
  python gateware/build.py --sim gateware/sim/tb_async_fifo.v
      each tb_X.v is compiled with  iverilog -g2005 -s <first module in file> -I rtl -y rtl
      (-y gateware/sim/models too if that directory exists, for vendor-primitive stubs), run
      with vvp -n (outputs in <build-root>/gateware/sim/), and FAILS if the exit code is non-zero, the output
      contains 'FAIL', or it exceeds --sim-timeout.  A tb should print a line containing
      'PASS' on success; its absence is reported as a warning.

  python gateware/build.py --tools                     # the tool versions

Exit status is 0 only if every requested step succeeded.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
from fractions import Fraction
from pathlib import Path

GATEWARE = Path(__file__).resolve().parent
REPO = GATEWARE.parent
RTL = GATEWARE / "rtl"
SIM = GATEWARE / "sim"
SIM_MODELS = SIM / "models"


def _devpaths():
    """glonass/devpaths.py, loaded by path (stdlib only; this script must not need numpy)."""
    import importlib.util
    mod = sys.modules.get("glonass_devpaths")
    if mod is None:
        spec = importlib.util.spec_from_file_location("glonass_devpaths", REPO / "glonass" / "devpaths.py")
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        sys.modules["glonass_devpaths"] = mod
    return mod


# Build outputs live outside the repository: <build-root>/gateware (GLONASS_BUILD_ROOT, default
# ~/glonass-build); GLONASS_GATEWARE_BUILD overrides the directory itself.
BUILD = Path(os.environ.get("GLONASS_GATEWARE_BUILD") or _devpaths().build("gateware"))
DEFAULT_OCS = _devpaths().oss_cad_suite()

# the FW-9 board names: the receiver, and the bring-up self-test image (gateware/litex/carrier_selftest.py)
FW9_BOARDS = ("carrier", "carrier_selftest")

# ----------------------------------------------------------------------------- FW-9 rule
# hardware/FIRMWARE_REQUIRED.md FW-9 / DESIGN.md "Clocking": the exclusion window is the
# MAX2769B ADC's complex Nyquist zone 1602 +/- 9.6 MHz.  A clock at f MHz is a jammer if some
# integer n puts n*f inside it; the PLL VCO counts even though it never leaves the die.
# Same numbers as tests/test_fw9_clocks.py (which is the text-level test); this is the
# netlist-level gate run on every build.
# NOT covered by this gate: strictly periodic FABRIC logic in a clocked domain is a
# clock too.  A counter / pacer / enable pattern with period N sys cycles radiates lines at 48/N MHz and
# its harmonics even though no net is a clock -- e.g. sample_hub.v's 2-of-5 pacer is a clean 9.6 MHz
# pattern whose 166th / 167th harmonics (1593.6 / 1603.2 MHz, the latter 75 kHz from channel k = +2)
# sit in the window.  Review such logic by hand like a clock: run it only when it is needed (the pacer
# runs only while a paced source streams, never in the live build), or give it a rate whose
# harmonics clear the occupied band 1597.55..1605.89 MHz.
FW9_WINDOW_LO_MHZ = Fraction("1592.4")
FW9_WINDOW_HI_MHZ = Fraction("1611.6")
FW9_FORBIDDEN_MHZ = {
    Fraction(100): "100 x 16 = 1600.0 MHz -- FW-9: the correlator/SDRAM clock is 96 MHz, never 100",
    Fraction(800): "800 x 2 = 1600.0 MHz -- FW-9: the ECP5 PLL VCO must never sit at 800 MHz",
}
# frequencies with an in-window harmonic that are accepted anyway: value = board restriction (None = any)
FW9_ALLOWED_MHZ = {
    Fraction("19.2"): None,  # the MAX2769B reference itself, 19.2 x 83 = 1593.6
    # The carrier's bring-up self-test bitstream (gateware/litex/carrier_selftest.py, checked as board
    # 'carrier_selftest'): the FPGA's on-chip OSCG, 310 MHz / 128 = 2.421875 MHz (nextpnr prints the
    # constraint as 2.42 MHz), lines at x658..665 all over the window -- and the OSCG drifts.  It is the
    # carrier's only clock without the RF module; the image runs while the board is checked, never as
    # the receiver (docs/CARRIER_BRINGUP.md), so the rule does not apply to it.  No receiver build uses it.
    Fraction("2.42"): "carrier_selftest",
}
# The carrier's CLKOUT watchdog (gateware/rtl/max2769b_wdog.v; cores/glonass.py Max2769bConfig): the same
# OSCG, on the receiver board, because the MAX2769B configuration master must run while CLKOUT -- every
# other clock of the carrier -- is dead.  Accepted on board 'carrier' for these two nets ONLY (the raw OSCG
# output, constrained to 2.42 MHz, and its DCCA-gated copy, which nextpnr derives as 2.4 MHz), and only when
# the netlist holds a DCCA whose CE is driven by logic: the raw net then feeds nothing but that DCC (no
# clock tree), and the gated global clock stands still while the receiver runs (CE = sys PLL unlocked, or
# the block has work: a lost CLKOUT, a firmware re-send).  The 2.42 MHz lines exist only while CLKOUT is
# missing or the configuration is being written, when there is nothing to receive.  The OSCG's own 310 MHz
# oscillator runs inside the block all the time (x5 = 1550, x6 = 1860 MHz at its nominal rate).
FW9_GATED_OSC_NETS = {"max2769b_wdog_osc": Fraction("2.42"), "max2769b_wdog_clk": Fraction("2.4")}
FW9_GATED_OSC_BOARD = "carrier"
FW9_VCO_MIN_MHZ, FW9_VCO_MAX_MHZ = Fraction(400), Fraction(800)
_FW9_FEEDBACK_DIV = {
    "CLKOP": "CLKOP_DIV", "CLKOS": "CLKOS_DIV", "CLKOS2": "CLKOS2_DIV", "CLKOS3": "CLKOS3_DIV",
    "INT_OP": "CLKOP_DIV", "INT_OS": "CLKOS_DIV", "INT_OS2": "CLKOS2_DIV", "INT_OS3": "CLKOS3_DIV",
}
_FW9_OUTPUT_DEFAULT = {"CLKOP": "ENABLED", "CLKOS": "DISABLED", "CLKOS2": "DISABLED", "CLKOS3": "DISABLED"}
_RE_PLL_INPUT = re.compile(r"Input frequency of PLL '([^']+)' is constrained to ([0-9.]+) MHz")
_RE_DERIVED = re.compile(r"Derived frequency constraint of ([0-9.]+) MHz for net (\S+)")
_RE_CONSTRAINED = re.compile(r"constraining clock net '([^']+)' to ([0-9.]+) MHz")


def fw9_harmonics(f_mhz: Fraction) -> list[int]:
    n_lo = max(1, math.ceil(FW9_WINDOW_LO_MHZ / f_mhz))
    n_hi = math.floor(FW9_WINDOW_HI_MHZ / f_mhz)
    return list(range(n_lo, n_hi + 1))


def fw9_verdict(f_mhz: Fraction, where: str, board: str) -> str | None:
    """None if the frequency is acceptable at this location, else the problem text."""
    if f_mhz <= 0:
        return f"{where}: non-positive frequency {float(f_mhz):g} MHz"
    if f_mhz in FW9_FORBIDDEN_MHZ:
        return f"{where}: {float(f_mhz):g} MHz is forbidden outright: {FW9_FORBIDDEN_MHZ[f_mhz]}"
    harm = fw9_harmonics(f_mhz)
    if not harm:
        return None
    landing = ", ".join(f"{n} x {float(f_mhz):g} = {float(n * f_mhz):.4f}" for n in harm)
    if f_mhz not in FW9_ALLOWED_MHZ:
        return f"{where}: {float(f_mhz):g} MHz puts a harmonic inside 1592.4..1611.6 MHz ({landing} MHz) -- FW-9"
    only = FW9_ALLOWED_MHZ[f_mhz]
    if only is not None and only != board:
        return f"{where}: {float(f_mhz):g} MHz ({landing} MHz) is accepted only on board {only!r}, not {board!r}"
    return None


def _yosys_param(v) -> int | str:
    """Yosys JSON encodes integer parameters as bit strings ('0000...0101') or numbers, and
    string parameters as text (with a trailing space when the text itself looks binary)."""
    if isinstance(v, bool):
        return int(v)
    if isinstance(v, int):
        return v
    t = str(v)
    if re.fullmatch(r"[01]+", t):
        return int(t, 2)
    return t.strip()


def fw9_pll_cells(netlist) -> list[dict]:
    """Every EHXPLLL cell in a yosys JSON netlist (path or already-loaded dict)."""
    if not isinstance(netlist, dict):
        netlist = json.loads(Path(netlist).read_text(encoding="utf-8"))
    out = []
    for mod in netlist.get("modules", {}).values():
        for name, cell in mod.get("cells", {}).items():
            if cell.get("type") != "EHXPLLL":
                continue
            out.append({
                "name": name,
                "params": {k: _yosys_param(v) for k, v in cell.get("parameters", {}).items()},
                "attrs": {k: (str(v).strip() if not isinstance(v, int) else v) for k, v in cell.get("attributes", {}).items()},
            })
    return out


def fw9_parse_nextpnr(text: str) -> tuple[dict[str, Fraction], list[tuple[str, Fraction]]]:
    """(PLL name -> constrained CLKI MHz, [(net, derived MHz), ...]) from a nextpnr-ecp5 log."""
    inputs = {m.group(1): Fraction(m.group(2)) for m in _RE_PLL_INPUT.finditer(text)}
    derived = [(m.group(2), Fraction(m.group(1))) for m in _RE_DERIVED.finditer(text)]
    return inputs, derived


def fw9_parse_constrained(text: str) -> list[tuple[str, Fraction]]:
    """[(net, MHz), ...] of the clock nets an .lpf FREQUENCY constraint names ('constraining clock net
    ... to F MHz': board clocks such as clkout_19m2, and any clock that is not a PLL output)."""
    return [(m.group(1), Fraction(m.group(2))) for m in _RE_CONSTRAINED.finditer(text)]


def fw9_gated_dcca(netlist) -> bool:
    """True if the yosys JSON netlist holds a DCCA cell whose CE is driven by a net (not tied to a constant:
    yosys writes constant bits as the strings "0" / "1")."""
    for mod in netlist.get("modules", {}).values():
        for cell in mod.get("cells", {}).values():
            if cell.get("type") == "DCCA":
                ce = cell.get("connections", {}).get("CE") or []
                if ce and all(isinstance(b, int) for b in ce):
                    return True
    return False


def _fw9_gated_osc_ok(net: str, f_mhz: Fraction, board: str, gated: bool) -> bool:
    """The carrier's gated CLKOUT-watchdog clock (FW9_GATED_OSC_NETS): accepted, nothing else."""
    name = re.sub(r"^\$glbnet\$", "", net)
    return board == FW9_GATED_OSC_BOARD and gated and FW9_GATED_OSC_NETS.get(name) == f_mhz


def fw9_check(board: str, netlist, nextpnr_text: str) -> list[str]:
    """FW-9 gate on the synthesised netlist + nextpnr's derived constraints. Returns problems."""
    problems: list[str] = []
    if not isinstance(netlist, dict):
        netlist = json.loads(Path(netlist).read_text(encoding="utf-8"))
    gated = fw9_gated_dcca(netlist)
    inputs, derived = fw9_parse_nextpnr(nextpnr_text)
    for net, f in derived:
        if _fw9_gated_osc_ok(net, f, board, gated):
            continue
        v = fw9_verdict(f, f"nextpnr derived constraint net {net}", board)
        if v:
            problems.append(v)
    # the clocks that come from the board (or an on-chip oscillator) rather than a PLL: their own
    # FREQUENCY constraints (nextpnr prints them to 0.01 MHz)
    for net, f in fw9_parse_constrained(nextpnr_text):
        if _fw9_gated_osc_ok(net, f, board, gated):
            continue
        v = fw9_verdict(f, f"clock net {net} (FREQUENCY constraint)", board)
        if v:
            problems.append(v)
    cells = fw9_pll_cells(netlist)
    # Every PLL nextpnr placed must be in the netlist being checked: a stale / wrong netlist with
    # fewer (or no) EHXPLLL cells would otherwise skip the VCO checks silently.
    cell_names = {c["name"] for c in cells}
    for name in inputs:
        if name not in cell_names:
            problems.append(
                f"EHXPLLL {name}: named by the nextpnr log but absent from the netlist -- the netlist and the "
                f"log are not from the same build, so its VCO cannot be verified (FW-9)"
            )
    for cell in cells:
        name, prm, attrs = cell["name"], cell["params"], cell["attrs"]
        where = f"EHXPLLL {name}"
        f_in = inputs.get(name)
        if f_in is None:
            problems.append(
                f"{where}: nextpnr derived no input-frequency constraint for it -- the net driving CLKI has "
                f"no FREQUENCY constraint, so the VCO cannot be verified (FW-9 requires it). Constrain the clock."
            )
            continue
        attr = attrs.get("FREQUENCY_PIN_CLKI")
        if attr is None:
            problems.append(f"{where}: no FREQUENCY_PIN_CLKI attribute (FW-9 requires the input frequency stated)")
        elif Fraction(str(attr)) != f_in:
            problems.append(
                f"{where}: FREQUENCY_PIN_CLKI=\"{attr}\" but the net actually driving CLKI is constrained to "
                f"{float(f_in):g} MHz -- the attribute and the real reference have diverged (FW-9)"
            )
        fb_path = str(prm.get("FEEDBK_PATH", "CLKOP"))
        fb_key = _FW9_FEEDBACK_DIV.get(fb_path)
        if fb_key is None:
            problems.append(f"{where}: FEEDBK_PATH={fb_path!r}: VCO not derivable from the dividers (FW-9)")
            continue
        clki_div = int(prm.get("CLKI_DIV", 1))
        clkfb_div = int(prm.get("CLKFB_DIV", 1))
        fb_div = int(prm.get(fb_key, 8))
        vco = f_in / clki_div * clkfb_div * fb_div
        v = fw9_verdict(vco, f"{where} VCO", board)
        if v:
            problems.append(v)
        if not (FW9_VCO_MIN_MHZ <= vco <= FW9_VCO_MAX_MHZ):
            problems.append(f"{where}: VCO {float(vco):g} MHz outside the EHXPLLL 400..800 MHz range")
        v = fw9_verdict(f_in, f"{where} CLKI", board)
        if v:
            problems.append(v)
        for out in ("CLKOP", "CLKOS", "CLKOS2", "CLKOS3"):
            if str(prm.get(f"{out}_ENABLE", _FW9_OUTPUT_DEFAULT[out])).upper() != "ENABLED":
                continue
            f_out = vco / int(prm.get(f"{out}_DIV", 8))
            v = fw9_verdict(f_out, f"{where} {out}", board)
            if v:
                problems.append(v)
            attr_out = attrs.get(f"FREQUENCY_PIN_{out}")
            if attr_out is not None and Fraction(str(attr_out)) != f_out:
                problems.append(
                    f"{where}: FREQUENCY_PIN_{out}=\"{attr_out}\" but the dividers give {float(f_out):g} MHz"
                )
    return problems


# SPI flash clock (LiteX builds): litespi's clkgen makes it in logic and drives it out through the
# ECP5 USRMCLK primitive, so it is neither a PLL output nor a nextpnr "derived" net -- the checks
# above cannot see it.  It is checked from the build's own constants (csr.csv
# spiflash_phy_frequency; litespi only divides sys by an even number: 24, 12, 8, 6 ... MHz at
# 48 MHz sys).  Every clock below 19.2 MHz has an in-window harmonic, so a flash clock is accepted
# only if (a) it is allowlisted here for the board with its justification, and (b) EVERY
# in-window harmonic lies at least FW9_FLASH_GUARD_MHZ outside the occupied GLONASS L1OF span
# (f_k = 1602 + 0.5625 k MHz, k = -7..+6, plus the +/-0.511 MHz BPSK main lobes =
# 1597.5515..1605.886 MHz).  Candidate table: gateware/litex/memmap.py fw9_flash_clock_table().
FW9_OCCUPIED_LO_MHZ = Fraction("1597.5515")
FW9_OCCUPIED_HI_MHZ = Fraction("1605.886")
FW9_FLASH_GUARD_MHZ = Fraction(1)
# value: (the boards it is accepted on, None = any; the justification)
FW9_FLASH_CLOCKS = {
    Fraction(24): (("carrier",),
                   "SPI flash clock, sys/2.  In the XIP SoC (soc.py --main-ram xip) it toggles in bursts (one per "
                   "I/D-cache line refill, 168 clocks = 7.0 us in the 1-1-2 mode the board's W25Q16RV is wired for) "
                   "whenever the CPU misses its caches -- also during RF sampling; in the SDRAM SoC only at boot and "
                   "while the update service writes the flash.  ONE in-window harmonic: x67 = 1608.0 MHz, "
                   "2.114 MHz above the occupied span (k = +6 main lobe ends at 1605.886 MHz); 12 MHz has "
                   "x133 = 1596.0 (1.552 MHz below) and x134 = 1608.0.  Energy: litespi's clkgen at div 2 is "
                   "exactly 50 % duty, so even harmonics of 12 MHz (x134) ideally vanish and the odd lines "
                   "scale as 1/n: per refill (same number of clocks, twice as long at 12 MHz) 24 MHz puts about "
                   "(133/67)^2 / 2 = 2x (+3 dB) the in-window energy of 12 MHz -- accepted for the wider guard "
                   "and twice the XIP throughput.  NOT a clean line: the burst gating spreads 1608 MHz into a "
                   "sinc envelope with ~143 kHz lobes (the band edge is ~15 lobes / ~-33 dB away, the whole "
                   "band 2.1..10.4 MHz below), and IO0 / IO1 carry NRZ data streams at 24 Mb/s whose sinc^2 "
                   "spectrum has nulls only at n x 24 MHz (1584, 1608): broadband energy over the ENTIRE "
                   "occupied span.  Only a measurement bounds those (the noise per channel "
                   "k = -7..+6 with the CPU reading the flash all the time against a block-RAM load); keep the "
                   "1 kHz path in .ramtext so refills during sampling stay rare.  8, 6, 4.8 ... MHz all put a "
                   "harmonic inside the span."),
    Fraction(12): (("carrier",),
                   "sys/4: the SCK of the FPGA <-> STM32 link (soc.py --host-link mcu_spi, cores/mculink.py, "
                   "docs/MCU_LINK.md), in 512-clock bursts (42.7 us, one 64-byte frame) at least every 1 ms, ALSO "
                   "during RF sampling; and the SPI flash clock of the bram self-test SoC, which reads the flash at "
                   "boot only (also acceptable for XIP: --xip-flash-div 4).  In-window harmonics x133 = 1596.0 MHz "
                   "(1.552 MHz below the span) and x134 = 1608.0 MHz (2.114 MHz above).  4 MHz -- the first draft of "
                   "the link -- would have put x400 / x401 on 1600.0 / 1604.0 MHz, inside the span (as every SCK "
                   "below ~8 MHz does).  MOSI / MISO carry 12 Mb/s NRZ bytes: broadband like the flash's data lines."),
}


def fw9_flash_harmonics(f_mhz: Fraction) -> list[tuple[int, Fraction, Fraction]]:
    """(n, n*f, clearance to the occupied span; <= 0 = inside it) for every in-window harmonic."""
    out = []
    for n in fw9_harmonics(f_mhz):
        h = n * f_mhz
        if h < FW9_OCCUPIED_LO_MHZ:
            clear = FW9_OCCUPIED_LO_MHZ - h
        elif h > FW9_OCCUPIED_HI_MHZ:
            clear = h - FW9_OCCUPIED_HI_MHZ
        else:
            clear = -min(h - FW9_OCCUPIED_LO_MHZ, FW9_OCCUPIED_HI_MHZ - h)
        out.append((n, h, clear))
    return out


def fw9_check_flash_clock(f_hz: int, board: str, where: str = "SPI flash clock") -> list[str]:
    """FW-9 verdict for a SPI flash clock of f_hz: [] if allowlisted and clear of the channels."""
    f = Fraction(int(f_hz), 1_000_000)
    probs = []
    if f in FW9_FORBIDDEN_MHZ:
        return [f"{where}: {float(f):g} MHz is forbidden outright: {FW9_FORBIDDEN_MHZ[f]}"]
    harm = fw9_flash_harmonics(f)
    if not harm:
        return []
    land = ", ".join(f"{n} x {float(f):g} = {float(h):.3f} MHz ({float(c):+.3f} MHz clear)" for n, h, c in harm)
    entry = FW9_FLASH_CLOCKS.get(f)
    if entry is None:
        probs.append(f"{where}: {float(f):g} MHz is not in gateware/build.py FW9_FLASH_CLOCKS (in-window harmonics: {land}) -- FW-9")
    elif entry[0] is not None and board not in entry[0]:
        probs.append(f"{where}: {float(f):g} MHz is allowlisted only for board(s) {', '.join(entry[0])}, not {board!r}")
    bad = [(n, h, c) for n, h, c in harm if c < FW9_FLASH_GUARD_MHZ]
    if bad:
        probs.append(f"{where}: {float(f):g} MHz puts harmonics on or within {float(FW9_FLASH_GUARD_MHZ):g} MHz of the "
                     f"occupied GLONASS channels ({float(FW9_OCCUPIED_LO_MHZ)}..{float(FW9_OCCUPIED_HI_MHZ)} MHz): "
                     + ", ".join(f"{n} x = {float(h):.3f} MHz ({float(c):+.3f})" for n, h, c in bad) + " -- FW-9")
    return probs


def fw9_check_litex_flash(build_dir, board: str) -> list[str]:
    """FW-9 check of a LiteX build's SPI flash clock (csr.csv constant spiflash_phy_frequency; a
    build without a flash core passes) and, by the same rule, of the STM32 link's SCK (constant
    glonass_mcu_spi_sck_hz, soc.py --host-link mcu_spi: it bursts during RF sampling as the XIP flash
    clock does).  The soc.py pre-bitstream gate and --fw9-check call it."""
    build_dir = Path(build_dir)
    csv = build_dir / "csr.csv"
    if not csv.is_file():
        csv = build_dir.parent / "csr.csv"
    if not csv.is_file():
        # a netlist-only directory (no LiteX constants): nothing says it has a flash core; soc.py's
        # pre-bitstream gate always has csr.csv (the LiteX builder writes it before synthesis)
        return []
    freq = sck = None
    for line in csv.read_text(encoding="utf-8", errors="replace").splitlines():
        f = line.split(",")
        if len(f) >= 3 and f[0] == "constant" and f[1] == "spiflash_phy_frequency":
            freq = int(f[2], 0)
        if len(f) >= 3 and f[0] == "constant" and f[1] == "glonass_mcu_spi_sck_hz":
            sck = int(f[2], 0)
    probs = [] if freq is None else fw9_check_flash_clock(freq, board)
    if sck is not None:
        probs += fw9_check_flash_clock(sck, board, "MCU link SCK")
    return probs


def fw9_flash_summary(build_dir) -> list[str]:
    """One summary line for a LiteX build's SPI flash clock (empty if it has no flash core)."""
    build_dir = Path(build_dir)
    csv = build_dir / "csr.csv" if (build_dir / "csr.csv").is_file() else build_dir.parent / "csr.csv"
    if not csv.is_file():
        return []
    consts = {}
    for line in csv.read_text(encoding="utf-8", errors="replace").splitlines():
        f = line.split(",")
        if len(f) >= 3 and f[0] == "constant":
            consts[f[1]] = f[2]
    out = []
    if "glonass_mcu_spi_sck_hz" in consts:
        s = Fraction(int(consts["glonass_mcu_spi_sck_hz"]), 1_000_000)
        out.append(f"MCU link SCK {float(s):g} MHz (64-byte frames, at least every 1 ms, also during RF sampling); "
                   "in-window harmonics " + ", ".join(f"x{n} = {float(h):.3f} MHz ({float(c):+.3f} MHz clear of the "
                                                      f"channels)" for n, h, c in fw9_flash_harmonics(s)))
    if "spiflash_phy_frequency" not in consts:
        return out
    f = Fraction(int(consts["spiflash_phy_frequency"]), 1_000_000)
    harm = ", ".join(f"x{n} = {float(h):.3f} MHz ({float(c):+.3f} MHz clear of the channels)"
                     for n, h, c in fw9_flash_harmonics(f))
    if consts.get("glonass_xip", "0") not in ("0", "None"):
        mode = "XIP: bursts on every cache refill, also during RF sampling"
    elif "glonass_xip_bios_offset" in consts and "glonass_flash_master" in consts:
        # the SDRAM SoC with the flash master (firmware/gnss/update.h): at boot, and during an update,
        # also while the receiver samples RF -- the same clock as the XIP builds run all the time, so the same rule
        mode = ("boot, and while the firmware's update service writes it (flash master), also during RF sampling: "
                "the BIOS executes from the flash and copies the firmware into the SDRAM")
    elif "glonass_xip_bios_offset" in consts:  # the SDRAM SoC: BIOS in the flash, firmware in SDRAM
        mode = "boot only: the BIOS executes from the flash and copies the firmware into the SDRAM"
    else:
        mode = "boot-time flash access only"
    return [f"SPI flash clock {float(f):g} MHz ({mode}); in-window harmonics {harm}"] + out


def fw9_summary(netlist, nextpnr_text: str) -> list[str]:
    """Human-readable lines for the build log."""
    inputs, derived = fw9_parse_nextpnr(nextpnr_text)
    lines = []
    for cell in fw9_pll_cells(netlist):
        prm = cell["params"]
        f_in = inputs.get(cell["name"])
        fb_key = _FW9_FEEDBACK_DIV.get(str(prm.get("FEEDBK_PATH", "CLKOP")), "CLKOP_DIV")
        vco = (f_in / int(prm.get("CLKI_DIV", 1)) * int(prm.get("CLKFB_DIV", 1)) * int(prm.get(fb_key, 8))) if f_in else None
        lines.append(f"EHXPLLL {cell['name']}: CLKI {float(f_in) if f_in else '?'} MHz (nextpnr), "
                     f"VCO {float(vco) if vco else '?'} MHz, CLKOP {float(vco / int(prm.get('CLKOP_DIV', 8))) if vco else '?'} MHz")
    for net, f in derived:
        lines.append(f"derived constraint: net {net} = {float(f):g} MHz")
    return lines


_NEXTPNR_MARKER = "Max frequency for clock"


def fw9_find_litex_inputs(build_dir: Path) -> tuple[Path | None, Path | None]:
    """(yosys JSON, nextpnr log) of a LiteX build directory (or its gateware/ subdirectory)."""
    build_dir = Path(build_dir)
    gw = build_dir / "gateware" if (build_dir / "gateware").is_dir() else build_dir
    jsons = [p for p in sorted(gw.glob("*.json"))
             if p.name != "csr.json" and not p.name.endswith(("_report.json", "report.json"))]
    # the yosys netlist is the big one with a "modules" section; pick the newest candidate
    jsons.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    netlist = None
    for p in jsons:
        with open(p, "r", encoding="utf-8", errors="replace") as f:
            head = f.read(4096)
        if '"modules"' in head or '"creator"' in head:
            netlist = p
            break
    # Only the build's own directories: the parent (<build-root>) is shared by
    # every build, so a log found there says nothing about THIS netlist.
    logs = []
    for d in dict.fromkeys((gw, build_dir)):
        for pat in ("*.log", "*.rpt"):
            for p in d.glob(pat):
                try:
                    if _NEXTPNR_MARKER in p.read_text(encoding="utf-8", errors="replace"):
                        logs.append(p)
                except OSError:
                    pass
    if logs:
        logs.sort(key=lambda p: p.stat().st_mtime, reverse=True)
        return netlist, logs[0]
    return netlist, None


def fw9_check_litex(build_dir: str, board: str, json_path: str | None = None, log_path: str | None = None) -> int:
    """Standalone FW-9 gate for a LiteX build.  0 clean, 1 violations, 2 inputs missing."""
    found_json, found_log = fw9_find_litex_inputs(Path(build_dir))
    netlist = Path(json_path) if json_path else found_json
    log = Path(log_path) if log_path else found_log
    if netlist is None or not netlist.is_file():
        print(f"build.py: FW-9: no yosys JSON netlist found in {build_dir} (give --fw9-json)", file=sys.stderr)
        return 2
    if log is None or not log.is_file():
        print(f"build.py: FW-9: no nextpnr log (a *.log/*.rpt containing {_NEXTPNR_MARKER!r}) found for "
              f"{build_dir} (give --fw9-log)", file=sys.stderr)
        return 2
    text = log.read_text(encoding="utf-8", errors="replace")
    if _NEXTPNR_MARKER not in text:
        print(f"build.py: FW-9: {log} is not a nextpnr log (no {_NEXTPNR_MARKER!r})", file=sys.stderr)
        return 2
    # nextpnr reads the netlist and writes its log afterwards: a log older than the netlist
    # belongs to an earlier build
    if log.stat().st_mtime < netlist.stat().st_mtime:
        print(f"build.py: FW-9: {log} is older than {netlist} -- they are not from the same build "
              f"(re-run the build, or give matching --fw9-json / --fw9-log)", file=sys.stderr)
        return 2
    print(f"== FW-9 check (LiteX build): board={board}\n  netlist {netlist}\n  nextpnr {log}")
    for line in fw9_summary(str(netlist), text) + fw9_flash_summary(Path(build_dir)):
        print("  " + line)
    problems = fw9_check(board, str(netlist), text)
    problems += fw9_check_litex_flash(Path(build_dir), board)
    if problems:
        print("build.py: FW-9 clock rule VIOLATED:\n  " + "\n  ".join(problems))
        return 1
    print("  FW-9 OK: no PLL VCO / output / derived clock is 100 or 800 MHz or has a harmonic in "
          "1592.4..1611.6 MHz (allowlist applied)")
    return 0


def die(msg: str, code: int = 1) -> None:
    print(f"build.py: ERROR: {msg}", file=sys.stderr)
    sys.exit(code)


def q(s: str) -> str:
    return f'"{s}"' if " " in s else s


# ----------------------------------------------------------------------------- toolchain
def setup_toolchain(required: list[str]) -> None:
    """Make sure the OSS CAD Suite binaries AND their lib/ directory are on PATH."""
    ocs_env = os.environ.get("OSS_CAD_SUITE")
    ocs = Path(ocs_env) if ocs_env else DEFAULT_OCS
    if shutil.which("yosys") is None:
        if not ((ocs / "bin" / "yosys.exe").exists() or (ocs / "bin" / "yosys").exists()):
            die(
                f"yosys not on PATH and OSS CAD Suite not found at {ocs}. "
                "Source gateware/env.sh (or env.ps1) or set OSS_CAD_SUITE."
            )
        os.environ["PATH"] = os.pathsep.join([str(ocs / "bin"), str(ocs / "lib"), os.environ.get("PATH", "")])
    # bin on PATH but lib missing -> the .exe dies with 0xC0000135 (missing DLL).  Fix silently.
    yosys = shutil.which("yosys")
    if yosys:
        bin_dir = Path(yosys).resolve().parent
        lib_dir = bin_dir.parent / "lib"
        if lib_dir.is_dir() and str(lib_dir) not in os.environ.get("PATH", "").split(os.pathsep):
            os.environ["PATH"] = os.pathsep.join([str(lib_dir), os.environ.get("PATH", "")])
    missing = [t for t in required if shutil.which(t) is None]
    if missing:
        die(f"tool(s) not found on PATH: {', '.join(missing)}")


def run(cmd: list[str], log: Path | None = None, cwd: Path | None = None, timeout: float | None = None,
        echo_output: bool = False) -> subprocess.CompletedProcess:
    print("+ " + " ".join(q(c) for c in cmd), flush=True)
    # Resolve the tool to its absolute path.  On Windows, ecppack (Project Trellis 1.4-82,
    # OSS CAD Suite 20260904) dies at start-up with STATUS_HEAP_CORRUPTION (0xC0000374,
    # rc 3221226356) and writes nothing when CreateProcess is handed the bare name
    # "ecppack"; invoked as ".../bin/ecppack.exe" it runs cleanly.  Resolving every tool
    # this way is harmless for the others.
    exe = shutil.which(cmd[0])
    if exe:
        cmd = [exe] + list(cmd[1:])
    try:
        proc = subprocess.run(
            cmd, cwd=str(cwd) if cwd else None, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, errors="replace", timeout=timeout,
        )
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") if isinstance(e.stdout, str) else (e.stdout or b"").decode("utf-8", "replace")
        out += f"\n*** TIMEOUT after {timeout} s ***\n"
        if log:
            log.write_text(out, encoding="utf-8")
        return subprocess.CompletedProcess(cmd, returncode=124, stdout=out, stderr="")
    if log:
        log.write_text(proc.stdout, encoding="utf-8")
    if echo_output and proc.stdout:
        print(proc.stdout, end="" if proc.stdout.endswith("\n") else "\n")
    return proc


def tail(text: str, n: int = 25) -> str:
    lines = text.rstrip("\n").split("\n")
    return "\n".join(lines[-n:])


# ----------------------------------------------------------------------------- bitstream
def run_ecppack(outdir: Path, cfg_out: Path, bit_out: Path, svf_out: Path) -> bool:
    """Run ecppack robustly on Windows.

    Project Trellis ecppack 1.4-82-g3afe7b5 (OSS CAD Suite 20260904) intermittently dies
    with STATUS_HEAP_CORRUPTION (0xC0000374 = rc 3221226356 / -1073740940) on Windows.
    Whether it crashes -- and whether before or after writing the outputs -- depends on the
    exact command-line bytes (absolute vs relative paths, --svf or not, argv[0] spelling);
    the .bit it does write is byte-identical across runs.  So: try several equivalent
    invocations (shortest relative form first, cwd = outdir), accept a run that exits 0 with
    the .bit present, and accept a crashed run only if a second run reproduces the .bit
    byte-for-byte.  The .svf is best-effort (only the .bit is needed for programming).
    """
    variants = [
        (["ecppack", "--svf", svf_out.name, cfg_out.name, bit_out.name], outdir),
        (["ecppack", cfg_out.name, bit_out.name], outdir),
        (["ecppack", "--svf", str(svf_out), str(cfg_out), str(bit_out)], outdir),
        (["ecppack", str(cfg_out), str(bit_out)], None),
    ]
    for i, (cmd, cwd) in enumerate(variants):
        bit_out.unlink(missing_ok=True)
        proc = run(cmd, log=outdir / ("ecppack.log" if i == 0 else f"ecppack_try{i}.log"), cwd=cwd)
        if not (bit_out.exists() and bit_out.stat().st_size > 0):
            print(f"  ecppack: attempt {i + 1} rc={proc.returncode}, no .bit written -> retrying another form")
            continue
        if proc.returncode == 0:
            if i > 0:
                print(f"  ecppack: OK on attempt {i + 1} (earlier form(s) crashed with the known 0xC0000374)")
            if not svf_out.exists():
                print("  ecppack: note: no .svf produced (only the .bit is needed for programming)")
            return True
        # crashed after writing something: verify by reproduction
        chk = outdir / f"{bit_out.stem}.recheck.bit"
        chk.unlink(missing_ok=True)
        run(["ecppack", cfg_out.name, chk.name], log=outdir / "ecppack_recheck.log", cwd=outdir)
        same = chk.exists() and chk.read_bytes() == bit_out.read_bytes()
        chk.unlink(missing_ok=True)
        if same:
            print(f"  ecppack: WARNING rc={proc.returncode} (0xC0000374 heap-corruption at exit); a second run "
                  f"reproduced the .bit byte-for-byte -> accepted")
            return True
        print(f"  ecppack: attempt {i + 1} rc={proc.returncode} and the .bit could not be reproduced -> retrying")
    return False


# ----------------------------------------------------------------------------- simulation
MODULE_RE = re.compile(r"^\s*module\s+([A-Za-z_][A-Za-z0-9_$]*)", re.M)


def find_tb_module(tb: Path) -> str:
    text = tb.read_text(encoding="utf-8", errors="replace")
    # strip comments so a commented-out module header is not picked
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    text = re.sub(r"//[^\n]*", "", text)
    m = MODULE_RE.search(text)
    return m.group(1) if m else tb.stem


def run_sims(tbs: list[str], timeout: float) -> bool:
    if tbs:
        files = [Path(t).resolve() for t in tbs]
        for f in files:
            if not f.exists():
                die(f"--sim {f}: not found")
    else:
        files = sorted(SIM.glob("tb_*.v")) if SIM.is_dir() else []
        if not files:
            print("  no testbenches found (gateware/sim/tb_*.v)")
            return True
    outdir = BUILD / "sim"
    outdir.mkdir(parents=True, exist_ok=True)
    lib_dirs = [RTL] + ([SIM_MODELS] if SIM_MODELS.is_dir() else [])
    results = []
    for tb in files:
        mod = find_tb_module(tb)
        vvp = outdir / f"{tb.stem}.vvp"
        log = outdir / f"{tb.stem}.log"
        cmd = ["iverilog", "-g2005", "-Wall", "-Wno-timescale", "-DSIMULATION", "-I", str(RTL)]
        for d in lib_dirs:
            cmd += ["-y", str(d)]
        cmd += ["-s", mod, "-o", str(vvp), str(tb)]
        proc = run(cmd, cwd=outdir)
        if proc.returncode != 0:
            log.write_text(proc.stdout, encoding="utf-8")
            print(tail(proc.stdout, 30))
            results.append((tb.name, "COMPILE-ERROR", ""))
            continue
        if proc.stdout.strip():
            print(tail(proc.stdout, 15))  # iverilog warnings
        # cwd = repo root: testbenches open their vector/hex files with repo-relative paths
        # (e.g. gateware/sim/glonass_code_vector.hex), the same convention as gateware/sim/run_all.sh.
        proc = run(["vvp", "-n", str(vvp)], log=log, cwd=REPO, timeout=timeout)
        out = proc.stdout
        failed = proc.returncode != 0 or "FAIL" in out
        has_pass = "PASS" in out
        if failed:
            print(tail(out, 30))
            why = "timeout" if proc.returncode == 124 else ("'FAIL' in output" if "FAIL" in out else f"rc={proc.returncode}")
            results.append((tb.name, "FAIL", why))
        else:
            results.append((tb.name, "PASS" if has_pass else "PASS?", "" if has_pass else "no 'PASS' line printed"))
    print("\n  simulation summary:")
    ok = True
    for name, status, why in results:
        ok &= status in ("PASS", "PASS?")
        print(f"    {status:<14} {name}  {why}")
    print(f"  logs: {outdir}")
    return ok


# ----------------------------------------------------------------------------- main
def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", choices=FW9_BOARDS, default="carrier",
                    help="with --fw9-check: the FW-9 board name (default carrier; carrier_selftest for the self-test image)")
    ap.add_argument("--sim", nargs="*", metavar="TB.v", help="run testbenches (default: all gateware/sim/tb_*.v)")
    ap.add_argument("--sim-timeout", type=float, default=300.0, help="per-testbench vvp timeout in s (default 300)")
    ap.add_argument("--tools", action="store_true", help="print tool versions and exit")
    ap.add_argument("--fw9-check", metavar="LITEX_BUILD_DIR",
                    help="run the FW-9 gate on a LiteX build's yosys JSON + nextpnr log and exit")
    ap.add_argument("--fw9-json", metavar="FILE", help="with --fw9-check: the yosys JSON netlist")
    ap.add_argument("--fw9-log", metavar="FILE", help="with --fw9-check: the nextpnr log")
    args = ap.parse_args(argv)

    if args.fw9_check:
        return fw9_check_litex(args.fw9_check, args.board, args.fw9_json, args.fw9_log)

    want_sim = args.sim is not None
    if not (want_sim or args.tools):
        ap.error("nothing to do: give --fw9-check BUILD_DIR, --sim (simulation) or --tools")
    setup_toolchain(["iverilog", "vvp"] if want_sim else ["yosys"])

    if args.tools:
        for tool, flag in (("yosys", "-V"), ("nextpnr-ecp5", "--version"), ("ecppack", "--help"),
                           ("iverilog", "-V"), ("vvp", "-V")):
            p = subprocess.run([tool, flag], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace")
            lines = [l for l in p.stdout.splitlines() if l.strip()]
            # ecppack has no --version; its usage banner names itself on the 2nd line.
            first = next((l for l in lines if "bitstream packer" in l), lines[0] if lines else "?")
            print(f"  {tool:<13} {first.split(': ', 1)[-1] if tool == 'ecppack' else first}")
        if not want_sim:
            return 0

    print("== simulation")
    if not run_sims(args.sim, args.sim_timeout):
        print("build.py: simulation FAILED")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
