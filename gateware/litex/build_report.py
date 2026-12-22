#!/usr/bin/env python3
"""Resource / timing / FW-9 table of LiteX builds, from each build's own nextpnr log.

    python gateware/litex/build_report.py [--md] <build dir> [<build dir> ...]

For every <build dir> (a soc.py --output-dir): the LAST "Device utilisation" block of
<dir>/gateware/build.log (post-route), the LAST (post-route) Fmax per clock domain, whether a .bit
exists (soc.py only runs ecppack when FW-9 and timing pass), and the FW-9 verdict recomputed by
gateware/build.py on the build's own yosys JSON + nextpnr log + flash clock, with the FW-9 allowlist
of the board the build is for (glonass/boards.py build_board).  Clock names are shortened where the net
name says which clock it is: j1_clkout_19m2 -> clk_adc, clk96_clk and carriercrg1 -> clk96 (the correlator),
carriercrg0 -> sys, carriercrg_clkos2 -> flash_phy (soc.py --xip-flash-36mhz).  The numbers in the net names
move with the build's options: tell the others apart by the frequency after the @ (48 sys, 96 clk96).
"""
from __future__ import annotations

import argparse
import importlib.util
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

import memmap  # noqa: E402

FMAX_RE = re.compile(r"Max frequency for clock\s+'([^']+)': ([0-9.]+) MHz \((PASS|FAIL) at ([0-9.]+) MHz\)")
KEYS = ("TRELLIS_COMB", "TRELLIS_FF", "TRELLIS_RAMW", "DP16KD", "MULT18X18D", "EHXPLLL")


def short(clk: str) -> str:
    for pat, name in (("carriercrg0", "sys"), ("clk96_clk", "clk96"), ("carriercrg1", "clk96"),
                      ("carriercrg_clkos2", "flash_phy"), ("clkout_19m2", "clk_adc")):
        if pat in clk:
            return name
    return clk


def one(d: Path) -> dict:
    gw = d / "gateware"
    log = gw / "build.log"
    r: dict = {"dir": str(d), "util": {}, "fmax": {}, "bit": (gw / "glonass_soc.bit").exists()}
    if not log.exists():
        r["error"] = "no build.log"
        return r
    text = log.read_text(encoding="utf-8", errors="replace")
    blocks = text.split("Info: Device utilisation:")
    if len(blocks) > 1:
        for l in blocks[-1].splitlines()[1:40]:
            m = re.match(r"Info:\s+(\S+):\s+(\d+)/\s*(\d+)\s+(\d+)%", l)
            if m:
                r["util"][m.group(1)] = (int(m.group(2)), int(m.group(3)), int(m.group(4)))
    for m in FMAX_RE.finditer(text):
        r["fmax"][short(m.group(1))] = (float(m.group(2)), m.group(3), float(m.group(4)))
    r["seed"] = (re.search(r"--seed (\d+)", text) or [None, "?"])[1]
    r["finished"] = "Program finished normally" in text
    try:
        spec = importlib.util.spec_from_file_location("gw_build", REPO / "gateware" / "build.py")
        b = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(b)
        js = gw / "glonass_soc.json"
        board = r["board"] = memmap.boards_module().build_board(d) or "carrier"
        probs = b.fw9_check(board, str(js), text) + b.fw9_check_litex_flash(d, board)
        r["fw9"] = "PASS" if not probs else "FAIL: " + "; ".join(probs)
    except Exception as e:  # noqa: BLE001
        r["fw9"] = f"n/a ({e})"
    return r


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dirs", nargs="+", type=Path)
    ap.add_argument("--md", action="store_true", help="markdown table")
    a = ap.parse_args(argv)
    rows = [one(d) for d in a.dirs]
    clocks = sorted({c for r in rows for c in r["fmax"]}, key=lambda c: ("sys", "clk96", "clk_adc").index(c)
                    if c in ("sys", "clk96", "clk_adc") else 9)
    hdr = ["build", "seed"] + list(KEYS) + [f"Fmax {c}" for c in clocks] + ["FW-9", ".bit"]
    out = []
    if a.md:
        out.append("| " + " | ".join(hdr) + " |")
        out.append("|" + "---|" * len(hdr))
    for r in rows:
        cells = [Path(r["dir"]).name, str(r.get("seed", "?"))]
        for k in KEYS:
            u = r["util"].get(k)
            cells.append(f"{u[0]}/{u[1]} ({u[2]}%)" if u else "-")
        for c in clocks:
            f = r["fmax"].get(c)
            cells.append(f"{f[0]:.2f} {f[1]} @{f[2]:.2f}" if f else "-")
        cells += [r.get("fw9", "-")[:60], "yes" if r["bit"] else "no"]
        out.append(("| " + " | ".join(cells) + " |") if a.md else "  ".join(cells))
    print("\n".join(out))
    return 0


if __name__ == "__main__":
    sys.exit(main())
