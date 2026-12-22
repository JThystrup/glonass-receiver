#!/usr/bin/env python3
"""Generate gateware/boards/carrier.lpf from the carrier's pin allocation.

Inputs (read only: the hardware design owns them):
  hardware/lib/carrier_pin_allocation.json  -- net -> caBGA256 ball, per functional block
  hardware/lib/FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv -- Lattice pinout: ball -> pad, bank, dual function

Output:
  gateware/boards/carrier.lpf  -- nextpnr-ecp5 constraints; gateware/litex/platforms/carrier.py reads the
  ports from it.

Port naming (carrier net -> gateware port):
  unitB_rf   CLKOUT_19M2, ADC_I1 ...   -> clkout_19m2, adc_i1 ...
  unitA_fifo FT_xxx -> ft_xxx ; FDn -> ft_d[n]
  sdram      SDRAM_xxx -> sdram_xxx ; SDRAM_An/DQn/BAn -> sdram_a[n] / sdram_dq[n] / sdram_ba[n]
  unitE_misc USER_LED -> led ; USER_BTN_N -> btn_n ; FPGA_TPn -> fpga_tpn
  mcu_link   MCU_xxx -> mcu_xxx

I/O standard is decided per BALL from the Lattice CSV bank column, not per block:
  bank 7 -> LVCMOS25   (carrier rail +2V5_IO7; hardware/INTERFACE.md "Constraint-file
                        requirement: bank 7 must be declared LVCMOS25")
  others -> LVCMOS33   (+3V3_DIG)
and the JSON block's declared "banks" field is cross-checked against the CSV; a mismatch
is an error, because a wrong bank means a wrong rail.

The output is deterministic (sorted, no timestamps): tests/test_carrier_lpf.py regenerates
it into a temp file and requires byte-identity with the committed carrier.lpf.

Usage:
  python gateware/tools/gen_carrier_lpf.py            # rewrite gateware/boards/carrier.lpf
  python gateware/tools/gen_carrier_lpf.py --check    # exit 1 if the committed file is stale
  python gateware/tools/gen_carrier_lpf.py -o out.lpf
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
DEFAULT_JSON = REPO / "hardware" / "lib" / "carrier_pin_allocation.json"
DEFAULT_CSV = REPO / "hardware" / "lib" / "FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv"
DEFAULT_OUT = REPO / "gateware" / "boards" / "carrier.lpf"

# Rail per bank on the carrier (hardware/INTERFACE.md).
BANK_IO_TYPE = {"7": "LVCMOS25"}
DEFAULT_IO_TYPE = "LVCMOS33"

# Block emission order and human titles (fixed, so the output is stable).
BLOCKS = [
    ("unitB_rf", "J3 RF-module interface (carrier J3 <- RF module J401): inputs bank 0 @ +3V3_DIG, outputs bank 7 @ +2V5_IO7"),
    ("unitA_fifo", "FT2232H synchronous FIFO (unit A), bank 2"),
    ("sdram", "SDRAM (banks 1, 3, 6)"),
    ("unitE_misc", "User LED / button / test points (unit E), bank 0"),
    ("mcu_link", "STM32G474 SPI slave link + 19.2 MHz HSE pass-through (sheet MCU), bank 0"),
]

# J1 contract (hardware/INTERFACE.md): net -> (J1 pin, direction as seen from the FPGA).
J1_SIGNALS = {
    "CLKOUT_19M2": (4, "in  (clock)"),
    "ADC_I1": (6, "in"),
    "ADC_I0": (8, "in"),
    "ADC_Q1": (10, "in"),
    "ADC_Q0": (12, "in"),
    "SPI_CS_N": (14, "out"),
    "SPI_SCLK": (16, "out"),
    "SPI_SDATA": (18, "out"),
    "PLL_LD": (19, "in"),
    "ANTFLAG": (20, "in"),
}

# Per-port overrides.  Everything else: PULLMODE=NONE, no FREQUENCY.
PULLMODE = {
    "spi_cs_n": "UP",  # HW-8: high while the MAX2769B waits for its first frame
    # J3 inputs from the RF module: the weak pull-down keeps them from floating when no module is fitted
    "adc_i0": "DOWN",
    "adc_i1": "DOWN",
    "adc_q0": "DOWN",
    "adc_q1": "DOWN",
    "antflag": "DOWN",
    "pll_ld": "DOWN",
    "clkout_19m2": "DOWN",
}
FREQUENCY_MHZ = {
    "clkout_19m2": "19.2",  # MAX2769B CLKOUT = ADC sample clock
    "ft_clk60": "60",  # FT2232H sync-FIFO clock (input to the FPGA)
}
# Extra IOBUF attributes (FPGA-TN-02032: LVCMOS33 DRIVE = 4/8/12/16 mA, SLEWRATE = SLOW/FAST).
IOBUF_EXTRA = {
    # 19.2 MHz to the STM32 HSE input through R51 (33R series).  The net starts under the RF
    # module and 83 x 19.2 MHz = 1593.6 MHz is in the sampled L1OF band: weakest driver, slow edge.
    "mcu_clk_19m2": "DRIVE=4 SLEWRATE=SLOW",
}


def port_name(block: str, net: str) -> str:
    """Map a carrier net name to the gateware top-level port name."""
    if block == "unitA_fifo":
        m = re.fullmatch(r"FD(\d+)", net)
        if m:
            return f"ft_d[{int(m.group(1))}]"
    if block == "sdram":
        m = re.fullmatch(r"SDRAM_(A|DQ|BA)(\d+)", net)
        if m:
            return f"sdram_{m.group(1).lower()}[{int(m.group(2))}]"
    if block == "unitE_misc":
        if net == "USER_LED":
            return "led"
        if net == "USER_BTN_N":
            return "btn_n"
    return net.lower()


def natural_key(s: str):
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]


def load_pinout(csv_path: Path) -> dict[str, dict[str, str]]:
    """Lattice FPGA-SC-02033 CSV -> {caBGA256 ball: {pad, bank, dual}}."""
    balls: dict[str, dict[str, str]] = {}
    with csv_path.open(newline="", encoding="utf-8", errors="replace") as fh:
        rows = csv.reader(fh)
        header = None
        for row in rows:
            if not row or row[0].startswith("#"):
                continue
            if header is None:
                if row[0] == "PAD":
                    header = row
                continue
            rec = dict(zip(header, row))
            ball = rec.get("CABGA256", "-").strip()
            if not ball or ball == "-":
                continue
            balls[ball] = {
                "pad": rec.get("Pin/Ball Function", "").strip(),
                "bank": rec.get("Bank", "").strip(),
                "dual": rec.get("Dual Function", "").strip(),
            }
    if header is None:
        raise ValueError(f"{csv_path}: no header row starting with 'PAD'")
    return balls


def generate(json_path: Path = DEFAULT_JSON, csv_path: Path = DEFAULT_CSV) -> str:
    alloc = json.loads(json_path.read_text(encoding="utf-8"))
    pinout = load_pinout(csv_path)

    seen_sites: dict[str, str] = {}
    seen_ports: dict[str, str] = {}
    out: list[str] = []
    w = out.append

    w("# gateware/boards/carrier.lpf -- GENERATED by gateware/tools/gen_carrier_lpf.py.  DO NOT EDIT.")
    w("#")
    w("# The FPGA of the GLONASS carrier board: the ball, I/O standard and pull of every port.")
    w("#")
    w("# Source of every ball: hardware/lib/carrier_pin_allocation.json")
    w(f"#   device : {alloc.get('device', '?')}")
    w("# Bank / pad per ball: hardware/lib/FPGA-SC-02033-2-0-ECP5U-25-Pinout.csv (CABGA256 column).")
    w("#")
    w("# I/O standards are per BANK RAIL (hardware/INTERFACE.md):")
    w("#   bank 7 = +2V5_IO7 -> LVCMOS25   (only the three FPGA->MAX2769B outputs live here: VOH <= 2.625 V")
    w("#                                    keeps the MAX2769B under its VCC+0.3 V abs-max)")
    w("#   module->FPGA inputs are on bank 0 (top bank, +3V3_DIG): a 2.5 V LEFT bank clamps 3.0 V inputs")
    w("#                                    (FPGA-TN-02032 4.8 / Table 4.2), top banks do not")
    w("#   all other banks = +3V3_DIG -> LVCMOS33")
    w("#")
    w("# The carrier has no oscillator for the FPGA: the system clock comes from CLKOUT_19M2, the RF module's")
    w("# 19.2 MHz.  FT_CLK60 (60 MHz) is the FT2232H's.")
    w("#")
    w("# Regenerate: python gateware/tools/gen_carrier_lpf.py   (--check to verify without writing)")
    w("")
    w("BLOCK RESETPATHS;")
    w("BLOCK ASYNCPATHS;")

    for block, title in BLOCKS:
        if block not in alloc["blocks"]:
            raise KeyError(f"{json_path}: block '{block}' missing")
        blk = alloc["blocks"][block]
        declared_banks = {b.strip() for b in str(blk.get("banks", "")).split(",") if b.strip()}
        assignments = blk["assignments"]

        w("")
        w("# " + "-" * 87)
        w(f"# {block}: {title}")
        if blk.get("note"):
            w(f"#   note: {blk['note']}")
        w("# " + "-" * 87)

        entries = []
        for net, ball in assignments.items():
            ball = ball.strip()
            info = pinout.get(ball)
            if info is None:
                raise ValueError(f"{block}/{net}: ball {ball} is not a caBGA256 I/O in the Lattice CSV")
            if declared_banks and info["bank"] not in declared_banks:
                raise ValueError(
                    f"{block}/{net}: ball {ball} is bank {info['bank']} per Lattice CSV, "
                    f"but the block declares banks {sorted(declared_banks)}"
                )
            port = port_name(block, net)
            if port in seen_ports:
                raise ValueError(f"port '{port}' from {block}/{net} collides with {seen_ports[port]}")
            if ball in seen_sites:
                raise ValueError(f"ball {ball} used by both {seen_sites[ball]} and {block}/{net}")
            seen_ports[port] = f"{block}/{net}"
            seen_sites[ball] = f"{block}/{net}"
            entries.append((port, net, ball, info))
        entries.sort(key=lambda e: natural_key(e[0]))

        if block == "unitB_rf":
            missing = sorted(set(J1_SIGNALS) - set(assignments))
            if missing:
                raise ValueError(f"unitB_rf is missing J1 nets: {missing}")
            w("#   J1 pin | net          | dir (FPGA)  | port        | ball | bank | Lattice pad / dual function")
            w("#   -------+--------------+-------------+-------------+------+------+----------------------------")
            for port, net, ball, info in sorted(entries, key=lambda e: J1_SIGNALS.get(e[1], (99, ""))[0]):
                pin, direction = J1_SIGNALS.get(net, ("?", "?"))
                dual = "" if info["dual"] in ("", "-") else f"  {info['dual']}"
                w(f"#   {pin!s:>6} | {net:<12} | {direction:<11} | {port:<11} | {ball:<4} | {info['bank']:>4} | {info['pad']}{dual}")
            w("#   J1 1,3 = +3V3_J1 (module regulates its own 3.0 V); J1 2,5,7,9,11,13,15,17 = GND.")

        for port, net, ball, info in entries:
            dual = "" if info["dual"] in ("", "-") else f", {info['dual']}"
            w(f"# {net} -> {ball} ({info['pad']}, bank {info['bank']}{dual})")
            w(f'LOCATE COMP "{port}" SITE "{ball}";')
            io_type = BANK_IO_TYPE.get(info["bank"], DEFAULT_IO_TYPE)
            pull = PULLMODE.get(port, "NONE")
            extra = f" {IOBUF_EXTRA[port]}" if port in IOBUF_EXTRA else ""
            w(f'IOBUF PORT "{port}" IO_TYPE={io_type} PULLMODE={pull}{extra};')
            if port in FREQUENCY_MHZ:
                w(f'FREQUENCY PORT "{port}" {FREQUENCY_MHZ[port]} MHz;')

        spares = blk.get("spares") or []
        if spares:
            spare_desc = []
            for s in spares:
                info = pinout.get(s)
                spare_desc.append(f"{s} ({info['pad']}, bank {info['bank']})" if info else s)
            w("# spares: " + "; ".join(spare_desc))

    w("")
    w("# " + "-" * 87)
    w(f"# {alloc.get('unexposed_io_balls', '')}")
    w("# " + "-" * 87)
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--json", type=Path, default=DEFAULT_JSON, help="carrier_pin_allocation.json")
    ap.add_argument("--csv", type=Path, default=DEFAULT_CSV, help="Lattice FPGA-SC-02033 pinout CSV")
    ap.add_argument("-o", "--out", type=Path, default=DEFAULT_OUT, help="output .lpf path")
    ap.add_argument("--check", action="store_true", help="do not write; exit 1 if --out is stale")
    args = ap.parse_args(argv)

    text = generate(args.json, args.csv)
    if args.check:
        current = args.out.read_text(encoding="utf-8").replace("\r\n", "\n") if args.out.exists() else None
        if current != text:
            print(f"STALE: {args.out} differs from the generator output (rerun without --check)", file=sys.stderr)
            return 1
        print(f"OK: {args.out} is up to date")
        return 0
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="utf-8", newline="\n") as fh:
        fh.write(text)
    print(f"wrote {args.out} ({text.count(chr(10))} lines)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
