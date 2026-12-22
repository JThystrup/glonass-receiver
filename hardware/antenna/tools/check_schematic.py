#!/usr/bin/env python3
"""Check the LNA schematic with KiCad's own tools: ERC, and the exported netlist against
gen_schematic.EXPECTED (every pin on its intended net, nothing extra, nothing missing).

    python check_schematic.py        exit 0 = clean
"""
import os, sys, subprocess, json, tempfile
sys.path.insert(0, os.path.dirname(__file__))
from sexpr import parse, find, find1
from gen_schematic import EXPECTED, PARTS

HERE = os.path.dirname(os.path.abspath(__file__))
KDIR = os.path.abspath(os.path.join(HERE, "..", "kicad"))
SCH = os.path.join(KDIR, "glonass_lna.kicad_sch")
CLI = os.environ.get("KICAD_CLI", r"C:\Program Files\KiCad\10.0\bin\kicad-cli.exe")


def netlist(path):
    """{net name without the sheet prefix: sorted ['REF.pin', ...]} from a kicad-cli kicadsexpr netlist."""
    root = parse(open(path, encoding="utf-8").read())[0]
    out = {}
    for n in find(find1(root, "nets"), "net"):
        name = str(find1(n, "name")[1]).lstrip("/")
        out[name] = sorted(f"{find1(x, 'ref')[1]}.{find1(x, 'pin')[1]}" for x in find(n, "node"))
    return out


def main():
    tmp = tempfile.mkdtemp()
    fails = []
    erc = os.path.join(tmp, "erc.json")
    subprocess.run([CLI, "sch", "erc", "--format", "json", "--severity-all", "-o", erc, SCH], check=True,
                   capture_output=True)
    rep = json.load(open(erc, encoding="utf-8"))
    viol = [v for s in rep.get("sheets", []) for v in s.get("violations", [])]
    for v in viol:
        print("ERC %-8s %-28s %s" % (v["severity"], v["type"], v["description"]))
        for it in v.get("items", []):
            print("      ", it.get("description"))
    errors = [v for v in viol if v["severity"] == "error"]
    if errors:
        fails.append("%d ERC errors" % len(errors))
    net = os.path.join(tmp, "lna.net")
    subprocess.run([CLI, "sch", "export", "netlist", "--format", "kicadsexpr", "-o", net, SCH], check=True,
                   capture_output=True)
    got = netlist(net)
    by_pins = {tuple(v): k for k, v in got.items()}
    for name, pins in EXPECTED.items():
        key = tuple(sorted(pins))
        if key not in by_pins:
            near = [(k, v) for k, v in got.items() if set(v) & set(pins)]
            fails.append("net %s %s not found; overlapping nets: %s" % (name, key, near))
        elif name in ("GND", "VDD") or not name.startswith("PON"):
            if by_pins[key] != name and name not in ("PON1", "PON2"):
                fails.append("net %s exists but is named %s" % (name, by_pins[key]))
    exp_pins = {p for v in EXPECTED.values() for p in v}
    got_pins = {p for v in got.values() for p in v if not p.startswith("#")}
    extra = got_pins - exp_pins
    # U3 pin 4 is the regulator's hidden no-connect pin; KiCad lists it on its own unconnected net
    extra -= {"U3.4"}
    if extra:
        fails.append("pins on unexpected nets: %s" % sorted(extra))
    if exp_pins - got_pins:
        fails.append("pins missing from the netlist: %s" % sorted(exp_pins - got_pins))
    refs = {p.split(".")[0] for p in got_pins}
    if refs != set(PARTS):
        fails.append("reference mismatch: %s" % sorted(refs ^ set(PARTS)))
    print("nets:", len(got), " ERC violations:", len(viol), " (errors %d)" % len(errors))
    for f in fails:
        print("FAIL", f)
    print("SCHEMATIC CHECK", "FAILED" if fails else "PASSED")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
